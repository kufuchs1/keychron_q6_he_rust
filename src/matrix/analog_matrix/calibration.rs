//! First-boot guided calibration and EEPROM persistence.
//!
//! Factored out of `analog_matrix` as free functions (none needed `self`)
//! so the scanner type keeps a single inherent impl. Contains the two-phase
//! calibration sequence (zero-travel pass followed by full-travel press
//! pass) and the EEPROM read/write/verify logic. The continuous background
//! auto-calibration that runs during normal scanning lives in
//! [`KeyEntry`](super::types::KeyEntry) and is driven by [`scan`](super::scan).

use super::{KeyMatrix, scan_pass};
use crate::{
    backlight::processor::{BACKLIGHT_CH, BacklightCmd, CalibPhase},
    eeprom::Ft24c64,
    layout::{COL, MATRIX_TO_LED, ROW, VALID_ROWS_BY_COL, valid_readings},
    matrix::{
        analog_matrix::types::{
            CALIB_HOLD_DURATION_MS,
            CALIB_PRESS_THRESHOLD,
            CALIB_SETTLE_AFTER_ALL_DONE,
            HallCfg,
            KeyCalibState,
            REF_ZERO_TRAVEL,
            ZERO_TRAVEL_DEAD_ZONE,
            ZeroEstimator,
            entry_full_from,
            resting_zero,
            zero_plausible,
        },
        calib_store::{self, CALIB_BUF_LEN, EEPROM_BASE_ADDR},
        hc164_cols::Hc164Cols,
    },
};
use core::hint::{likely, unlikely};
use embassy_stm32::{adc::ConfiguredSequence, crc::Crc, i2c::mode::Master, pac::adc};
use embassy_time::{Duration, Instant};

/// Scans discarded at the start of the boot zero measurement, as in the
/// stock firmware: the first readings after power-up are unreliable.
const ZERO_DISCARD_PASSES: u8 = 5;

/// Recompute the hot-path calibration fields
/// for every key from the freshly measured zero-travel readings in
/// `zero_raw`, using the full-travel value stored in each
/// [`KeyEntry::entry_full`](super::types::KeyEntry::entry_full).
///
/// Called after EEPROM load and after first-boot calibration to make the
/// scan loop hot path purely arithmetic.
pub(super) fn apply_calib(keys: &mut KeyMatrix, zero_raw: &[[u16; COL]; ROW]) {
    for (col, key_col) in keys.iter_mut().enumerate() {
        for (key, zero_row) in key_col.iter_mut().zip(zero_raw.iter()) {
            if let Some(&zero) = zero_row.get(col) {
                key.apply_zero(zero);
            }
        }
    }
}

/// Measure every key's zero-travel (resting) ADC value over
/// `cfg.calib_passes` full-matrix scans.
///
/// All keys should be fully released during this pass. The first
/// [`ZERO_DISCARD_PASSES`] scans after the sequence starts are discarded
/// (the first readings after power-up are unreliable). Each key's samples go
/// through a [`ZeroEstimator`], which ignores outliers and keys touched for
/// part of the window. The result is reduced by [`ZERO_TRAVEL_DEAD_ZONE`] so
/// that the resting position sits cleanly below the measured value,
/// preventing ADC noise from producing spurious non-zero travel readings,
/// and then goes through [`resting_zero`], so a key held for the whole pass
/// falls back to the reference while dead sensors stay implausible.
pub(super) async fn calibrate_zero_raw(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    cfg: HallCfg,
) -> [[u16; COL]; ROW] {
    for _ in 0..ZERO_DISCARD_PASSES {
        scan_pass(cols, seq, buf, |_col, _readings| {}).await;
    }
    let mut estimators = [[ZeroEstimator::NEW; COL]; ROW];
    for _ in 0..cfg.calib_passes {
        scan_pass(cols, seq, buf, |col, readings| {
            for (est_row, &raw) in estimators.iter_mut().zip(readings.iter()) {
                if let Some(est) = est_row.get_mut(col) {
                    est.add(raw);
                }
            }
        })
        .await;
    }

    let mut result = [[REF_ZERO_TRAVEL; COL]; ROW];
    for (res_row, est_row) in result.iter_mut().zip(estimators.iter()) {
        for (res, est) in res_row.iter_mut().zip(est_row.iter()) {
            // Leave the REF_ZERO_TRAVEL initializer in place without samples
            // (calib_passes == 0).
            if let Some(rest) = est.finish() {
                *res = resting_zero(rest.saturating_sub(ZERO_TRAVEL_DEAD_ZONE));
            }
        }
    }
    result
}

/// Count sensor positions that both have a physical hall element and a
/// plausible zero-travel reading.
///
/// [`VALID_ROWS_BY_COL`] already filters to sensor-present positions; the
/// additional [`zero_plausible`] check discards any sensor whose resting
/// ADC is too far from [`REF_ZERO_TRAVEL`] to produce reliable calibration
/// data, using the same predicate that later decides
/// [`KeyEntry::is_calibrated`](super::types::KeyEntry::is_calibrated). The
/// result drives both the Phase A early-exit condition and the displayed
/// progress percentage so they agree on the denominator.
pub(super) fn count_real_sensors(zero_raw: &[[u16; COL]; ROW]) -> usize {
    let mut total: usize = 0;
    for (col_idx, valid) in VALID_ROWS_BY_COL.iter().enumerate() {
        for &row_u8 in valid.valid_rows() {
            let in_range = zero_raw
                .get(usize::from(row_u8))
                .and_then(|row_slice| row_slice.get(col_idx))
                .copied()
                .is_some_and(zero_plausible);
            if in_range {
                total = total.saturating_add(1);
            }
        }
    }
    total
}

/// Run the guided first-boot two-phase calibration, persist the result to
/// EEPROM, and apply it to `keys`.
///
/// Backlight signals during the process:
/// - **Amber** - zero-travel pass, all keys must be released.
/// - **Red → blue gradient with green per accepted key** - full-travel press
///   window; the background interpolates with progress while each accepted key
///   turns solid green individually.
/// - **Green blink ×3** - all keys accepted; keys may be released.
/// - **Green for 2 s** - calibration stored successfully.
/// - **Amber** - EEPROM write-back verification failed, or no key was pressed
///   at all; keyboard will re-calibrate on the next boot.
///
/// Keys not pressed during the full-travel window fall back to
/// `zero - DEFAULT_FULL_RANGE` so the keyboard remains functional. If no key
/// was accepted at all (the prompt was ignored, or this run was triggered by
/// an unreadable EEPROM), the result is used for this session only and the
/// EEPROM is left untouched, so a block that may still be readable is never
/// overwritten with default ranges.
pub(super) async fn run_first_boot_calib(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    cfg: HallCfg,
    eeprom: &mut Ft24c64<'_, Master>,
    crc: &mut Crc<'_>,
    keys: &mut KeyMatrix,
) {
    let mut eeprom_buf = [0_u8; CALIB_BUF_LEN];

    BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Zero)).await;
    let zero_raw = calibrate_zero_raw(cols, seq, buf, cfg).await;

    BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Full)).await;
    let (full_raw, accepted) = sample_full_raw(cols, seq, buf, cfg, &zero_raw).await;

    // Compute entry_full for every key from the measured zero and the
    // minimum ADC seen during the full-travel press window; see
    // `entry_full_from` for the never-pressed fallback policy.
    for (col, key_col) in keys.iter_mut().enumerate() {
        for (row, key) in key_col.iter_mut().enumerate() {
            let zero = zero_raw.get(row).and_then(|row_slice| row_slice.get(col)).copied().unwrap_or(REF_ZERO_TRAVEL);
            let seen_min = full_raw.get(row).and_then(|row_slice| row_slice.get(col)).copied().unwrap_or(u16::MAX);
            key.entry_full = entry_full_from(zero, seen_min);
        }
    }

    apply_calib(keys, &zero_raw);

    if accepted == 0 {
        BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Zero)).await;
        return;
    }

    calib_store::serialize(keys, &mut eeprom_buf, crc);

    // Verify by reading back into a separate buffer and comparing it byte
    // for byte with what was written, so the check cannot pass on bytes the
    // read never delivered. The read-back buffer starts as the bitwise
    // inverse of the block, so every byte must actually be overwritten.
    let mut readback = eeprom_buf.map(|byte| !byte);
    let verified = eeprom.erase().await.is_ok()
        && eeprom.write(EEPROM_BASE_ADDR, &eeprom_buf).await.is_ok()
        && eeprom.read(EEPROM_BASE_ADDR, &mut readback).await.is_ok()
        && readback == eeprom_buf;

    if !verified {
        // Signal amber so the user knows calibration will repeat on the
        // next boot.
        BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Zero)).await;
        return;
    }
    BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Done)).await;
}

/// Phase A of full-travel calibration: drive the per-key
/// Waiting → Holding → Accepted state machine, repaint each accepted key
/// green, push gradient progress updates, and exit early once all real
/// keys are accepted or the user-supplied `duration` elapses.
///
/// Updates `min_raw` with the deepest ADC reading seen per key
/// throughout the pass (even for keys that have already been accepted),
/// and returns the final accepted count so the caller can decide whether
/// to send the all-accepted backlight signal.
pub(super) async fn run_calib_press_phase(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    zero_raw: &[[u16; COL]; ROW],
    min_raw: &mut [[u16; COL]; ROW],
    total_keys: usize,
    duration: Duration,
) -> usize {
    let deadline = Instant::now().saturating_add(duration);
    let hold_duration = Duration::from_millis(CALIB_HOLD_DURATION_MS);
    let mut calib_state: [[KeyCalibState; COL]; ROW] = [[KeyCalibState::Waiting; COL]; ROW];
    let mut calibrated_count: usize = 0;
    let mut leds_done: u128 = 0;
    let mut pct: u8 = 0;
    let mut progress_dirty = false;

    while Instant::now() < deadline && calibrated_count < total_keys {
        scan_pass(cols, seq, buf, |col, readings| {
            // valid_readings yields only positions with a physical sensor;
            // columns with no sensors iterate zero times and never touch the
            // calibration state machine, matching the hot-path pattern in
            // `scan`.
            for (row_u8, raw) in valid_readings(col, readings) {
                let key_row = usize::from(row_u8);

                // Always track the deepest reading seen, regardless of
                // whether the key has been accepted yet.
                min_into(min_raw, key_row, col, raw);

                let Some(key_state) = calib_state.get_mut(key_row).and_then(|row_slice| row_slice.get_mut(col)) else {
                    continue;
                };

                // Skip keys already accepted.
                if likely(matches!(*key_state, KeyCalibState::Accepted)) {
                    continue;
                }

                let zero =
                    zero_raw.get(key_row).and_then(|row_slice| row_slice.get(col)).copied().unwrap_or(REF_ZERO_TRAVEL);
                let pressed = zero.saturating_sub(raw) >= CALIB_PRESS_THRESHOLD;

                match *key_state {
                    KeyCalibState::Waiting if pressed => {
                        // Start hold timer on first threshold crossing.
                        *key_state = KeyCalibState::Holding(Instant::now());
                    },
                    KeyCalibState::Holding(_) if !pressed => {
                        // Released before hold duration; reset so the user
                        // must press it all the way down again.
                        *key_state = KeyCalibState::Waiting;
                    },
                    KeyCalibState::Holding(first_seen) if unlikely(first_seen.elapsed() >= hold_duration) => {
                        // Hold duration satisfied; accept this key.
                        *key_state = KeyCalibState::Accepted;
                        calibrated_count = calibrated_count.saturating_add(1);

                        // Paint the key green and advance the gradient; sent
                        // once per pass below.
                        if let Some(led_row) = MATRIX_TO_LED.get(key_row)
                            && let Some(&Some(led_idx)) = led_row.get(col)
                            && let Some(bit) = 1_u128.checked_shl(u32::from(led_idx))
                        {
                            leds_done |= bit;
                        }
                        // Progress percentage in 0..=100; saturating at every
                        // step so a zero or overflowing total yields 0 rather
                        // than panicking.
                        pct = u8::try_from(calibrated_count.saturating_mul(100).checked_div(total_keys).unwrap_or(0))
                            .unwrap_or(100)
                            .min(100);
                        progress_dirty = true;
                    },
                    // Holding while still pressed but under the hold
                    // duration, Waiting while still released, or
                    // Accepted: no state change.
                    KeyCalibState::Accepted | KeyCalibState::Holding(_) | KeyCalibState::Waiting => {},
                }
            }
        })
        .await;
        // Best-effort: a blocking send would stall the calibration state
        // machine behind the backlight. The update is cumulative, so one
        // that does not fit is retried after the next pass.
        if progress_dirty {
            progress_dirty = BACKLIGHT_CH.sender().try_send(BacklightCmd::CalibProgress { leds_done, pct }).is_err();
        }
    }
    calibrated_count
}

/// Sample the matrix for `cfg.full_calib_duration` (or until all real
/// keys are accepted), recording the minimum ADC reading seen per key.
///
/// Lower ADC = more magnet travel, so the minimum reading over the window
/// is the deepest press seen. A key is accepted only after it has stayed
/// continuously below [`CALIB_PRESS_THRESHOLD`] for
/// [`CALIB_HOLD_DURATION_MS`]; releasing and re-pressing resets the timer.
/// The LED turns green only at acceptance, not at first crossing.
///
/// After all keys are accepted a [`CALIB_SETTLE_AFTER_ALL_DONE`]
/// continuation window keeps updating `min_raw` so the stored value
/// reflects the true bottom-out ADC, not merely the acceptance instant.
///
/// Returns the per-key minima and the number of keys accepted.
pub(super) async fn sample_full_raw(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    cfg: HallCfg,
    zero_raw: &[[u16; COL]; ROW],
) -> ([[u16; COL]; ROW], usize) {
    let mut min_raw = [[u16::MAX; COL]; ROW];
    let total_keys = count_real_sensors(zero_raw).max(1);

    let calibrated_count =
        run_calib_press_phase(cols, seq, buf, zero_raw, &mut min_raw, total_keys, cfg.full_calib_duration).await;

    // If all keys were accepted (not just a deadline timeout), signal the
    // backlight to blink green so the user knows to release their keys.
    // Best-effort: missing this signal only skips the animation.
    if calibrated_count >= total_keys {
        BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::AllAccepted)).await;
    }

    // Phase B: continue sampling for CALIB_SETTLE_AFTER_ALL_DONE regardless
    // of whether Phase A ended by full acceptance or timeout.  This gives
    // every accepted key time to reach its true bottom-out ADC rather than
    // storing the value at the moment of acceptance, and still captures the
    // deepest reading seen for any keys that ran out of time.
    settle_min_raw(cols, seq, buf, &mut min_raw, CALIB_SETTLE_AFTER_ALL_DONE).await;

    (min_raw, calibrated_count)
}

/// Phase B of full-travel calibration: continue updating `min_raw` for
/// `duration` without any state-machine work or backlight signaling, so
/// each key has time to settle to its true bottom-out ADC.
pub(super) async fn settle_min_raw(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    min_raw: &mut [[u16; COL]; ROW],
    duration: Duration,
) {
    let deadline = Instant::now().saturating_add(duration);
    while Instant::now() < deadline {
        scan_pass(cols, seq, buf, |col, readings| {
            for (row_u8, raw) in valid_readings(col, readings) {
                min_into(min_raw, usize::from(row_u8), col, raw);
            }
        })
        .await;
    }
}

/// Update the running per-key minimum at `(key_row, col)` with a new ADC
/// reading via safe indexing.
///
/// Out-of-bounds positions are silently skipped; `min_raw` is dimensioned to
/// match the matrix and the calling indices come from
/// [`crate::layout::valid_readings`] (backed by
/// [`crate::layout::VALID_ROWS_BY_COL`], which is bounded by `ROW`/`COL`),
/// so this only fires on a structural bug.
#[inline]
fn min_into(min_raw: &mut [[u16; COL]; ROW], key_row: usize, col: usize, raw: u16) {
    if let Some(cell) = min_raw.get_mut(key_row).and_then(|min_row| min_row.get_mut(col)) {
        *cell = (*cell).min(raw);
    }
}
