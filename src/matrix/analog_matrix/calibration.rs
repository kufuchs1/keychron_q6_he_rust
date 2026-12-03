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
    eeprom::{Ft24c64, PAGE_SIZE},
    layout::{COL, MATRIX_TO_LED, ROW, VALID_ROWS_BY_COL, valid_readings},
    matrix::{
        analog_matrix::types::{
            BOOT_ZERO_MAX,
            BOOT_ZERO_MIN,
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
        calib_store::{self, ALL_PAGES, BLOCK_PAGES, CALIB_BUF_LEN, SLOT_ADDRS, SlotImages, Slots},
        hc164_cols::Hc164Cols,
    },
};
use core::hint::{likely, unlikely};
use embassy_stm32::{adc::ConfiguredSequence, crc::Crc, i2c::mode::Master, pac::adc};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Instant};

/// Scans discarded at the start of the boot zero measurement, as in the
/// stock firmware: the first readings after power-up are unreliable.
const ZERO_DISCARD_PASSES: u8 = 5;

/// Auto-calibration results waiting for [`run_calib_store`]. A full channel
/// only delays an update: the key keeps it pending and retries.
pub(super) static CALIB_UPDATES: Channel<CriticalSectionRawMutex, CalibUpdate, 8> = Channel::new();

/// The calibration storage: the EEPROM, the CRC unit for the block checksum
/// and which of the two slots holds the current calibration.
pub(super) struct Storage<'borrow, 'peripherals> {
    /// CRC unit for the block checksum.
    pub crc:    &'borrow mut Crc<'peripherals>,
    /// The EEPROM holding both slots.
    pub eeprom: &'borrow mut Ft24c64<'peripherals, Master>,
    /// What each slot is known to hold.
    pub images: &'borrow mut SlotImages,
    /// Which slot holds the current calibration.
    pub slots:  &'borrow mut Slots,
}

/// What the calibration store keeps for the whole session. Lives in a static
/// so the boot code and then the store task can borrow it for `'static`
/// without a copy in either future.
pub(super) struct StoreState {
    /// The stored calibration of this session, patched and rewritten by
    /// [`run_calib_store`] whenever the auto-calibrator updates a key.
    pub block:  [u8; CALIB_BUF_LEN],
    /// What each slot is known to hold, read at boot and kept up to date by
    /// every verified write, so rewrites only send the changed pages.
    pub images: SlotImages,
    /// Which slot holds the current calibration.
    pub slots:  Slots,
}

impl StoreState {
    /// Nothing loaded or known yet.
    pub const EMPTY: Self = Self { block: [0; CALIB_BUF_LEN], images: SlotImages::UNKNOWN, slots: Slots::NONE };
}

/// An auto-calibration result that became the stored calibration of one key
/// and has to be written to the EEPROM.
pub(super) struct CalibUpdate {
    /// Full-travel reading to store.
    pub full:  u16,
    /// Column-major key index (`col * ROW + row`), as serialized.
    pub index: usize,
    /// Resting reading to store.
    pub zero:  u16,
}

/// Recompute the hot-path calibration fields
/// for every key from the zero-travel readings in `zero_raw`, using the
/// full-travel value stored in each
/// [`KeyEntry::entry_full`](super::types::KeyEntry::entry_full).
///
/// Used after first-boot calibration to make the scan loop hot path purely
/// arithmetic.
pub(super) fn apply_calib(keys: &mut KeyMatrix, zero_raw: &[[u16; COL]; ROW]) {
    for (col, key_col) in keys.iter_mut().enumerate() {
        for (key, zero_row) in key_col.iter_mut().zip(zero_raw.iter()) {
            if let Some(&zero) = zero_row.get(col) {
                key.apply_zero(zero);
            }
        }
    }
}

/// Apply the boot zero pass (`means`, see [`measure_zero_raw`]) to every key
/// with a sensor, the way the stock firmware does (see
/// [`KeyEntry::apply_boot_zero`](super::types::KeyEntry::apply_boot_zero)).
///
/// Returns whether the stored calibration should be written back: as in
/// stock, only when a key's resting point is stored for the first time and
/// every sensor's average was inside the boot resting window (no key held,
/// none out of range). Later moves of the zero only change the live
/// calibration for this session.
pub(super) fn apply_boot_zero(keys: &mut KeyMatrix, means: &[[u16; COL]; ROW]) -> bool {
    let mut changed = false;
    let mut all_in_window = true;
    for (col_idx, valid) in VALID_ROWS_BY_COL.iter().enumerate() {
        for &row_u8 in valid.valid_rows() {
            let row = usize::from(row_u8);
            let Some(&mean) = means.get(row).and_then(|means_row| means_row.get(col_idx)) else { continue };
            let Some(key) = keys.get_mut(col_idx).and_then(|key_col| key_col.get_mut(row)) else { continue };
            changed |= key.apply_boot_zero(mean);
            all_in_window &= (BOOT_ZERO_MIN..=BOOT_ZERO_MAX).contains(&mean);
        }
    }
    changed && all_in_window
}

/// Measure every key's resting ADC value over `passes` full-matrix scans.
///
/// All keys should be fully released during this pass. The first
/// [`ZERO_DISCARD_PASSES`] scans after the sequence starts are discarded
/// (the first readings after power-up are unreliable). Each key's samples go
/// through a [`ZeroEstimator`], which ignores outliers and keys touched for
/// part of the window; stock uses a plain average of 8 scans instead. The
/// dead zone, the resting window and the held-key handling are applied by the
/// callers. A key without samples (`passes == 0`) reads as
/// [`REF_ZERO_TRAVEL`].
pub(super) async fn measure_zero_raw(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    passes: u32,
) -> [[u16; COL]; ROW] {
    for _ in 0..ZERO_DISCARD_PASSES {
        scan_pass(cols, seq, buf, |_col, _readings| {}).await;
    }
    let mut estimators = [[ZeroEstimator::NEW; COL]; ROW];
    for _ in 0..passes {
        scan_pass(cols, seq, buf, |col, readings| {
            for (est_row, &raw) in estimators.iter_mut().zip(readings.iter()) {
                if let Some(est) = est_row.get_mut(col) {
                    est.add(raw);
                }
            }
        })
        .await;
    }
    estimators.map(|est_row| est_row.map(|est| est.finish().unwrap_or(REF_ZERO_TRAVEL)))
}

/// Write auto-calibration results to the EEPROM as they arrive, like the stock
/// firmware does. Runs as its own executor task, so the I2C transfers never
/// stall scanning and the scan's wakes never poll it.
///
/// `block` must hold the serialized calibration of the current session. Every
/// queued update patches its key's entry (updates that arrive during a write
/// are coalesced into the next one), and the block is written with the next
/// sequence number to the slot that does not hold the current calibration
/// (see [`Slots`] and [`write_slot`]), so a power loss mid-write leaves the
/// previous block intact. A failed write is retried with the next update.
/// Nothing is written while no valid calibration is stored.
pub(super) async fn run_calib_store(storage: Storage<'_, '_>, block: &mut [u8; CALIB_BUF_LEN]) -> ! {
    loop {
        let first = CALIB_UPDATES.receive().await;
        let mut patched = calib_store::set_entry(block, first.index, first.zero, first.full);
        while let Ok(update) = CALIB_UPDATES.try_receive() {
            patched |= calib_store::set_entry(block, update.index, update.zero, update.full);
        }
        // A session running on defaults (no slot could be read and the
        // first-boot calibration stored nothing) must not write: either slot
        // may still hold a good calibration that was only unreadable.
        if patched && storage.slots.has_current() {
            let (slot, seq) = storage.slots.next();
            calib_store::seal(block, seq, storage.crc);
            if write_slot(storage.eeprom, storage.images, slot, block).await {
                storage.slots.commit(slot, seq);
            }
        }
    }
}

/// Serialize `keys` into the calibration block, write it to the slot that does
/// not hold the current calibration (see [`Slots`]) and verify it by reading
/// it back. Returns whether the verified write succeeded; only then does the
/// written slot become the current one.
///
/// With `erase` the whole device is blanked first (first-boot calibration,
/// which takes about a second), so no older block in the other slot can
/// outrank the new one; the boot write-back only writes its slot.
pub(super) async fn store_calib(storage: &mut Storage<'_, '_>, keys: &KeyMatrix, erase: bool) -> bool {
    if erase {
        *storage.slots = Slots::NONE;
        storage.images.forget(0);
        storage.images.forget(1);
    }
    let (slot, seq) = storage.slots.next();
    let mut eeprom_buf = [0_u8; CALIB_BUF_LEN];
    calib_store::serialize(keys, seq, &mut eeprom_buf, storage.crc);
    let verified = (!erase || storage.eeprom.erase().await.is_ok())
        && write_slot(storage.eeprom, storage.images, slot, &eeprom_buf).await;
    if verified {
        storage.slots.commit(slot, seq);
    }
    verified
}

/// Verify that `slot` holds `block` by reading it back into the slot's image,
/// which becomes known on a match.
async fn verify_slot(
    eeprom: &mut Ft24c64<'_, Master>,
    images: &mut SlotImages,
    slot: usize,
    block: &[u8; CALIB_BUF_LEN],
) -> bool {
    let Some(&addr) = SLOT_ADDRS.get(slot) else { return false };
    let Some(readback) = images.readback_buf(slot, block) else { return false };
    eeprom.read(addr, readback).await.is_ok() && images.confirm(slot, block)
}

/// Write the pages of `block` selected by `pages` (bit `i` for bytes `32 i ..`)
/// to `slot`, each run of consecutive pages in one write.
async fn write_pages(eeprom: &mut Ft24c64<'_, Master>, slot: usize, block: &[u8; CALIB_BUF_LEN], pages: u32) -> bool {
    let Some(&addr) = SLOT_ADDRS.get(slot) else { return false };
    let mut page = 0_usize;
    while page < BLOCK_PAGES {
        let selected =
            |index: usize| u32::try_from(index).is_ok_and(|bit| pages.checked_shr(bit).unwrap_or(0) & 1 != 0);
        if !selected(page) {
            page = page.saturating_add(1);
            continue;
        }
        let mut end = page.saturating_add(1);
        while end < BLOCK_PAGES && selected(end) {
            end = end.saturating_add(1);
        }
        let start = page.saturating_mul(PAGE_SIZE);
        let stop = end.saturating_mul(PAGE_SIZE).min(CALIB_BUF_LEN);
        let (Some(chunk), Ok(offset)) = (block.get(start..stop), u16::try_from(start)) else { return false };
        if eeprom.write(addr.saturating_add(offset), chunk).await.is_err() {
            return false;
        }
        page = end;
    }
    true
}

/// Write `block` to `slot` and verify it by reading it back. Returns whether
/// the slot now holds `block`.
///
/// Only the pages that differ from what the slot is known to hold are written
/// ([`SlotImages::dirty_pages`]; every page when its content is unknown). The
/// slot is not the current one, so a torn write only invalidates it. If the
/// read-back does not match after a partial write, the whole block is written
/// and verified once more.
async fn write_slot(
    eeprom: &mut Ft24c64<'_, Master>,
    images: &mut SlotImages,
    slot: usize,
    block: &[u8; CALIB_BUF_LEN],
) -> bool {
    let pages = images.dirty_pages(slot, block);
    images.forget(slot);
    if write_pages(eeprom, slot, block, pages).await && verify_slot(eeprom, images, slot, block).await {
        return true;
    }
    pages != ALL_PAGES
        && write_pages(eeprom, slot, block, ALL_PAGES).await
        && verify_slot(eeprom, images, slot, block).await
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
    keys: &mut KeyMatrix,
    storage: &mut Storage<'_, '_>,
) {
    BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Zero)).await;
    let means = measure_zero_raw(cols, seq, buf, cfg.calib_passes).await;
    // Dead zone below the average; a key held during the pass falls back to
    // the reference while dead sensors stay implausible.
    let zero_raw =
        means.map(|means_row| means_row.map(|mean| resting_zero(mean.saturating_sub(ZERO_TRAVEL_DEAD_ZONE))));

    BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Full)).await;
    let (full_raw, accepted) = sample_full_raw(cols, seq, buf, cfg, &zero_raw).await;

    // Compute entry_full for every key from the measured zero and the
    // minimum ADC seen during the full-travel press window; see
    // `entry_full_from` for the never-pressed fallback policy.
    for (col, key_col) in keys.iter_mut().enumerate() {
        for (row, key) in key_col.iter_mut().enumerate() {
            let zero = zero_raw.get(row).and_then(|row_slice| row_slice.get(col)).copied().unwrap_or(REF_ZERO_TRAVEL);
            let seen_min = full_raw.get(row).and_then(|row_slice| row_slice.get(col)).copied().unwrap_or(u16::MAX);
            let mean = means.get(row).and_then(|row_slice| row_slice.get(col)).copied().unwrap_or(0);
            key.entry_full = entry_full_from(zero, seen_min);
            // Store the resting point only when it was measured cleanly
            // inside the boot window; otherwise the next boot measures it.
            key.entry_zero = if (BOOT_ZERO_MIN..=BOOT_ZERO_MAX).contains(&mean) { zero } else { 0 };
        }
    }

    apply_calib(keys, &zero_raw);

    if accepted == 0 {
        BACKLIGHT_CH.sender().send(BacklightCmd::CalibPhase(CalibPhase::Zero)).await;
        return;
    }

    if !store_calib(storage, keys, true).await {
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
