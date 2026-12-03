//! Hot-path matrix scan loop.
//!
//! Factored out of `analog_matrix` as free functions (they never needed
//! `self`) so the scanner type keeps a single inherent impl while this code
//! lives in its own module.
//!
//! The loop is double-buffered (pipelined): while the ADC+DMA converts the
//! currently selected column, the CPU processes the previous column's
//! readings in `process_column`, hiding the per-column processing window
//! behind the DMA transfer. Before each conversion the column gets its
//! settle time on a timer ([`Hc164Cols::settled`]), so the executor runs
//! other tasks or sleeps instead of spinning.
//! `process_column` is synchronous and only updates key state. A column whose
//! pressed set changed is re-selected and re-read twice before the change is
//! published (stock bounce re-check), so the per-key loop carries no await
//! points.

use crate::{
    board::{Q6RowPins, scan_timing},
    keyboard::send_key,
    layout::{COL, ROW, valid_readings},
    matrix::{
        analog_matrix::{
            AdcPart,
            KeyMatrix,
            calibration::{CALIB_UPDATES, CalibUpdate},
            scan_pass,
            types::{HallCfg, KeyEntry, RtTuning, VALID_RAW_MAX, VALID_RAW_MIN, coarse_ms_now},
        },
        hc164_cols::Hc164Cols,
    },
    usb::request_remote_wakeup,
    usb_state::{UsbReceiver, wait_active},
};
use core::{
    hint::{cold_path, likely, unlikely},
    mem::swap,
};
use embassy_futures::{
    join::join,
    select::{Either, select},
};
use embassy_stm32::{adc::ConfiguredSequence, exti::ExtiInput, gpio::Output, mode::Async, pac::adc};
use embassy_time::{Duration, Timer};

/// Delay after re-powering the hall-sensor rail before its readings are
/// trusted, letting the sensor outputs settle.
///
/// Hardware-dependent; validate on the board and lengthen if a key ever
/// phantom-wakes the host on resume.
const SENSOR_SETTLE: Duration = Duration::from_millis(2);

/// Number of throwaway matrix passes after re-powering the rail, before any
/// reading is trusted: at the start of every awake window and in the
/// spacebar wake check.
///
/// The first reads after power-up are unreliable (the stock firmware
/// discards several at boot for the same reason); flushing them keeps a
/// power-up transient from being mistaken for a keypress.
const SUSPEND_DISCARD_PASSES: u8 = 3;

/// Delay between the two press-detection passes that must agree before a
/// suspended keyboard wakes the host.
///
/// A power-up or sensor transient does not survive this gap, but a key a
/// user is actually holding does, so the host only wakes on a real press.
const SUSPEND_CONFIRM_DELAY: Duration = Duration::from_millis(8);

/// How long a confirmed spacebar wake keeps the matrix powered while waiting
/// for the host to resume before parking it again.
///
/// A host that has armed remote wakeup resumes within tens of milliseconds;
/// one that has not never resumes, and the hall-sensor rail must not stay on
/// through the rest of the suspend.
const RESUME_TIMEOUT: Duration = Duration::from_secs(1);

/// Extra reads of a column whose pressed set changed, before the change is
/// reported (stock: `ANALOG_DEBOUCE_TIME` 3, i.e. the first read plus two
/// re-checks). If any re-check disagrees with the first read, the change is
/// not reported on this pass and is retried on the next.
const BOUNCE_RECHECKS: u8 = 2;

/// Pressed-row masks (bit `row`) last reported to the keyboard task, one per
/// column. Differs from the key state while a change waits for the bounce
/// re-check.
type Reported = [u8; COL];

/// Process one column's ADC readings: advance the auto-calibrator, noise-gate
/// each populated row, recompute travel, and run the rapid-trigger state
/// machine, updating each key's `pressed` state.
///
/// `readings` must hold the row readings sampled while `col` was selected.
/// Columns with no sensors yield nothing from [`valid_readings`] and return
/// without touching the key-state machine.
#[optimize(speed)]
fn process_column(keys: &mut KeyMatrix, readings: &[u16; ROW], col: usize, tuning: RtTuning) {
    // valid_readings yields exactly the populated sensor positions (one
    // presence check per column instead of one per key); hoist keys[col]
    // out of the inner loop.
    let Some(key_col) = keys.get_mut(col) else { return };
    // Timestamp for the auto-calibrator's ~1 s release-time bound, read once
    // per column on its first valid reading. One value per column is plenty;
    // the whole column processes in microseconds.
    let mut now: Option<u32> = None;
    for (row_u8, raw_reading) in valid_readings(col, readings) {
        let row = usize::from(row_u8);
        let Some(entry) = key_col.get_mut(row) else { continue };
        step_key(entry, raw_reading, tuning, &mut now);
        if unlikely(entry.ac_store_pending) {
            cold_path();
            let update = CalibUpdate {
                full:  entry.entry_full,
                index: col.saturating_mul(ROW).saturating_add(row),
                zero:  entry.entry_zero,
            };
            entry.ac_store_pending = CALIB_UPDATES.try_send(update).is_err();
        }
    }
}

/// The pressed rows of one column as a bit mask (bit `row`).
fn pressed_mask(key_col: &[KeyEntry; ROW]) -> u8 {
    key_col.iter().enumerate().fold(0_u8, |mask, (row, key)| if key.pressed { mask | (1_u8 << row) } else { mask })
}

/// Feed one raw reading through a key's pipeline, updating its `pressed`
/// state.
///
/// Same order as the stock firmware's `update_raw_value`: a reading outside
/// the valid raw window is dropped entirely; every reading inside it advances
/// the auto-calibrator (which needs the ungated resting readings); only then
/// is it noise-gated against the last accepted reading, and readings that
/// pass recompute travel and run the rapid-trigger state machine. `now`
/// caches the coarse timestamp across the keys of one column.
#[inline]
#[optimize(speed)]
fn step_key(entry: &mut KeyEntry, raw: u16, tuning: RtTuning, now: &mut Option<u32>) {
    if unlikely(!(VALID_RAW_MIN..=VALID_RAW_MAX).contains(&raw)) {
        return;
    }

    // Read the timer only when the auto-calibrator uses it (at most once
    // per column), so keys at rest cost no timer access.
    let now_ms = if entry.auto_calib_needs_time(raw) { *now.get_or_insert_with(coarse_ms_now) } else { 0 };
    entry.auto_calib_step(raw, now_ms);

    // Skip if the reading has not changed beyond the noise gate.
    if likely(entry.last_raw.abs_diff(raw) <= tuning.noise_gate) {
        return;
    }

    // Record the raw value now so that repeated identical readings are
    // filtered by the noise gate even when travel_from later returns None
    // (uncalibrated position).
    entry.last_raw = raw;

    let Some(new_travel) = entry.travel_from(raw) else { return };

    // After the noise gate, travel often resolves to the same quantized
    // value; skip redundant rapid-trigger work.
    if likely(new_travel == entry.travel) {
        return;
    }
    entry.travel = new_travel;
    let _transition = entry.step_rapid_trigger(new_travel, tuning);
}

/// Report the rows of column `col` whose pressed state in `mask` differs from
/// the `reported` mask, then record `mask` as reported.
async fn publish(col: usize, reported: &mut u8, mask: u8) {
    // The matrix has 21 columns and 6 rows, so both always fit in a u8.
    let Ok(col_u8) = u8::try_from(col) else { return };
    let changed = *reported ^ mask;
    *reported = mask;
    for row_u8 in (0_u8..8).filter(|row| changed & (1_u8 << row) != 0) {
        send_key(row_u8, col_u8, mask & (1_u8 << row_u8) != 0).await;
    }
}

/// Pipelined full-rate scan body. Returns cleanly the moment the host
/// suspends; `prev`/`prev_col` are local so each (re)entry after a resume
/// starts a fresh pipeline rather than processing a column against stale,
/// pre-suspend readings.
///
/// Suspend is detected *cooperatively*, by polling `UsbReceiver::try_get`
/// once per matrix pass, rather than by letting the supervisor drop this
/// future mid-read. Cooperative detection matters because
/// [`ConfiguredSequence::read`] is **not** cancellation-safe with respect to
/// the ADC: it calls `start()` and then awaits the DMA transfer, and
/// `ConfiguredSequence`'s own `Drop` (which issues the ADC `stop()`) never runs
/// while the sequence is kept alive across suspend. Dropping the read future
/// mid-transfer aborts only the DMA, leaving the ADC converting the rest of the
/// scan with nothing draining it; a stale sample stays latched in the data
/// register and shifts every subsequent fixed-length read by one row on resume.
/// Always completing the in-flight read before returning keeps the data
/// register drained and the rows aligned.
///
/// The poll runs once per pass instead of once per column: that keeps the
/// `Watch`'s critical-section lock off the per-column budget and delays
/// suspend detection by at most one pass (~0.36 ms), which is noise against
/// the multi-millisecond USB suspend timeline.
///
/// Double-buffered: the first poll of [`ConfiguredSequence::read`] inside
/// [`join`] arms the DMA transfer and starts the ADC sequence, then the
/// previous column's readings are processed on the CPU while the conversion
/// proceeds in hardware. This hides the per-column processing window behind
/// the DMA transfer (development benchmarks measured ~9.8 µs DMA versus
/// ~3.5 µs processing), so a column costs its settle time plus one
/// conversion.
///
/// When a processed column's pressed set differs from what was last
/// reported, [`bounce_recheck`] re-selects it and reads it again before the
/// change is published; the common case (no change) costs nothing.
#[optimize(speed)]
async fn active_scan(
    cols: &mut Hc164Cols<'_>,
    keys: &mut KeyMatrix,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    usb: &mut UsbReceiver,
    reported: &mut Reported,
    tuning: RtTuning,
) {
    let mut prev = [0_u16; ROW];
    let mut prev_col: Option<usize> = None;
    loop {
        // Stop between completed passes (never mid-transfer) once the host
        // suspends, so the ADC sequence always finishes and the data
        // register is left drained and row-aligned for the next resume.
        if usb.try_get() == Some(false) {
            return;
        }
        cols.reset();
        for col in 0..COL {
            cols.settled().await;
            scan_timing(true);
            join(seq.read(buf), async {
                if let Some(done_col) = prev_col {
                    process_column(keys, &prev, done_col, tuning);
                }
            })
            .await;
            scan_timing(false);
            cols.advance();
            swap(buf, &mut prev);
            let Some(done_col) = prev_col.replace(col) else { continue };
            let Some(slot) = reported.get_mut(done_col) else { continue };
            let first = keys.get(done_col).map_or(0, pressed_mask);
            if likely(first == *slot) {
                continue;
            }
            cold_path();
            // `buf` is free here: `prev` holds the column just converted.
            let agreed = bounce_recheck(cols, keys, seq, buf, done_col, first, tuning).await;
            // Back to where the pipeline expects the register: the column
            // after the one just converted.
            cols.select_column(col.saturating_add(1));
            if agreed {
                publish(done_col, slot, first).await;
            }
        }
    }
}

/// Re-select column `col` and read it [`BOUNCE_RECHECKS`] more times,
/// processing each read. Returns whether every re-read left the column's
/// pressed set equal to `first`. Leaves `col` selected.
async fn bounce_recheck(
    cols: &mut Hc164Cols<'_>,
    keys: &mut KeyMatrix,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    col: usize,
    first: u8,
    tuning: RtTuning,
) -> bool {
    cols.select_column(col);
    for _ in 0..BOUNCE_RECHECKS {
        cols.settled().await;
        seq.read(buf).await;
        process_column(keys, buf, col, tuning);
        if keys.get(col).map_or(0, pressed_mask) != first {
            return false;
        }
    }
    true
}

/// Confirm a real, sustained press: two absolute-travel checks
/// [`SUSPEND_CONFIRM_DELAY`] apart must both see a pressed key, so a sensor
/// settling artifact after the rail powers up cannot wake the host.
async fn confirmed_press(
    cols: &mut Hc164Cols<'_>,
    keys: &KeyMatrix,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    act_threshold: u8,
) -> bool {
    if !any_key_pressed(cols, keys, seq, buf, act_threshold).await {
        return false;
    }
    Timer::after(SUSPEND_CONFIRM_DELAY).await;
    any_key_pressed(cols, keys, seq, buf, act_threshold).await
}

/// Event-driven scan supervisor: full-rate scan while the host is awake, park
/// on the PC5 spacebar wake interrupt while suspended. No USB-state polling
/// and no periodic trickle scan: the chip sits in STOP mode through suspend
/// and wakes only on the resume event or a spacebar wake edge. Other matrix
/// keys cannot wake a suspended host.
///
/// The ADC [`ConfiguredSequence`] is built fresh for each awake window and
/// dropped when the host suspends. Embassy exposes no public ADC stop, but
/// `ConfiguredSequence`'s `Drop` issues one, so dropping the sequence both
/// stops the ADC (its clock would otherwise keep running through suspend) and
/// releases `adc_part`, letting us park the row pins to a defined low while
/// they are not committed to the ADC channel API.
///
/// While suspended the sensor rail (PC13) is cut, the HC164 control lines and
/// the analog row pins are pulled low, and the ADC is stopped between checks.
#[optimize(speed)]
pub(super) async fn run(
    cols: &mut Hc164Cols<'_>,
    keys: &mut KeyMatrix,
    adc_part: &mut AdcPart,
    power: &mut Output<'_>,
    wake: &mut ExtiInput<'_, Async>,
    usb: &mut UsbReceiver,
    cfg: HallCfg,
) -> ! {
    let tuning = RtTuning::from_cfg(cfg);

    // Scratch buffer for one column's row readings; lives for the whole scan so
    // calibration's own buffer can be dropped before we take over `adc_part`.
    let mut buf = [0_u16; ROW];
    let mut reported: Reported = [0; COL];

    // Hold off scanning until the host first configures the device.
    wait_active(usb).await;

    loop {
        // Awake: clear any suspend pull-down, build a fresh ADC sequence (which
        // re-asserts analog mode on the rows), and full-rate scan until the
        // host suspends. `active_scan` returns on its own when it observes the
        // suspend edge, always finishing the in-flight ADC read first: it must
        // not be cancelled mid-transfer, or a stale sample left latched in the
        // ADC data register would shift every row by one on the next resume.
        adc_part.rows.set_active();
        {
            let mut seq = adc_part.configure_sequence();
            // Flush any rail power-up transient (a host resume re-powers the
            // rail just before this) before readings reach the key state.
            for _ in 0..SUSPEND_DISCARD_PASSES {
                scan_pass(cols, &mut seq, &mut buf, |_col, _readings| {}).await;
            }
            active_scan(cols, keys, &mut seq, &mut buf, usb, &mut reported, tuning).await;
        }; // `seq` dropped here: ADC stopped, `adc_part` released.

        // Suspended: rail off, HC164 and rows parked low, ADC already stopped.
        park_matrix(&mut adc_part.rows, cols, power);
        loop {
            match select(wait_active(usb), wake.wait_for_falling_edge()).await {
                Either::First(()) => break, // host resumed on its own
                Either::Second(()) => {
                    cold_path();
                    if wake_check(cols, keys, adc_part, power, &mut buf, &mut reported, tuning).await
                        && matches!(select(wait_active(usb), Timer::after(RESUME_TIMEOUT)).await, Either::First(()))
                    {
                        break;
                    }
                    park_matrix(&mut adc_part.rows, cols, power);
                },
            }
        }

        // Resumed: bring the matrix back up; the awake window rebuilds the
        // ADC sequence before scanning resumes.
        wake_matrix(&mut adc_part.rows, cols, power).await;
    }
}

/// Handle a spacebar wake edge during suspend: power the matrix up, flush the
/// settling transient, and if a sustained press is confirmed, absorb it into
/// the key state and ask the host to resume. Returns whether a wakeup was
/// requested.
///
/// Confirmed presses are *absorbed* rather than published: the key-state
/// machine records them as pressed, so the keystroke that woke the host is
/// not typed into whatever has focus once it resumes, and its eventual
/// release finds nothing held in the keyboard task. Releases are published:
/// a key held when the host suspended and let go before the wake must reach
/// the host, or it would stay pressed there after the resume.
async fn wake_check(
    cols: &mut Hc164Cols<'_>,
    keys: &mut KeyMatrix,
    adc_part: &mut AdcPart,
    power: &mut Output<'_>,
    buf: &mut [u16; ROW],
    reported: &mut Reported,
    tuning: RtTuning,
) -> bool {
    wake_matrix(&mut adc_part.rows, cols, power).await;
    let mut seq = adc_part.configure_sequence();
    for _ in 0..SUSPEND_DISCARD_PASSES {
        scan_pass(cols, &mut seq, buf, |_col, _readings| {}).await;
    }
    if !confirmed_press(cols, keys, &mut seq, buf, tuning.act_threshold).await {
        return false;
    }
    scan_pass(cols, &mut seq, buf, |col, readings| process_column(keys, readings, col, tuning)).await;
    for (col, (key_col, slot)) in keys.iter().zip(reported.iter_mut()).enumerate() {
        // Absorb presses (count them as reported without sending them), so
        // the publish sends only releases.
        let mask = pressed_mask(key_col);
        *slot |= mask;
        publish(col, slot, mask).await;
    }
    request_remote_wakeup();
    true
}

/// Test whether any calibrated key is currently pressed past the actuation
/// point, by its absolute travel rather than any change from a prior reading.
///
/// Reads the whole matrix once without mutating key state, so it is safe to
/// call repeatedly for confirmation and leaves the edge-triggered
/// [`process_column`] machine free to record the real transition afterwards.
async fn any_key_pressed(
    cols: &mut Hc164Cols<'_>,
    keys: &KeyMatrix,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    act_threshold: u8,
) -> bool {
    let mut pressed = false;
    scan_pass(cols, seq, buf, |col, readings| {
        let Some(key_col) = keys.get(col) else { return };
        pressed |= valid_readings(col, readings).any(|(row_u8, raw)| {
            (VALID_RAW_MIN..=VALID_RAW_MAX).contains(&raw)
                && key_col
                    .get(usize::from(row_u8))
                    .and_then(|entry| entry.travel_from(raw))
                    .is_some_and(|travel| travel >= act_threshold)
        });
    })
    .await;
    pressed
}

/// Park the matrix for suspend: analog rows and HC164 control lines to a
/// defined input-pull-down, hall-sensor rail cut. The ADC must already be
/// stopped (its `ConfiguredSequence` dropped) so the row pins are free to
/// leave analog mode.
fn park_matrix(rows: &mut Q6RowPins<'_>, cols: &mut Hc164Cols<'_>, power: &mut Output<'_>) {
    rows.set_low_power();
    cols.set_low_power();
    power.set_low();
}

/// Wake the matrix from suspend: restore the hall-sensor rail, wait out the
/// [`SENSOR_SETTLE`] window, and return the HC164 control lines and analog
/// rows to their active configurations. The caller rebuilds the ADC sequence
/// afterwards; [`Q6RowPins::set_active`] only clears the suspend pull-down,
/// while the sequence build re-asserts analog mode.
async fn wake_matrix(rows: &mut Q6RowPins<'_>, cols: &mut Hc164Cols<'_>, power: &mut Output<'_>) {
    power.set_high();
    Timer::after(SENSOR_SETTLE).await;
    cols.set_active();
    rows.set_active();
}
