use super::lut;
pub use super::lut::{VALID_RAW_MAX, VALID_RAW_MIN};
use core::hint::{cold_path, unlikely};
use embassy_time::{Duration, Instant};

/// Confidence score required before the auto-calibrator updates the live
/// calibration data for a key.
///
/// As in the stock firmware: cycles are scored with graded weights (see the
/// `AUTO_CALIB_WEIGHT_*` constants), so two deep cycles, four good ones or
/// six marginal ones commit an update. Confidence is only cleared when the
/// key re-arms from idle (see [`AutoCalibPhase::Idle`]).
pub const AUTO_CALIB_CONFIDENCE_THRESHOLD: u8 = 12;

/// Bottom-of-travel ADC jitter tolerance: while pressing, a reading within
/// this many counts of the tracked minimum still counts as resting at the
/// physical bottom and refreshes the bottom timestamp (stock: 100).
pub const AUTO_CALIB_FULL_JITTER: u16 = 100;

/// Absolute ADC value at or below which an armed key counts as fully pressed
/// and starts an auto-calibration cycle (stock: 2199).
pub const AUTO_CALIB_FULL_TRAVEL_THRESHOLD: u16 = 2199;

/// ADC range (zero candidate - full) a cycle must exceed to be scored at all,
/// with [`AUTO_CALIB_WEIGHT_MIN`] (stock: more than 900).
pub const AUTO_CALIB_MIN_RANGE: u16 = 900;

/// Largest downward step of the zero-travel calibration a single
/// auto-calibration commit may make.
///
/// Upward moves (the key rests higher than calibrated) are applied in full.
/// A lower resting point is only approached in steps of this size, so a
/// finger hovering partway down after a press, which can look like a rest,
/// cannot drag the zero (and with it the actuation point) deep into the
/// stroke at once, while genuine drift and a key held at boot still
/// converge over a few cycles.
pub const AUTO_CALIB_MAX_ZERO_DROP: u16 = 50;

/// Distance below the observed bottom at which the stock firmware sets the
/// live full when an auto-calibration update is too close to the stored
/// calibration to be written back (stock: 15). See
/// [`KeyEntry::update_calib_if_drifted`].
pub const AUTO_CALIB_QUIRK_FULL_MARGIN: u16 = 15;

/// ADC margin above the committed zero a key must rise to before the
/// auto-calibrator re-arms after a commit (stock: 50).
pub const AUTO_CALIB_REARM_MARGIN: u16 = 50;

/// Difference in full travel from the stored calibration above which an
/// auto-calibration update is written to the EEPROM (stock: more than 50).
pub const AUTO_CALIB_STORE_FULL_THRESHOLD: u16 = 50;

/// Difference in zero from the stored calibration above which an
/// auto-calibration update is written to the EEPROM (stock: more than 15).
pub const AUTO_CALIB_STORE_ZERO_THRESHOLD: u16 = 15;

/// Readings within [`AUTO_CALIB_ZERO_JITTER`] of the release peak averaged
/// into the resting-point candidate (stock: 8).
pub const AUTO_CALIB_REST_SAMPLES: u8 = 8;

/// Minimum time from the release peak to completing the resting average for
/// a cycle to be scored, in [`coarse_ms_now`] units.
///
/// A safeguard of this firmware, not in stock: a rapid-trigger turnaround
/// spends only a few milliseconds near its apex before the key goes down
/// again, while a released key rests until the next press. Without this
/// dwell a turnaround that hovers within the jitter band could be scored as
/// a rest and commit a zero far below the real resting point.
pub const AUTO_CALIB_MIN_REST_DWELL: u32 = 30;

/// ADC range a cycle must exceed to score [`AUTO_CALIB_WEIGHT_GOOD`]
/// (stock: more than 1000).
pub const AUTO_CALIB_RANGE_GOOD: u16 = 1000;

/// ADC range a cycle must exceed to score [`AUTO_CALIB_WEIGHT_STRONG`]
/// (stock: more than 1100).
pub const AUTO_CALIB_RANGE_STRONG: u16 = 1100;

/// ADC rise above the tracked minimum that ends the pressing phase and starts
/// tracking the release (stock: more than 800).
pub const AUTO_CALIB_RELEASE_THRESHOLD: u16 = DEFAULT_FULL_RANGE.saturating_sub(AUTO_CALIB_FULL_JITTER);

/// Maximum time from the last reading at the physical bottom to completing
/// the resting-point average for a cycle to be scored, in [`coarse_ms_now`]
/// units (stock: 1000 ms).
///
/// Cycles slower than this are long holds or slow drifts masquerading as
/// cycles and must not feed the calibration.
pub const AUTO_CALIB_VALID_RELEASE_WINDOW: u32 = 1000;

/// Confidence points for a cycle with range > [`AUTO_CALIB_RANGE_GOOD`]
/// (stock: 3).
pub const AUTO_CALIB_WEIGHT_GOOD: u8 = 3;

/// Confidence points for a cycle with range > [`AUTO_CALIB_MIN_RANGE`]
/// (stock: 2).
pub const AUTO_CALIB_WEIGHT_MIN: u8 = 2;

/// Confidence points for a cycle with range > [`AUTO_CALIB_RANGE_STRONG`]
/// (stock: 6, so two such cycles commit).
pub const AUTO_CALIB_WEIGHT_STRONG: u8 = 6;

/// Resting-position jitter band below the tracked release peak: readings
/// within it are averaged as the resting point, a drop below it means the key
/// was pressed again and aborts the cycle (stock: 50).
pub const AUTO_CALIB_ZERO_JITTER: u16 = 50;

/// Minimum ADC difference between the current zero-travel calibration and a
/// newly observed zero candidate required before committing an update.
///
/// Prevents small fluctuations from repeatedly rewriting calibration constants
/// when the resting position shifts only within normal noise or drift bounds.
/// Acts as a hysteresis band on zero updates, reducing churn in the derived
/// constants and avoiding unnecessary recomputation.
pub const AUTO_CALIB_ZERO_UPDATE_THRESHOLD: u16 = 10;

/// ADC value a key held down through the boot zero pass must rise above
/// before the auto-calibrator considers it (stock: 2820, the lower bound of
/// the boot resting window).
pub const BOOT_ZERO_MIN: u16 = 2820;

/// Minimum ADC difference between the current full-travel calibration and a
/// newly observed full-travel candidate required before committing an update
/// (stock: more than 30).
pub const AUTO_CALIB_FULL_UPDATE_THRESHOLD: u16 = 30;

/// ADC counts added to the measured full-travel minimum before storing it as
/// the calibration floor; see [`full_from_min`].
pub const BOTTOM_JITTER: u16 = 80;

/// Duration a key must remain continuously pressed past
/// [`CALIB_PRESS_THRESHOLD`] before it is accepted as a valid full-travel
/// sample and its LED turns green.
pub const CALIB_HOLD_DURATION_MS: u64 = 1000;

/// Minimum ADC delta (zero - raw) required to consider a key genuinely pressed
/// during live full-travel calibration sampling.
///
/// A real full-travel press produces ~900 counts of delta, so 450 requires
/// roughly half travel, large enough to reject ADC noise (~100 counts) while
/// still triggering well before the physical bottom.
pub const CALIB_PRESS_THRESHOLD: u16 = 450;

/// Extra sampling time after all keys have been accepted during full-travel
/// calibration, allowing each key's minimum ADC to settle at its true
/// physical bottom rather than the first crossing of [`CALIB_PRESS_THRESHOLD`].
pub const CALIB_SETTLE_AFTER_ALL_DONE: Duration = Duration::from_millis(2000);

/// Maximum acceptable distance from [`REF_ZERO_TRAVEL`] for a key to be
/// considered to have a valid hall-effect sensor at its position.
pub const CALIB_ZERO_TOLERANCE: u16 = 500;

/// Travel (fine units, 1/60 mm) of the rapid-trigger bottom dead zone: a
/// pressed key is not rapid-trigger released while its travel is at or above
/// this minus the release sensitivity, so jitter at the physical bottom never
/// releases it (stock: `BOTTOM_DEAD_ZONE` 38 × 0.1 mm = 3.8 mm).
pub const RT_BOTTOM_DEAD_ZONE: u8 = 228;

/// Default full-range calibration delta used when no better value is available.
pub const DEFAULT_FULL_RANGE: u16 = 900;

/// Resting reading assumed for a key with no stored resting point (stock:
/// `DEFAULT_ZERO_TRAVEL_VALUE`, 3000).
pub const DEFAULT_ZERO_TRAVEL: u16 = 3000;

/// Expected travel distance in fine travel units
/// ([`FULL_TRAVEL_UNIT`] × [`TRAVEL_SCALE`]); represents 4.0 mm.
pub const FULL_TRAVEL_FINE: u8 = FULL_TRAVEL_UNIT.saturating_mul(TRAVEL_SCALE);

/// Precomputed numerator for the Q16.16 `inv_scale` field
/// (`FULL_TRAVEL_FINE * INV_SCALE_ONE`).
pub const FULL_TRAVEL_SCALED: u32 = u32::from(FULL_TRAVEL_FINE).saturating_mul(INV_SCALE_ONE);

/// Expected travel distance in configuration units (mm/20); represents
/// 4.0 mm.
pub const FULL_TRAVEL_UNIT: u8 = 80;

/// Number of fractional bits in the Q16.16 `inv_scale`.
pub const INV_SCALE_FRAC_BITS: u32 = 16;

/// The value of `1.0` in the Q16.16 format used by `inv_scale`.
pub const INV_SCALE_ONE: u32 = 1_u32.checked_shl(INV_SCALE_FRAC_BITS).expect("INV_SCALE_FRAC_BITS < u32::BITS");

/// `0.5` in the Q16.16 format used by `inv_scale`; added before the final
/// right-shift so travel rounds to nearest.
const INV_SCALE_HALF: u32 = INV_SCALE_ONE.checked_shr(1).unwrap_or(0);

/// Minimum ADC delta (zero - full) required to treat a full-travel reading as
/// usable. Guards only against completely flat or absent sensor readings;
/// intentionally small so any genuine press is accepted.
pub const MIN_USEFUL_FULL_RANGE: u16 = 100;

/// Reference zero-travel ADC value used for calibration and used-sensor
/// validation.
pub const REF_ZERO_TRAVEL: u16 = 3121;

/// LUT value at [`REF_ZERO_TRAVEL`]: the zero-travel origin every key's
/// travel is measured from once its reading is shifted onto the reference
/// curve (see [`shift_to_reference`]).
const LUT_REF_ZERO: u16 = lut::lookup(REF_ZERO_TRAVEL);

/// Fine travel quanta per 0.05 mm configuration unit.
///
/// Travel is tracked internally at 1/60 mm (the same fine unit the stock
/// firmware uses), three quanta per 0.05 mm configuration step, so
/// rapid-trigger comparisons are exact instead of carrying up to half a
/// configuration step of quantisation slop. [`HallCfg`] stays in 0.05 mm
/// units; [`RtTuning::from_cfg`] converts to fine units once at startup.
///
/// 0.05 mm is the finest honest configuration step for this sensor: ADC
/// noise of ~10 counts spans roughly 0.045 mm of travel deep in the stroke
/// and up to about 0.1 mm near rest (the hall response is flattest there),
/// so finer steps would be indistinguishable in practice.
pub const TRAVEL_SCALE: u8 = 3;

/// ADC counts subtracted from the averaged zero-travel reading before storing
/// it as the calibration zero point.
///
/// Places the resting zero point slightly below the true ADC average so the
/// key sits cleanly at zero travel while fully released. Without this margin,
/// thermal or mechanical drift that nudges the resting ADC upward would
/// immediately produce a small non-zero travel reading, feeding spurious
/// input into the rapid-trigger extremum tracker.
pub const ZERO_TRAVEL_DEAD_ZONE: u16 = 20;

/// Upper bound of the boot resting window: a boot average above it keeps the
/// stored zero (stock: 3500). See [`KeyEntry::apply_boot_zero`].
pub const BOOT_ZERO_MAX: u16 = 3500;

/// The stored zero is only replaced at boot when the new resting candidate
/// differs from it by more than this (stock: 30).
pub const BOOT_ZERO_HYSTERESIS: u16 = 30;

/// Samples per block of the boot resting-point estimate; see
/// [`ZeroEstimator`].
pub const ZERO_BLOCK_SAMPLES: u16 = 32;

/// Compile-time regression tests for the pure per-key logic: the calibration
/// derivations, the rapid-trigger state machine, and the auto-calibration
/// cycle scorer. They run during const evaluation, so every build re-verifies
/// the state machines with zero runtime or flash cost and no target-side test
/// harness.
const _: () = {
    /// A [`KeyEntry`] exactly as [`Default`] builds it, constructible in
    /// const context (`derive(Default)` is not const-callable).
    const fn fresh_entry() -> KeyEntry {
        KeyEntry {
            ac_confidence: 0,
            ac_full_at: 0,
            ac_held: false,
            ac_peak_at: 0,
            ac_phase: AutoCalibPhase::Idle,
            ac_rest_count: 0,
            ac_rest_sum: 0,
            ac_store_pending: false,
            ac_zero_cand: 0,
            extremum: 0,
            entry_zero: 0,
            inv_scale: 0,
            pressed: false,
            travel: 0,
            ..
        }
    }

    /// Feed `n` samples of `value` into `est`.
    /// Drive one press/release cycle through the auto-calibrator: arm, press
    /// to `bottom`, release to `rest`, then [`AUTO_CALIB_REST_SAMPLES`]
    /// readings alternating `rest` and `rest - 2`, `step` time units apart.
    /// Returns the time after the last reading.
    const fn cycle(key: &mut KeyEntry, bottom: u16, rest: u16, start: u32, step: u32) -> u32 {
        let mut now = start;
        let readings = [3100_u16, 2600, bottom, bottom.saturating_add(3), 2500, 3000, rest];
        let mut i = 0_usize;
        while i < readings.len() {
            if let Some(&raw) = readings.get(i) {
                key.auto_calib_step(raw, now);
            }
            now = now.saturating_add(step);
            i = i.saturating_add(1);
        }
        let mut sample = 0_u8;
        while sample < AUTO_CALIB_REST_SAMPLES {
            let raw = if sample.is_multiple_of(2) { rest.saturating_sub(2) } else { rest };
            key.auto_calib_step(raw, now);
            now = now.saturating_add(step);
            sample = sample.saturating_add(1);
        }
        now
    }

    /// Agreement with the stock firmware: `(zero, full, raw, stock travel)`
    /// cases produced by running Keychron's stock Q6 HE v1.2.1 travel code
    /// (0x08008C4C / 0x08009CC0) under emulation, across the whole plausible
    /// resting window and at 15/50/85 % of the stroke. The LUT reconstruction
    /// may differ from the stock f32 polynomial by at most one fine unit.
    const STOCK_TRAVEL: [(u16, u16, u16, u8); 21] = [
        (2650, 1750, 2515, 69),
        (2650, 1750, 2200, 171),
        (2650, 1750, 1885, 223),
        (2800, 2000, 2680, 66),
        (2800, 2000, 2400, 168),
        (2800, 2000, 2120, 223),
        (2950, 1950, 2800, 72),
        (2950, 1950, 2450, 172),
        (2950, 1950, 2100, 222),
        (3121, 2221, 2986, 69),
        (3121, 2221, 2671, 171),
        (3121, 2221, 2356, 223),
        (3300, 2400, 3165, 69),
        (3300, 2400, 2850, 171),
        (3300, 2400, 2535, 223),
        (3450, 2350, 3285, 73),
        (3450, 2350, 2900, 171),
        (3450, 2350, 2515, 219),
        (3600, 2700, 3465, 69),
        (3600, 2700, 3150, 171),
        (3600, 2700, 2835, 223),
    ];

    /// Feed `n` samples of `value` into `est`.
    const fn feed(est: &mut ZeroEstimator, value: u16, n: u32) {
        let mut i = 0_u32;
        while i < n {
            est.add(value);
            i = i.saturating_add(1);
        }
    }

    // --- Calibration derivation -------------------------------------------
    // Boot flow: entry_full keeps its DEFAULT_FULL_RANGE-derived default and
    // a fresh resting reading is applied. The travel map must anchor its
    // endpoints exactly: zero travel at rest, full travel at the stored
    // bottom, and something strictly in between at half stroke.
    let mut key = fresh_entry();
    key.apply_zero(REF_ZERO_TRAVEL);
    assert!(key.is_calibrated(), "a resting reading at the reference must calibrate the key");
    assert!(matches!(key.travel_from(REF_ZERO_TRAVEL), Some(0)), "the resting reading must map to zero travel");
    assert!(
        matches!(key.travel_from(key.entry_full), Some(FULL_TRAVEL_FINE)),
        "the stored bottom must map to exactly full travel"
    );
    let mid_travel =
        if let Some(travel) = key.travel_from(REF_ZERO_TRAVEL.saturating_sub(450)) { travel } else { 0_u8 };
    assert!(0 < mid_travel && mid_travel < FULL_TRAVEL_FINE, "half stroke must map strictly between the endpoints");

    // A boot-time reading far below the reference means the key was held
    // during the zero pass: fall back to the reference instead of disabling
    // the position.
    let mut held = fresh_entry();
    held.apply_zero(REF_ZERO_TRAVEL.saturating_sub(CALIB_ZERO_TOLERANCE).saturating_sub(1));
    assert!(held.is_calibrated(), "a held key must stay usable after the boot zero pass");
    assert!(held.calib_zero == REF_ZERO_TRAVEL, "a held key must fall back to the reference resting point");

    // A reading far above the reference indicates a missing or faulty
    // sensor: the position must be excluded from the travel hot path.
    let mut missing = fresh_entry();
    missing.apply_zero(REF_ZERO_TRAVEL.saturating_add(CALIB_ZERO_TOLERANCE).saturating_add(1));
    assert!(!missing.is_calibrated(), "an implausible resting reading must disable the position");
    assert!(missing.travel_from(REF_ZERO_TRAVEL).is_none(), "a disabled position must yield no travel");

    // A reading below the travel range is a dead or shorted-low sensor, not a
    // held key: the position must be disabled, not pressed forever.
    let mut dead = fresh_entry();
    dead.apply_zero(0);
    assert!(!dead.is_calibrated(), "a sensor reading at the ADC floor must disable the position");

    // A stored bottom above the measured resting point (corrupt or
    // mis-recorded) falls back to the default range instead of disabling the
    // key on every boot.
    let mut inverted = fresh_entry();
    inverted.entry_full = 2730;
    inverted.apply_zero(2630);
    assert!(inverted.is_calibrated(), "a stored bottom above the resting point must not disable the key");
    assert!(
        inverted.calib_full == 2630_u16.saturating_sub(DEFAULT_FULL_RANGE),
        "a stored bottom above the resting point must fall back to the default range"
    );

    // A position disabled at boot by an implausibly high zero comes back
    // with two strong cycles once the sensor reads normally.
    let mut revived = fresh_entry();
    revived.apply_zero(REF_ZERO_TRAVEL.saturating_add(CALIB_ZERO_TOLERANCE).saturating_add(1));
    let revived_at = cycle(&mut revived, 1900, 3100, 0, 5);
    cycle(&mut revived, 1900, 3100, revived_at, 5);
    assert!(revived.is_calibrated(), "a disabled position must be revived by a strong auto-calibration cycle");

    // --- Rapid trigger ------------------------------------------------------
    // Defaults: actuation 60, press sensitivity 30, release sensitivity 18,
    // release floor 42 (actuation - 0.3 mm), trough floor 30 (all in fine
    // travel units).
    let tuning = RtTuning::from_cfg(HallCfg { .. });
    let clamped = RtTuning::from_cfg(HallCfg { rt_sensitivity_press: 0, rt_sensitivity_release: 0, .. });
    assert!(
        clamped.sensitivity_press == TRAVEL_SCALE && clamped.sensitivity_release == TRAVEL_SCALE,
        "zero-config sensitivities must clamp to one step so the dead-band never disappears"
    );

    let mut rt = fresh_entry();
    assert!(rt.step_rapid_trigger(0, tuning).is_none(), "resting travel must not fire");
    assert!(matches!(rt.step_rapid_trigger(70, tuning), Some(true)), "crossing the actuation point must press");
    assert!(rt.step_rapid_trigger(80, tuning).is_none(), "peak tracking must not emit events");
    assert!(rt.step_rapid_trigger(65, tuning).is_none(), "a dip inside the release dead-band must stay pressed");
    assert!(
        matches!(rt.step_rapid_trigger(62, tuning), Some(false)),
        "dropping the release sensitivity below the peak must release mid-stroke"
    );
    assert!(rt.step_rapid_trigger(80, tuning).is_none(), "a climb short of the press sensitivity must stay released");
    assert!(
        matches!(rt.step_rapid_trigger(92, tuning), Some(true)),
        "climbing the press sensitivity above the trough must re-fire without a full reset"
    );
    assert!(
        matches!(rt.step_rapid_trigger(30, tuning), Some(false)),
        "falling below the release floor must force an immediate release"
    );
    assert!(rt.step_rapid_trigger(59, tuning).is_none(), "sub-actuation travel must not fire");
    assert!(
        matches!(rt.step_rapid_trigger(65, tuning), Some(true)),
        "the trough floor must let a hovering key re-fire right at the actuation point"
    );

    // Release hysteresis: a pressed key dipping just above the actuation
    // point stays pressed; only the release floor (or the release
    // sensitivity below its peak) releases it.
    let mut hyst = fresh_entry();
    assert!(matches!(hyst.step_rapid_trigger(60, tuning), Some(true)), "reaching the actuation point must press");
    assert!(
        hyst.step_rapid_trigger(59, tuning).is_none(),
        "jitter just above the actuation point must not release (no chatter)"
    );
    assert!(hyst.step_rapid_trigger(60, tuning).is_none(), "jitter back to the actuation point must not re-press");
    assert!(hyst.step_rapid_trigger(43, tuning).is_none(), "travel inside the hysteresis band must stay pressed");
    assert!(matches!(hyst.step_rapid_trigger(41, tuning), Some(false)), "rising above the release floor must release");
    assert!(hyst.step_rapid_trigger(59, tuning).is_none(), "travel short of the actuation point must not fire");
    assert!(
        matches!(hyst.step_rapid_trigger(60, tuning), Some(true)),
        "a key released above the release floor must re-fire right at the actuation point"
    );

    // Stock releases at the release floor itself (`travel <= deactn`), which
    // matters when the release sensitivity is coarser than the hysteresis.
    let coarse = RtTuning::from_cfg(HallCfg { rt_sensitivity_release: 20, .. });
    let mut floor = fresh_entry();
    assert!(matches!(floor.step_rapid_trigger(60, coarse), Some(true)), "reaching the actuation point must press");
    assert!(matches!(floor.step_rapid_trigger(42, coarse), Some(false)), "reaching the release floor must release");

    // Bottom dead zone: no rapid-trigger release while travel stays at or
    // above RT_BOTTOM_DEAD_ZONE minus the release sensitivity (210 here).
    let mut bottom = fresh_entry();
    assert!(matches!(bottom.step_rapid_trigger(240, tuning), Some(true)), "a full press must press");
    assert!(bottom.step_rapid_trigger(215, tuning).is_none(), "jitter near the bottom must not release");
    assert!(matches!(bottom.step_rapid_trigger(209, tuning), Some(false)), "leaving the dead zone must release");

    // An RT release inside the hysteresis band is not a full reset: the key
    // re-fires only after the press sensitivity, as anywhere else.
    let mut band = fresh_entry();
    assert!(matches!(band.step_rapid_trigger(70, tuning), Some(true)), "crossing the actuation point must press");
    assert!(
        matches!(band.step_rapid_trigger(52, tuning), Some(false)),
        "the release sensitivity must release inside the hysteresis band"
    );
    assert!(band.step_rapid_trigger(65, tuning).is_none(), "a climb short of the press sensitivity must stay released");
    assert!(
        matches!(band.step_rapid_trigger(82, tuning), Some(true)),
        "climbing the press sensitivity above the trough must re-fire"
    );

    // A key that has rested since boot and is first seen fully pressed in a
    // single reading (the wake scan after suspend) must press.
    let mut untouched = fresh_entry();
    assert!(
        matches!(untouched.step_rapid_trigger(FULL_TRAVEL_FINE, tuning), Some(true)),
        "a first reading at full travel must press a key untouched since boot"
    );

    // --- Auto-calibration ---------------------------------------------------
    // Stock scoring: a strong cycle (range > 1100) earns 6, so it takes two
    // to commit. The rest readings average 3149; minus the dead zone that is
    // the committed zero, and the bottom plus BOTTOM_JITTER the full.
    let mut auto_key = fresh_entry();
    auto_key.apply_zero(REF_ZERO_TRAVEL);
    let first_at = cycle(&mut auto_key, 1950, 3150, 0, 5);
    assert!(auto_key.ac_confidence == AUTO_CALIB_WEIGHT_STRONG, "one strong cycle must score 6");
    assert!(auto_key.calib_zero == REF_ZERO_TRAVEL, "one strong cycle must not commit");
    assert!(matches!(auto_key.ac_phase, AutoCalibPhase::Armed), "a scored cycle must re-arm without clearing");
    let committed_at = cycle(&mut auto_key, 1950, 3150, first_at, 5);
    assert!(matches!(auto_key.ac_phase, AutoCalibPhase::Committed), "the second strong cycle must commit");
    assert!(
        auto_key.calib_zero == 3149_u16.saturating_sub(ZERO_TRAVEL_DEAD_ZONE),
        "the committed zero must be the resting average minus the dead zone"
    );
    assert!(auto_key.calib_full == 1950_u16.saturating_add(BOTTOM_JITTER), "the committed full must be min + 80");
    assert!(
        auto_key.ac_store_pending
            && auto_key.entry_zero == auto_key.calib_zero
            && auto_key.entry_full == auto_key.calib_full,
        "an update far from the stored calibration must become the stored calibration and be written back"
    );
    assert!(
        matches!(auto_key.travel_from(auto_key.calib_full), Some(FULL_TRAVEL_FINE)),
        "the committed bottom must map to exactly full travel"
    );
    // After a commit the key only re-arms once it rises the margin above the
    // committed zero, and re-arming clears the confidence.
    auto_key.auto_calib_step(3170, committed_at);
    assert!(matches!(auto_key.ac_phase, AutoCalibPhase::Committed), "rest near the zero must not re-arm");
    auto_key.auto_calib_step(3180, committed_at.saturating_add(5));
    assert!(matches!(auto_key.ac_phase, AutoCalibPhase::Idle), "rising past the margin must leave Committed");
    auto_key.auto_calib_step(3180, committed_at.saturating_add(10));
    assert!(
        matches!(auto_key.ac_phase, AutoCalibPhase::Armed) && auto_key.ac_confidence == 0,
        "re-arming must clear the confidence"
    );

    // An update close to the stored calibration (within 15 / 50) is applied
    // for this session only, with the stock firmware's full of min - 15.
    let mut quirk = fresh_entry();
    quirk.entry_zero = REF_ZERO_TRAVEL;
    quirk.entry_full = 2041;
    quirk.apply_zero(3100);
    let quirk_at = cycle(&mut quirk, 1950, 3150, 0, 5);
    cycle(&mut quirk, 1950, 3150, quirk_at, 5);
    assert!(quirk.calib_zero == 3129, "the update must still be applied");
    assert!(
        quirk.calib_full == 1950_u16.saturating_sub(AUTO_CALIB_QUIRK_FULL_MARGIN),
        "an update close to the stored calibration must use min - 15 for the full"
    );
    assert!(
        !quirk.ac_store_pending && quirk.entry_zero == REF_ZERO_TRAVEL && quirk.entry_full == 2041,
        "an update close to the stored calibration must not be written back"
    );

    // Graded scoring: cycles with 1000 < range <= 1100 earn 3 each, so four
    // commit; 900 < range <= 1000 earns 2, so six.
    let mut good = fresh_entry();
    good.apply_zero(REF_ZERO_TRAVEL);
    let mut good_at = 0_u32;
    let mut good_cycles = 0_u8;
    while good_cycles < 3 {
        good_at = cycle(&mut good, 2099, 3150, good_at, 5);
        good_cycles = good_cycles.saturating_add(1);
    }
    assert!(good.ac_confidence == 9, "three good cycles must score 3 each without committing");
    cycle(&mut good, 2099, 3150, good_at, 5);
    assert!(matches!(good.ac_phase, AutoCalibPhase::Committed), "four good cycles must commit");

    // A resting average completed outside the release window is not scored.
    let mut slow = fresh_entry();
    slow.apply_zero(REF_ZERO_TRAVEL);
    cycle(&mut slow, 1950, 3150, 0, 100);
    assert!(slow.ac_confidence == 0, "a slow release must not add confidence");

    // A shallow cycle never starts (raw must reach 2199) or scores nothing.
    let mut shallow = fresh_entry();
    shallow.apply_zero(REF_ZERO_TRAVEL);
    cycle(&mut shallow, 2250, 3150, 0, 5);
    assert!(shallow.ac_confidence == 0, "a press above the trigger must not score");

    // A re-press during the release (a drop of more than 50 below the peak)
    // aborts the cycle without scoring.
    let mut turnaround = fresh_entry();
    turnaround.apply_zero(REF_ZERO_TRAVEL);
    turnaround.auto_calib_step(3100, 0);
    turnaround.auto_calib_step(1950, 5);
    turnaround.auto_calib_step(3000, 10);
    turnaround.auto_calib_step(2900, 15);
    assert!(
        matches!(turnaround.ac_phase, AutoCalibPhase::Armed) && turnaround.ac_confidence == 0,
        "a re-press during the release must abort to Armed without scoring"
    );

    // Safeguard: a resting average completed within the dwell of the peak
    // (a turnaround hovering near its apex) is not scored.
    let mut hover = fresh_entry();
    hover.apply_zero(REF_ZERO_TRAVEL);
    cycle(&mut hover, 1950, 3150, 0, 2);
    assert!(hover.ac_confidence == 0, "a rest shorter than the dwell must not score");

    // Safeguard: a committed lower resting point moves the zero by at most
    // AUTO_CALIB_MAX_ZERO_DROP per commit.
    let mut lower = fresh_entry();
    lower.apply_zero(REF_ZERO_TRAVEL);
    let lower_at = cycle(&mut lower, 1850, 3021, 0, 5);
    cycle(&mut lower, 1850, 3021, lower_at, 5);
    assert!(
        lower.calib_zero == REF_ZERO_TRAVEL.saturating_sub(AUTO_CALIB_MAX_ZERO_DROP),
        "a lower resting point must be approached in bounded steps"
    );

    // A key held through the boot zero pass is ignored until it rises above
    // BOOT_ZERO_MIN.
    let mut held_boot = fresh_entry();
    held_boot.apply_zero(REF_ZERO_TRAVEL);
    held_boot.ac_held = true;
    held_boot.auto_calib_step(2000, 0);
    held_boot.auto_calib_step(2820, 5);
    assert!(matches!(held_boot.ac_phase, AutoCalibPhase::Idle), "a held key must stay idle until released");
    held_boot.auto_calib_step(2821, 10);
    assert!(
        matches!(held_boot.ac_phase, AutoCalibPhase::Armed) && !held_boot.ac_held,
        "a held key must arm once it rises above BOOT_ZERO_MIN"
    );

    // --- Boot resting point ---
    // Stock window [2820, 3500], dead zone 20, hysteresis 30 against the
    // stored zero; a moved zero resets the live full to zero - 900 and leaves
    // the stored calibration alone.
    let mut boot = fresh_entry();
    boot.entry_zero = 3100;
    boot.entry_full = 2150;
    assert!(!boot.apply_boot_zero(3140), "a stored zero must not be written back");
    assert!(boot.calib_zero == 3100 && boot.calib_full == 2150, "within the hysteresis the stored values apply");
    assert!(!boot.apply_boot_zero(3160), "a moved zero must not be written back either");
    assert!(boot.calib_zero == 3140, "a moved zero must become the live zero (average minus 20)");
    assert!(boot.calib_full == 3140_u16.saturating_sub(DEFAULT_FULL_RANGE), "a moved zero must reset the live full");
    assert!(boot.entry_zero == 3100 && boot.entry_full == 2150, "the stored calibration must stay untouched");

    // No stored zero: measured against the stock default 3000; stored once.
    let mut unmeasured = fresh_entry();
    unmeasured.entry_full = 2100;
    assert!(unmeasured.apply_boot_zero(3041), "a key without a stored zero must store it");
    assert!(unmeasured.entry_zero == 3000 && unmeasured.calib_zero == 3000, "within the hysteresis the default stays");
    assert!(unmeasured.calib_full == 2100, "within the hysteresis of the default the stored full applies");

    // Held through the boot pass: keep the stored calibration, flag the key.
    let mut held_at_boot = fresh_entry();
    held_at_boot.entry_zero = 3110;
    assert!(!held_at_boot.apply_boot_zero(2500), "a held key must not store anything");
    assert!(held_at_boot.calib_zero == 3110 && held_at_boot.ac_held, "a held key keeps its zero and is flagged");

    // Above the window but plausible: keep the stored zero.
    let mut high = fresh_entry();
    high.entry_zero = 3400;
    assert!(!high.apply_boot_zero(3560) && high.calib_zero == 3400, "above the window the stored zero stays");

    // A stored zero below the window stands for the stock default.
    let mut low_stored = fresh_entry();
    low_stored.entry_zero = 2700;
    assert!(
        !low_stored.apply_boot_zero(2000) && low_stored.calib_zero == DEFAULT_ZERO_TRAVEL,
        "a stored zero below the window must fall back to the stock default"
    );

    // Dead or missing sensors stay disabled.
    let mut dead_boot = fresh_entry();
    dead_boot.entry_zero = 3100;
    assert!(!dead_boot.apply_boot_zero(100) && !dead_boot.is_calibrated(), "a dead sensor must be disabled");
    let mut floating = fresh_entry();
    floating.entry_zero = 3100;
    assert!(!floating.apply_boot_zero(4095) && !floating.is_calibrated(), "a floating sensor must be disabled");

    // --- Boot resting-point estimate ----------------------------------------
    // A key at rest throughout: the plain average.
    let mut quiet = ZeroEstimator::NEW;
    feed(&mut quiet, 3100, 512);
    assert!(matches!(quiet.finish(), Some(3100)), "a key at rest must yield its resting value");

    // Alternating noise around the resting value averages out.
    let mut noisy = ZeroEstimator::NEW;
    let mut i = 0_u32;
    while i < 256 {
        noisy.add(3095);
        noisy.add(3105);
        i = i.saturating_add(1);
    }
    assert!(matches!(noisy.finish(), Some(3100)), "symmetric noise must average out");

    // A single full-scale spike (e.g. a power-up transient) is ignored.
    let mut spike = ZeroEstimator::NEW;
    spike.add(4095);
    feed(&mut spike, 3100, 511);
    assert!(matches!(spike.finish(), Some(3100)), "a single spike must not move the resting value");

    // A key pressed for most of the window and released at the end still
    // yields its true resting value.
    let mut touched = ZeroEstimator::NEW;
    feed(&mut touched, 2000, 400);
    feed(&mut touched, 3100, 112);
    assert!(matches!(touched.finish(), Some(3100)), "a key released during the window must yield its rest");

    // A key held throughout yields its held value (resting_zero then falls
    // back to the reference).
    let mut held_est = ZeroEstimator::NEW;
    feed(&mut held_est, 2000, 512);
    assert!(matches!(held_est.finish(), Some(2000)), "a held key must yield its held value");
    assert!(ZeroEstimator::NEW.finish().is_none(), "no samples must yield no estimate");

    // --- Scoring and derivation helpers -------------------------------------
    // Stock thresholds are exclusive: the range must exceed each bound.
    assert!(cycle_weight(AUTO_CALIB_MIN_RANGE) == 0, "a range at the minimum must score nothing");
    assert!(
        cycle_weight(AUTO_CALIB_MIN_RANGE.saturating_add(1)) == AUTO_CALIB_WEIGHT_MIN,
        "a range just above the minimum must score the low weight"
    );
    assert!(
        cycle_weight(AUTO_CALIB_RANGE_GOOD.saturating_add(1)) == AUTO_CALIB_WEIGHT_GOOD,
        "a good range must score the mid weight"
    );
    assert!(
        cycle_weight(AUTO_CALIB_RANGE_STRONG.saturating_add(1)) == AUTO_CALIB_WEIGHT_STRONG,
        "a strong range must score the high weight"
    );
    assert!(
        AUTO_CALIB_WEIGHT_STRONG.saturating_mul(2) >= AUTO_CALIB_CONFIDENCE_THRESHOLD,
        "two strong cycles must commit"
    );

    assert!(
        full_from_min(VALID_RAW_MIN, 0) == VALID_RAW_MIN,
        "a degenerate zero must clamp to the raw floor instead of panicking"
    );
    assert!(
        entry_full_from(REF_ZERO_TRAVEL, u16::MAX) == REF_ZERO_TRAVEL.saturating_sub(DEFAULT_FULL_RANGE),
        "a never-pressed key must fall back to the default range"
    );
    assert!(
        entry_full_from(REF_ZERO_TRAVEL, 2000) == 2000_u16.saturating_add(BOTTOM_JITTER),
        "a genuine press must store the observed bottom plus the jitter margin"
    );
    assert!(
        entry_full_from(REF_ZERO_TRAVEL, REF_ZERO_TRAVEL.saturating_sub(CALIB_PRESS_THRESHOLD).saturating_add(1))
            == REF_ZERO_TRAVEL.saturating_sub(DEFAULT_FULL_RANGE),
        "a press shallower than the acceptance threshold must not be trusted as the bottom"
    );
    assert!(resting_zero(2000) == REF_ZERO_TRAVEL, "a key held during the zero pass must fall back to the reference");
    assert!(resting_zero(0) == 0, "a reading below the travel range must stay implausible");
    assert!(
        entry_full_from(resting_zero(1960), 1980) == 1980_u16.saturating_add(BOTTOM_JITTER),
        "a key held during the first-boot zero pass must store its observed bottom"
    );

    assert!(
        zero_plausible(REF_ZERO_TRAVEL.saturating_sub(CALIB_ZERO_TOLERANCE)),
        "the tolerance band must be inclusive"
    );
    assert!(
        !zero_plausible(REF_ZERO_TRAVEL.saturating_add(CALIB_ZERO_TOLERANCE).saturating_add(1)),
        "readings outside the tolerance band must be implausible"
    );

    // Agreement with the stock firmware; see `STOCK_TRAVEL`.
    let mut case = 0_usize;
    while case < STOCK_TRAVEL.len() {
        if let Some(&(zero, full, raw, stock)) = STOCK_TRAVEL.get(case) {
            let mut stock_key = fresh_entry();
            stock_key.entry_full = full;
            stock_key.apply_zero(zero);
            let travel = if let Some(travel) = stock_key.travel_from(raw) { travel } else { u8::MAX };
            assert!(travel.abs_diff(stock) <= 1, "travel must match the stock firmware within one fine unit");
        }
        case = case.saturating_add(1);
    }
};

/// Phase the auto-calibrator is currently in for a single key.
///
/// Mirrors the stock firmware's per-key state machine:
/// `Idle → Armed → Pressing → Releasing → Armed …`, and after an update
/// `Committed → Idle`. A cycle is scored when the key completes a press to
/// the physical bottom and comes back to rest; a re-press during the release
/// aborts the cycle back to `Armed` without scoring.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum AutoCalibPhase {
    /// Waiting for a reading at or below
    /// [`AUTO_CALIB_FULL_TRAVEL_THRESHOLD`].
    Armed,
    /// An update was just committed; waiting for the key to rise
    /// [`AUTO_CALIB_REARM_MARGIN`] above the committed zero.
    Committed,
    /// Not yet armed. Arming clears the confidence score; a key held down
    /// during the boot zero pass is only armed once it rises above
    /// [`BOOT_ZERO_MIN`].
    #[default]
    Idle,
    /// Key is pressed; tracking the minimum ADC reading (deepest travel).
    Pressing,
    /// Key is releasing; tracking the peak and averaging the readings that
    /// settle within [`AUTO_CALIB_ZERO_JITTER`] of it.
    Releasing,
}

/// Configuration parameters for hall-effect key sensing.
#[derive(Clone, Copy, Default)]
pub struct HallCfg {
    /// Minimum travel threshold in mm/20 units (1 = 0.05 mm) before a key is
    /// considered actuated.
    pub actuation_pt:           u8           = 20,
    /// Number of full-matrix passes fed into each key's boot resting-point
    /// estimate ([`ZeroEstimator`]).
    pub calib_passes:           u32          = 512,
    /// Duration of the full-travel sampling window during first-boot
    /// calibration.
    pub full_calib_duration:    Duration     = Duration::from_secs(180),
    /// Raw ADC delta at or below which a reading is treated as noise and
    /// discarded (stock: 4, i.e. only readings that moved by more than 4
    /// counts are processed).
    pub noise_gate:             u16          = 4,
    /// How far above the actuation point a pressed key must rise to be
    /// released unconditionally, in mm/20 units (6 = 0.3 mm, as in the stock
    /// firmware). Stops a key resting at the actuation point from chattering.
    pub release_hysteresis:     u8           = 6,
    /// Minimum upward travel from the trough required to register a new press,
    /// in mm/20 units (e.g. 1 = 0.05 mm).
    pub rt_sensitivity_press:   u8           = 10,
    /// Minimum downward travel from the peak required to register a release,
    /// in mm/20 units (e.g. 1 = 0.05 mm).
    pub rt_sensitivity_release: u8           = 6,
}

/// Rapid-trigger tuning values derived once from [`HallCfg`] before the scan
/// loop starts, so the hot path reads pre-clamped constants instead of
/// re-deriving them on every pass. All travel values are in fine travel
/// units (1/60 mm each, [`TRAVEL_SCALE`] quanta per configuration step).
#[derive(Clone, Copy)]
pub struct RtTuning {
    /// Minimum travel threshold before a key is considered actuated, in
    /// fine travel units.
    pub act_threshold:       u8,
    /// Raw ADC delta at or below which readings are treated as noise.
    pub noise_gate:          u16,
    /// Travel at or below which a pressed key is released unconditionally and a
    /// released key fully resets: the actuation point minus the release
    /// hysteresis, in fine travel units.
    pub release_floor:       u8,
    /// Minimum upward travel from the trough required to register a press,
    /// in fine travel units.
    pub sensitivity_press:   u8,
    /// Minimum downward travel from the peak required to register a
    /// release, in fine travel units.
    pub sensitivity_release: u8,
    /// Lower clamp applied to the released-side extremum once a key reaches
    /// [`RtTuning::release_floor`], so it re-fires cleanly at the
    /// actuation point.
    pub trough_floor:        u8,
}

impl RtTuning {
    /// Derive the tuning values from `cfg`, converting the 0.05 mm
    /// configuration units into fine travel units.
    ///
    /// Both sensitivities are clamped to 1 so a zero config value never
    /// disables the dead-band.
    #[must_use = "returns the derived tuning; `cfg` is not modified"]
    pub const fn from_cfg(cfg: HallCfg) -> Self {
        let act_threshold = cfg.actuation_pt.saturating_mul(TRAVEL_SCALE);
        let sensitivity_press = cfg.rt_sensitivity_press.max(1).saturating_mul(TRAVEL_SCALE);
        Self {
            act_threshold,
            noise_gate: cfg.noise_gate,
            release_floor: act_threshold.saturating_sub(cfg.release_hysteresis.saturating_mul(TRAVEL_SCALE)),
            sensitivity_press,
            sensitivity_release: cfg.rt_sensitivity_release.max(1).saturating_mul(TRAVEL_SCALE),
            trough_floor: act_threshold.saturating_sub(sensitivity_press),
        }
    }
}

/// Hold-detection state for a single key during the full-travel calibration
/// pass.
///
/// The state machine transitions:
/// [`KeyCalibState::Waiting`] -> [`KeyCalibState::Holding`] (t) when the key
/// crosses [`CALIB_PRESS_THRESHOLD`]; [`KeyCalibState::Holding`] (t) ->
/// [`KeyCalibState::Waiting`] if the key is released before
/// [`CALIB_HOLD_DURATION_MS`]; [`KeyCalibState::Holding`] (t) ->
/// [`KeyCalibState::Accepted`] when the hold duration is satisfied.
#[derive(Clone, Copy)]
pub enum KeyCalibState {
    /// Hold duration satisfied; this key is fully calibrated.
    Accepted,
    /// Key crossed the threshold at the stored [`Instant`]; hold timer is
    /// running.
    Holding(Instant),
    /// Key has not yet crossed the press threshold, or was released and reset.
    Waiting,
}

/// Streaming estimate of one key's resting (zero-travel) ADC value from the
/// boot calibration passes.
///
/// Samples are averaged in blocks of [`ZERO_BLOCK_SAMPLES`], and the result
/// is the second-highest block average:
///
/// - a single outlier (a spike, a power-up transient) moves only one block
///   average, which is then not the one chosen;
/// - a key touched for part of the window only lowers the blocks it was pressed
///   in (lower ADC = more travel), so the blocks where it was at rest still
///   give its true resting value, as long as it rested for at least two blocks;
/// - for a key at rest throughout it matches the plain average to within a
///   fraction of a count.
///
/// A key held for the whole window yields its held value, which
/// [`resting_zero`] then replaces with the reference.
#[derive(Clone, Copy)]
pub struct ZeroEstimator {
    /// Highest block average so far.
    best:   u16,
    /// Number of completed blocks.
    blocks: u16,
    /// Samples in the current block.
    count:  u16,
    /// Second-highest block average so far.
    second: u16,
    /// Sum of the samples in the current block.
    sum:    u32,
}

impl ZeroEstimator {
    /// No samples yet.
    pub const NEW: Self = Self { best: 0, blocks: 0, count: 0, second: 0, sum: 0 };

    /// Add one ADC sample.
    pub const fn add(&mut self, raw: u16) {
        self.sum = self.sum.saturating_add(u32::from(raw));
        self.count = self.count.saturating_add(1);
        if self.count >= ZERO_BLOCK_SAMPLES {
            let mean = self.mean();
            self.push(mean);
            self.sum = 0;
            self.count = 0;
        }
    }

    /// The resting estimate: the second-highest block average, or with
    /// fewer than two complete blocks the best available average; `None`
    /// without any sample.
    #[must_use = "returns the estimate without side effects"]
    pub const fn finish(self) -> Option<u16> {
        match self.blocks {
            0 if self.count == 0 => None,
            0 => Some(self.mean()),
            1 => Some(self.best),
            _ => Some(self.second),
        }
    }

    /// Average of the current block's samples.
    const fn mean(&self) -> u16 {
        let avg = match self.sum.checked_div(u32::from(self.count)) {
            Some(avg) => avg,
            None => 0,
        };
        u16::try_from(avg).unwrap_or(u16::MAX)
    }

    /// Record a completed block average.
    const fn push(&mut self, mean: u16) {
        if mean > self.best {
            self.second = self.best;
            self.best = mean;
        } else if mean > self.second {
            self.second = mean;
        } else {
            // Neither of the two highest blocks.
        }
        self.blocks = self.blocks.saturating_add(1);
    }
}

/// All per-key data accessed on every scan iteration, in a single flat struct.
///
/// Fields are listed alphabetically. The STM32F401's Cortex-M4 has no data
/// cache and no tightly-coupled memory, so field order has no cache-line
/// effect and the exact layout is left to the compiler.
///
/// The matrix stores entries column-major as `[[KeyEntry; ROW]; COL]` so all
/// row entries for one HC164 column are contiguous in SRAM; the column scan
/// walks them with a fixed stride.
///
/// Initialise via [`Default`]; call [`KeyEntry::apply_zero`] with the measured
/// resting ADC after loading EEPROM or completing first-boot calibration.
#[derive(Default)]
pub struct KeyEntry {
    /// Confidence score; raised per scored cycle by the graded
    /// `AUTO_CALIB_WEIGHT_*` values, cleared when the key re-arms.
    pub ac_confidence: u8,
    /// Timestamp ([`coarse_ms_now`] units) of the last reading at the
    /// physical bottom, used by the release-time bound.
    pub ac_full_at:    u32,
    /// Candidate full-travel ADC minimum tracked during the pressing phase.
    /// Initialised to `u16::MAX` so the first genuine press overwrites it.
    pub ac_full_cand:  u16 = u16::MAX,
    /// Key was held down during the boot zero pass; it is not armed until it
    /// rises above [`BOOT_ZERO_MIN`].
    pub ac_held:       bool,
    /// Timestamp ([`coarse_ms_now`] units) of the latest release peak, used
    /// for the rest dwell.
    pub ac_peak_at:    u32,
    /// Current phase of the auto-calibration state machine.
    pub ac_phase:      AutoCalibPhase,
    /// Readings averaged so far into the resting-point candidate.
    pub ac_rest_count: u8,
    /// Sum of the readings averaged so far into the resting-point candidate.
    pub ac_rest_sum:   u16,
    /// The stored calibration (`entry_*`) was updated by the auto-calibrator
    /// and still has to be written to the EEPROM.
    pub ac_store_pending: bool,
    /// Release peak while releasing; the resting-point candidate (average
    /// minus [`ZERO_TRAVEL_DEAD_ZONE`]) once a cycle has been scored.
    pub ac_zero_cand:  u16,
    /// Raw ADC at full travel currently in use; stored for drift detection in
    /// [`KeyEntry::update_calib_if_drifted`].
    pub calib_full:    u16 = REF_ZERO_TRAVEL.saturating_sub(DEFAULT_FULL_RANGE),
    /// Raw ADC at zero travel; stored for drift detection in
    /// [`KeyEntry::update_calib_if_drifted`].
    pub calib_zero:    u16 = REF_ZERO_TRAVEL,
    /// Persistent full-travel ADC reading loaded from / stored to EEPROM.
    /// Combined with a freshly measured zero reading on each boot to derive
    /// the hot-path fields via [`KeyEntry::apply_zero`].
    pub entry_full:    u16 = REF_ZERO_TRAVEL.saturating_sub(DEFAULT_FULL_RANGE),
    /// Persistent resting (zero-travel) ADC reading loaded from / stored to
    /// EEPROM; 0 when none is stored (the first-boot calibration could not
    /// measure it cleanly).
    pub entry_zero:    u16,
    /// Local extremum for rapid-trigger in fine travel units (peak while
    /// pressed, trough while released). Starts at zero travel, the trough of a
    /// released key at rest, and is reset to `new_travel` on every
    /// press↔release transition.
    pub extremum:      u8,
    /// Q16.16 reciprocal of the calibrated travel range; `0` marks a
    /// position with no usable calibration (missing or faulty sensor, or a
    /// degenerate range), which the travel hot path skips.
    pub inv_scale:     u32,
    /// Raw ADC from the previous scan cycle (noise gate filter).
    /// `u16::MAX` on first boot so the first real reading always passes.
    pub last_raw:      u16 = u16::MAX,
    /// Whether the key is currently considered pressed.
    pub pressed:       bool,
    /// Quantised travel value from the previous scan cycle, in fine travel
    /// units (1/60 mm each).
    pub travel:        u8,
}

impl KeyEntry {
    /// Apply the power-on zero pass to this key the way the stock firmware
    /// does (`calibrate()` in `CALIB_ZERO_TRAVEL_POWER_ON`), given the boot
    /// resting estimate `mean` (see [`ZeroEstimator`]; stock uses a plain
    /// average of 8 scans). Returns whether the key's resting
    /// point was stored for the first time and should be written back.
    ///
    /// The stored calibration is the baseline. No stored zero stands for
    /// [`DEFAULT_ZERO_TRAVEL`], and a stored zero below [`BOOT_ZERO_MIN`] for
    /// [`DEFAULT_ZERO_TRAVEL`] with the default range, like stock's
    /// `update_default_travel` and `calibration_validate`.
    ///
    /// - `mean` inside `[BOOT_ZERO_MIN, BOOT_ZERO_MAX]`: the candidate is the
    ///   mean minus [`ZERO_TRAVEL_DEAD_ZONE`]. If it differs from the baseline
    ///   zero by more than [`BOOT_ZERO_HYSTERESIS`], it becomes the live zero
    ///   and the live full is reset to `zero - DEFAULT_FULL_RANGE`; the stored
    ///   calibration is left alone. Only a key that had no stored zero gets the
    ///   live zero stored (stock saves the zeros only on the very first
    ///   power-on calibration).
    /// - Below [`BOOT_ZERO_MIN`] (key held down): the baseline is used and the
    ///   key is flagged so the auto-calibrator waits for its release.
    /// - Above [`BOOT_ZERO_MAX`]: the baseline is used.
    ///
    /// A reading below the travel range or implausibly far above the
    /// reference (a dead or missing sensor) disables the position.
    pub const fn apply_boot_zero(&mut self, mean: u16) -> bool {
        if mean < VALID_RAW_MIN || !zero_plausible(mean) && mean > REF_ZERO_TRAVEL {
            self.apply_zero(mean);
            return false;
        }
        let default_full = DEFAULT_ZERO_TRAVEL.saturating_sub(DEFAULT_FULL_RANGE);
        let (base_zero, base_full) = if self.entry_zero == 0 {
            (DEFAULT_ZERO_TRAVEL, if self.entry_full == 0 { default_full } else { self.entry_full })
        } else if self.entry_zero < BOOT_ZERO_MIN {
            (DEFAULT_ZERO_TRAVEL, default_full)
        } else {
            (self.entry_zero, self.entry_full)
        };
        if mean >= BOOT_ZERO_MIN && mean <= BOOT_ZERO_MAX {
            let candidate = mean.saturating_sub(ZERO_TRAVEL_DEAD_ZONE);
            if candidate.abs_diff(base_zero) > BOOT_ZERO_HYSTERESIS {
                self.apply_calib(candidate, candidate.saturating_sub(DEFAULT_FULL_RANGE));
            } else {
                self.apply_stored(base_zero, base_full);
            }
            let first = self.entry_zero == 0;
            if first {
                self.entry_zero = self.calib_zero;
            }
            return first;
        }
        if mean < BOOT_ZERO_MIN {
            self.ac_held = true;
        }
        self.apply_stored(base_zero, base_full);
        false
    }

    /// Recompute the hot-path calibration fields from `zero` and `full` ADC
    /// readings.
    ///
    /// Updates `inv_scale`, `calib_zero` and `calib_full` in
    /// place. Uses ceiling division on the inverse scale so the scaled travel
    /// at exactly the full-travel LUT delta reaches [`FULL_TRAVEL_FINE`] after
    /// the right-shift rather than [`FULL_TRAVEL_FINE`] - 1. A resting reading
    /// outside [`CALIB_ZERO_TOLERANCE`] of [`REF_ZERO_TRAVEL`] marks a missing
    /// sensor: `inv_scale` is zeroed so the position yields no travel (see
    /// [`KeyEntry::is_calibrated`]).
    const fn apply_calib(&mut self, zero: u16, full: u16) {
        let full_lut = lut::lookup(shift_to_reference(full, zero));
        let delta = u32::from(full_lut.saturating_sub(LUT_REF_ZERO));
        // Ceiling division of `FULL_TRAVEL_SCALED` by `delta` (0 when
        // `delta == 0`, i.e. a degenerate calibration that the travel hot
        // path then treats as uncalibrated). Rounding up makes the scaled
        // travel at the full-travel LUT delta reach exactly the full-travel
        // unit after the right-shift rather than one count short.
        self.inv_scale = if zero_plausible(zero) {
            FULL_TRAVEL_SCALED.saturating_add(delta.saturating_sub(1)).checked_div(delta).unwrap_or(0)
        } else {
            0
        };
        self.calib_zero = zero;
        self.calib_full = full;
    }

    /// Apply a stored calibration (`zero`, `full`), replacing a full that
    /// leaves less than [`MIN_USEFUL_FULL_RANGE`] below the zero with the
    /// default range, as [`KeyEntry::apply_zero`] does.
    const fn apply_stored(&mut self, zero: u16, full: u16) {
        let usable_full = if full.saturating_add(MIN_USEFUL_FULL_RANGE) > zero {
            zero.saturating_sub(DEFAULT_FULL_RANGE).max(VALID_RAW_MIN)
        } else {
            full
        };
        self.apply_calib(zero, usable_full);
    }

    /// Recompute calibration from a freshly measured `zero`-travel reading
    /// paired with the full-travel stored in [`KeyEntry::entry_full`].
    ///
    /// The reading goes through [`resting_zero`]: a key held down during the
    /// zero pass falls back to [`REF_ZERO_TRAVEL`] (it registers as pressed
    /// until released, and the auto-calibrator refines the zero afterwards),
    /// while readings of a missing, faulty or shorted sensor stay
    /// implausible, so [`KeyEntry::apply_calib`] disables the position.
    ///
    /// A stored full-travel value that leaves less than
    /// [`MIN_USEFUL_FULL_RANGE`] below the resting point (corrupt storage, or
    /// a bottom recorded against the wrong resting point) is replaced by the
    /// default range for this session, so the key stays usable instead of
    /// being disabled on every boot; the auto-calibrator then refines it.
    pub const fn apply_zero(&mut self, zero: u16) {
        let resting = resting_zero(zero);
        let full = if self.entry_full.saturating_add(MIN_USEFUL_FULL_RANGE) > resting {
            resting.saturating_sub(DEFAULT_FULL_RANGE).max(VALID_RAW_MIN)
        } else {
            self.entry_full
        };
        self.apply_calib(resting, full);
    }

    /// Whether [`KeyEntry::auto_calib_step`] uses its timestamp for `raw`:
    /// only while a press/release cycle is tracked or about to start. Lets
    /// the scan skip reading the timer for keys at rest.
    #[must_use = "returns whether a timestamp is needed, without side effects"]
    #[inline]
    pub const fn auto_calib_needs_time(&self, raw: u16) -> bool {
        match self.ac_phase {
            AutoCalibPhase::Armed => raw <= AUTO_CALIB_FULL_TRAVEL_THRESHOLD,
            AutoCalibPhase::Pressing | AutoCalibPhase::Releasing => true,
            AutoCalibPhase::Committed | AutoCalibPhase::Idle => false,
        }
    }

    /// The releasing phase of [`KeyEntry::auto_calib_step`]: track the peak,
    /// average the readings that settle near it, then score the cycle and
    /// commit once the confidence threshold is reached.
    const fn auto_calib_release_step(&mut self, raw: u16, now: u32) {
        if raw > self.ac_zero_cand {
            // Still rising: a new peak restarts the resting average.
            self.ac_zero_cand = raw;
            self.ac_peak_at = now;
            self.ac_rest_count = 0;
            self.ac_rest_sum = 0;
            return;
        }
        if self.ac_zero_cand.saturating_sub(raw) > AUTO_CALIB_ZERO_JITTER {
            // Pressed again before coming to rest: abort without scoring.
            self.ac_phase = AutoCalibPhase::Armed;
            return;
        }
        self.ac_rest_sum = self.ac_rest_sum.saturating_add(raw);
        self.ac_rest_count = self.ac_rest_count.saturating_add(1);
        if self.ac_rest_count < AUTO_CALIB_REST_SAMPLES {
            return;
        }
        self.ac_phase = AutoCalibPhase::Armed;
        // Stock scores only when the resting average completes within the
        // release window of leaving the bottom (wrapping_sub handles timestamp
        // wraparound); the dwell additionally rejects a rapid-trigger
        // turnaround that hovered near its apex.
        if now.wrapping_sub(self.ac_full_at) >= AUTO_CALIB_VALID_RELEASE_WINDOW
            || now.wrapping_sub(self.ac_peak_at) < AUTO_CALIB_MIN_REST_DWELL
        {
            return;
        }
        let mean = self.ac_rest_sum.checked_div(u16::from(AUTO_CALIB_REST_SAMPLES)).unwrap_or(0);
        self.ac_zero_cand = mean.saturating_sub(ZERO_TRAVEL_DEAD_ZONE);
        let range = self.ac_zero_cand.saturating_sub(self.ac_full_cand);
        self.ac_confidence = self.ac_confidence.saturating_add(cycle_weight(range));
        if self.ac_confidence < AUTO_CALIB_CONFIDENCE_THRESHOLD {
            return;
        }
        cold_path();
        self.ac_phase = AutoCalibPhase::Committed;
        // A lower resting point is approached in bounded steps; see
        // AUTO_CALIB_MAX_ZERO_DROP. Only a trusted zero is stepped; a position
        // disabled by an implausible zero takes the candidate at once so it
        // can come back.
        let new_zero = if self.is_calibrated() {
            self.ac_zero_cand.max(self.calib_zero.saturating_sub(AUTO_CALIB_MAX_ZERO_DROP))
        } else {
            self.ac_zero_cand
        };
        let new_full = full_from_min(new_zero, self.ac_full_cand);
        self.update_calib_if_drifted(new_zero, new_full, self.ac_full_cand);
    }

    /// Advance the auto-calibration state machine with a new ADC reading.
    ///
    /// Called on every scan reading that passes the noise gate, before the
    /// travel computation and rapid-trigger logic; `now` is the current
    /// [`coarse_ms_now`] timestamp. Follows the stock firmware's algorithm
    /// (thresholds, 8-reading resting average, graded scoring, commit
    /// hysteresis, re-arm margin), plus two safeguards of this firmware: a
    /// minimum rest dwell after the release peak
    /// ([`AUTO_CALIB_MIN_REST_DWELL`]) and a bounded downward zero step per
    /// commit ([`AUTO_CALIB_MAX_ZERO_DROP`]).
    pub const fn auto_calib_step(&mut self, raw: u16, now: u32) {
        match self.ac_phase {
            AutoCalibPhase::Idle => {
                if self.ac_held {
                    if raw <= BOOT_ZERO_MIN {
                        return;
                    }
                    self.ac_held = false;
                }
                self.ac_confidence = 0;
                self.ac_phase = AutoCalibPhase::Armed;
            },
            AutoCalibPhase::Armed => {
                if raw <= AUTO_CALIB_FULL_TRAVEL_THRESHOLD {
                    self.ac_full_cand = raw;
                    self.ac_full_at = now;
                    self.ac_phase = AutoCalibPhase::Pressing;
                }
            },
            AutoCalibPhase::Pressing => {
                if raw < self.ac_full_cand {
                    // Key is pressing deeper; track the running minimum.
                    self.ac_full_cand = raw;
                    self.ac_full_at = now;
                } else if raw.saturating_sub(self.ac_full_cand) <= AUTO_CALIB_FULL_JITTER {
                    // Still at the physical bottom: refresh the bottom
                    // timestamp so the release window measures the release.
                    self.ac_full_at = now;
                } else if raw.saturating_sub(self.ac_full_cand) > AUTO_CALIB_RELEASE_THRESHOLD {
                    self.ac_zero_cand = raw;
                    self.ac_peak_at = now;
                    self.ac_rest_count = 0;
                    self.ac_rest_sum = 0;
                    self.ac_phase = AutoCalibPhase::Releasing;
                } else {
                    // Partial lift; stay in Pressing.
                }
            },
            AutoCalibPhase::Releasing => self.auto_calib_release_step(raw, now),
            AutoCalibPhase::Committed => {
                if raw > self.ac_zero_cand.saturating_add(AUTO_CALIB_REARM_MARGIN) {
                    self.ac_phase = AutoCalibPhase::Idle;
                }
            },
        }
    }

    /// Whether this position has a working sensor and a usable travel range,
    /// i.e. whether [`KeyEntry::travel_from`] yields travel at all.
    #[must_use = "returns the calibration state without side effects"]
    #[inline]
    pub const fn is_calibrated(&self) -> bool { self.inv_scale != 0 }

    /// Apply rapid-trigger logic for a new travel reading and report a press
    /// state transition if one occurred.
    ///
    /// Tracks the per-key extremum (peak while pressed, trough while released)
    /// and decides whether the key has just toggled state. Returns `None` if
    /// no transition occurred (extremum is still updated in place); returns
    /// `Some(now_pressed)` and resets the extremum to `new_travel` on a press
    /// or release transition so the next direction starts fresh from the
    /// transition point.
    ///
    /// Follows the stock firmware's `rapid_trigger_action`. A pressed key is
    /// released when it rises `sensitivity_release` above its peak, except
    /// within the bottom dead zone ([`RT_BOTTOM_DEAD_ZONE`] minus the release
    /// sensitivity), where bottom-out jitter must not release it; and
    /// unconditionally once it reaches [`RtTuning::release_floor`] (the
    /// actuation point minus the release hysteresis), so a key resting right
    /// at the actuation point cannot chatter. At or above the release floor
    /// the key counts as fully reset: [`RtTuning::trough_floor`] clamps the
    /// trough so it re-fires right at the actuation point instead of needing a
    /// further `sensitivity_press`.
    #[inline]
    #[optimize(speed)]
    pub const fn step_rapid_trigger(&mut self, new_travel: u8, tuning: RtTuning) -> Option<bool> {
        let below_release_floor = new_travel <= tuning.release_floor;
        let now_pressed = if self.pressed {
            // Track the peak while held; release when travel drops at least
            // `sensitivity_release` below it, or below the release floor.
            self.extremum = self.extremum.max(new_travel);
            if below_release_floor {
                false
            } else {
                new_travel > self.extremum.saturating_sub(tuning.sensitivity_release)
                    || new_travel >= RT_BOTTOM_DEAD_ZONE.saturating_sub(tuning.sensitivity_release)
            }
        } else {
            // Track the trough while released; re-press when travel climbs at
            // least `sensitivity_press` above it AND reaches the actuation
            // point. The trough is not required to have reset first, so a
            // finger hovering mid-travel after an RT-release can re-fire
            // after `sensitivity_press` alone.
            self.extremum = self.extremum.min(new_travel);
            new_travel >= tuning.act_threshold && new_travel >= self.extremum.saturating_add(tuning.sensitivity_press)
        };
        let changed = now_pressed != self.pressed;
        self.pressed = now_pressed;
        if changed {
            // Reset extremum so the next direction starts fresh from the
            // transition point.
            self.extremum = new_travel;
        }
        if !now_pressed && below_release_floor {
            // Fully reset: re-fire at the actuation point.
            self.extremum = self.extremum.min(tuning.trough_floor);
        }
        if changed { Some(now_pressed) } else { None }
    }

    /// Convert a raw ADC reading into a travel value.
    ///
    /// Returns `None` if the position is uncalibrated (`inv_scale == 0`).
    /// Otherwise: shift the reading onto the reference curve (see
    /// [`shift_to_reference`]), look up its LUT value, subtract the LUT value
    /// at the reference resting point, multiply by the Q16.16 `inv_scale`,
    /// and round off the fractional bits. The result is in fine
    /// travel units; the final clamp to [`FULL_TRAVEL_FINE`] keeps
    /// bottom-of-travel jitter pinned at the maximum.
    #[inline]
    #[optimize(speed)]
    pub const fn travel_from(&self, raw: u16) -> Option<u8> {
        if unlikely(!self.is_calibrated()) {
            cold_path();
            return None;
        }
        let delta = lut::lookup(shift_to_reference(raw, self.calib_zero)).saturating_sub(LUT_REF_ZERO);
        let scaled = u32::from(delta).saturating_mul(self.inv_scale);
        // Round to nearest like the stock firmware (`(u32)(t + 0.5)`) instead
        // of truncating, which would read up to one fine unit shallow.
        let travel =
            scaled.saturating_add(INV_SCALE_HALF).wrapping_shr(INV_SCALE_FRAC_BITS).min(u32::from(FULL_TRAVEL_FINE));
        Some(u8::try_from(travel).unwrap_or(FULL_TRAVEL_FINE))
    }

    /// Commit an auto-calibration result the way the stock firmware does.
    ///
    /// Nothing happens unless the zero moved by more than
    /// [`AUTO_CALIB_ZERO_UPDATE_THRESHOLD`] or the full by more than
    /// [`AUTO_CALIB_FULL_UPDATE_THRESHOLD`] from the live calibration. Then:
    ///
    /// - If the result differs from the stored calibration (`entry_*`) by more
    ///   than [`AUTO_CALIB_STORE_ZERO_THRESHOLD`] /
    ///   [`AUTO_CALIB_STORE_FULL_THRESHOLD`], it becomes the stored calibration
    ///   and is flagged for writing to the EEPROM (`ac_store_pending`).
    /// - Otherwise it is applied for this session only, and, like stock, with
    ///   the full set [`AUTO_CALIB_QUIRK_FULL_MARGIN`] below the observed
    ///   bottom `observed_min` instead of [`BOTTOM_JITTER`] above it.
    ///
    /// An implausible new zero is never committed: it would disable the key
    /// mid-session instead of refining it.
    pub const fn update_calib_if_drifted(&mut self, new_zero: u16, new_full: u16, observed_min: u16) {
        if !zero_plausible(new_zero) {
            return;
        }
        if self.calib_zero.abs_diff(new_zero) <= AUTO_CALIB_ZERO_UPDATE_THRESHOLD
            && self.calib_full.abs_diff(new_full) <= AUTO_CALIB_FULL_UPDATE_THRESHOLD
        {
            return;
        }
        if self.entry_zero.abs_diff(new_zero) > AUTO_CALIB_STORE_ZERO_THRESHOLD
            || self.entry_full.abs_diff(new_full) > AUTO_CALIB_STORE_FULL_THRESHOLD
        {
            self.entry_zero = new_zero;
            self.entry_full = new_full;
            self.ac_store_pending = true;
            self.apply_calib(new_zero, new_full);
        } else {
            self.apply_calib(new_zero, observed_min.saturating_sub(AUTO_CALIB_QUIRK_FULL_MARGIN).max(VALID_RAW_MIN));
        }
    }
}

/// Coarse millisecond-scale timestamp for the auto-calibrator's
/// release-time bound.
///
/// Derived from the 1 MHz embassy tick counter by a right-shift (one unit
/// = 1.024 ms) so the scan hot path never pays for a 64-bit division. The
/// low 32 bits wrap roughly every 50 days; elapsed times are computed with
/// wrapping subtraction, so a wrap mid-cycle merely mis-scores a single
/// auto-calibration cycle.
#[must_use = "reading the timer has no effect other than returning the timestamp"]
#[inline]
pub fn coarse_ms_now() -> u32 {
    u32::try_from(Instant::now().as_ticks().wrapping_shr(10) & u64::from(u32::MAX)).unwrap_or(0)
}

/// Grade a press/release cycle's confidence weight from its observed ADC
/// range (zero - full).
///
/// Deeper cycles are stronger evidence of the key's true endpoints. With the
/// stock weights, two cycles beyond [`AUTO_CALIB_RANGE_STRONG`], four beyond
/// [`AUTO_CALIB_RANGE_GOOD`] or six beyond [`AUTO_CALIB_MIN_RANGE`] reach
/// [`AUTO_CALIB_CONFIDENCE_THRESHOLD`]; anything narrower scores nothing.
#[must_use = "returns the confidence weight without side effects"]
#[inline]
pub const fn cycle_weight(range: u16) -> u8 {
    if range > AUTO_CALIB_RANGE_STRONG {
        AUTO_CALIB_WEIGHT_STRONG
    } else if range > AUTO_CALIB_RANGE_GOOD {
        AUTO_CALIB_WEIGHT_GOOD
    } else if range > AUTO_CALIB_MIN_RANGE {
        AUTO_CALIB_WEIGHT_MIN
    } else {
        0
    }
}

/// Derive the persistent full-travel calibration ([`KeyEntry::entry_full`])
/// from a measured `zero`-travel reading and the minimum ADC observed during
/// the first-boot full-travel window.
///
/// The observed minimum is trusted only for a press at least
/// [`CALIB_PRESS_THRESHOLD`] deep, the depth the press phase itself requires
/// to accept a key; it then goes through [`full_from_min`]. Shallower minima
/// are brushes or abandoned partial presses: storing them would turn the key
/// into a permanent hair trigger (`entry_full` is persisted, auto-calibration
/// only corrects it in RAM). Such keys, and keys never pressed during the
/// window, fall back to the synthetic `zero - DEFAULT_FULL_RANGE` floor
/// (clamped to [`VALID_RAW_MIN`]) so the keyboard stays usable with a
/// sensible default range that the auto-calibrator refines as the key is
/// used.
#[must_use = "returns the full-travel value to store; no calibration is changed"]
#[inline]
pub const fn entry_full_from(zero: u16, observed_min: u16) -> u16 {
    if zero.saturating_sub(observed_min) >= CALIB_PRESS_THRESHOLD {
        full_from_min(zero, observed_min)
    } else {
        zero.saturating_sub(DEFAULT_FULL_RANGE).max(VALID_RAW_MIN)
    }
}

/// Compute a calibrated full-travel ADC value from a measured minimum and
/// zero-travel reading.
///
/// Adds [`BOTTOM_JITTER`] to the measured minimum so jitter at the physical
/// bottom does not produce spurious rapid-trigger releases, caps the result
/// at least [`MIN_USEFUL_FULL_RANGE`] below `zero` so a non-trivial travel
/// range survives, then enforces a [`VALID_RAW_MIN`] floor. Shared by both
/// the first-boot calibration (with a default-range fallback for never-pressed
/// keys) and the runtime auto-calibrator.
///
/// Uses `.min(hi).max(lo)` rather than `.clamp(lo, hi)` because the upper
/// bound can fall below the lower bound for pathological sensor values
/// (`zero < VALID_RAW_MIN + MIN_USEFUL_FULL_RANGE`); `clamp` panics in that
/// case, while this ordering safely degrades to [`VALID_RAW_MIN`].
#[must_use = "returns the full-travel value; no calibration is changed"]
#[inline]
pub const fn full_from_min(zero: u16, observed_min: u16) -> u16 {
    observed_min.saturating_add(BOTTOM_JITTER).min(zero.saturating_sub(MIN_USEFUL_FULL_RANGE)).max(VALID_RAW_MIN)
}

/// The resting reading to calibrate against for a measured zero-pass value.
///
/// A reading inside the travel range ([`VALID_RAW_MIN`] or more) but more
/// than [`CALIB_ZERO_TOLERANCE`] below [`REF_ZERO_TRAVEL`] means the key was
/// held down during the zero pass, so the reference stands in for it. A
/// reading below the travel range cannot come from a magnet over a working
/// sensor (a dead or shorted-low sensor) and, like readings far above the
/// reference, is returned unchanged so it stays implausible and the position
/// is disabled instead of becoming a permanently pressed key.
#[must_use = "returns the resting reading; no calibration is changed"]
#[inline]
pub const fn resting_zero(zero: u16) -> u16 {
    if zero >= VALID_RAW_MIN && zero.saturating_add(CALIB_ZERO_TOLERANCE) < REF_ZERO_TRAVEL {
        REF_ZERO_TRAVEL
    } else {
        zero
    }
}

/// Shift `raw` so that a key resting at `zero` lines up with
/// [`REF_ZERO_TRAVEL`] on the transfer curve: `raw + REF_ZERO_TRAVEL - zero`.
///
/// This is how the stock firmware applies the polynomial: each key's curve is
/// translated so its own resting point sits on the reference resting point,
/// then travel is read relative to that point. Evaluating the curve at the
/// absolute reading instead would bend the mid-stroke travel of every key
/// whose resting reading is not exactly [`REF_ZERO_TRAVEL`], because the
/// polynomial is non-linear. A reading above `zero` shifts above the
/// reference point and therefore maps to zero travel.
#[inline]
const fn shift_to_reference(raw: u16, zero: u16) -> u16 { raw.saturating_add(REF_ZERO_TRAVEL).saturating_sub(zero) }

/// Whether a resting (zero-travel) ADC reading is close enough to
/// [`REF_ZERO_TRAVEL`] to indicate a working hall sensor at that position.
///
/// The single definition of "plausible sensor" shared by the calibration
/// arithmetic ([`KeyEntry::apply_calib`] zeroes `inv_scale` when it fails,
/// which gates the entire travel hot path) and the first-boot progress
/// accounting (`count_real_sensors`), so the two can never disagree on which
/// positions count as real keys.
#[must_use = "returns the plausibility check without side effects"]
#[inline]
pub const fn zero_plausible(zero: u16) -> bool { zero.abs_diff(REF_ZERO_TRAVEL) <= CALIB_ZERO_TOLERANCE }
