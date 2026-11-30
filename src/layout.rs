//! Keymap, LED and sensor tables for the selected physical layout.

/// Layout-independent shared tables, encoder map, and compile-time guards.
mod shared;

::cfg_if::cfg_if! {
    if #[cfg(feature = "ansi_layout")] {
        /// ANSI physical layout tables.
        mod ansi;
        use ansi as selected;
    } else if #[cfg(feature = "iso_layout")] {
        /// ISO physical layout tables.
        mod iso;
        use iso as selected;
    } else if #[cfg(feature = "jis_layout")] {
        /// JIS physical layout tables.
        mod jis;
        use jis as selected;
    } else {
        compile_error!("You must enable one of: ansi_layout, iso_layout, jis_layout");
    }
}

use crate::keycode::{Action, EncoderAction, KeyCode};
pub use selected::led::LED_LAYOUT;
use selected::{
    layout::{MAC_ROW5, ROW0, ROW1, ROW2, ROW3, ROW4, WIN_ROW5},
    led::{LED_MAPPING_ROW0, LED_MAPPING_ROW1, LED_MAPPING_ROW2, LED_MAPPING_ROW3, LED_MAPPING_ROW4, LED_MAPPING_ROW5},
    sensor::{SENSOR_ROW0, SENSOR_ROW1, SENSOR_ROW2, SENSOR_ROW3, SENSOR_ROW4, SENSOR_ROW5},
};
use shared::layout::ENCODER_VOLUME;

/// Number of columns in the key matrix.
pub const COL: usize = 21;
/// Number of rows in the key matrix.
pub const ROW: usize = 6;
/// Number of supported layers.
pub const NUM_LAYER: usize = 2;
/// Layer selected while the Mac/Windows switch reads high.
pub const MAC_LAYER: usize = 0;
/// Layer selected while the Mac/Windows switch reads low.
pub const WIN_LAYER: usize = 1;

/// Key bindings for every layer, indexed `[layer][row][col]`.
///
/// A `static` so the table stays in flash: nothing remaps keys at runtime,
/// so there is no reason to copy it into RAM.
pub static KEYMAP: [[[Action; COL]; ROW]; NUM_LAYER] = [
    // MAC_LAYER
    [ROW0, ROW1, ROW2, ROW3, ROW4, MAC_ROW5],
    // WIN_LAYER
    [ROW0, ROW1, ROW2, ROW3, ROW4, WIN_ROW5],
];

/// Rotary-encoder binding for every layer.
pub static ENCODER_MAP: [EncoderAction; NUM_LAYER] = [ENCODER_VOLUME, ENCODER_VOLUME];

/// Matrix-position-to-LED-index map, row-major `[[Option<u8>; COL]; ROW]`.
///
/// `None` marks a matrix position with no backlight LED.
pub const MATRIX_TO_LED: [[Option<u8>; COL]; ROW] =
    [LED_MAPPING_ROW0, LED_MAPPING_ROW1, LED_MAPPING_ROW2, LED_MAPPING_ROW3, LED_MAPPING_ROW4, LED_MAPPING_ROW5];

/// Backlight LED index of the Caps Lock key, resolved from the default keymap
/// at compile time; the backlight task paints this LED red while Caps Lock is
/// active.
pub const CAPS_LOCK_LED_INDEX: usize = lock_led_index(LockKey::Caps);

/// Backlight LED index of the Num Lock key, resolved from the default keymap
/// at compile time; the backlight task lights this LED while Num Lock is
/// active.
pub const NUM_LOCK_LED_INDEX: usize = lock_led_index(LockKey::Num);

/// Compile-time consistency guards tying [`MATRIX_TO_LED`] to [`LED_LAYOUT`].
///
/// Checks that every mapped LED index is in bounds for [`LED_LAYOUT`] (so a
/// `stage_led` call can never address a missing LED), that no LED index is
/// claimed by two matrix positions, that the number of mapped positions
/// equals the number of LEDs (catching renumbering typos that drop or
/// double-book an LED), and that every index fits the 128-bit calibration
/// progress bitset (`BacklightState::calib_leds_done`).
const _: () = {
    let mut claimed = [false; LED_LAYOUT.len()];
    let mut mapped: usize = 0;
    let mut row = 0_usize;
    while row < ROW {
        let mut col = 0_usize;
        while col < COL {
            if let Some(led_row) = MATRIX_TO_LED.get(row)
                && let Some(&Some(led_idx)) = led_row.get(col)
            {
                let idx = usize::from(led_idx);
                assert!(idx < LED_LAYOUT.len(), "MATRIX_TO_LED references an LED index beyond LED_LAYOUT");
                assert!(idx < 128, "LED indices must fit the u128 calibration progress bitset");
                if let Some(slot) = claimed.get_mut(idx) {
                    assert!(!*slot, "an LED index appears at two matrix positions in MATRIX_TO_LED");
                    *slot = true;
                }
                mapped = mapped.saturating_add(1);
            }
            col = col.saturating_add(1);
        }
        row = row.saturating_add(1);
    }
    assert!(mapped == LED_LAYOUT.len(), "every LED in LED_LAYOUT must be reachable from MATRIX_TO_LED");
};

/// Per-position hall-effect sensor presence map, row-major
/// `[[bool; COL]; ROW]`. `true` where a physical sensor exists.
const SENSOR_POSITIONS: [[bool; COL]; ROW] =
    [SENSOR_ROW0, SENSOR_ROW1, SENSOR_ROW2, SENSOR_ROW3, SENSOR_ROW4, SENSOR_ROW5];

/// Per-column table of valid sensor positions, built at compile time from
/// `SENSOR_POSITIONS`.
///
/// Only positions where a physical hall-effect sensor is present are stored;
/// the scan loop iterates exactly these positions and skips all others without
/// a branch or a runtime sensor check.
///
/// Stored as a `static` rather than `const` so the linker places exactly one
/// copy in `.rodata` at a fixed address; the STM32F4 ART prefetch buffer
/// then keeps repeated accesses cheap across scan iterations rather than
/// re-fetching the table from inlined copies at every call site.
pub static VALID_ROWS_BY_COL: [ColValidKeys; COL] = {
    const EMPTY_COL: ColValidKeys = ColValidKeys { count: 0, rows: [0; ROW] };

    let mut result = [EMPTY_COL; COL];
    let mut col = 0_usize;
    while col < COL {
        let mut count = 0_usize;
        let mut row = 0_usize;
        while row < ROW {
            // SENSOR_POSITIONS is row-major, so transpose the indices here to
            // walk it column-major without a separate intermediate table.
            let has_sensor = if let Some(sensor_row) = SENSOR_POSITIONS.get(row)
                && let Some(&val) = sensor_row.get(col)
            {
                val
            } else {
                false
            };

            if has_sensor {
                if let Some(col_entry) = result.get_mut(col)
                    && let Some(slot) = col_entry.rows.get_mut(count)
                {
                    *slot = u8::try_from(row).unwrap_or(u8::MAX);
                }
                count = count.saturating_add(1);
            }
            row = row.saturating_add(1);
        }
        if let Some(col_entry) = result.get_mut(col) {
            col_entry.count = count;
        }
        col = col.saturating_add(1);
    }
    result
};

/// Precomputed list of valid sensor rows for one HC164 column.
///
/// Only the first [`ColValidKeys::count`] entries of [`ColValidKeys::rows`]
/// are populated; the remainder are zeroed placeholders that are never read.
/// Each row value indexes both the ADC DMA buffer and the key-state matrix:
/// the ADC channel order matches the matrix row order on this hardware.
#[derive(Clone, Copy)]
pub struct ColValidKeys {
    /// Number of valid entries in [`ColValidKeys::rows`].
    pub count: usize,
    /// Matrix rows with a physical hall-effect sensor present, in ascending
    /// order.
    pub rows:  [u8; ROW],
}

impl ColValidKeys {
    /// The populated prefix of [`ColValidKeys::rows`]: every matrix row in
    /// this column with a physical hall-effect sensor, in ascending order.
    ///
    /// Returns an empty slice for columns with no sensors (or on a structural
    /// `count > ROW` bug), so callers can iterate directly without a separate
    /// presence check.
    #[must_use = "returns the sensor rows of this column without side effects"]
    #[inline]
    pub const fn valid_rows(&self) -> &[u8] { if let Some(rows) = self.rows.get(..self.count) { rows } else { &[] } }
}

/// Lock keys whose backlight LEDs double as lock-state indicators.
#[derive(Clone, Copy)]
enum LockKey {
    /// The Caps Lock key.
    Caps,
    /// The Num Lock key.
    Num,
}

/// Iterate the populated sensor positions of column `col`, yielding
/// `(row, raw)` pairs of the matrix row index and that row's reading in
/// `readings`.
///
/// Wraps the [`VALID_ROWS_BY_COL`] lookup and the per-row buffer access so
/// the scan and calibration passes share one definition of "every real key
/// in this column with its ADC value". Columns without sensors (or an
/// out-of-range `col`) yield nothing. Readings are returned unclamped;
/// callers that feed the travel pipeline clamp to the LUT domain
/// themselves, while the calibration passes want the raw value.
#[inline]
#[optimize(speed)]
pub fn valid_readings(col: usize, readings: &[u16; ROW]) -> impl Iterator<Item = (u8, u16)> {
    let rows: &[u8] = if let Some(valid) = VALID_ROWS_BY_COL.get(col) { valid.valid_rows() } else { &[] };
    rows.iter().filter_map(move |&row_u8| readings.get(usize::from(row_u8)).copied().map(move |raw| (row_u8, raw)))
}

/// Whether `action` is the plain HID key binding for `lock`.
const fn is_lock_key(action: Action, lock: LockKey) -> bool {
    match lock {
        LockKey::Caps => matches!(action, Action::Key(KeyCode::CapsLock)),
        LockKey::Num => matches!(action, Action::Key(KeyCode::NumLock)),
    }
}

/// Locate the backlight LED index of `lock`'s key at compile time.
///
/// Walks the base layer of [`KEYMAP`] for the position bound to
/// the lock key and maps it through [`MATRIX_TO_LED`]. Deriving the index
/// from the layout tables instead of hard-coding it matters because layouts
/// number their LEDs differently: JIS inserts extra keys, shifting every
/// index after them relative to ANSI/ISO. A layout that lacks the key or
/// maps it to no LED fails the build here instead of shipping an indicator
/// that silently lights the wrong key.
#[expect(clippy::panic, reason = "only evaluated at compile time; a panic here is a build error, not a runtime abort")]
const fn lock_led_index(lock: LockKey) -> usize {
    let Some(base_layer) = KEYMAP.first() else {
        panic!("default keymap has no base layer");
    };
    let mut row = 0_usize;
    while row < ROW {
        let mut col = 0_usize;
        while col < COL {
            if let Some(action_row) = base_layer.get(row)
                && let Some(&action) = action_row.get(col)
                && is_lock_key(action, lock)
            {
                if let Some(led_row) = MATRIX_TO_LED.get(row)
                    && let Some(&Some(led_idx)) = led_row.get(col)
                {
                    return usize::from(led_idx);
                }
                panic!("lock-indicator key has no backlight LED in MATRIX_TO_LED");
            }
            col = col.saturating_add(1);
        }
        row = row.saturating_add(1);
    }
    panic!("default keymap binds no lock-indicator key");
}
