//! Commands accepted by the backlight task.

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};

/// Capacity of [`BACKLIGHT_CH`].
///
/// Sized to absorb one message per variant type arriving in quick succession
/// without blocking the matrix scanner.
///
/// The matrix side uses blocking sends solely for the calibration phase
/// transitions (at most four per calibration, which always fit) and a
/// best-effort `try_send` for progress updates, at most one per matrix pass.
/// Each progress update carries the full cumulative state, so one that does
/// not fit is simply retried on the next pass and nothing is lost.
const BACKLIGHT_CH_CAPACITY: usize = 8;

/// Channel used to send backlight indicator commands.
pub static BACKLIGHT_CH: Channel<CriticalSectionRawMutex, BacklightCmd, BACKLIGHT_CH_CAPACITY> = Channel::new();

/// Commands for the backlight task.
#[derive(Copy, Clone)]
pub enum BacklightCmd {
    /// Signal a first-boot calibration phase transition via the backlight.
    CalibPhase(CalibPhase),
    /// Report full-travel calibration progress.
    ///
    /// Carries the cumulative state, so any delivered update makes up for
    /// earlier ones that were dropped.
    CalibProgress {
        /// Bitset of the LEDs whose keys are accepted; each is painted green.
        leds_done: u128,
        /// Share of keys accepted, 0-100; drives the red→blue gradient.
        pct:       u8,
    },
    /// Update Caps Lock / Num Lock indicator LED states.
    Indicators {
        /// Whether Caps Lock is currently active.
        caps: bool,
        /// Whether Num Lock is currently active.
        num:  bool,
    },
    /// Host suspend/resume transition: `true` = configured/awake, `false` =
    /// suspended.
    ///
    /// Sent by `UsbStateTask` on each USB lifecycle edge so the backlight cuts
    /// or restores immediately rather than at poll granularity.
    Power(bool),
}

/// Calibration phase signaled to the backlight task during first-boot setup.
#[derive(Copy, Clone)]
pub enum CalibPhase {
    /// All keys accepted; the settle window is running.
    /// Backlight: three short green flashes - signals the user every key has
    /// been recorded and all keys may be released.
    AllAccepted,
    /// Calibration complete and persisted to EEPROM; keyboard is ready.
    /// Backlight color: green for 2 s, then restores normal white.
    Done,
    /// Full-travel pass in progress; user should press every key to the bottom.
    /// Backlight color: red→blue gradient (0 % → 100 % of keys accepted);
    /// individual accepted keys light up green immediately.
    Full,
    /// Zero-travel pass in progress; keys should be fully released.
    /// Backlight color: amber.
    Zero,
}
