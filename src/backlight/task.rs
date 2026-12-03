//! Backlight task: owns the SPI bus and LED driver chips, drains the
//! command channel, and decides *when* to repaint.
//!
//! The display state model and the frame painting functions live in
//! `render`; this module reacts to indicator commands, guided-calibration
//! phase transitions, and USB power edges, and calls into `render` with a
//! consistent `BacklightState`.

use crate::{
    backlight::{
        processor::{BACKLIGHT_CH, BacklightCmd, CalibPhase},
        render::{
            BacklightDriver,
            BacklightFlags,
            BacklightState,
            BusError,
            CALIB_AMBER,
            CALIB_GREEN,
            CalibDisplay,
            INDICATOR_OFF,
            INDICATOR_WHITE,
            brightness_ramp,
            fill_all_leds,
            render_all,
            render_calib,
            render_indicators,
        },
    },
    layout::LED_LAYOUT,
};
use CalibPhase::{AllAccepted, Done, Full, Zero};
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_stm32::{
    gpio::Output,
    mode::Async,
    spi::{Spi, mode::Master},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::Timer;
use snled27351_driver::transport::spi::Controller;
use static_cell::StaticCell;

/// Shared SPI bus protected by an async-aware mutex.
static SPI_BUS: StaticCell<Mutex<CriticalSectionRawMutex, Spi<'static, Async, Master>>> = StaticCell::new();

/// Duration in milliseconds to hold the solid-green display after calibration
/// is successfully stored, before returning to normal white backlight.
const CALIB_DONE_HOLD_MS: u64 = 2000;
/// Number of on/off cycles in the "all keys accepted" blink animation.
const CALIB_ALL_DONE_BLINK_COUNT: u8 = 3;
/// Duration of each on and each off half-period of the blink (milliseconds).
const CALIB_ALL_DONE_BLINK_HALF_MS: u64 = 150;

/// Backlight controller owning its SPI bus and LED driver chips.
///
/// Construct with [`BacklightRunner::new`], then drive with
/// [`BacklightRunner::run`]; all LED control goes through it.
pub struct BacklightRunner {
    /// LED driver chips behind the shared SPI bus.
    driver: BacklightDriver,
}

impl BacklightRunner {
    /// Apply a single first-boot calibration phase transition to the
    /// backlight: paint the amber/red-blue/blinking-green/solid-green frames
    /// described in [`CalibPhase`] and update the calibration tracking fields
    /// so subsequent renders behave consistently.
    async fn handle_calib_phase(&mut self, state: &mut BacklightState, phase: CalibPhase) {
        match phase {
            Zero => {
                // Amber: zero-travel pass, all keys should be fully released.
                state.calib_display = CalibDisplay::Zero;
                _ = fill_all_leds(&mut self.driver, CALIB_AMBER, state.brightness).await;
            },
            Full => {
                // Reset calib tracking and render the initial red frame via
                // render_calib so the full-travel phase starts consistently.
                state.calib_display = CalibDisplay::Full;
                state.calib_leds_done = 0;
                state.calib_pct = 0;
                _ = render_calib(&mut self.driver, *state).await;
            },
            AllAccepted => {
                // Blink solid green × CALIB_ALL_DONE_BLINK_COUNT to signal
                // that every key has been recorded and keys may be released.
                // Calibration is still in progress (in_calib stays true).
                for blink_index in 0..CALIB_ALL_DONE_BLINK_COUNT {
                    _ = fill_all_leds(&mut self.driver, CALIB_GREEN, state.brightness).await;
                    Timer::after_millis(CALIB_ALL_DONE_BLINK_HALF_MS).await;
                    if blink_index < CALIB_ALL_DONE_BLINK_COUNT.saturating_sub(1) {
                        _ = fill_all_leds(&mut self.driver, INDICATOR_OFF, state.brightness).await;
                        Timer::after_millis(CALIB_ALL_DONE_BLINK_HALF_MS).await;
                    }
                }
                // Leave the keyboard solid green heading into Done.
            },
            Done => {
                // Solid green hold for 2 s to confirm calibration is stored.
                _ = fill_all_leds(&mut self.driver, CALIB_GREEN, state.brightness).await;
                Timer::after_millis(CALIB_DONE_HOLD_MS).await;
                // Clear all calibration state before returning to normal white
                // so stale bits cannot bleed into the next render.
                state.calib_display = CalibDisplay::None;
                state.calib_leds_done = 0;
                state.calib_pct = 0;
                _ = render_all(&mut self.driver, *state).await;
            },
        }
    }

    /// Apply a single [`BacklightCmd`] arriving on [`BACKLIGHT_CH`].
    async fn handle_cmd(&mut self, state: &mut BacklightState, cmd: BacklightCmd) {
        match cmd {
            BacklightCmd::CalibPhase(phase) => self.handle_calib_phase(state, phase).await,
            BacklightCmd::CalibProgress { leds_done, pct } => {
                // Cumulative: assign rather than merge, so the display always
                // matches the newest state even if earlier updates were lost.
                state.calib_leds_done = leds_done;
                state.calib_pct = pct;
                _ = render_calib(&mut self.driver, *state).await;
            },
            BacklightCmd::Indicators { caps, num } => {
                state.flags.set(BacklightFlags::CAPS_LOCK, caps);
                state.flags.set(BacklightFlags::NUM_LOCK, num);
                // While a guided-calibration frame owns the display, only
                // record the flags: repainting the two indicator LEDs here
                // would clobber the amber/gradient/green frame, exactly like
                // the connect-path repaint this mirrors. The post-calibration
                // `render_all` repaints the indicators from the flags.
                if state.calib_display == CalibDisplay::None {
                    // Background is already correct; only repaint indicator
                    // LEDs.
                    _ = render_indicators(&mut self.driver, *state).await;
                }
            },
            BacklightCmd::Power(on) => self.handle_power(state, on).await,
        }
    }

    /// React to a USB host connection transition.
    ///
    /// On disconnect the backlight is blanked at once (a suspended device
    /// must drop to suspend current within 10 ms, USB 2.0 §7.1.7.6) and the
    /// driver chips are put into hardware sleep via the shared SDB line (the
    /// chips' lowest power state, ~1.5 µA versus ~2.1 mA for software
    /// shutdown); on reconnect the chips are woken back up and the backlight is
    /// ramped to the current global brightness. No-op while the connection
    /// state is unchanged.
    ///
    /// While a first-boot calibration owns the display, the connect path
    /// repaints the active calibration frame instead of running the white
    /// ramp. Without this, the first connection tick after boot (or a USB
    /// resume mid-calibration) would clobber the guided amber/gradient
    /// display with a one-second ramp to solid white.
    async fn handle_power(&mut self, state: &mut BacklightState, connected: bool) {
        if connected == state.flags.get(BacklightFlags::HOST_CONNECTED) {
            return;
        }
        state.flags.set(BacklightFlags::HOST_CONNECTED, connected);
        if connected {
            _ = self.driver.hardware_wake().await;
            if state.calib_display == CalibDisplay::None {
                // Ramp to the state-tracked brightness rather than a fixed
                // 100% so any future brightness adjustment survives the
                // reconnect instead of being silently reset.
                _ = brightness_ramp(&mut self.driver, INDICATOR_WHITE, state.brightness, *state).await;
            } else {
                _ = self.render_current(*state).await;
            }
        } else {
            // Host disconnected or suspended: blank the LEDs at once (zeroing
            // the PWM registers, so the retained frame cannot flash on the
            // next `hardware_wake`), then drop the chips into hardware sleep
            // (SDB low) until the next connect event wakes them. Registers
            // are retained but inaccessible while asleep, so nothing may
            // touch the bus until `hardware_wake` runs.
            _ = fill_all_leds(&mut self.driver, INDICATOR_OFF, state.brightness).await;
            _ = self.driver.hardware_sleep().await;
        }
    }

    /// Construct and take ownership of the SPI bus and all chip-select pins.
    ///
    /// Initialises the shared bus, wraps each CS in its own `SpiDevice`, and
    /// builds the `BacklightDriver`. All further interaction is through
    /// [`BacklightRunner::run`].
    pub fn new(
        spi: Spi<'static, Async, Master>,
        cs0: Output<'static>,
        cs1: Output<'static>,
        sdb: Output<'static>,
    ) -> Self {
        let spi_bus = SPI_BUS.init(Mutex::new(spi));
        let device0 = SpiDevice::new(spi_bus, cs0);
        let device1 = SpiDevice::new(spi_bus, cs1);
        let transport = Controller::new([device0, device1], sdb);
        let driver = BacklightDriver::new(transport, LED_LAYOUT);
        Self { driver }
    }

    /// Repaint whichever frame currently owns the display: the active
    /// guided-calibration frame, or the normal white background with the
    /// indicator overlays.
    ///
    /// Used by the USB connect/resume repaint path so an unrelated event can
    /// never replace the calibration display with the wrong frame.
    ///
    /// # Errors
    ///
    /// Returns `Err` if any bus transaction fails. See
    /// [`BacklightDriver::flush`].
    async fn render_current(&mut self, state: BacklightState) -> Result<(), BusError> {
        match state.calib_display {
            CalibDisplay::None => render_all(&mut self.driver, state).await,
            CalibDisplay::Zero => fill_all_leds(&mut self.driver, CALIB_AMBER, state.brightness).await,
            CalibDisplay::Full => render_calib(&mut self.driver, state).await,
        }
    }

    /// Initialises both SNLED27351 driver chips, then enters an event loop
    /// that drains [`BACKLIGHT_CH`], routing every indicator, calibration,
    /// and power command to [`BacklightRunner::handle_cmd`].
    ///
    /// Backlight failures are non-critical: the keyboard remains fully
    /// functional without LEDs, so each handler ignores driver errors via
    /// `_ = …`.
    pub async fn run(&mut self) -> ! {
        // Init success is judged by the write path alone. Do NOT gate this
        // on `Driver::read_id`: SPI read-back does not work on this board
        // (verified on hardware - the ID probe always fails and only the
        // ~600 ms retry timeout ran out), so a read-back check can never
        // pass and would only delay the backlight on every boot.
        for _ in 0_u8..3_u8 {
            if self.driver.init(0xFF).await.is_ok() {
                break;
            }
            Timer::after_millis(200).await;
        }

        let rx = BACKLIGHT_CH.receiver();
        let mut state = BacklightState::default();

        loop {
            let cmd = rx.receive().await;
            self.handle_cmd(&mut state, cmd).await;
        }
    }
}
