//! Matrix scanning submodules.

/// Analog hall-effect matrix implementation.
pub mod analog_matrix;
/// Calibration EEPROM serialization.
pub mod calib_store;
/// Knob push switch.
pub mod encoder_switch;
/// HC164 column selector.
pub mod hc164_cols;
/// Volume knob quadrature decoder.
pub mod knob;
/// Mac/Windows layer switch.
pub mod layer_toggle;

use embassy_stm32::{exti::ExtiInput, mode::Async};
use embassy_time::{Duration, Timer};

/// Default debounce window shared by the discrete switch inputs (encoder
/// switch and layer toggle).
pub const INPUT_DEBOUNCE: Duration = Duration::from_millis(15);

/// Wait until `pin` leaves the level `last_high`, sleep out the `debounce`
/// window, then sample and return the settled logic level (`true` = high).
///
/// The change -> settle -> sample debounce protocol shared by the discrete
/// switch inputs, kept in one place so it cannot drift between them. It
/// waits on the level relative to the caller's last recorded state rather
/// than on an edge, so a change that happened while the caller was busy
/// (e.g. blocked on a full input queue) is still seen. Callers loop until
/// the settled level differs from their last recorded state, which also
/// absorbs bounce trains that settle back at the old level.
pub async fn debounced_change(pin: &mut ExtiInput<'_, Async>, last_high: bool, debounce: Duration) -> bool {
    if last_high {
        pin.wait_for_low().await;
    } else {
        pin.wait_for_high().await;
    }
    Timer::after(debounce).await;
    pin.is_high()
}
