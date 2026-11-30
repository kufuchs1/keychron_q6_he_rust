use crate::{
    keyboard::send_key,
    matrix::{INPUT_DEBOUNCE, debounced_change},
};
use embassy_stm32::{exti::ExtiInput, mode::Async};

/// Debounced knob push switch, reported as a key at a fixed matrix position.
pub struct EncoderSwitch<'peripherals> {
    /// Matrix column the switch reports as.
    col:          u8,
    /// Last debounced state (`true` = pressed).
    last_pressed: bool,
    /// External interrupt-backed input pin for the switch.
    pin:          ExtiInput<'peripherals, Async>,
    /// Matrix row the switch reports as.
    row:          u8,
}

impl<'peripherals> EncoderSwitch<'peripherals> {
    /// Create the switch reporting as matrix position (`row`, `col`).
    #[must_use = "the switch must be run or it is never read"]
    pub const fn new(pin: ExtiInput<'peripherals, Async>, row: u8, col: u8) -> Self {
        Self { pin, row, col, last_pressed: false }
    }

    /// Report debounced press and release transitions forever.
    pub async fn run(&mut self) -> ! {
        loop {
            // The switch is active-low: pressed while the pin reads low.
            let pressed = !debounced_change(&mut self.pin, !self.last_pressed, INPUT_DEBOUNCE).await;
            if pressed != self.last_pressed {
                self.last_pressed = pressed;
                send_key(self.row, self.col, pressed).await;
            }
        }
    }
}
