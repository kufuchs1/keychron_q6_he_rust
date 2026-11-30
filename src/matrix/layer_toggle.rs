use crate::{
    keyboard::{INPUT_CH, InputEvent},
    layout::{MAC_LAYER, WIN_LAYER},
    matrix::{INPUT_DEBOUNCE, debounced_change},
    usb_state::{USB_ACTIVE, UsbReceiver, wait_active, wait_suspended},
};
use embassy_futures::select::{Either, select};
use embassy_stm32::{exti::ExtiInput, gpio::Pull, mode::Async};
use embassy_time::Timer;

/// The Mac/Windows slide switch: selects the base layer from its position.
///
/// High selects [`MAC_LAYER`], low selects [`WIN_LAYER`]. While the USB bus
/// is suspended the input is switched to a pull-down and not watched; on
/// resume the pull-up is restored and the switch is read again.
pub struct LayerToggle<'peripherals> {
    /// Last layer reported, `None` before the first read.
    last_layer: Option<usize>,
    /// External interrupt input pin used to read the switch state.
    pin:        ExtiInput<'peripherals, Async>,
    /// Sets the pull of `pin`.
    set_pull:   fn(Pull),
    /// USB activity edges; `None` disables the suspend handling.
    usb:        Option<UsbReceiver>,
}

impl<'peripherals> LayerToggle<'peripherals> {
    /// Create the switch reader.
    ///
    /// `set_pull` must change the pull of the pin wrapped by `pin`.
    #[must_use = "the switch must be run or the layer never follows it"]
    pub fn new(pin: ExtiInput<'peripherals, Async>, set_pull: fn(Pull)) -> Self {
        Self { pin, set_pull, last_layer: None, usb: USB_ACTIVE.receiver() }
    }

    /// Report the layer for `level_high` if it differs from the last one.
    async fn report(&mut self, level_high: bool) {
        let layer = if level_high { MAC_LAYER } else { WIN_LAYER };
        if self.last_layer != Some(layer) {
            self.last_layer = Some(layer);
            INPUT_CH.send(InputEvent::Layer(layer)).await;
        }
    }

    /// Follow the switch forever, starting with its power-on position.
    pub async fn run(&mut self) -> ! {
        let initial = self.pin.is_high();
        self.report(initial).await;
        loop {
            let last_high = self.last_layer != Some(WIN_LAYER);
            let level = if let Some(usb) = self.usb.as_mut() {
                match select(debounced_change(&mut self.pin, last_high, INPUT_DEBOUNCE), wait_suspended(usb)).await {
                    Either::First(level) => level,
                    Either::Second(()) => {
                        (self.set_pull)(Pull::Down);
                        wait_active(usb).await;
                        (self.set_pull)(Pull::Up);
                        Timer::after(INPUT_DEBOUNCE).await;
                        self.pin.is_high()
                    },
                }
            } else {
                debounced_change(&mut self.pin, last_high, INPUT_DEBOUNCE).await
            };
            self.report(level).await;
        }
    }
}
