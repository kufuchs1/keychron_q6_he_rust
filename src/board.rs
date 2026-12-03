//! Board-specific hardware description for the Keychron Q6 HE.
//!
//! Everything that is a fixed property of this PCB rather than firmware
//! behavior lives here: the analog row pin set and its suspend parking,
//! the STM32F401 clock tree, and the flash/ADC register tweaks applied at
//! boot, and the interrupt bindings. `main` does the task wiring; this
//! module describes the board.

use crate::layout::ROW;
use core::mem::ManuallyDrop;
use cortex_m::interrupt::free;
use embassy_stm32::{
    Config,
    Peri,
    adc::{self, AdcChannel as _, BorrowedAdcChannel},
    bind_interrupts,
    dma,
    exti,
    gpio::{Flex, Pin, Pull, Speed},
    i2c,
    pac,
    peripherals::{self, ADC1},
    rcc::{
        AHBPrescaler,
        APBPrescaler,
        Hse,
        HseMode,
        Pll,
        PllMul,
        PllPDiv,
        PllPreDiv,
        PllQDiv,
        PllSource,
        Sysclk,
        mux::Clk48sel,
    },
    time::Hertz,
    usb,
};
use pac::{ADC1_COMMON, SYSCFG, adccommon::vals::Adcpre, gpio::vals::Pupdr};

bind_interrupts!(
    /// Interrupt bindings for every peripheral the firmware drives.
    pub struct Irqs {
        DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
        DMA2_STREAM3 => dma::InterruptHandler<peripherals::DMA2_CH3>;
        DMA1_STREAM4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
        DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
        ADC => adc::InterruptHandler<peripherals::ADC1>;
        EXTI3 => exti::InterruptHandler<peripherals::EXTI3>;
        EXTI9_5 => exti::InterruptHandler<peripherals::EXTI5>;
        EXTI15_10 => exti::InterruptHandler<peripherals::EXTI12>,
            exti::InterruptHandler<peripherals::EXTI14>,
            exti::InterruptHandler<peripherals::EXTI15>;
        OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
        I2C3_EV => i2c::EventInterruptHandler<peripherals::I2C3>;
        I2C3_ER => i2c::ErrorInterruptHandler<peripherals::I2C3>;
    }
);

/// Pin number of the layer toggle switch input on port B.
const LAYER_TOGGLE_PIN: usize = 12;

/// Owns the six analog row pins of the Q6 HE matrix.
///
/// The current embassy ADC API exposes channels only as transient
/// [`BorrowedAdcChannel`] borrows of an owned pin (the owned, type-erased
/// `AnyAdcChannel` was removed upstream), so the matrix scanner cannot store
/// pre-erased channels. This holder keeps the concrete pins alive and
/// re-borrows them on demand for each ADC sequence build.
pub struct Q6RowPins<'peripherals> {
    /// Row 4 analog input (`ADC1_IN0`).
    pub pa0: Peri<'peripherals, peripherals::PA0>,
    /// Row 5 analog input (`ADC1_IN1`).
    pub pa1: Peri<'peripherals, peripherals::PA1>,
    /// Row 0 analog input (`ADC1_IN10`).
    pub pc0: Peri<'peripherals, peripherals::PC0>,
    /// Row 1 analog input (`ADC1_IN11`).
    pub pc1: Peri<'peripherals, peripherals::PC1>,
    /// Row 2 analog input (`ADC1_IN12`).
    pub pc2: Peri<'peripherals, peripherals::PC2>,
    /// Row 3 analog input (`ADC1_IN13`).
    pub pc3: Peri<'peripherals, peripherals::PC3>,
}

impl Q6RowPins<'_> {
    /// Re-borrow every row pin into a fresh [`BorrowedAdcChannel`], in matrix
    /// row order, for one `ConfiguredSequence` construction. The channels
    /// borrow `self` only while the sequence is built.
    pub fn reborrow_channels(&mut self) -> [BorrowedAdcChannel<'_, ADC1>; ROW] {
        [
            self.pc0.reborrow_adc(),
            self.pc1.reborrow_adc(),
            self.pc2.reborrow_adc(),
            self.pc3.reborrow_adc(),
            self.pa0.reborrow_adc(),
            self.pa1.reborrow_adc(),
        ]
    }

    /// Clear the suspend pull-down ahead of resuming analog sampling.
    ///
    /// The ADC's analog-mode setup (`reborrow_adc`) only writes the mode
    /// register and leaves the pull configuration untouched, so a pull-down
    /// left over from [`Q6RowPins::set_low_power`] would otherwise drag the
    /// hall-sensor reading low. This returns every row to a no-pull input
    /// before the sequence is rebuilt.
    pub fn set_active(&mut self) {
        release_row_pull(&mut self.pc0);
        release_row_pull(&mut self.pc1);
        release_row_pull(&mut self.pc2);
        release_row_pull(&mut self.pc3);
        release_row_pull(&mut self.pa0);
        release_row_pull(&mut self.pa1);
    }

    /// Park the row pins for suspend by driving each to input-pull-down,
    /// mirroring the stock firmware's `setPinInputLow` on every row. While
    /// the sensor rail is cut the analog row nodes would otherwise float (the
    /// ADC leaves them in high-impedance analog mode), and a floating node
    /// can couple noise into the PC5 spacebar wake circuit; a defined low
    /// avoids that. Undone by [`Q6RowPins::set_active`] before the next
    /// sequence build re-asserts analog mode.
    pub fn set_low_power(&mut self) {
        park_row_low(&mut self.pc0);
        park_row_low(&mut self.pc1);
        park_row_low(&mut self.pc2);
        park_row_low(&mut self.pc3);
        park_row_low(&mut self.pa0);
        park_row_low(&mut self.pa1);
    }
}

/// Pins this firmware has no function for, held at the levels Keychron's
/// stock firmware uses in wired mode so none float.
///
/// Pin roles follow the stock Q6 HE board definition: PA4, PC4 and PB1 are the
/// pads of the LKBT51 wireless module (not fitted), PB0 is the USB power
/// sense, PB13 the charger status and PA15 the battery LED. The wireless mode
/// switch inputs PA9 and PA10 are left untouched.
pub struct Q6UnusedPins<'peripherals> {
    /// Battery LED; driven low (off).
    pub pa15: Peri<'peripherals, peripherals::PA15>,
    /// Unconnected; pull-down.
    pub pa2:  Peri<'peripherals, peripherals::PA2>,
    /// LKBT51 SPI chip select pad; pull-up.
    pub pa4:  Peri<'peripherals, peripherals::PA4>,
    /// SPI1 MISO, unused by the TX-only backlight bus; pull-down.
    pub pa6:  Peri<'peripherals, peripherals::PA6>,
    /// USB power sense; pull-down.
    pub pb0:  Peri<'peripherals, peripherals::PB0>,
    /// LKBT51 interrupt output pad; pull-up.
    pub pb1:  Peri<'peripherals, peripherals::PB1>,
    /// Charger status; pull-down.
    pub pb13: Peri<'peripherals, peripherals::PB13>,
    /// BOOT1; pull-down.
    pub pb2:  Peri<'peripherals, peripherals::PB2>,
    /// Unconnected; pull-down.
    pub pb4:  Peri<'peripherals, peripherals::PB4>,
    /// Unconnected; pull-down.
    pub pb6:  Peri<'peripherals, peripherals::PB6>,
    /// Unconnected; pull-up.
    pub pc10: Peri<'peripherals, peripherals::PC10>,
    /// Unconnected; pull-up.
    pub pc11: Peri<'peripherals, peripherals::PC11>,
    /// Unconnected; pull-up.
    pub pc12: Peri<'peripherals, peripherals::PC12>,
    /// `OSC32_IN`, no LSE fitted; pull-up.
    pub pc14: Peri<'peripherals, peripherals::PC14>,
    /// `OSC32_OUT`, no LSE fitted; pull-up.
    pub pc15: Peri<'peripherals, peripherals::PC15>,
    /// LKBT51 reset pad; pull-up, or the [`scan_timing`] output with the
    /// `scan-timing` feature.
    pub pc4:  Peri<'peripherals, peripherals::PC4>,
    /// Unconnected; pull-down.
    pub pc6:  Peri<'peripherals, peripherals::PC6>,
    /// Unconnected; pull-up.
    pub pc7:  Peri<'peripherals, peripherals::PC7>,
    /// Unconnected; pull-up.
    pub pc8:  Peri<'peripherals, peripherals::PC8>,
    /// HSE crystal input; pull-down while the oscillator is off in STOP.
    pub ph0:  Peri<'peripherals, peripherals::PH0>,
    /// HSE crystal output; pull-down while the oscillator is off in STOP.
    pub ph1:  Peri<'peripherals, peripherals::PH1>,
}

impl Q6UnusedPins<'_> {
    /// Apply the levels documented on each field and keep them for the rest of
    /// the program.
    pub fn park(self) {
        hold_low(self.pa15);
        hold_input(self.pa2, Pull::Down);
        hold_input(self.pa4, Pull::Up);
        hold_input(self.pa6, Pull::Down);
        hold_input(self.pb0, Pull::Down);
        hold_input(self.pb1, Pull::Up);
        hold_input(self.pb13, Pull::Down);
        hold_input(self.pb2, Pull::Down);
        hold_input(self.pb4, Pull::Down);
        hold_input(self.pb6, Pull::Down);
        hold_input(self.pc10, Pull::Up);
        hold_input(self.pc11, Pull::Up);
        hold_input(self.pc12, Pull::Up);
        hold_input(self.pc14, Pull::Up);
        hold_input(self.pc15, Pull::Up);
        #[cfg(not(feature = "scan-timing"))]
        hold_input(self.pc4, Pull::Up);
        #[cfg(feature = "scan-timing")]
        hold_low(self.pc4);
        hold_input(self.pc6, Pull::Down);
        hold_input(self.pc7, Pull::Up);
        hold_input(self.pc8, Pull::Up);
        hold_input(self.ph0, Pull::Down);
        hold_input(self.ph1, Pull::Down);
    }
}

/// With the `scan-timing` feature, drive PC4 (the unpopulated LKBT51 reset
/// pad) `high` or low; without it, do nothing.
///
/// The scan loop drives it high just before a column's conversion starts and
/// low once the conversion (and the previous column's processing) is done.
/// With the HC164 clock (PB5) on a second channel, the column settle is the
/// time from a PB5 rising edge to the next PC4 rising edge, and a pass spans
/// 21 PC4 pulses (the HC164 reset, PD2, marks its start).
#[cfg(feature = "scan-timing")]
#[inline]
pub fn scan_timing(high: bool) {
    pac::GPIOC.bsrr().write(|w| {
        if high {
            w.set_bs(4, true);
        } else {
            w.set_br(4, true);
        }
    });
}

/// Without the `scan-timing` feature the timing output does nothing.
#[cfg(not(feature = "scan-timing"))]
#[inline]
pub const fn scan_timing(_high: bool) {}

/// Configure `pin` as an input with `pull` and keep that configuration after
/// the driver handle is gone.
fn hold_input<P>(pin: Peri<'_, P>, pull: Pull)
where
    P: Pin,
{
    let mut flex = ManuallyDrop::new(Flex::new(pin));
    flex.set_as_input(pull);
}

/// Drive `pin` low as a push-pull output and keep it there after the driver
/// handle is gone.
fn hold_low<P>(pin: Peri<'_, P>)
where
    P: Pin,
{
    let mut flex = ManuallyDrop::new(Flex::new(pin));
    flex.set_low();
    flex.set_as_output(Speed::Low);
}

/// Drive one row pin to input-pull-down and leave it there.
///
/// A [`Flex`] resets its pin to disconnected (floating analog) on drop, so it
/// is wrapped in [`ManuallyDrop`] to persist the pull-down through suspend.
/// Nothing is leaked but the register state; the pin is reclaimed by
/// `reborrow_adc` (analog) or [`release_row_pull`] (no-pull) on resume.
fn park_row_low<P>(pin: &mut Peri<'_, P>)
where
    P: Pin,
{
    let mut flex = ManuallyDrop::new(Flex::new(pin.reborrow()));
    flex.set_as_input(Pull::Down);
}

/// Return one row pin to a no-pull input, clearing a suspend pull-down before
/// the ADC re-asserts analog mode (which only sets the mode register and would
/// otherwise leave the pull-down in place, biasing the reading).
fn release_row_pull<P>(pin: &mut Peri<'_, P>)
where
    P: Pin,
{
    let mut flex = ManuallyDrop::new(Flex::new(pin.reborrow()));
    flex.set_as_input(Pull::None);
}

/// Build the STM32F401 clock, bus and low-power configuration used at boot.
///
/// HSE 16 MHz -> PLL (/8 x168 -> 336 MHz VCO) -> SYSCLK 84 MHz via /P=4 and
/// USB clock 48 MHz via /Q=7. AHB runs at full SYSCLK; APB1 at /2 (42 MHz)
/// for the slower peripherals; APB2 at full speed for ADC and SPI.
pub fn stm32_config() -> Config {
    let mut config = Config::default();
    config.rcc.hse = Some(Hse { freq: Hertz(16_000_000), mode: HseMode::Oscillator });
    config.rcc.hsi = false;
    config.rcc.pll_src = PllSource::Hse;
    config.rcc.pll = Some(Pll {
        prediv: PllPreDiv::Div8,     // 16/8 = 2 MHz
        mul:    PllMul::Mul168,      // 2*168 = 336 MHz (VCO)
        divp:   Some(PllPDiv::Div4), // 336/4 = 84 MHz (SYSCLK)
        divq:   Some(PllQDiv::Div7), // 336/7 = 48 MHz
        divr:   None,
    });
    config.rcc.ahb_pre = AHBPrescaler::Div1; // 84 MHz
    config.rcc.apb1_pre = APBPrescaler::Div2; // 42 MHz
    config.rcc.apb2_pre = APBPrescaler::Div1; // 84 MHz
    config.rcc.sys = Sysclk::Pll1P;
    config.rcc.mux.clk48sel = Clk48sel::Pll1Q;
    config.enable_debug_during_sleep = false;
    config
}

/// Enable the FLASH instruction cache, data cache, and prefetch buffer to
/// keep wait-stated flash reads off the hot path.
pub fn enable_flash_acceleration() {
    pac::FLASH.acr().modify(|w| {
        w.set_icen(true);
        w.set_dcen(true);
        w.set_prften(true);
    });
}

/// Set the pull of the layer toggle switch input (PB12).
pub fn set_layer_toggle_pull(pull: Pull) {
    let pupdr = match pull {
        Pull::None => Pupdr::Floating,
        Pull::Up => Pupdr::PullUp,
        Pull::Down => Pupdr::PullDown,
    };
    free(|_| pac::GPIOB.pupdr().modify(|w| w.set_pupdr(LAYER_TOGGLE_PIN, pupdr)));
}

/// Power down the flash while in STOP mode.
pub fn enable_flash_power_down_in_stop() { pac::PWR.cr1().modify(|w| w.set_fpds(true)); }

/// Apply the board's ADC clocking and noise tweaks.
///
/// Sets the ADC prescaler to /2 (42 MHz, overclocked from the 36 MHz spec)
/// and enables the STM32 AN4073 Option 2 workaround (`ADC1DC2`) to reduce
/// ADC noise coupling from USB activity on the STM32F401.
pub fn tune_adc() {
    ADC1_COMMON.ccr().modify(|w| w.set_adcpre(Adcpre::Div2));
    SYSCFG.pmc().modify(|w| w.set_adc1dc2(true));
}
