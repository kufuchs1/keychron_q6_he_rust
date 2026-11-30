#![no_main]
#![no_std]
#![feature(
    const_convert,
    const_trait_impl,
    const_cmp,
    const_index,
    const_option_ops,
    const_result_trait_fn,
    impl_trait_in_assoc_type,
    likely_unlikely,
    default_field_values
)]
extern crate cortex_m as _;

/// Backlight driver integration.
mod backlight;
/// Board-specific hardware description (pins, clocks, register tweaks).
mod board;
/// EEPROM I²C driver.
mod eeprom;
/// Key event processing and HID report generation.
mod keyboard;
/// Key actions and HID usages.
mod keycode;
/// Keymap, LED and sensor tables for the selected physical layout.
mod layout;
/// Matrix scanning components.
mod matrix;
/// USB device and HID interfaces.
mod usb;
/// USB host connection state helpers shared across tasks.
mod usb_state;

use crate::{
    backlight::task::BacklightRunner,
    board::{
        Irqs,
        Q6RowPins,
        Q6UnusedPins,
        enable_flash_acceleration,
        enable_flash_power_down_in_stop,
        set_layer_toggle_pull,
        stm32_config,
        tune_adc,
    },
    eeprom::{Ft24c64, I2cPins},
    keyboard::Keyboard,
    matrix::{
        analog_matrix::{AdcPart, AnalogHallMatrix, HallCfg},
        encoder_switch::EncoderSwitch,
        hc164_cols::Hc164Cols,
        knob::Encoder,
        layer_toggle::LayerToggle,
    },
    usb::Usb,
};
use embassy_executor::{Spawner, main};
use embassy_futures::join::{join, join5};
use embassy_stm32::{
    adc::{self, Adc, SampleTime},
    crc::Crc,
    exti::ExtiInput,
    gpio::{Flex, Level, Output, Pull, Speed},
    i2c::{self, I2c},
    init,
    pac,
    spi,
    time::Hertz,
    usb::{self as stm32_usb, Driver},
};
use embassy_time::Duration;
use static_cell::ConstStaticCell;

/// Matrix position the knob push switch reports as (bound to Mute).
const ENCODER_SWITCH_POS: (u8, u8) = (0, 13);

/// Entry point for the firmware.
#[main(entry = "cortex_m_rt::entry", executor = "embassy_stm32::executor::Executor")]
async fn main(spawner: Spawner) {
    // Tasks run inline as one joined future; the executor's spawner is unused
    // by our code but is part of the signature the `#[main]` macro requires.
    _ = spawner;
    let peripheral = init(stm32_config());
    enable_flash_acceleration();
    enable_flash_power_down_in_stop();
    // Created first so STOP mode is blocked before USB enumeration starts.
    let mut usb_state_task = usb_state::UsbStateTask::new();
    Q6UnusedPins {
        pa15: peripheral.PA15,
        pa2:  peripheral.PA2,
        pa4:  peripheral.PA4,
        pa6:  peripheral.PA6,
        pb0:  peripheral.PB0,
        pb1:  peripheral.PB1,
        pb13: peripheral.PB13,
        pb2:  peripheral.PB2,
        pb4:  peripheral.PB4,
        pb6:  peripheral.PB6,
        pc10: peripheral.PC10,
        pc11: peripheral.PC11,
        pc12: peripheral.PC12,
        pc14: peripheral.PC14,
        pc15: peripheral.PC15,
        pc4:  peripheral.PC4,
        pc6:  peripheral.PC6,
        pc7:  peripheral.PC7,
        pc8:  peripheral.PC8,
        ph0:  peripheral.PH0,
        ph1:  peripheral.PH1,
    }
    .park();

    // Usb config
    static EP_OUT_BUFFER: ConstStaticCell<[u8; 1024]> = ConstStaticCell::new([0; 1024]);
    let usb_config = {
        let mut usb_config = stm32_usb::Config::default();
        usb_config.vbus_detection = false;
        usb_config
    };
    let driver = Driver::new_fs(
        peripheral.USB_OTG_FS,
        peripheral.PA12, // DP
        peripheral.PA11, // DM
        Irqs,
        &mut EP_OUT_BUFFER.take()[..],
        usb_config,
    );
    usb_state::enable_otg_wakeup();
    let mut usb = Usb::new(driver);

    // PC13 powers the hall-sensor rail; driven high here and handed to the
    // matrix scanner, which keeps it high during calibration and active
    // scanning and cuts it between passes while the USB bus is suspended.
    let matrix_power = Output::new(peripheral.PC13, Level::High, Speed::Low);
    // PC5: hardware wake line of the spacebar, pulled up so it idles high;
    // pressing the spacebar pulls it low, and the matrix parks on that falling
    // edge during USB suspend.
    let wake = ExtiInput::new(peripheral.PC5, peripheral.EXTI5, Pull::Up, Irqs);

    // HC164 columns
    let ds = Flex::new(peripheral.PB3);
    let cp = Flex::new(peripheral.PB5);
    let mr = Flex::new(peripheral.PD2);
    let cols = Hc164Cols::new(ds, cp, mr);

    // ADC matrix (rows are ADC pins)
    let adc = Adc::new(peripheral.ADC1, Irqs, adc::Config::default());

    // ADC prescaler and the AN4073 USB-noise workaround; see `board::tune_adc`.
    tune_adc();
    // Own the row pins so they can be re-borrowed into fresh ADC channels for
    // each sequence read. The new embassy ADC API no longer provides an owned,
    // type-erased channel; channels are transient borrows of their pins.
    let row_pins = Q6RowPins {
        pc0: peripheral.PC0,
        pc1: peripheral.PC1,
        pc2: peripheral.PC2,
        pc3: peripheral.PC3,
        pa0: peripheral.PA0,
        pa1: peripheral.PA1,
    };

    let i2c_config = {
        let mut cfg = i2c::Config::default();
        // Fast-mode, the STM32F401 I2C peripheral's rated maximum.
        cfg.frequency = Hertz(400_000);
        // A transfer that stalls this long is wedged; fail fast so the EEPROM
        // driver recovers the bus instead of waiting out the 1 s default.
        cfg.timeout = Duration::from_millis(25);
        cfg
    };
    let i2c3 = I2c::new(
        peripheral.I2C3,
        peripheral.PA8,      // SCL (PA8 = I2C3_SCL)
        peripheral.PC9,      // SDA (PC9 = I2C3_SDA)
        peripheral.DMA1_CH4, // TX DMA
        peripheral.DMA1_CH2, // RX DMA
        Irqs,
        i2c_config,
    );
    let eeprom_wp = Flex::new(peripheral.PB10);
    let eeprom = Ft24c64::new(
        i2c3,
        pac::I2C3,
        I2cPins { scl: 8, scl_port: pac::GPIOA, sda: 9, sda_port: pac::GPIOC },
        eeprom_wp,
    );

    // Hardware CRC peripheral for EEPROM calibration block checksums.
    let crc = Crc::new(peripheral.CRC);

    let adc_part = AdcPart::new(adc, row_pins, peripheral.DMA2_CH0, SampleTime::Cycles56);
    let mut matrix = AnalogHallMatrix::new(adc_part, cols, HallCfg::default(), eeprom, crc, matrix_power, wake);
    // Rotary encoder
    let pin_a = ExtiInput::new(peripheral.PB14, peripheral.EXTI14, Pull::Up, Irqs);
    let pin_b = ExtiInput::new(peripheral.PB15, peripheral.EXTI15, Pull::Up, Irqs);
    let mut encoder = Encoder::new(pin_a, pin_b);
    let enc_sw_pin = ExtiInput::new(peripheral.PA3, peripheral.EXTI3, Pull::Up, Irqs);
    let (enc_sw_row, enc_sw_col) = ENCODER_SWITCH_POS;
    let mut enc_switch = EncoderSwitch::new(enc_sw_pin, enc_sw_row, enc_sw_col);

    // Mac/Windows switch: high selects the Mac layer, low the Windows layer.
    let layer_toggle_pin = ExtiInput::new(peripheral.PB12, peripheral.EXTI12, Pull::Up, Irqs);
    let mut layer_toggle = LayerToggle::new(layer_toggle_pin, set_layer_toggle_pull);

    let mut keyboard = Keyboard::new();

    // LED backlight. The bus is TX-only: read-back from the SNLED27351
    // chips does not work on this board (verified on hardware), so no MISO
    // pin and no RX DMA are claimed and nothing in the firmware ever issues
    // a read. This mirrors the stock firmware, whose SPI driver for these
    // chips is write-only.
    let spi_config = {
        let mut spi_config = spi::Config::default();
        spi_config.frequency = Hertz(3_500_000);
        spi_config.mode = spi::MODE_0;
        spi_config
    };
    let spi_backlight = spi::Spi::new_txonly(
        peripheral.SPI1,     // SPI1
        peripheral.PA5,      // SCK
        peripheral.PA7,      // MOSI
        peripheral.DMA2_CH3, // TX DMA
        Irqs,
        spi_config,
    );
    let cs0 = Output::new(peripheral.PB8, Level::High, Speed::VeryHigh);
    let cs1 = Output::new(peripheral.PB9, Level::High, Speed::VeryHigh);
    let sdb = Output::new(peripheral.PB7, Level::Low, Speed::VeryHigh);
    let mut backlight = BacklightRunner::new(spi_backlight, cs0, cs1, sdb);

    // Start.
    //
    // All tasks share this single thread-mode executor as one joined future.
    // Every channel between them uses `CriticalSectionRawMutex`, so moving a
    // task (e.g. the matrix scanner) onto a higher-priority interrupt
    // executor would remain sound.
    join(
        join5(matrix.run(), keyboard.run(), usb.run(), backlight.run(), usb_state_task.run()),
        join(join(encoder.run(), enc_switch.run()), layer_toggle.run()),
    )
    .await;
}
