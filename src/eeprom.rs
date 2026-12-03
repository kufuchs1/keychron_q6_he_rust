//! FT24C64 I²C EEPROM driver.
//!
//! The embassy I²C v1 driver (STM32F4) starts a transfer by writing CR1 to
//! request a START right after the previous transfer requested a STOP,
//! without waiting for that STOP to complete. RM0368 forbids writing CR1
//! while a STOP/START request is pending; if the two collide, the transfer
//! fails and the driver leaves the peripheral wedged (no STOP sent, SB or
//! START left set), so every later transfer fails too. Whether they collide
//! depends on how many CPU cycles separate the two writes, so it can change
//! with code layout (e.g. wrapping the read in a retry loop) as well as with
//! the bus speed. This driver therefore
//! waits for the bus to go idle before every transfer
//! ([`Ft24c64::wait_bus_idle`]) and resets the peripheral after any failure
//! other than a NACK ([`Ft24c64::recover`]).
//!
//! Neither embassy nor a peripheral reset can free a bus that the EEPROM
//! itself holds low (SDA stuck low after an interrupted transfer), so the
//! recovery also performs the standard I²C bus clear ([`Ft24c64::bus_clear`]),
//! and the first access waits out the EEPROM's power-up time as the stock
//! firmware does.

use cortex_m::asm::delay;
use embassy_stm32::{
    gpio::{Flex, Pull, Speed},
    i2c::{Error, Error::Overrun, I2c, mode::MasterMode},
    mode::Async,
    pac::{
        gpio::{
            Gpio,
            vals::{Idr, Moder},
        },
        i2c::I2c as I2cRegs,
    },
};
use embassy_time::{Duration, Instant, Timer};
use embedded_hal_async::i2c::Operation;

/// 7-bit I²C device address: base 0x50 with A0 wired high on this board
/// (A1 = A2 = GND), giving 0x51.
const DEVICE_ADDR: u8 = 0x51;
/// Total size of the FT24C64 in bytes (64 Kbit). Public so users of the
/// driver can bounds-check their block layouts at compile time.
pub const EEPROM_SIZE: usize = 8192;
/// Page write size in bytes per the FT24C64 datasheet.
pub const PAGE_SIZE: usize = 32;
/// Number of successive I²C acknowledgement polls during page writes.
const READY_POLL_ATTEMPTS: u8 = 255;
/// Time after a page write before the first acknowledgement poll.
///
/// The FT24C64's self-timed write cycle takes up to 5 ms, during which every
/// poll is an I²C transfer the chip does not acknowledge; waiting most of it on
/// a timer keeps the bus and the I²C interrupts quiet instead of polling every
/// few tens of microseconds.
const WRITE_CYCLE_WAIT: Duration = Duration::from_millis(2);
/// Delay between acknowledgement polls after [`WRITE_CYCLE_WAIT`].
const WRITE_POLL_INTERVAL: Duration = Duration::from_micros(200);
/// Number of successive I²C acknowledgement polls before a read, limited to a
/// shorter budget to avoid stalling the keyboard for the full write-cycle
/// window when the device is absent or malfunctioning.
const READ_POLL_ATTEMPTS: u8 = 20;
/// Delay between successive I²C acknowledgement polls before a read.
const READY_POLL_INTERVAL: Duration = Duration::from_micros(20);
/// Longest wait for the bus to go idle before a transfer before the bus is
/// cleared and the peripheral reset. A STOP takes a few microseconds; the
/// margin covers a bus that is busy for a while after power-up.
const BUS_IDLE_TIMEOUT: Duration = Duration::from_millis(25);
/// Longest wait for the bus to go idle after a bus clear and reset.
const BUS_IDLE_AFTER_RECOVERY_TIMEOUT: Duration = Duration::from_millis(2);
/// Delay between checks of a busy bus. A timer wait rather than a yield, so a
/// bus that stays busy until a timeout does not keep the executor spinning.
const BUS_IDLE_POLL_INTERVAL: Duration = Duration::from_micros(20);
/// SCL pulses of a bus clear: enough to finish any byte the EEPROM is
/// sending (UM10204 §3.1.16).
const BUS_CLEAR_PULSES: u8 = 9;
/// Half an SCL period of the bus clear in `delay()` iterations (about
/// three cycles each at 84 MHz): about 5 µs, i.e. a 100 kHz clock.
const BUS_CLEAR_HALF_PERIOD: u32 = 140;
/// Time from start-up before the first access, as in the stock firmware,
/// so the EEPROM has finished its power-on reset.
const POWER_UP_DELAY: Duration = Duration::from_millis(10);

/// The SCL and SDA pins of the I²C bus, for the bus clear.
///
/// Both must be configured open-drain (the I²C alternate function does
/// that), so switching them to GPIO output can only pull the lines low.
#[derive(Clone, Copy)]
pub struct I2cPins {
    /// Pin number of SCL within its port.
    pub scl:      usize,
    /// GPIO port of SCL.
    pub scl_port: Gpio,
    /// Pin number of SDA within its port.
    pub sda:      usize,
    /// GPIO port of SDA.
    pub sda_port: Gpio,
}

impl I2cPins {
    /// Whether SDA currently reads high (released).
    fn sda_high(self) -> bool { self.sda_port.idr().read().idr(self.sda) == Idr::High }
}

/// Driver for the FT24C64 64-Kbit (8 K × 8) I²C EEPROM.
pub struct Ft24c64<'peripherals, IM: MasterMode> {
    /// I²C peripheral used for all device communication.
    i2c:      I2c<'peripherals, Async, IM>,
    /// Bus pins, for the bus clear.
    pins:     I2cPins,
    /// Earliest time of the first access (see [`POWER_UP_DELAY`]).
    ready_at: Instant,
    /// Registers of the same I²C peripheral, for the bus-idle wait and the
    /// error recovery the embassy driver does not provide.
    regs:     I2cRegs,
    /// Write-protect pin managed as input pull-up when idle, output-low when
    /// writing.
    wp:       Flex<'peripherals>,
}

impl<'peripherals, IM: MasterMode> Ft24c64<'peripherals, IM> {
    /// Return the write-protect pin to its idle pulled-high state.
    fn assert_wp(&mut self) { self.wp.set_as_input(Pull::Up); }

    /// Free a bus that the EEPROM holds low (standard I²C bus clear,
    /// UM10204 §3.1.16), then leave it idle with a STOP.
    ///
    /// If the EEPROM was interrupted mid-byte (MCU reset, aborted transfer)
    /// it keeps driving SDA low until it is clocked to the end of that byte;
    /// no peripheral reset can release it. With SDA low, SCL is switched to
    /// a GPIO output and pulsed (at about 100 kHz) until SDA is released, up
    /// to [`BUS_CLEAR_PULSES`] times; then a STOP is generated by hand and
    /// both pins are handed back to the I²C peripheral. Does nothing while
    /// SDA is high.
    fn bus_clear(&self) {
        let pins = self.pins;
        if pins.sda_high() {
            return;
        }
        let scl_mode = pins.scl_port.moder().read().moder(pins.scl);
        let sda_mode = pins.sda_port.moder().read().moder(pins.sda);
        pins.scl_port.bsrr().write(|w| w.set_bs(pins.scl, true));
        pins.scl_port.moder().modify(|w| w.set_moder(pins.scl, Moder::Output));
        let mut pulses = 0_u8;
        while pulses < BUS_CLEAR_PULSES && !pins.sda_high() {
            pins.scl_port.bsrr().write(|w| w.set_br(pins.scl, true));
            delay(BUS_CLEAR_HALF_PERIOD);
            pins.scl_port.bsrr().write(|w| w.set_bs(pins.scl, true));
            delay(BUS_CLEAR_HALF_PERIOD);
            pulses = pulses.saturating_add(1);
        }
        // STOP: SDA goes high while SCL is high.
        pins.scl_port.bsrr().write(|w| w.set_br(pins.scl, true));
        delay(BUS_CLEAR_HALF_PERIOD);
        pins.sda_port.bsrr().write(|w| w.set_br(pins.sda, true));
        pins.sda_port.moder().modify(|w| w.set_moder(pins.sda, Moder::Output));
        delay(BUS_CLEAR_HALF_PERIOD);
        pins.scl_port.bsrr().write(|w| w.set_bs(pins.scl, true));
        delay(BUS_CLEAR_HALF_PERIOD);
        pins.sda_port.bsrr().write(|w| w.set_bs(pins.sda, true));
        delay(BUS_CLEAR_HALF_PERIOD);
        pins.sda_port.moder().modify(|w| w.set_moder(pins.sda, sda_mode));
        pins.scl_port.moder().modify(|w| w.set_moder(pins.scl, scl_mode));
    }

    /// Whether no STOP/START request is pending and the bus is idle.
    fn bus_idle(&self) -> bool {
        let cr1 = self.regs.cr1().read();
        !cr1.stop() && !cr1.start() && !self.regs.sr2().read().busy()
    }

    /// Drive the write-protect pin low so the device accepts writes.
    ///
    /// Must be paired with a [`Ft24c64::assert_wp`] call before returning so
    /// the pin returns to its idle pulled-high state.
    fn deassert_wp(&mut self) {
        self.wp.set_low();
        self.wp.set_as_output(Speed::Low);
    }

    /// Erase the entire EEPROM by writing `0xFF` to all [`EEPROM_SIZE`] bytes.
    ///
    /// Pages are written sequentially from address `0x0000` to `0x1FFF` (256
    /// pages × 32 bytes). After each page write the driver polls for
    /// readiness before continuing with the next page.
    ///
    /// Call this before writing new calibration data to guarantee no stale
    /// data survives in any region of the device.
    ///
    /// # Errors
    ///
    /// Returns the first [`Error`] encountered. Any pages written before the
    /// failure are not rolled back.
    pub async fn erase(&mut self) -> Result<(), Error> {
        Timer::at(self.ready_at).await;
        self.deassert_wp();

        let blank = [0xFF_u8; PAGE_SIZE];
        let mut offset = 0_usize;
        let mut result = Ok(());
        while offset < EEPROM_SIZE {
            let Ok(addr) = u16::try_from(offset) else {
                result = Err(Overrun);
                break;
            };
            result = self.write_page_raw(addr, &blank).await;
            if result.is_err() {
                break;
            }
            offset = offset.saturating_add(PAGE_SIZE);
        }

        self.assert_wp();
        result
    }

    /// Create a new driver and bring the bus to a known idle state.
    ///
    /// `regs` must be the register block of the peripheral behind `i2c`,
    /// and `pins` its SCL and SDA pins.
    pub fn new(i2c: I2c<'peripherals, Async, IM>, regs: I2cRegs, pins: I2cPins, mut wp: Flex<'peripherals>) -> Self {
        // Input pull-up: write-protect asserted via pull resistor.
        wp.set_as_input(Pull::Up);
        let driver = Self { i2c, pins, ready_at: Instant::now().saturating_add(POWER_UP_DELAY), regs, wp };
        // Clear a bus left held by the EEPROM (e.g. by a reset mid-transfer)
        // and start from a freshly reset peripheral.
        driver.recover();
        driver
    }

    /// Poll the device with a zero-length write until it ACKs, indicating
    /// the device is ready to accept commands. Used both after page writes
    /// to wait for the internal write cycle to complete, and on first access
    /// after power-on to wait out the reset delay.
    ///
    /// Retries up to `max_attempts` times with `interval` between each
    /// attempt. Returns `Ok(())` as soon as the device
    /// acknowledges, or [`Error`] if it does not become ready within
    /// `max_attempts`.
    async fn poll_until_ready(&mut self, max_attempts: u8, interval: Duration) -> Result<(), Error> {
        let mut attempts = 0_u8;
        loop {
            if let Err(error) = self.wait_bus_idle().await {
                return Err(error);
            }
            let result = self.i2c.write(DEVICE_ADDR, &[]).await;
            if result.is_ok() {
                return Ok(());
            }
            if !matches!(result, Err(Error::Nack)) {
                // Not "still busy" but a failed transfer: unwedge the bus.
                self.recover();
                return result;
            }
            attempts = attempts.saturating_add(1);
            if attempts >= max_attempts {
                return result;
            }
            Timer::after(interval).await;
        }
    }

    /// Read `buf.len()` bytes starting at 16-bit word address `addr`.
    ///
    /// Polls the device until it acknowledges before issuing the read,
    /// accommodating the power-on reset delay without requiring a fixed
    /// worst-case wait from the caller.
    pub async fn read(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Error> {
        self.read_with(addr, buf, false).await
    }

    /// [`Ft24c64::read`] with the transfer done by polling the I²C flags
    /// instead of by DMA and interrupts.
    pub async fn read_blocking(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Error> {
        self.read_with(addr, buf, true).await
    }

    /// One read, by DMA or (`blocking`) by polling.
    async fn read_with(&mut self, addr: u16, buf: &mut [u8], blocking: bool) -> Result<(), Error> {
        Timer::at(self.ready_at).await;
        let ready = self.poll_until_ready(READ_POLL_ATTEMPTS, READY_POLL_INTERVAL).await;
        if let Err(error) = ready {
            return Err(error);
        }
        if let Err(error) = self.wait_bus_idle().await {
            return Err(error);
        }
        let addr_bytes = addr.to_be_bytes();
        let result = if blocking {
            self.i2c.blocking_write_read(DEVICE_ADDR, &addr_bytes, buf)
        } else {
            self.i2c.write_read(DEVICE_ADDR, &addr_bytes, buf).await
        };
        if result.is_err() {
            self.recover();
        }
        result
    }

    /// Reset the I²C peripheral after a failed transfer, keeping its timing
    /// configuration.
    ///
    /// The embassy driver leaves the peripheral mid-transfer on most errors
    /// (no STOP, SB/START still set), after which every transfer fails.
    /// Pulsing SWRST (the ES0222 workaround that embassy applies only at
    /// init) returns it to idle; the clock and rise-time registers are
    /// restored afterwards because SWRST clears them. Before the reset, a bus
    /// held low by the EEPROM is freed with [`Ft24c64::bus_clear`].
    fn recover(&self) {
        let regs = self.regs;
        let freq = regs.cr2().read().freq();
        let ccr = regs.ccr().read();
        let trise = regs.trise().read();
        regs.cr1().modify(|w| w.set_pe(false));
        self.bus_clear();
        regs.cr1().modify(|w| w.set_swrst(true));
        regs.cr1().modify(|w| w.set_swrst(false));
        regs.cr2().modify(|w| w.set_freq(freq));
        regs.ccr().write_value(ccr);
        regs.trise().write_value(trise);
        regs.cr1().modify(|w| w.set_pe(true));
    }

    /// Wait until the previous transfer's STOP (or START) request has
    /// completed and the bus is idle, so the next transfer never writes CR1
    /// while a request is pending (RM0368, `I2C_CR1`).
    ///
    /// If the bus is still busy after [`BUS_IDLE_TIMEOUT`], it is cleared and
    /// the peripheral reset ([`Ft24c64::recover`]), and the wait repeats once.
    ///
    /// # Errors
    ///
    /// [`Error::Timeout`] if the bus is still busy after the recovery.
    async fn wait_bus_idle(&self) -> Result<(), Error> {
        if self.wait_idle_until(Instant::now().saturating_add(BUS_IDLE_TIMEOUT)).await {
            return Ok(());
        }
        self.recover();
        if self.wait_idle_until(Instant::now().saturating_add(BUS_IDLE_AFTER_RECOVERY_TIMEOUT)).await {
            Ok(())
        } else {
            Err(Error::Timeout)
        }
    }

    /// Wait until [`Ft24c64::bus_idle`] or `deadline`; returns whether the
    /// bus went idle.
    async fn wait_idle_until(&self, deadline: Instant) -> bool {
        loop {
            if self.bus_idle() {
                return true;
            }
            if Instant::now() >= deadline {
                return false;
            }
            Timer::after(BUS_IDLE_POLL_INTERVAL).await;
        }
    }

    /// Write `data` starting at 16-bit word address `start_addr`.
    pub async fn write(&mut self, start_addr: u16, data: &[u8]) -> Result<(), Error> {
        Timer::at(self.ready_at).await;
        self.deassert_wp();

        let mut offset = 0_usize;
        let mut result = Ok(());

        while offset < data.len() {
            // Convert byte offset to an u16 address, saturating on overflow so
            // we never silently wrap into a wrong EEPROM location.
            let addr = start_addr.saturating_add(u16::try_from(offset).unwrap_or(u16::MAX));

            // Bytes remaining before the next 32-byte page boundary.
            let page_offset = usize::from(addr).rem_euclid(PAGE_SIZE);
            let page_remaining = PAGE_SIZE.saturating_sub(page_offset);

            // Bytes to write on this page, the smaller of the remaining page
            // space and the remaining data.
            let chunk_len = page_remaining.min(data.len().saturating_sub(offset));
            let chunk = data.get(offset..offset.saturating_add(chunk_len)).unwrap_or(&[]);

            result = self.write_page_raw(addr, chunk).await;
            if result.is_err() {
                break;
            }

            offset = offset.saturating_add(chunk_len);
        }

        self.assert_wp();
        result
    }

    /// Write one aligned page to the device without managing the write-protect
    /// pin.
    ///
    /// Callers must deassert WP before calling and re-assert it afterward.
    /// `chunk` must not cross a page boundary.
    async fn write_page_raw(&mut self, addr: u16, chunk: &[u8]) -> Result<(), Error> {
        let addr_bytes = addr.to_be_bytes();
        if let Err(error) = self.wait_bus_idle().await {
            return Err(error);
        }
        let result =
            self.i2c.transaction(DEVICE_ADDR, &mut [Operation::Write(&addr_bytes), Operation::Write(chunk)]).await;
        if result.is_err() {
            self.recover();
            return result;
        }
        Timer::after(WRITE_CYCLE_WAIT).await;
        self.poll_until_ready(READY_POLL_ATTEMPTS, WRITE_POLL_INTERVAL).await
    }
}
