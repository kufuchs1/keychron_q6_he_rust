//! Hall-effect analog matrix scanner with EEPROM-backed per-key calibration
//! and continuous auto-calibration.

/// First-boot guided calibration and EEPROM persistence.
mod calibration;
/// Sparse hall-sensor transfer-function table with linear interpolation.
mod lut;
/// Hot-path matrix scan loop.
mod scan;
/// Calibration types, constants, per-key runtime state, and the calibration
/// arithmetic that operates on it.
pub mod types;

use crate::{
    board::{Irqs, Q6RowPins},
    eeprom::Ft24c64,
    layout::{COL, ROW},
    matrix::{
        analog_matrix::types::KeyEntry,
        calib_store::{self, CALIB_BUF_LEN, SLOT_ADDRS, SlotImages, Slots, try_deserialize},
        hc164_cols::Hc164Cols,
    },
    usb_state::USB_ACTIVE,
};
use core::{array::from_fn, future::pending, mem::swap};
use embassy_futures::{
    join::join,
    select::{Either, select},
    yield_now,
};
use embassy_stm32::{
    Peri,
    adc::{Adc, ConfiguredSequence, SampleTime},
    crc::Crc,
    exti::ExtiInput,
    gpio::Output,
    i2c::mode::Master,
    mode::Async,
    pac::adc,
    peripherals::{ADC1, DMA2_CH0},
};
use embassy_time::{Duration, Timer};
pub use types::HallCfg;

/// The boot reads of the calibration block, tried in order until one
/// yields a valid block: whether it polls instead of using DMA, and how long
/// to wait before it.
///
/// The same read that can fail right after power-up succeeds later in the
/// session (the save's read-back always verifies), so the attempts are
/// spread over about eight seconds before the block is treated as missing,
/// alternating the DMA read with a polled one. A boot whose first read
/// succeeds behaves exactly as with a single read; only a boot that would
/// otherwise fall back to calibration waits longer.
const BOOT_READS: [(bool, Duration); 9] = [
    (false, Duration::from_millis(0)),
    (false, Duration::from_millis(10)),
    (false, Duration::from_millis(10)),
    (true, Duration::from_millis(100)),
    (false, Duration::from_millis(250)),
    (true, Duration::from_millis(500)),
    (false, Duration::from_millis(1000)),
    (true, Duration::from_millis(2000)),
    (false, Duration::from_millis(4000)),
];

/// Per-key runtime state for the whole matrix, column-major
/// (`[[KeyEntry; ROW]; COL]`) so the per-column inner scan loop walks one
/// contiguous SRAM block per HC164 column.
pub type KeyMatrix = [[KeyEntry; ROW]; COL];

/// ADC-related peripherals grouped to allow split borrows when constructing
/// a [`ConfiguredSequence`].
pub struct AdcPart {
    /// ADC peripheral used for sampling hall sensors.
    adc:         Adc<'static, ADC1, Async>,
    /// DMA channel used for non-blocking ADC sequence reads.
    dma:         Peri<'static, DMA2_CH0>,
    /// Owned row pins, re-borrowed into ADC channels for each sequence read.
    rows:        Q6RowPins<'static>,
    /// ADC sample time applied to every channel in the sequence.
    sample_time: SampleTime,
}

impl AdcPart {
    /// Create a [`ConfiguredSequence`] over all row channels.
    ///
    /// Programs the ADC sequence registers once; the returned reader can be
    /// triggered repeatedly without reprogramming. The row pins are re-borrowed
    /// only while the sequence is being built, so the returned reader borrows
    /// just the ADC and DMA channel.
    fn configure_sequence(&mut self) -> ConfiguredSequence<'_, adc::Adc> {
        let st = self.sample_time;
        self.adc.configure_sequence(
            self.dma.reborrow(),
            self.rows.reborrow_channels().into_iter().map(|ch| (ch, st)),
            Irqs,
        )
    }

    /// Create a new [`AdcPart`] from the given peripherals.
    #[must_use = "the ADC part does nothing until handed to the matrix scanner"]
    pub const fn new(
        adc: Adc<'static, ADC1, Async>,
        rows: Q6RowPins<'static>,
        dma: Peri<'static, DMA2_CH0>,
        sample_time: SampleTime,
    ) -> Self {
        Self { adc, dma, rows, sample_time }
    }
}

/// Hall-effect analog matrix scanner with EEPROM-backed per-key calibration
/// and continuous auto-calibration.
///
/// On first boot (or after EEPROM corruption) the firmware performs a guided
/// two-phase calibration:
///
/// 1. **Zero-travel pass** - all keys fully released; the firmware estimates
///    each key's resting point from `HallCfg::calib_passes` scans. Backlight
///    signals amber.
/// 2. **Full-travel pass** - user presses every key to the bottom within
///    `HallCfg::full_calib_duration`; each key must be held for
///    [`types::CALIB_HOLD_DURATION_MS`] before it is accepted and its LED turns
///    green.
///
/// After all keys are accepted a
/// [`types::CALIB_SETTLE_AFTER_ALL_DONE`]
/// window continues sampling to capture the true bottom-out ADC. Validated
/// entries (resting and bottom reading per key) are written to the FT24C64
/// EEPROM and verified by read-back. On every later boot the resting point is
/// re-measured like the stock firmware does: the stored zero is replaced (and
/// written back) only when it moved by more than the boot hysteresis.
///
/// During normal operation the auto-calibrator refines both zero and
/// full-travel values from complete press/release cycles, with the stock
/// firmware's thresholds and scoring, keeping the scanner accurate as the
/// sensor drifts without requiring user interaction.
pub struct AnalogHallMatrix {
    /// ADC peripherals and channels grouped for split-borrow compatibility.
    adc_part: AdcPart,
    /// Sensing and scanning configuration.
    cfg:      HallCfg,
    /// Column driver used to select the active column via the HC164.
    cols:     Hc164Cols<'static>,
    /// Hardware CRC peripheral used for EEPROM calibration block checksums.
    crc:      Crc<'static>,
    /// EEPROM driver for loading and persisting calibration data.
    eeprom:   Ft24c64<'static, Master>,
    /// Per-key runtime state, calibration, and auto-calibration.
    keys:     KeyMatrix,
    /// Hall-sensor power rail (PC13), held high during calibration and active
    /// scanning and cut between passes while the USB bus is suspended.
    power:    Output<'static>,
    /// Hardware wake line of the spacebar (PC5); parks the scanner during
    /// suspend.
    wake:     ExtiInput<'static, Async>,
}

impl AnalogHallMatrix {
    /// Create a new matrix scanner.
    ///
    /// Calibration is deferred to [`AnalogHallMatrix::run`], which loads from
    /// EEPROM on subsequent boots or runs a full first-boot calibration pass.
    #[must_use = "the scanner must be run or no key is ever read"]
    pub fn new(
        adc_part: AdcPart,
        cols: Hc164Cols<'static>,
        cfg: HallCfg,
        eeprom: Ft24c64<'static, Master>,
        crc: Crc<'static>,
        power: Output<'static>,
        wake: ExtiInput<'static, Async>,
    ) -> Self {
        Self { adc_part, cfg, cols, crc, eeprom, keys: from_fn(|_| from_fn(|_| KeyEntry::default())), power, wake }
    }

    /// Calibrate (from EEPROM or with the guided first-boot flow), then scan
    /// forever.
    pub async fn run(&mut self) -> ! {
        // What each slot holds, read into here at boot and kept up to date by
        // every verified write, so rewrites only send the changed pages.
        let mut images = SlotImages::UNKNOWN;

        // Read both calibration slots and load the newer valid one; a slot
        // with a torn write (power lost mid-write) fails its CRC and is
        // ignored. Retry on an I2C failure (the EEPROM driver resets the
        // peripheral after one, so the next attempt starts clean) or when
        // neither slot validates, which a transfer disturbed on the bus can
        // also produce. `try_deserialize` validates the whole block before
        // touching `keys`, so a failed attempt changes nothing.
        let mut slots = Slots::NONE;
        let mut loaded = false;
        for &(polled, wait) in &BOOT_READS {
            Timer::after(wait).await;
            let mut seqs = [None; 2];
            for (slot, (seq, &addr)) in seqs.iter_mut().zip(SLOT_ADDRS.iter()).enumerate() {
                let Some(slot_buf) = images.buf_mut(slot) else { continue };
                let read = if polled {
                    self.eeprom.read_blocking(addr, slot_buf).await
                } else {
                    self.eeprom.read(addr, slot_buf).await
                };
                if read.is_ok() {
                    *seq = calib_store::block_seq(slot_buf, &mut self.crc);
                }
            }
            if let Some((slot, seq)) = calib_store::pick_slot(seqs)
                && let Some(slot_buf) = images.buf_mut(slot)
                && try_deserialize(slot_buf, &mut self.keys, &mut self.crc)
            {
                images.mark_known(slot);
                slots = Slots::loaded(slot, seq);
                loaded = true;
                break;
            }
        }
        let mut buf = [0_u16; ROW];

        // Scope the calibration sequence so it is dropped (stopping the ADC)
        // before `scan::run` takes over `adc_part` to build and tear down its
        // own sequences around each suspend.
        {
            let mut seq = self.adc_part.configure_sequence();
            if loaded {
                // Re-measure the resting point on every boot, as stock does:
                // the stored zero is only replaced when it moved by more than
                // the hysteresis, and the change is written back when every
                // key was cleanly at rest.
                let means =
                    calibration::measure_zero_raw(&mut self.cols, &mut seq, &mut buf, self.cfg.calib_passes).await;
                if calibration::apply_boot_zero(&mut self.keys, &means) {
                    // A failed write is retried on the next boot, which
                    // measures the same change again.
                    let mut storage = calibration::Storage {
                        crc:    &mut self.crc,
                        eeprom: &mut self.eeprom,
                        images: &mut images,
                        slots:  &mut slots,
                    };
                    let _stored = calibration::store_calib(&mut storage, &self.keys, false).await;
                }
            } else {
                calibration::run_first_boot_calib(
                    &mut self.cols,
                    &mut seq,
                    &mut buf,
                    self.cfg,
                    &mut self.keys,
                    &mut calibration::Storage {
                        crc:    &mut self.crc,
                        eeprom: &mut self.eeprom,
                        images: &mut images,
                        slots:  &mut slots,
                    },
                )
                .await;
            }
        }

        let Some(mut usb) = USB_ACTIVE.receiver() else {
            loop {
                pending::<()>().await;
            }
        };
        // The stored calibration of this session, patched and rewritten by
        // the store task whenever the auto-calibrator updates a key.
        let mut block = [0_u8; CALIB_BUF_LEN];
        calib_store::serialize(&self.keys, 0, &mut block, &mut self.crc);
        let scan = scan::run(
            &mut self.cols,
            &mut self.keys,
            &mut self.adc_part,
            &mut self.power,
            &mut self.wake,
            &mut usb,
            self.cfg,
        );
        let mut storage = calibration::Storage {
            crc:    &mut self.crc,
            eeprom: &mut self.eeprom,
            images: &mut images,
            slots:  &mut slots,
        };
        let store = calibration::run_calib_store(&mut storage, &mut block);
        match select(scan, store).await {
            Either::First(never) | Either::Second(never) => never,
        }
    }
}

/// Run one full matrix pass: for each column, yield to the executor (doubling
/// as the column settle delay), read all row ADCs, advance the HC164
/// walking-one, and hand the readings to `on_col` together with the column
/// index.
///
/// Pipelined like the full-rate scan loop (`scan::active_scan`): while a
/// column converts, `on_col` runs on the previous column's readings, and the
/// last column is handed over once the pass is done. `buf` is the conversion
/// buffer; the second buffer lives here.
///
/// Shared by every calibration pass and the suspend/resume passes in `scan`,
/// so the column-sequencing protocol stays in one place and cannot drift
/// between them.
async fn scan_pass<F>(
    cols: &mut Hc164Cols<'_>,
    seq: &mut ConfiguredSequence<'_, adc::Adc>,
    buf: &mut [u16; ROW],
    mut on_col: F,
) where
    F: FnMut(usize, &[u16; ROW]),
{
    let mut prev = [0_u16; ROW];
    cols.reset();
    for col in 0..COL {
        yield_now().await;
        join(seq.read(buf), async {
            if let Some(done_col) = col.checked_sub(1) {
                on_col(done_col, &prev);
            }
        })
        .await;
        cols.advance();
        swap(buf, &mut prev);
    }
    on_col(COL.saturating_sub(1), &prev);
}
