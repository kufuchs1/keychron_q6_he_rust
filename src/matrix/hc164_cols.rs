use cortex_m::asm::delay;
use embassy_stm32::gpio::{Flex, Pull, Speed};
use embassy_time::{Duration, Instant, Timer};

/// Time a newly selected column gets before its rows are converted, so the
/// hall sensors' outputs and the row lines have settled on the new column.
///
/// The scan used to get this time implicitly: before every conversion it
/// re-polled all device futures, which were joined into one, about 4.6 µs per
/// column (3,300 passes per second at ~9.8 µs per conversion). Running the
/// devices as separate tasks removed most of that gap, so it is now an
/// explicit wait of at least the old gap: one tick more than it, because the
/// deadline is taken on the 1 µs tick and can fall up to a tick early.
const COLUMN_SETTLE: Duration = Duration::from_micros(6);

/// Minimum spacing between HC164 control-line edges, in CPU cycles (at least
/// 95 ns at 84 MHz).
///
/// Covers the 74HC164 clock pulse width, data setup time and reset recovery
/// time at 3.3 V.
const EDGE_SPACING_CYCLES: u32 = 8;

/// Column selector driven by an HC164 shift register.
///
/// The register holds a walking-one: exactly one column line is high at a
/// time. Every scan pass must follow the same protocol, which both the
/// calibration passes and the hot scan loop rely on:
///
/// 1. [`Hc164Cols::reset`] once before the pass, leaving column 0 selected.
/// 2. Wait for [`Hc164Cols::settled`], then read the rows for the selected
///    column.
/// 3. [`Hc164Cols::advance`] once after each read to select the next column.
///
/// After `COL - 1` advances the walking-one has moved past the last column;
/// the next pass starts with a fresh [`Hc164Cols::reset`]. Reordering reads
/// and advances desynchronises the selected column from the loop index for
/// the remainder of the pass.
pub struct Hc164Cols<'peripherals> {
    /// Clock input (`CP`) for shifting data into the register.
    cp:         Flex<'peripherals>,
    /// Serial data input (`DS`) for the shift register.
    ds:         Flex<'peripherals>,
    /// Master reset (`MR`) input for clearing the register.
    mr:         Flex<'peripherals>,
    /// When the column selected last has settled (see [`COLUMN_SETTLE`]).
    settled_at: Instant,
}

impl<'peripherals> Hc164Cols<'peripherals> {
    /// Advance the walking-one to the next column.
    /// Call this for every column after the first.
    #[inline]
    pub fn advance(&mut self) {
        self.cp.set_high();
        self.settled_at = Instant::now().saturating_add(COLUMN_SETTLE);
        delay(EDGE_SPACING_CYCLES);
        self.cp.set_low();
    }

    /// Clear the register so no column is selected (all outputs low).
    ///
    /// Used by [`Hc164Cols::reset`] at the start of every pass and by
    /// [`Hc164Cols::set_low_power`] when parking the register for USB
    /// suspend, so no sensor column is left driven while scanning is idle.
    #[inline]
    fn clear(&mut self) {
        self.mr.set_low();
        delay(EDGE_SPACING_CYCLES);
        self.mr.set_high();
        delay(EDGE_SPACING_CYCLES);
    }

    /// Create a new column selector for the HC164.
    pub fn new(mut ds: Flex<'peripherals>, mut cp: Flex<'peripherals>, mut mr: Flex<'peripherals>) -> Self {
        ds.set_as_output(Speed::VeryHigh);
        cp.set_as_output(Speed::VeryHigh);
        mr.set_as_output(Speed::VeryHigh);
        ds.set_low();
        cp.set_low();
        mr.set_low();
        Self { cp, ds, mr, settled_at: Instant::MIN }
    }

    /// Reset the register and clock in the walking-one at position 0.
    /// Call this before the first column of every scan.
    #[inline]
    pub fn reset(&mut self) {
        self.clear();
        self.ds.set_high();
        delay(EDGE_SPACING_CYCLES);
        self.advance();
        self.ds.set_low();
    }

    /// Select column `col` directly: reset to column 0, then advance `col`
    /// times. Used to go back to an earlier column for the scan's bounce
    /// re-check; `col` equal to the column count leaves the register in the
    /// same state as advancing past the last column.
    #[inline]
    pub fn select_column(&mut self, col: usize) {
        self.reset();
        for _ in 0..col {
            self.advance();
        }
    }

    /// Restore the control lines to push-pull outputs after a resume.
    #[inline]
    pub fn set_active(&mut self) {
        self.ds.set_as_output(Speed::VeryHigh);
        self.cp.set_as_output(Speed::VeryHigh);
        self.mr.set_as_output(Speed::VeryHigh);
    }

    /// Park the control lines for suspend, mirroring the stock firmware's
    /// `matrix_enter_low_power`: clear the register, then tristate DS/CP/MR to
    /// input-pulldown so the MCU does not backfeed the unpowered HC164. Pair
    /// with [`Hc164Cols::set_active`] on resume.
    #[inline]
    pub fn set_low_power(&mut self) {
        self.clear();
        self.ds.set_as_input(Pull::Down);
        self.cp.set_as_input(Pull::Down);
        self.mr.set_as_input(Pull::Down);
    }

    /// Wait until the selected column has settled: [`COLUMN_SETTLE`] after the
    /// last [`Hc164Cols::advance`] (which [`Hc164Cols::reset`] and
    /// [`Hc164Cols::select_column`] end with). A timer wait, so the executor
    /// runs other tasks or sleeps meanwhile; it always yields once, even when
    /// the column settled already, which makes it the scan's executor yield
    /// point too.
    #[inline]
    pub async fn settled(&self) { Timer::at(self.settled_at).await; }
}
