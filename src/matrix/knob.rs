use crate::keyboard::{Direction, INPUT_CH, InputEvent};
use embassy_futures::select::select;
use embassy_stm32::{exti::ExtiInput, mode::Async};

/// Quadrature transitions per detent of the volume knob.
const PULSES_PER_DETENT: i8 = 4;

/// Pulse contribution of every quadrature transition, indexed by
/// `previous_state | new_state << 2` with each state packed as
/// `a_low | b_low << 1`.
///
/// `+1` steps clockwise, `-1` counter-clockwise; `0` marks no movement or
/// an invalid double transition (both lines flipped at once), which is
/// ignored rather than guessed.
const TRANSITION_PULSES: [i8; 16] = [0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0];

/// Quadrature decoder for the volume knob.
///
/// Waits on the line levels rather than on edges, so a transition that
/// happens between reading the state and arming the wait is never missed.
pub struct Encoder<'peripherals> {
    /// Quadrature channel A.
    pin_a:  ExtiInput<'peripherals, Async>,
    /// Quadrature channel B.
    pin_b:  ExtiInput<'peripherals, Async>,
    /// Pulses accumulated toward the next detent; signed by direction.
    pulses: i8,
}

impl<'peripherals> Encoder<'peripherals> {
    /// Create a decoder over the two (pulled-up, active-low) channels.
    #[must_use = "the encoder must be run or knob rotation is never read"]
    pub const fn new(pin_a: ExtiInput<'peripherals, Async>, pin_b: ExtiInput<'peripherals, Async>) -> Self {
        Self { pin_a, pin_b, pulses: 0 }
    }

    /// Current line state packed as `a_low | b_low << 1`.
    fn read_state(&self) -> u8 { u8::from(self.pin_a.is_low()) | u8::from(self.pin_b.is_low()).wrapping_shl(1) }

    /// Decode rotation forever, queueing one [`InputEvent::Encoder`] per
    /// detent.
    ///
    /// Detents are a full quadrature cycle apart, so a detent is emitted on
    /// returning to the rest line state seen at power-on. Arriving there
    /// without a full count (a transition was missed) drops the partial
    /// count, so one missed edge costs at most one detent instead of shifting
    /// every later detent and direction reversal.
    pub async fn run(&mut self) -> ! {
        let mut state = self.read_state();
        // The knob rests in a detent at power-on; detents are a full cycle
        // apart, so every detent has this line state.
        let detent = state;
        loop {
            // Wait for either line to leave its current level.
            let (a_low, b_low) = (state & 0b01 != 0, state & 0b10 != 0);
            let pin_a = &mut self.pin_a;
            let pin_b = &mut self.pin_b;
            let wait_a = async move { if a_low { pin_a.wait_for_high().await } else { pin_a.wait_for_low().await } };
            let wait_b = async move { if b_low { pin_b.wait_for_high().await } else { pin_b.wait_for_low().await } };
            select(wait_a, wait_b).await;

            let next = self.read_state();
            let index = usize::from(state | next.wrapping_shl(2));
            state = next;
            let step = TRANSITION_PULSES.get(index).copied().unwrap_or(0);
            self.pulses = self.pulses.saturating_add(step);
            let direction = if self.pulses >= PULSES_PER_DETENT {
                Direction::Clockwise
            } else if self.pulses <= PULSES_PER_DETENT.saturating_neg() {
                Direction::CounterClockwise
            } else {
                if next == detent {
                    // Back in the detent without a full cycle: resync.
                    self.pulses = 0;
                }
                continue;
            };
            self.pulses = 0;
            INPUT_CH.send(InputEvent::Encoder(direction)).await;
        }
    }
}
