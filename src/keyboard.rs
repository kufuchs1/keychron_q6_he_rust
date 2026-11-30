//! Key event processing: resolves matrix positions through the keymap and
//! turns them into HID reports.
//!
//! Every input device (hall matrix, encoder switch, rotary encoder, Mac/Win
//! switch) pushes an [`InputEvent`] into [`INPUT_CH`]. [`Keyboard::run`]
//! is the single consumer: it keeps the pressed-key state and queues one
//! report per state change for the USB endpoint writers
//! ([`send_keyboard`] for the 6-key boot report, [`send_composite`] for the
//! NKRO and consumer reports). Keys go to the NKRO report while
//! [`nkro_active`], otherwise to the boot report; the unused one is held at
//! "nothing pressed".

use crate::{
    keycode::{Action, KeyCode, MediaKey},
    layout::{COL, ENCODER_MAP, KEYMAP, MAC_LAYER, ROW},
    usb::{CompositeState, NkroReport, nkro_active, send_composite, send_keyboard},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_usb::class::hid::KeyboardReport;

/// Capacity of [`INPUT_CH`].
///
/// Producers block when it is full, so this only bounds how far the matrix
/// can run ahead of report generation; it never drops events.
const INPUT_CH_CAPACITY: usize = 16;

/// Input events from every device, consumed by [`Keyboard::run`].
pub static INPUT_CH: Channel<CriticalSectionRawMutex, InputEvent, INPUT_CH_CAPACITY> = Channel::new();

/// Rotation direction of one encoder detent.
#[derive(Clone, Copy)]
pub enum Direction {
    /// Clockwise detent.
    Clockwise,
    /// Counter-clockwise detent.
    CounterClockwise,
}

/// An input transition reported by a device.
#[derive(Clone, Copy)]
pub enum InputEvent {
    /// One rotary-encoder detent.
    Encoder(Direction),
    /// A matrix position was pressed or released.
    Key {
        /// Matrix column.
        col:     u8,
        /// `true` on press, `false` on release.
        pressed: bool,
        /// Matrix row.
        row:     u8,
    },
    /// Select the base layer (the Mac/Windows switch moved).
    Layer(usize),
}

/// Pressed-key state and keymap resolution.
pub struct Keyboard {
    /// Action captured at press time for every held position, `Action::No`
    /// when released.
    ///
    /// Releases use this instead of the keymap so a key held across a
    /// layer switch releases what it pressed, never leaving a key stuck.
    held:      [[Action; COL]; ROW],
    /// Active base layer, an index into [`KEYMAP`].
    layer:     usize,
    /// Active consumer usage, `0` for none.
    media:     u16,
    /// Every held key as an N-key-rollover report.
    nkro:      NkroReport,
    /// Whether keys were last reported through the NKRO report.
    nkro_mode: bool,
    /// Held keys as the 6-key boot report (modifiers and up to six keys).
    report:    KeyboardReport,
}

impl Keyboard {
    /// Apply `action` going down (`pressed`) or up and queue the resulting
    /// report if anything changed.
    async fn apply(&mut self, action: Action, pressed: bool) {
        match action {
            Action::Key(code) => {
                if self.update_keyboard(code, pressed) {
                    self.publish(true).await;
                }
            },
            Action::Media(key) => {
                if self.update_media(key, pressed) {
                    self.publish(false).await;
                }
            },
            Action::No => {},
        }
    }

    /// The state the composite interface should show: the NKRO keys only
    /// while they are the reporting path.
    const fn composite(&self) -> CompositeState {
        CompositeState { keys: if self.nkro_mode { self.nkro } else { NkroReport::EMPTY }, media: self.media }
    }

    /// Handle one input event.
    async fn handle(&mut self, event: InputEvent) {
        match event {
            InputEvent::Key { row, col, pressed } => {
                let Some(slot) =
                    self.held.get_mut(usize::from(row)).and_then(|held_row| held_row.get_mut(usize::from(col)))
                else {
                    return;
                };
                let action = if pressed {
                    let bound = KEYMAP
                        .get(self.layer)
                        .and_then(|layer| layer.get(usize::from(row)))
                        .and_then(|keys| keys.get(usize::from(col)))
                        .copied()
                        .unwrap_or(Action::No);
                    *slot = bound;
                    bound
                } else {
                    core::mem::replace(slot, Action::No)
                };
                self.apply(action, pressed).await;
            },
            InputEvent::Encoder(direction) => {
                let Some(binding) = ENCODER_MAP.get(self.layer) else { return };
                let action = match direction {
                    Direction::Clockwise => binding.clockwise,
                    Direction::CounterClockwise => binding.counter_clockwise,
                };
                self.apply(action, true).await;
                self.apply(action, false).await;
            },
            InputEvent::Layer(layer) => {
                if layer < KEYMAP.len() {
                    self.layer = layer;
                }
            },
        }
    }

    /// Create the keyboard with nothing held, on the Mac layer until the
    /// switch reports its position.
    #[must_use = "the keyboard must be run or no reports are produced"]
    pub const fn new() -> Self {
        Self {
            held:      [[Action::No; COL]; ROW],
            layer:     MAC_LAYER,
            media:     0,
            nkro:      NkroReport::EMPTY,
            nkro_mode: false,
            report:    KeyboardReport { modifiers: 0, keycodes: [0; 6] },
        }
    }

    /// Queue the report(s) for a change of the keys (`keys_changed`) or of
    /// the consumer usage.
    ///
    /// Keys go to exactly one interface. When the reporting mode switches
    /// (see [`nkro_active`]), the interface being left is first set to
    /// "nothing pressed" and the other then gets the full current state, so
    /// no key is ever reported twice or left stuck.
    async fn publish(&mut self, keys_changed: bool) {
        let mode = nkro_active();
        let switched = mode != self.nkro_mode;
        self.nkro_mode = mode;
        if switched {
            if mode {
                send_keyboard(KeyboardReport { modifiers: 0, keycodes: [0; 6] }).await;
                send_composite(self.composite()).await;
            } else {
                send_composite(self.composite()).await;
                send_keyboard(self.report).await;
            }
        } else if keys_changed && !mode {
            send_keyboard(self.report).await;
        } else {
            send_composite(self.composite()).await;
        }
    }

    /// Consume [`INPUT_CH`] forever, queueing a report per state change.
    pub async fn run(&mut self) -> ! {
        loop {
            let event = INPUT_CH.receive().await;
            self.handle(event).await;
        }
    }

    /// Add or remove `code` in both keyboard reports. Returns whether either
    /// changed.
    ///
    /// Modifiers set their bit in the modifier byte; other keys take the
    /// first free slot of the six-key array and are compacted out on
    /// release so the array stays front-packed. A seventh simultaneous
    /// non-modifier key does not fit (6-key rollover); it is added once a
    /// slot frees while it is still held.
    fn update_keyboard(&mut self, code: KeyCode, pressed: bool) -> bool {
        let before = self.report;
        let nkro_before = self.nkro;
        let usage = code.usage();
        if let Some(bit) = code.modifier_bit() {
            if pressed {
                self.report.modifiers |= bit;
            } else {
                self.report.modifiers &= !bit;
            }
            self.nkro.set_modifiers(self.report.modifiers);
            return self.report != before;
        }
        self.nkro.set(usage, pressed);
        if pressed {
            let keys = &mut self.report.keycodes;
            if !keys.contains(&usage)
                && let Some(free) = keys.iter_mut().find(|slot| **slot == 0)
            {
                *free = usage;
            }
        } else if let Some(pos) = self.report.keycodes.iter().position(|&slot| slot == usage)
            && let Some(tail) = self.report.keycodes.get_mut(pos..)
        {
            tail.rotate_left(1);
            if let Some(last) = tail.last_mut() {
                *last = 0;
            }
            // A key held while the report was full never got a slot: give it
            // the freed one. `handle` already cleared the released position
            // in `held`, so the released key itself is never picked.
            if before.keycodes.last().is_some_and(|&slot| slot != 0) {
                let keys = &self.report.keycodes;
                let refill = self.held.as_flattened().iter().find_map(|action| match *action {
                    Action::Key(held_code)
                        if held_code.modifier_bit().is_none() && !keys.contains(&held_code.usage()) =>
                    {
                        Some(held_code.usage())
                    },
                    Action::Key(_) | Action::Media(_) | Action::No => None,
                });
                if let Some(next) = refill
                    && let Some(last) = self.report.keycodes.last_mut()
                {
                    *last = next;
                }
            }
        } else {
            // Releasing a key that never made it into the report (rollover).
        }
        self.report != before || self.nkro != nkro_before
    }

    /// Set or clear the active consumer usage. Returns whether it changed.
    ///
    /// The consumer report carries one usage, so a newer press replaces an
    /// older one and a release only clears the usage it matches.
    const fn update_media(&mut self, key: MediaKey, pressed: bool) -> bool {
        let usage = key.usage();
        let next = if pressed {
            usage
        } else if self.media == usage {
            0
        } else {
            self.media
        };
        let changed = next != self.media;
        self.media = next;
        changed
    }
}

impl Default for Keyboard {
    fn default() -> Self { Self::new() }
}

/// Queue a matrix transition for the keyboard task.
///
/// Waits while [`INPUT_CH`] is full, so events are never dropped.
pub async fn send_key(row: u8, col: u8, pressed: bool) { INPUT_CH.send(InputEvent::Key { row, col, pressed }).await; }
