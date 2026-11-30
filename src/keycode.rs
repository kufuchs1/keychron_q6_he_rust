//! Key actions and the HID usages they send.
//!
//! The keymap is a fixed table of [`Action`]s stored in flash; there is no
//! runtime remapping, so the whole vocabulary is the small set of usages the
//! Q6 HE layouts actually bind.

/// Bind a matrix position to a keyboard-page usage, e.g. `key!(Escape)`.
#[macro_export]
macro_rules! key {
    ($code:ident) => {
        $crate::keycode::Action::Key($crate::keycode::KeyCode::$code)
    };
}

/// Bind a matrix position to a consumer-page usage, e.g. `media!(Mute)`.
#[macro_export]
macro_rules! media {
    ($code:ident) => {
        $crate::keycode::Action::Media($crate::keycode::MediaKey::$code)
    };
}

/// What a key does when pressed.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// A key on the keyboard/keypad usage page (0x07), including modifiers.
    Key(KeyCode),
    /// A key on the consumer usage page (0x0C).
    Media(MediaKey),
    /// Nothing is bound to this position.
    No,
}

/// What one detent of the rotary encoder does, per direction.
///
/// Each detent taps the bound action: press and release are sent back to
/// back.
#[derive(Clone, Copy)]
pub struct EncoderAction {
    /// Action tapped on a clockwise detent.
    pub clockwise:         Action,
    /// Action tapped on a counter-clockwise detent.
    pub counter_clockwise: Action,
}

/// Keyboard/keypad usages (HID usage page 0x07) bound by the layouts.
///
/// Discriminants are the HID usage IDs; `LCtrl..=RGui` (0xE0-0xE7) are the
/// eight modifiers, which travel in the report's modifier byte instead of a
/// key slot.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[expect(dead_code, reason = "every layout leaves some layout-specific usages (ISO, JIS) unbound")]
#[expect(clippy::min_ident_chars, reason = "letter keys are named by their letter")]
pub enum KeyCode {
    /// `a` / `A`.
    A              = 0x04,
    /// Application (context menu) key.
    Application    = 0x65,
    /// `b` / `B`.
    B              = 0x05,
    /// `\` / `|` (ANSI).
    Backslash      = 0x31,
    /// Backspace.
    Backspace      = 0x2A,
    /// `c` / `C`.
    C              = 0x06,
    /// Caps Lock.
    CapsLock       = 0x39,
    /// `,` / `<`.
    Comma          = 0x36,
    /// `d` / `D`.
    D              = 0x07,
    /// Delete forward.
    Delete         = 0x4C,
    /// `.` / `>`.
    Dot            = 0x37,
    /// Down arrow.
    Down           = 0x51,
    /// `e` / `E`.
    E              = 0x08,
    /// End.
    End            = 0x4D,
    /// Return.
    Enter          = 0x28,
    /// `=` / `+`.
    Equal          = 0x2E,
    /// Escape.
    Escape         = 0x29,
    /// `f` / `F`.
    F              = 0x09,
    /// F1.
    F1             = 0x3A,
    /// F10.
    F10            = 0x43,
    /// F11.
    F11            = 0x44,
    /// F12.
    F12            = 0x45,
    /// F13.
    F13            = 0x68,
    /// F14.
    F14            = 0x69,
    /// F15.
    F15            = 0x6A,
    /// F16.
    F16            = 0x6B,
    /// F2.
    F2             = 0x3B,
    /// F3.
    F3             = 0x3C,
    /// F4.
    F4             = 0x3D,
    /// F5.
    F5             = 0x3E,
    /// F6.
    F6             = 0x3F,
    /// F7.
    F7             = 0x40,
    /// F8.
    F8             = 0x41,
    /// F9.
    F9             = 0x42,
    /// `g` / `G`.
    G              = 0x0A,
    /// `` ` `` / `~`.
    Grave          = 0x35,
    /// `h` / `H`.
    H              = 0x0B,
    /// Home.
    Home           = 0x4A,
    /// `i` / `I`.
    I              = 0x0C,
    /// Insert.
    Insert         = 0x49,
    /// International 1 (JIS `ろ`).
    International1 = 0x87,
    /// International 3 (JIS `¥`).
    International3 = 0x89,
    /// International 4 (JIS Henkan).
    International4 = 0x8A,
    /// International 5 (JIS Muhenkan).
    International5 = 0x8B,
    /// `j` / `J`.
    J              = 0x0D,
    /// `k` / `K`.
    K              = 0x0E,
    /// `0` / `)`.
    Kc0            = 0x27,
    /// `1` / `!`.
    Kc1            = 0x1E,
    /// `2` / `@`.
    Kc2            = 0x1F,
    /// `3` / `#`.
    Kc3            = 0x20,
    /// `4` / `$`.
    Kc4            = 0x21,
    /// `5` / `%`.
    Kc5            = 0x22,
    /// `6` / `^`.
    Kc6            = 0x23,
    /// `7` / `&`.
    Kc7            = 0x24,
    /// `8` / `*`.
    Kc8            = 0x25,
    /// `9` / `(`.
    Kc9            = 0x26,
    /// Keypad `0`.
    Kp0            = 0x62,
    /// Keypad `1`.
    Kp1            = 0x59,
    /// Keypad `2`.
    Kp2            = 0x5A,
    /// Keypad `3`.
    Kp3            = 0x5B,
    /// Keypad `4`.
    Kp4            = 0x5C,
    /// Keypad `5`.
    Kp5            = 0x5D,
    /// Keypad `6`.
    Kp6            = 0x5E,
    /// Keypad `7`.
    Kp7            = 0x5F,
    /// Keypad `8`.
    Kp8            = 0x60,
    /// Keypad `9`.
    Kp9            = 0x61,
    /// Keypad `*`.
    KpAsterisk     = 0x55,
    /// Keypad `.`.
    KpDot          = 0x63,
    /// Keypad Enter.
    KpEnter        = 0x58,
    /// Keypad `-`.
    KpMinus        = 0x56,
    /// Keypad `+`.
    KpPlus         = 0x57,
    /// Keypad `/`.
    KpSlash        = 0x54,
    /// `l` / `L`.
    L              = 0x0F,
    /// Left Alt (Option).
    LAlt           = 0xE2,
    /// Left Control.
    LCtrl          = 0xE0,
    /// Left GUI (Command / Windows).
    LGui           = 0xE3,
    /// Left Shift.
    LShift         = 0xE1,
    /// Language 1 (Kana / Hangul).
    Language1      = 0x90,
    /// Language 2 (Eisu / Hanja).
    Language2      = 0x91,
    /// Left arrow.
    Left           = 0x50,
    /// `[` / `{`.
    LeftBracket    = 0x2F,
    /// `m` / `M`.
    M              = 0x10,
    /// `-` / `_`.
    Minus          = 0x2D,
    /// `n` / `N`.
    N              = 0x11,
    /// `\` / `|` next to left shift (ISO).
    NonusBackslash = 0x64,
    /// `#` / `~` next to Enter (ISO).
    NonusHash      = 0x32,
    /// Num Lock.
    NumLock        = 0x53,
    /// `o` / `O`.
    O              = 0x12,
    /// `p` / `P`.
    P              = 0x13,
    /// Page Down.
    PageDown       = 0x4E,
    /// Page Up.
    PageUp         = 0x4B,
    /// Pause.
    Pause          = 0x48,
    /// Print Screen.
    PrintScreen    = 0x46,
    /// `q` / `Q`.
    Q              = 0x14,
    /// `'` / `"`.
    Quote          = 0x34,
    /// `r` / `R`.
    R              = 0x15,
    /// Right Alt (Option / `AltGr`).
    RAlt           = 0xE6,
    /// Right Control.
    RCtrl          = 0xE4,
    /// Right GUI (Command / Windows).
    RGui           = 0xE7,
    /// Right Shift.
    RShift         = 0xE5,
    /// Right arrow.
    Right          = 0x4F,
    /// `]` / `}`.
    RightBracket   = 0x30,
    /// `s` / `S`.
    S              = 0x16,
    /// Scroll Lock.
    ScrollLock     = 0x47,
    /// `;` / `:`.
    Semicolon      = 0x33,
    /// `/` / `?`.
    Slash          = 0x38,
    /// Space bar.
    Space          = 0x2C,
    /// `t` / `T`.
    T              = 0x17,
    /// Tab.
    Tab            = 0x2B,
    /// `u` / `U`.
    U              = 0x18,
    /// Up arrow.
    Up             = 0x52,
    /// `v` / `V`.
    V              = 0x19,
    /// `w` / `W`.
    W              = 0x1A,
    /// `x` / `X`.
    X              = 0x1B,
    /// `y` / `Y`.
    Y              = 0x1C,
    /// `z` / `Z`.
    Z              = 0x1D,
}

impl KeyCode {
    /// First modifier usage (Left Control).
    const FIRST_MODIFIER: u8 = 0xE0;

    /// The modifier-byte bit for this key, or `None` for a non-modifier.
    ///
    /// Bit `n` of the boot-report modifier byte is usage `0xE0 + n`.
    #[must_use = "returns the modifier mask without side effects"]
    #[inline]
    pub const fn modifier_bit(self) -> Option<u8> {
        match self.usage().checked_sub(Self::FIRST_MODIFIER) {
            Some(shift) => 1_u8.checked_shl(u32::from(shift)),
            None => None,
        }
    }

    /// The HID usage ID of this key on the keyboard/keypad page.
    #[must_use = "returns the usage ID without side effects"]
    #[inline]
    #[expect(clippy::as_conversions, reason = "reading the `repr(u8)` discriminant is lossless")]
    pub const fn usage(self) -> u8 { self as u8 }
}

/// Consumer-page usages (HID usage page 0x0C) bound by the layouts.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum MediaKey {
    /// Mute.
    Mute       = 0x00E2,
    /// Volume Decrement.
    VolumeDown = 0x00EA,
    /// Volume Increment.
    VolumeUp   = 0x00E9,
}

impl MediaKey {
    /// The HID usage ID of this key on the consumer page.
    #[must_use = "returns the usage ID without side effects"]
    #[inline]
    #[expect(clippy::as_conversions, reason = "reading the `repr(u16)` discriminant is lossless")]
    pub const fn usage(self) -> u16 { self as u16 }
}
