use snled27351_driver::{Led, pwm_register};

/// Backlight LED indices for matrix row 0; `None` marks a position with no LED.
pub const LED_MAPPING_ROW0: [Option<u8>; 21] = [
    Some(0),
    Some(1),
    Some(2),
    Some(3),
    Some(4),
    Some(5),
    Some(6),
    Some(7),
    Some(8),
    Some(9),
    Some(10),
    Some(11),
    Some(12),
    None,
    Some(13),
    Some(14),
    Some(15),
    Some(16),
    Some(17),
    Some(18),
    Some(19),
];
/// Backlight LED indices for matrix row 1; `None` marks a position with no LED.
pub const LED_MAPPING_ROW1: [Option<u8>; 21] = [
    Some(20),
    Some(21),
    Some(22),
    Some(23),
    Some(24),
    Some(25),
    Some(26),
    Some(27),
    Some(28),
    Some(29),
    Some(30),
    Some(31),
    Some(32),
    Some(33),
    Some(34),
    Some(35),
    Some(36),
    Some(37),
    Some(38),
    Some(39),
    Some(40),
];
/// Backlight LED indices for matrix row 2; `None` marks a position with no LED.
pub const LED_MAPPING_ROW2: [Option<u8>; 21] = [
    Some(41),
    Some(42),
    Some(43),
    Some(44),
    Some(45),
    Some(46),
    Some(47),
    Some(48),
    Some(49),
    Some(50),
    Some(51),
    Some(52),
    Some(53),
    Some(54),
    Some(55),
    Some(56),
    Some(57),
    Some(58),
    Some(59),
    Some(60),
    Some(61),
];
/// Backlight LED indices for matrix row 3; `None` marks a position with no LED.
pub const LED_MAPPING_ROW3: [Option<u8>; 21] = [
    Some(62),
    Some(63),
    Some(64),
    Some(65),
    Some(66),
    Some(67),
    Some(68),
    Some(69),
    Some(70),
    Some(71),
    Some(72),
    Some(73),
    Some(74),
    None,
    None,
    None,
    None,
    Some(75),
    Some(76),
    Some(77),
    None,
];

/// Build the [`Led`] entry for one RGB key on driver chip `driver`.
///
/// On this board every key's three channels share one CA source line (`ca`,
/// 1-based) and occupy three consecutive CB sink lines starting at `cb`
/// (1-based): red on CB `cb`, green on CB `cb + 2`, blue on CB `cb + 1`.
/// [`pwm_register`] asserts both indices at compile time, so a typo in a
/// layout table fails the build instead of lighting the wrong channel.
#[inline]
#[must_use = "the LED descriptor does nothing unless placed in a layout table"]
pub const fn rgb(driver: u8, cb: u8, ca: u8) -> Led {
    Led::new(driver, pwm_register(cb, ca), pwm_register(cb.wrapping_add(2), ca), pwm_register(cb.wrapping_add(1), ca))
}
