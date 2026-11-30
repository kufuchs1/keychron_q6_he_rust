//! Backlight control modules.

/// Gamma 2.2 correction lookup for 8-bit LED PWM values.
mod gamma;
/// Backlight command channel and message types.
pub mod processor;
/// Display state model, colors, and frame painting.
mod render;
/// Backlight task: command handling and power policy.
pub mod task;
