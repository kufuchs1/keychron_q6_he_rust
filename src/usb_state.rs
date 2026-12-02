//! USB suspend/resume fan-out and STOP-mode gating.
//!
//! The USB device handler (`usb::DeviceHandler`) publishes every bus state
//! change to [`USB_STATE`]. `UsbStateTask` follows it and, on each edge, pushes
//! the active/suspended transition to the backlight (via `BACKLIGHT_CH`) and
//! the matrix (via `USB_ACTIVE`). Nothing polls; both consumers react to edges.
//!
//! The same task gates STOP mode: a [`WakeGuard`] blocks STOP whenever the bus
//! is not suspended, from boot on. The OTG PHY clock gating while suspended
//! and the OTG FS wakeup EXTI line that wakes the chip on host resume or bus
//! reset are handled by embassy-stm32's USB driver (`low-power` feature).

use crate::backlight::processor::{BACKLIGHT_CH, BacklightCmd};
use core::future::pending;
use embassy_stm32::rcc::{StopMode, WakeGuard};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    watch::{Receiver, Watch},
};

/// Latest USB lifecycle state.
///
/// A retained-value [`Watch`]: the report writers peek it with
/// [`Watch::try_get`] and wait on it for a resume; [`UsbStateTask`] follows
/// its changes.
pub static USB_STATE: Watch<CriticalSectionRawMutex, UsbState, USB_STATE_RECEIVERS> = Watch::new();

/// Receiver count for [`USB_STATE`] ([`UsbStateTask`] and the two report
/// writers).
const USB_STATE_RECEIVERS: usize = 3;

/// Receiver count for [`USB_ACTIVE`] (matrix scan task and layer toggle).
const USB_ACTIVE_RECEIVERS: usize = 2;

/// Latest USB activity edge: `true` = host configured and awake, `false` =
/// suspended.
///
/// A retained-value [`Watch`] rather than a pub/sub channel, so a receiver
/// created after the initial `Configured` edge still observes it.
pub static USB_ACTIVE: Watch<CriticalSectionRawMutex, bool, USB_ACTIVE_RECEIVERS> = Watch::new();

/// Receiver handle for [`USB_STATE`].
pub type UsbStateReceiver = Receiver<'static, CriticalSectionRawMutex, UsbState, USB_STATE_RECEIVERS>;

/// Receiver handle for [`USB_ACTIVE`].
pub type UsbReceiver = Receiver<'static, CriticalSectionRawMutex, bool, USB_ACTIVE_RECEIVERS>;

/// Lifecycle state of the USB device, as seen by the device handler.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum UsbState {
    /// Enumerated and configured by the host; reports are delivered.
    Configured,
    /// The peripheral is off (no bus attached yet).
    Disabled,
    /// Attached and reset, but not configured yet.
    Enabled,
    /// The host suspended the bus while configured.
    Suspended,
}

/// Event subscriber fanning USB transitions out to the backlight and matrix
/// and gating STOP mode on the suspend state.
///
/// Construct before USB enumeration starts so STOP is blocked from boot.
pub struct UsbStateTask {
    /// Receiver of [`USB_STATE`]; `None` only if its single slot is taken.
    rx:         Option<UsbStateReceiver>,
    /// Blocks STOP mode while held; `None` only while the bus is suspended.
    stop_block: Option<WakeGuard>,
}

impl UsbStateTask {
    /// Take the [`USB_STATE`] receiver and block STOP mode until the first
    /// suspend.
    #[must_use = "the task must be run or USB transitions are never forwarded"]
    pub fn new() -> Self { Self { rx: USB_STATE.receiver(), stop_block: Some(WakeGuard::new(StopMode::Stop1)) } }

    /// Follow [`USB_STATE`] forever, forwarding active/suspended edges to the
    /// matrix ([`USB_ACTIVE`]) and the backlight, and gating STOP mode.
    pub async fn run(&mut self) -> ! {
        let tx = USB_ACTIVE.sender();
        let mut prev = false;
        loop {
            let usb = match self.rx.as_mut() {
                Some(rx) => rx.changed().await,
                None => pending().await,
            };
            self.set_suspended(usb == UsbState::Suspended);
            let active = usb == UsbState::Configured;
            if active != prev {
                prev = active;
                tx.send(active);
                BACKLIGHT_CH.sender().send(BacklightCmd::Power(active)).await;
            }
        }
    }

    /// Allow STOP mode while suspended; block it otherwise.
    ///
    /// The USB driver gates the OTG PHY clock on suspend and arms the OTG FS
    /// wakeup line itself; this guard additionally keeps STOP blocked before
    /// the first bus reset, which the driver does not.
    fn set_suspended(&mut self, suspended: bool) {
        if suspended {
            self.stop_block = None;
        } else if self.stop_block.is_none() {
            self.stop_block = Some(WakeGuard::new(StopMode::Stop1));
        } else {
            // Already blocking STOP.
        }
    }
}

impl Default for UsbStateTask {
    fn default() -> Self { Self::new() }
}

/// Wait until the bus is suspended.
///
/// Resolves immediately if the retained value is already suspended, otherwise
/// on the first suspending transition.
pub async fn wait_suspended(rx: &mut UsbReceiver) {
    if rx.try_get() == Some(false) {
        return;
    }
    loop {
        if !rx.changed().await {
            return;
        }
    }
}

/// Wait until the host is configured and awake.
///
/// Resolves immediately if the retained value is already active, otherwise on
/// the first activating transition.
pub async fn wait_active(rx: &mut UsbReceiver) {
    if rx.try_get() == Some(true) {
        return;
    }
    loop {
        if rx.changed().await {
            return;
        }
    }
}
