//! USB suspend/resume fan-out and STOP-mode gating.
//!
//! The USB device handler (`usb::DeviceHandler`) publishes every bus state
//! change to [`USB_STATE`]. `UsbStateTask` follows it and, on each edge, pushes
//! the active/suspended transition to the backlight (via `BACKLIGHT_CH`) and
//! the matrix (via `USB_ACTIVE`). Nothing polls; both consumers react to edges.
//!
//! The same task gates STOP mode: a [`WakeGuard`] blocks STOP whenever the bus
//! is not suspended. While suspended the guard is released and the OTG PHY
//! clock is gated; [`OtgWakeupHandler`] wakes the chip on host resume or bus
//! reset through the OTG FS wakeup EXTI line.

use crate::backlight::processor::{BACKLIGHT_CH, BacklightCmd};
use core::future::pending;
use cortex_m::interrupt::free;
use embassy_stm32::{
    interrupt::typelevel::{Handler, Interrupt as _, OTG_FS_WKUP},
    pac::{EXTI, USB_OTG_FS},
    rcc::{StopMode, WakeGuard},
};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    watch::{Receiver, Watch},
};

/// EXTI line connected to the OTG FS wakeup event (RM0368 §10.2.5).
const OTG_FS_WKUP_LINE: usize = 18;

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

    /// Allow STOP mode and gate the OTG PHY clock while suspended; block STOP
    /// and ungate the PHY clock otherwise.
    ///
    /// Gating is skipped if the core no longer reports suspend.
    fn set_suspended(&mut self, suspended: bool) {
        if suspended {
            free(|_| {
                if USB_OTG_FS.dsts().read().suspsts() {
                    USB_OTG_FS.pcgcctl().modify(|w| w.set_stppclk(true));
                }
            });
            self.stop_block = None;
        } else {
            if self.stop_block.is_none() {
                self.stop_block = Some(WakeGuard::new(StopMode::Stop1));
            }
            USB_OTG_FS.pcgcctl().modify(|w| w.set_stppclk(false));
        }
    }
}

impl Default for UsbStateTask {
    fn default() -> Self { Self::new() }
}

/// Interrupt handler for the OTG FS wakeup EXTI line.
///
/// Runs after the executor has restored the clock tree on leaving STOP.
/// Clears the line's pending bit and ungates the OTG PHY clock so the core can
/// process the resume or bus reset that raised the line.
pub struct OtgWakeupHandler;

impl Handler<OTG_FS_WKUP> for OtgWakeupHandler {
    unsafe fn on_interrupt() {
        EXTI.pr(0).write(|w| w.set_line(OTG_FS_WKUP_LINE, true));
        USB_OTG_FS.pcgcctl().modify(|w| w.set_stppclk(false));
    }
}

/// Route the OTG FS wakeup event to its EXTI line on the rising edge and
/// enable its interrupt, so host activity wakes the chip from STOP.
///
/// Call once after the USB driver has been created; bind
/// [`OtgWakeupHandler`] to `OTG_FS_WKUP`.
pub fn enable_otg_wakeup() {
    free(|_| {
        EXTI.ftsr(0).modify(|w| w.set_line(OTG_FS_WKUP_LINE, false));
        EXTI.rtsr(0).modify(|w| w.set_line(OTG_FS_WKUP_LINE, true));
        EXTI.pr(0).write(|w| w.set_line(OTG_FS_WKUP_LINE, true));
        EXTI.imr(0).modify(|w| w.set_line(OTG_FS_WKUP_LINE, true));
    });
    OTG_FS_WKUP::unpend();
    // SAFETY: `OtgWakeupHandler` only clears its own EXTI pending bit and the
    // OTG PHY clock gate; it takes no locks and shares no state with code
    // running inside critical sections.
    unsafe {
        OTG_FS_WKUP::enable();
    }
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
