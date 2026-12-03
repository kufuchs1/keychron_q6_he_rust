//! USB device: a HID boot keyboard (interface 0) with lock-LED output, and a
//! report-ID composite interface (interface 1) carrying an N-key-rollover
//! keyboard report and the consumer-control report for media keys.
//!
//! The keyboard interface is declared a boot keyboard (subclass Boot,
//! protocol Keyboard) with the boot report layout, so Linux enables remote
//! wakeup for it automatically, and answers `SET_PROTOCOL`/`GET_PROTOCOL` as
//! the HID specification requires of such an interface. The report bytes are
//! identical in boot and report protocol.
//!
//! Keys go to exactly one of the two keyboard reports at a time; the other
//! stays at "nothing pressed" so no key is ever seen twice. The NKRO report
//! is used while [`nkro_active`]: the host runs report protocol and its HID
//! driver has fetched interface 1's report descriptor since the last bus
//! reset (OS drivers do; BIOS/UEFI boot keyboard drivers bind interface 0
//! only). Otherwise the 6-key boot report on interface 0 carries the keys.
//!
//! [`Usb::run`] drives the device state machine (including remote wakeup),
//! runs one writer per input endpoint fed by [`send_keyboard`] and
//! [`send_composite`], and forwards the host's lock LEDs to the backlight.

use crate::{
    backlight::processor::{BACKLIGHT_CH, BacklightCmd},
    usb_state::{USB_STATE, UsbState, UsbStateReceiver},
};
use core::{
    cell::Cell,
    future::pending,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
};
use embassy_futures::{
    join::join5,
    select::{Either, select},
};
use embassy_stm32::{peripherals::USB_OTG_FS, uid::uid_hex, usb::Driver};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    channel::Channel,
    signal::Signal,
};
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::{
    Builder,
    Config as UsbConfig,
    Handler,
    UsbDevice,
    class::hid::{
        HidBootProtocol,
        HidProtocolMode,
        HidSubclass,
        KeyboardReport,
        ReportId,
        device::{self as hid, HidReader, HidReaderWriter, HidWriter, ReadError, RequestHandler},
    },
    control::{InResponse, OutResponse, Recipient, Request, RequestType},
};
use static_cell::{ConstStaticCell, StaticCell};

/// USB vendor ID (Keychron).
const VID: u16 = 0x3434;
/// USB product ID (Q6 HE).
const PID: u16 = 0x0B60;
/// Manufacturer string.
const MANUFACTURER: &str = "Keychron";
/// Product string.
const PRODUCT: &str = "Q6 HE";
/// Maximum bus current drawn once configured, in milliamps.
const MAX_POWER_MA: u16 = 450;

/// Keyboard boot report length in bytes.
const KEYBOARD_REPORT_LEN: usize = 8;
/// Lock-LED output report length in bytes.
const LED_REPORT_LEN: usize = 1;
/// Bytes in the NKRO key bitmap: one bit per usage `0x00..=0xDF` (the
/// modifiers `0xE0..=0xE7` travel in their own byte).
const NKRO_BITMAP_LEN: usize = 28;
/// Report ID of the NKRO keyboard report on the composite interface.
const NKRO_REPORT_ID: u8 = 1;
/// Report ID of the consumer-control report on the composite interface.
const MEDIA_REPORT_ID: u8 = 2;
/// Consumer-control report length in bytes: report ID and one 16-bit usage.
const MEDIA_REPORT_LEN: usize = 3;
/// Longest composite-interface input report: report ID, modifiers, bitmap.
const COMPOSITE_REPORT_LEN: usize = NKRO_BITMAP_LEN.saturating_add(2);
/// Interface number of the composite interface (created second).
const COMPOSITE_INTERFACE: u16 = 1;
/// HID class descriptor type of a report descriptor.
const HID_DESC_TYPE_REPORT: u8 = 0x22;

/// Capacity of [`KEYBOARD_REPORTS`].
const KEYBOARD_REPORTS_CAPACITY: usize = 16;
/// Capacity of [`COMPOSITE_REPORTS`].
const COMPOSITE_REPORTS_CAPACITY: usize = 16;

/// How long an armed write may go unread before its writer starts
/// coalescing queued reports into the newest one (subject to
/// [`RESUME_GRACE`]).
///
/// A host that is listening polls every 1 ms, so within this window every
/// report is delivered in order (a quick tap is never collapsed away). Past
/// it the host is not reading the endpoint (a BIOS that only reads the boot
/// interface, a control-pipe-polling bootloader), and only the newest state
/// matters.
const HOST_STALL: Duration = Duration::from_millis(20);

/// Time after the bus becomes active (configured or resumed) during which
/// reports are never coalesced, however long a write stays unread.
///
/// After a resume the host keeps the bus silent for its resume signalling
/// and recovery, and its driver then has to resubmit the interrupt pipe:
/// tens of milliseconds for a runtime resume, up to seconds when waking
/// from system sleep. Keys typed in that window must still arrive in order,
/// so the queue backs up (blocking producers once full) instead.
const RESUME_GRACE: Duration = Duration::from_secs(3);

/// Bus idle time the device must wait out before driving remote-wakeup
/// resume signalling, counted from the suspend interrupt.
///
/// USB 2.0 (7.1.7.7, `TWTRSM`) requires at least 5 ms of idle bus; the OTG
/// core raises the suspend interrupt after 3 ms, so 3 ms more leaves margin.
const REMOTE_WAKEUP_HOLDOFF: Duration = Duration::from_millis(3);

/// A device-initiated wakeup after which the bus goes idle again within this
/// window was not followed by the host (its controller cannot wake the
/// system, or wakes it without resuming the port).
///
/// A host that honours the wakeup keeps driving resume and then SOFs, so
/// the bus stays busy far longer than this.
const FUTILE_WAKE_WINDOW: Duration = Duration::from_millis(100);

/// Input armed on an endpoint within this window before the bus suspends
/// may never have been read: the host stops reading its interrupt pipes a
/// few milliseconds before it suspends the port, and the OTG core reports
/// the suspend only after 3 ms of bus idle. Such input requests a remote
/// wakeup.
///
/// Older pending writes are not input the host was about to miss but an
/// endpoint it ignores, and must not wake it. Runtime autosuspend needs
/// seconds of idle and system suspend takes far longer than this from the
/// last keystroke, so a report the host did read does not trigger a
/// spurious wake in practice.
const PENDING_AT_SUSPEND: Duration = Duration::from_millis(50);

/// Num Lock bit of the LED output report.
const LED_NUM_LOCK: u8 = 0b0000_0001;
/// Caps Lock bit of the LED output report.
const LED_CAPS_LOCK: u8 = 0b0000_0010;

/// Composite interface report descriptor: an NKRO keyboard (report ID 1:
/// modifier byte, a 224-bit usage bitmap, and the lock-LED output like the
/// boot keyboard) and consumer control (report ID 2: one 16-bit usage).
const COMPOSITE_DESCRIPTOR: &[u8] = &[
    0x05,
    0x01, // Usage Page (Generic Desktop)
    0x09,
    0x06, // Usage (Keyboard)
    0xA1,
    0x01, // Collection (Application)
    0x85,
    NKRO_REPORT_ID, //   Report ID (1)
    0x05,
    0x07, //   Usage Page (Keyboard/Keypad)
    0x19,
    0xE0, //   Usage Minimum (Left Control)
    0x29,
    0xE7, //   Usage Maximum (Right GUI)
    0x15,
    0x00, //   Logical Minimum (0)
    0x25,
    0x01, //   Logical Maximum (1)
    0x75,
    0x01, //   Report Size (1)
    0x95,
    0x08, //   Report Count (8)
    0x81,
    0x02, //   Input (Data, Variable, Absolute)
    0x19,
    0x00, //   Usage Minimum (0)
    0x29,
    0xDF, //   Usage Maximum (0xDF)
    0x95,
    0xE0, //   Report Count (224)
    0x81,
    0x02, //   Input (Data, Variable, Absolute)
    0x05,
    0x08, //   Usage Page (LED)
    0x19,
    0x01, //   Usage Minimum (Num Lock)
    0x29,
    0x05, //   Usage Maximum (Kana)
    0x95,
    0x05, //   Report Count (5)
    0x91,
    0x02, //   Output (Data, Variable, Absolute)
    0x75,
    0x03, //   Report Size (3)
    0x95,
    0x01, //   Report Count (1)
    0x91,
    0x01, //   Output (Constant)
    0xC0, // End Collection
    0x05,
    0x0C, // Usage Page (Consumer)
    0x09,
    0x01, // Usage (Consumer Control)
    0xA1,
    0x01, // Collection (Application)
    0x85,
    MEDIA_REPORT_ID, //   Report ID (2)
    0x15,
    0x00, //   Logical Minimum (0)
    0x26,
    0xFF,
    0x03, //   Logical Maximum (0x3FF)
    0x19,
    0x00, //   Usage Minimum (0)
    0x2A,
    0xFF,
    0x03, //   Usage Maximum (0x3FF)
    0x75,
    0x10, //   Report Size (16)
    0x95,
    0x01, //   Report Count (1)
    0x81,
    0x00, //   Input (Data, Array, Absolute)
    0xC0, // End Collection
];

/// The boot keyboard endpoint: one 8-byte report.
const KEYBOARD_ENDPOINT: Endpoint<KeyboardReport, KEYBOARD_REPORT_LEN> = Endpoint {
    initial: KeyboardReport { modifiers: 0, keycodes: [0; 6] },
    skip:    || false,
    step:    |host, latest| (host != latest).then(|| (latest, latest.to_bytes(), KEYBOARD_REPORT_LEN)),
};

/// The composite endpoint: the NKRO report first, then the consumer report,
/// each written only when it differs from what the host holds. Skipped under
/// the boot protocol, whose hosts never read it.
const COMPOSITE_ENDPOINT: Endpoint<CompositeState, COMPOSITE_REPORT_LEN> = Endpoint {
    initial: CompositeState::EMPTY,
    skip:    || BOOT_MODE.load(Ordering::Relaxed),
    step:    |host, latest| {
        if host.keys != latest.keys {
            let after = CompositeState { keys: latest.keys, media: host.media };
            Some((after, latest.keys.to_bytes(), COMPOSITE_REPORT_LEN))
        } else if host.media != latest.media {
            let mut bytes = [0_u8; COMPOSITE_REPORT_LEN];
            let [lo, hi] = latest.media.to_le_bytes();
            if let Some(dst) = bytes.get_mut(..MEDIA_REPORT_LEN) {
                dst.copy_from_slice(&[MEDIA_REPORT_ID, lo, hi]);
            }
            Some((latest, bytes, MEDIA_REPORT_LEN))
        } else {
            None
        }
    },
};

/// Keyboard reports queued for the keyboard endpoint writer, oldest first.
static KEYBOARD_REPORTS: Channel<CriticalSectionRawMutex, KeyboardReport, KEYBOARD_REPORTS_CAPACITY> = Channel::new();

/// Composite-interface states (NKRO keys and consumer usage) queued for its
/// endpoint writer, oldest first.
static COMPOSITE_REPORTS: Channel<CriticalSectionRawMutex, CompositeState, COMPOSITE_REPORTS_CAPACITY> = Channel::new();

/// Set once the host has fetched the composite interface's report
/// descriptor since the last bus reset, i.e. a HID driver that reads the
/// NKRO report is bound; see [`nkro_active`].
static NKRO_BOUND: AtomicBool = AtomicBool::new(false);

/// When the bus last became active (configured or resumed); starts
/// [`RESUME_GRACE`].
static ACTIVE_SINCE: Mutex<CriticalSectionRawMutex, Cell<Instant>> = Mutex::new(Cell::new(Instant::from_ticks(0)));

/// Whether the host has armed remote wakeup (`SET_FEATURE`); cleared by
/// `CLEAR_FEATURE` and bus reset.
static WAKEUP_ARMED: AtomicBool = AtomicBool::new(false);

/// Counts suspends; a wakeup is requested at most once per suspend.
static SUSPEND_EPOCH: AtomicU32 = AtomicU32::new(0);

/// The [`SUSPEND_EPOCH`] a wakeup was last requested for.
static WAKE_EPOCH: AtomicU32 = AtomicU32::new(0);

/// Set when the host did not follow our last remote wakeup (see
/// [`FUTILE_WAKE_WINDOW`]); cleared when the host resumes or resets the bus
/// on its own. While set, a suspended host is treated as one that cannot be
/// woken: reports are coalesced instead of queued, and no further wakeups
/// are attempted for queued reports.
static WAKE_FUTILE: AtomicBool = AtomicBool::new(false);

/// Set while the host has selected the boot protocol (BIOS, UEFI, some
/// KVMs). Such a host only reads the keyboard interface, so consumer reports
/// are skipped instead of blocking the writer.
static BOOT_MODE: AtomicBool = AtomicBool::new(false);

/// Latest lock-LED byte from the host, from either the interrupt OUT
/// endpoint or a control-pipe `SET_REPORT`.
static HOST_LEDS: Signal<CriticalSectionRawMutex, u8> = Signal::new();

/// Raised when input arrives while the bus is suspended; the device task
/// answers with a remote wakeup.
static REMOTE_WAKEUP: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The board's USB driver.
pub type UsbDriver = Driver<'static, USB_OTG_FS>;

/// The N-key-rollover keyboard report: modifiers plus one bit per usage.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct NkroReport {
    /// Usage bitmap, bit `u % 8` of byte `u / 8` for usage `u`.
    bits:      [u8; NKRO_BITMAP_LEN],
    /// Modifier byte, as in the boot report.
    modifiers: u8,
}

impl NkroReport {
    /// Nothing pressed.
    pub const EMPTY: Self = Self { bits: [0; NKRO_BITMAP_LEN], modifiers: 0 };

    /// Set or clear the bit of non-modifier `usage`; usages beyond the
    /// bitmap are ignored.
    pub const fn set(&mut self, usage: u8, pressed: bool) {
        let mask = 1_u8.wrapping_shl(u32::from(usage & 0b111));
        if let Some(byte) = self.bits.get_mut(usize::from(usage.wrapping_shr(3))) {
            if pressed {
                *byte |= mask;
            } else {
                *byte &= !mask;
            }
        }
    }

    /// Replace the modifier byte (same bit layout as the boot report).
    pub const fn set_modifiers(&mut self, modifiers: u8) { self.modifiers = modifiers; }

    /// Serialize with the report ID for the composite interface.
    #[must_use = "returns the serialized report without side effects"]
    const fn to_bytes(self) -> [u8; COMPOSITE_REPORT_LEN] {
        let mut bytes = [0_u8; COMPOSITE_REPORT_LEN];
        if let Some((header, bitmap)) = bytes.split_first_chunk_mut::<2>() {
            *header = [NKRO_REPORT_ID, self.modifiers];
            if let Some(dst) = bitmap.get_mut(..NKRO_BITMAP_LEN) {
                dst.copy_from_slice(&self.bits);
            }
        }
        bytes
    }
}

/// Everything the composite interface reports: the NKRO keys and the active
/// consumer usage.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct CompositeState {
    /// NKRO keyboard report.
    pub keys:  NkroReport,
    /// Active consumer usage, `0` for none.
    pub media: u16,
}

impl CompositeState {
    /// Nothing pressed.
    pub const EMPTY: Self = Self { keys: NkroReport::EMPTY, media: 0 };
}

/// How one input endpoint turns state into reports.
struct Endpoint<T, const N: usize> {
    /// State before anything was queued (nothing pressed).
    initial: T,
    /// Whether reports are currently discarded instead of written.
    skip:    fn() -> bool,
    /// See [`Step`].
    step:    Step<T, N>,
}

/// The next report that moves the host from state `host` (first argument)
/// toward `latest` (second), with the host state after it and the report
/// length; `None` when the host is up to date.
type Step<T, const N: usize> = fn(T, T) -> Option<(T, [u8; N], usize)>;

/// Device-level USB event handler: tracks the bus lifecycle and publishes it
/// to [`USB_STATE`].
struct DeviceHandler {
    /// Last state published.
    state: UsbState,
}

impl DeviceHandler {
    /// Record and publish `state`.
    fn publish(&mut self, state: UsbState) {
        if state == UsbState::Configured {
            ACTIVE_SINCE.lock(|since| since.set(Instant::now()));
        }
        if state == UsbState::Suspended {
            SUSPEND_EPOCH.fetch_add(1, Ordering::Relaxed);
        }
        self.state = state;
        USB_STATE.sender().send(state);
    }
}

#[expect(
    clippy::missing_trait_methods,
    reason = "only the bus lifecycle callbacks and one observed request matter here"
)]
impl Handler for DeviceHandler {
    fn configured(&mut self, configured: bool) {
        self.publish(if configured { UsbState::Configured } else { UsbState::Enabled });
    }

    /// Observe (never answer) the host fetching the composite interface's
    /// report descriptor: its HID driver will read the NKRO report. This
    /// handler is registered before the HID classes, so it sees the request
    /// first and passes it on by returning `None`.
    fn control_in<'buf>(&'buf mut self, req: Request, _buf: &'buf mut [u8]) -> Option<InResponse<'buf>> {
        if req.request_type == RequestType::Standard
            && req.recipient == Recipient::Interface
            && req.request == Request::GET_DESCRIPTOR
            && req.index == COMPOSITE_INTERFACE
            && req.descriptor_type_index().0 == HID_DESC_TYPE_REPORT
        {
            NKRO_BOUND.store(true, Ordering::Relaxed);
        }
        None
    }

    fn enabled(&mut self, enabled: bool) { self.publish(if enabled { UsbState::Enabled } else { UsbState::Disabled }); }

    fn remote_wakeup_enabled(&mut self, enabled: bool) { WAKEUP_ARMED.store(enabled, Ordering::Relaxed); }

    fn reset(&mut self) {
        BOOT_MODE.store(false, Ordering::Relaxed);
        NKRO_BOUND.store(false, Ordering::Relaxed);
        WAKEUP_ARMED.store(false, Ordering::Relaxed);
        WAKE_FUTILE.store(false, Ordering::Relaxed);
        self.publish(UsbState::Enabled);
    }

    fn suspended(&mut self, suspended: bool) {
        // Only a configured device is treated as suspended: a bus that
        // suspends before enumeration (charger, charge-only cable) leaves the
        // keyboard inactive instead of arming the suspend path. Resume
        // always returns to `Configured`, the only state a suspend leaves.
        if suspended {
            if self.state == UsbState::Configured {
                self.publish(UsbState::Suspended);
            }
        } else if self.state == UsbState::Suspended {
            self.publish(UsbState::Configured);
        } else {
            // Resume without a tracked suspend: nothing changed.
        }
    }
}

/// HID class request handler for the keyboard interface.
struct KeyboardRequests;

#[expect(clippy::missing_trait_methods, reason = "idle rate and GET_REPORT keep their defaults")]
impl RequestHandler for KeyboardRequests {
    fn get_protocol(&self) -> HidProtocolMode {
        if BOOT_MODE.load(Ordering::Relaxed) { HidProtocolMode::Boot } else { HidProtocolMode::Report }
    }

    fn set_protocol(&mut self, protocol: HidProtocolMode) -> OutResponse {
        BOOT_MODE.store(protocol == HidProtocolMode::Boot, Ordering::Relaxed);
        OutResponse::Accepted
    }

    /// Lock LEDs sent over the control pipe instead of the OUT endpoint.
    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        if matches!(id, ReportId::Out(_))
            && let Some(&leds) = data.first()
        {
            HOST_LEDS.signal(leds);
        }
        OutResponse::Accepted
    }
}

/// HID class request handler for the composite interface: lock LEDs sent to
/// the NKRO keyboard's output report.
struct CompositeRequests;

#[expect(clippy::missing_trait_methods, reason = "only the LED output report needs handling here")]
impl RequestHandler for CompositeRequests {
    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        // The data stage starts with the report ID on an interface that uses
        // report IDs.
        if id == ReportId::Out(NKRO_REPORT_ID)
            && let [NKRO_REPORT_ID, leds, ..] = *data
        {
            HOST_LEDS.signal(leds);
        }
        OutResponse::Accepted
    }
}

/// The USB device and its two HID interfaces.
pub struct Usb {
    /// Composite (NKRO keyboard and consumer-control) input reports.
    composite_writer: HidWriter<'static, UsbDriver, COMPOSITE_REPORT_LEN>,
    /// The embassy-usb device state machine.
    device:           UsbDevice<'static, UsbDriver>,
    /// Lock-LED output reports from the keyboard interface.
    keyboard_reader:  HidReader<'static, UsbDriver, LED_REPORT_LEN>,
    /// Keyboard input reports.
    keyboard_writer:  HidWriter<'static, UsbDriver, KEYBOARD_REPORT_LEN>,
}

impl Usb {
    /// Build the device descriptors and both HID interfaces.
    ///
    /// Call once; the descriptor buffers and class state are `static`.
    #[must_use = "the USB device must be run or the host never sees the keyboard"]
    pub fn new(driver: UsbDriver) -> Self {
        static CONFIG_DESC: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; 128]);
        static BOS_DESC: ConstStaticCell<[u8; 16]> = ConstStaticCell::new([0; 16]);
        static MSOS_DESC: ConstStaticCell<[u8; 16]> = ConstStaticCell::new([0; 16]);
        static CONTROL_BUF: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; 128]);
        static DEVICE_HANDLER: ConstStaticCell<DeviceHandler> =
            ConstStaticCell::new(DeviceHandler { state: UsbState::Disabled });
        static KEYBOARD_REQUESTS: ConstStaticCell<KeyboardRequests> = ConstStaticCell::new(KeyboardRequests);
        static KEYBOARD_STATE: StaticCell<hid::State<'static>> = StaticCell::new();
        static COMPOSITE_REQUESTS: ConstStaticCell<CompositeRequests> = ConstStaticCell::new(CompositeRequests);
        static COMPOSITE_STATE: StaticCell<hid::State<'static>> = StaticCell::new();

        let mut config = UsbConfig::new(VID, PID);
        config.manufacturer = Some(MANUFACTURER);
        config.product = Some(PRODUCT);
        // The chip's 96-bit unique ID, so two boards on one host never share
        // a serial number.
        config.serial_number = Some(uid_hex());
        config.max_power = MAX_POWER_MA;
        config.supports_remote_wakeup = true;
        // Every function is a single HID interface, so no interface
        // association descriptors: the conventional plain composite keyboard
        // (device class 0) that BIOS keyboard drivers expect.
        config.composite_with_iads = false;
        config.device_class = 0;
        config.device_sub_class = 0;
        config.device_protocol = 0;

        let mut builder =
            Builder::new(driver, config, CONFIG_DESC.take(), BOS_DESC.take(), MSOS_DESC.take(), CONTROL_BUF.take());
        builder.handler(DEVICE_HANDLER.take());

        // Boot subclass and keyboard protocol on the primary interface: the
        // report layout is the boot layout, so it reads identically in both
        // protocols, and Linux enables remote wakeup for boot keyboards.
        let keyboard = HidReaderWriter::<_, LED_REPORT_LEN, KEYBOARD_REPORT_LEN>::new(
            &mut builder,
            KEYBOARD_STATE.init(hid::State::new()),
            hid::Config {
                report_descriptor: KeyboardReport::DESCRIPTOR,
                request_handler:   Some(KEYBOARD_REQUESTS.take()),
                poll_ms:           1,
                max_packet_size:   8,
                hid_subclass:      HidSubclass::Boot,
                hid_boot_protocol: HidBootProtocol::Keyboard,
                interface_name:    None,
            },
        );
        // Must be the second interface: see COMPOSITE_INTERFACE.
        let composite_writer = HidWriter::new(&mut builder, COMPOSITE_STATE.init(hid::State::new()), hid::Config {
            report_descriptor: COMPOSITE_DESCRIPTOR,
            request_handler:   Some(COMPOSITE_REQUESTS.take()),
            poll_ms:           1,
            max_packet_size:   32,
            hid_subclass:      HidSubclass::No,
            hid_boot_protocol: HidBootProtocol::None,
            interface_name:    None,
        });
        let (keyboard_reader, keyboard_writer) = keyboard.split();
        Self { device: builder.build(), keyboard_reader, keyboard_writer, composite_writer }
    }

    /// Run the device, both report writers and the LED reader forever.
    pub async fn run(&mut self) -> ! {
        let (Some(mut keyboard_usb), Some(mut composite_usb)) = (USB_STATE.receiver(), USB_STATE.receiver()) else {
            // Unreachable: `USB_STATE` reserves a receiver for each writer.
            loop {
                pending::<()>().await;
            }
        };
        join5(
            run_device(&mut self.device),
            deliver_reports(&mut self.keyboard_writer, &KEYBOARD_REPORTS, &mut keyboard_usb, KEYBOARD_ENDPOINT),
            deliver_reports(&mut self.composite_writer, &COMPOSITE_REPORTS, &mut composite_usb, COMPOSITE_ENDPOINT),
            read_leds(&mut self.keyboard_reader),
            forward_leds(),
        )
        .await
        .0
    }
}

/// Forward lock-LED changes from [`HOST_LEDS`] to the backlight.
async fn forward_leds() -> ! {
    let mut last: Option<u8> = None;
    loop {
        let leds = HOST_LEDS.wait().await & (LED_NUM_LOCK | LED_CAPS_LOCK);
        if last != Some(leds) {
            last = Some(leds);
            BACKLIGHT_CH
                .sender()
                .send(BacklightCmd::Indicators { caps: leds & LED_CAPS_LOCK != 0, num: leds & LED_NUM_LOCK != 0 })
                .await;
        }
    }
}

/// Ask a suspended host to resume.
///
/// Answered by the device task with a remote-wakeup signal; ignored unless
/// the bus is suspended and the host armed remote wakeup.
pub fn request_remote_wakeup() { REMOTE_WAKEUP.signal(()); }

/// Read lock-LED output reports from the keyboard interface's OUT endpoint.
async fn read_leds(reader: &mut HidReader<'static, UsbDriver, LED_REPORT_LEN>) -> ! {
    let mut buf = [0_u8; LED_REPORT_LEN];
    loop {
        match reader.read(&mut buf).await {
            Ok(_) => {
                let [leds] = buf;
                HOST_LEDS.signal(leds);
            },
            Err(ReadError::Disabled) => reader.ready().await,
            Err(ReadError::BufferOverflow | ReadError::Sync(_)) => {},
        }
    }
}

/// Run the device state machine, answering [`REMOTE_WAKEUP`] while the bus
/// is suspended.
///
/// A wakeup after which the bus suspends again within [`FUTILE_WAKE_WINDOW`]
/// marks the host as not wakeable ([`WAKE_FUTILE`]) until it resumes or
/// resets the bus by itself.
async fn run_device(device: &mut UsbDevice<'static, UsbDriver>) -> ! {
    let mut woke_at: Option<Instant> = None;
    loop {
        device.run_until_suspend().await;
        // Runs in the same poll in which the suspend was published, so the
        // writers see the verdict before they react to the suspend.
        if let Some(at) = woke_at.take() {
            WAKE_FUTILE.store(Instant::now() < at.saturating_add(FUTILE_WAKE_WINDOW), Ordering::Relaxed);
        }
        // A request raised before this suspend is stale.
        REMOTE_WAKEUP.reset();
        let earliest = Instant::now().saturating_add(REMOTE_WAKEUP_HOLDOFF);
        // The holdoff runs inside the race with `wait_resume`, so a host
        // resume during it is still processed before any signalling.
        let wakeup = async {
            REMOTE_WAKEUP.wait().await;
            Timer::at(earliest).await;
        };
        match select(device.wait_resume(), wakeup).await {
            // The host resumed or reset the bus by itself.
            Either::First(()) => WAKE_FUTILE.store(false, Ordering::Relaxed),
            // Fails if the host has not armed remote wakeup; the device then
            // simply stays suspended.
            Either::Second(()) => {
                if device.remote_wakeup().await.is_ok() {
                    woke_at = Some(Instant::now());
                }
            },
        }
    }
}

/// Fold newer reports into `latest` once the host has demonstrably stopped
/// reading the endpoint; never completes.
///
/// Raced against an in-flight endpoint write, which normally wins within a
/// millisecond, so in the usual case this takes nothing and every report
/// stays queued in order. Folding starts only once the write has been
/// unread for [`HOST_STALL`] *and* the bus has been active for
/// [`RESUME_GRACE`] (a resuming host is silent but will read again), and
/// never while a suspended host can still be woken: those reports stay
/// queued for delivery after the resume.
///
/// A suspend up to `wake_until` means the input may be unread (see
/// [`PENDING_AT_SUSPEND`]) and asks the host to wake.
async fn absorb<T, const CAP: usize>(
    queue: &Channel<CriticalSectionRawMutex, T, CAP>,
    usb: &mut UsbStateReceiver,
    latest: &mut T,
    wake_until: Instant,
) -> ! {
    let stalled_from = Instant::now().saturating_add(HOST_STALL);
    loop {
        if host_will_wake() {
            // New input pending at the suspend edge: wake the host for it.
            if Instant::now() <= wake_until {
                wake_host_once();
            }
            _ = usb.changed().await;
            continue;
        }
        let active_since = ACTIVE_SINCE.lock(|since| since.get()).saturating_add(RESUME_GRACE);
        let fold_from = if stalled_from > active_since { stalled_from } else { active_since };
        if Instant::now() < fold_from {
            _ = select(Timer::at(fold_from), usb.changed()).await;
            continue;
        }
        if let Either::First(report) = select(queue.receive(), usb.changed()).await {
            *latest = report;
        }
    }
}

/// Write the states queued on `queue` to one input endpoint, forever.
///
/// The writer tracks the state the host holds and writes the reports that
/// move it to each queued state in turn (one per changed report; see
/// [`Endpoint::step`]). While the bus is suspended nothing is armed: if the
/// host can be woken, the state waits (and later ones stay queued) for the
/// resume; if it cannot, newer states are folded into the newest so
/// producers never block. A write the host stops reading is handled by
/// [`absorb`]. After a write completes, the reports for the newest state
/// follow if it changed meanwhile, so the host always ends up with the
/// current state, releases included.
async fn deliver_reports<T, const N: usize, const CAP: usize>(
    writer: &mut HidWriter<'static, UsbDriver, N>,
    queue: &Channel<CriticalSectionRawMutex, T, CAP>,
    usb: &mut UsbStateReceiver,
    endpoint: Endpoint<T, N>,
) -> !
where
    T: Copy + PartialEq,
{
    // What the host holds; reset to "nothing pressed" when an endpoint
    // write fails (bus reset or unplug).
    let mut host = endpoint.initial;
    // When the last input was armed on the endpoint; the host may not have
    // read it if the bus suspends right after.
    let mut input_armed_at: Option<Instant> = None;
    loop {
        let mut latest = next_report(queue, usb, input_armed_at).await;
        if (endpoint.skip)() {
            continue;
        }
        // Deliver until the host holds the newest state.
        loop {
            while USB_STATE.try_get() == Some(UsbState::Suspended) {
                if host_will_wake() {
                    // `latest` is unsent input: wake the host for it.
                    wake_host_once();
                    _ = usb.changed().await;
                } else if let Either::Second(report) = select(usb.changed(), queue.receive()).await {
                    latest = report;
                } else {
                    // State changed: re-check.
                }
            }
            let Some((after, bytes, len)) = (endpoint.step)(host, latest) else { break };
            let report = bytes.get(..len).unwrap_or(&bytes);
            let wake_until = Instant::now().saturating_add(PENDING_AT_SUSPEND);
            // Errors mean the endpoint is disabled (bus reset or unplug): the
            // report is dropped like any report sent to an absent host.
            let delivered = match select(writer.write(report), absorb(queue, usb, &mut latest, wake_until)).await {
                Either::First(result) => result.is_ok(),
                Either::Second(never) => never,
            };
            if !delivered {
                // A host that reconnects starts from nothing pressed.
                host = endpoint.initial;
                break;
            }
            input_armed_at = Some(Instant::now());
            host = after;
        }
    }
}

/// Whether new input was armed on an endpoint within [`PENDING_AT_SUSPEND`]
/// of now, so the host may not have read it before suspending.
fn armed_recently(input_armed_at: Option<Instant>) -> bool {
    input_armed_at.is_some_and(|at| Instant::now() <= at.saturating_add(PENDING_AT_SUSPEND))
}

/// Whether the bus is suspended and the host can be woken (remote wakeup
/// armed and not shown futile), i.e. whether queued reports will be read
/// once a requested wakeup lands.
fn host_will_wake() -> bool {
    USB_STATE.try_get() == Some(UsbState::Suspended)
        && WAKEUP_ARMED.load(Ordering::Relaxed)
        && !WAKE_FUTILE.load(Ordering::Relaxed)
}

/// Request a remote wakeup if the host can be woken and none was requested
/// during this suspend yet.
///
/// Once per suspend is enough: the request either resumes the bus (a new
/// suspend starts a new epoch) or the host cannot follow it, and repeating
/// it would only wake the chip from STOP for nothing.
fn wake_host_once() {
    if host_will_wake() {
        let epoch = SUSPEND_EPOCH.load(Ordering::Relaxed);
        if WAKE_EPOCH.swap(epoch, Ordering::Relaxed) != epoch {
            request_remote_wakeup();
        }
    }
}

/// Wait for the next queued state.
///
/// A completed write only means the report is in the endpoint FIFO, not
/// that the host read it. If the bus suspends within [`PENDING_AT_SUSPEND`]
/// of `input_armed_at`, the input may be unread and the host is asked to
/// wake.
async fn next_report<T, const CAP: usize>(
    queue: &Channel<CriticalSectionRawMutex, T, CAP>,
    usb: &mut UsbStateReceiver,
    input_armed_at: Option<Instant>,
) -> T {
    loop {
        if host_will_wake() && armed_recently(input_armed_at) {
            wake_host_once();
        }
        if let Either::First(report) = select(queue.receive(), usb.changed()).await {
            return report;
        }
    }
}

/// Whether keys currently go to the NKRO report on the composite interface
/// rather than the 6-key boot report on interface 0.
///
/// True while the host uses report protocol and has fetched the composite
/// interface's report descriptor since the last bus reset (a full HID
/// driver reads it). A BIOS or bootloader that binds only the boot
/// keyboard either selects boot protocol or never fetches that
/// descriptor, so it keeps receiving the boot report.
#[must_use = "returns the reporting mode without side effects"]
pub fn nkro_active() -> bool { NKRO_BOUND.load(Ordering::Relaxed) && !BOOT_MODE.load(Ordering::Relaxed) }

/// Queue a composite-interface state (NKRO keys and consumer usage).
///
/// Waits while the queue is full. Input while the bus is suspended requests
/// a remote wakeup, also while waiting for room.
pub async fn send_composite(state: CompositeState) {
    wake_host_once();
    COMPOSITE_REPORTS.send(state).await;
    wake_host_once();
}

/// Queue a boot keyboard report for interface 0.
///
/// Waits while the queue is full. Input while the bus is suspended requests
/// a remote wakeup, also while waiting for room.
pub async fn send_keyboard(report: KeyboardReport) {
    wake_host_once();
    KEYBOARD_REPORTS.send(report).await;
    wake_host_once();
}
