//! Console and evdev input from a USB HID boot keyboard.

use alloc::{borrow::ToOwned, format, string::String, sync::Arc, vec::Vec};
use core::time::Duration;

use ax_input::{
    ErasedInputDevice, Event, EventType, InputDevice, InputDeviceId, InputError, InputResult,
};
use crab_usb::usb_if::descriptor::DeviceDescriptor;
use usb_keyboard::{
    BootKeyboardEndpoint, Key, KeyEvent, KeyboardState, Modifiers, NamedKey, probe_boot_keyboard,
};

use super::serial::ConsoleInputSink;
use crate::{
    StarryResult,
    pseudofs::{
        dev::event::EventDev,
        usbfs::{self, UsbDeviceHandle},
    },
};

const KEYBOARD_REPORT_LEN: usize = 8;
const KEYBOARD_SHORT_REPORT_DELAY: Duration = Duration::from_millis(10);
const INITIAL_DISCOVERY_TIMEOUT: Duration = Duration::from_secs(3);
const HID_REQUEST_TYPE_CLASS_INTERFACE: u8 = 0x21;
const HID_REQUEST_SET_PROTOCOL: u8 = 0x0b;
const HID_PROTOCOL_BOOT: u16 = 0;
const BUS_USB: u16 = 0x03;
const EV_SYN_REPORT: u16 = 0;

/// Minimal metadata-only input device for the one-shot boot keyboard.
///
/// Reports are pulled by the USB worker and pushed directly into `EventDev`,
/// so `read_event` never supplies a second queue.
struct UsbKeyboardDevice {
    name: String,
    physical: String,
    unique: String,
    device_id: InputDeviceId,
}

impl UsbKeyboardDevice {
    fn from_snapshot(
        snapshot: &usbfs::UsbDeviceSnapshotInfo,
        endpoint: BootKeyboardEndpoint,
    ) -> Self {
        let (vendor, product, version) =
            DeviceDescriptor::parse(&snapshot.descriptor_blob).map_or((0, 0, 0), |descriptor| {
                (
                    descriptor.vendor_id,
                    descriptor.product_id,
                    descriptor.device_version,
                )
            });
        Self {
            name: "USB HID Boot Keyboard".to_owned(),
            physical: format!(
                "usb-bus{}/device{}/input{}",
                snapshot.bus_num, snapshot.device_num, endpoint.interface
            ),
            unique: String::new(),
            device_id: InputDeviceId {
                bus_type: BUS_USB,
                vendor,
                product,
                version,
            },
        }
    }
}

impl InputDevice for UsbKeyboardDevice {
    fn name(&self) -> &str {
        &self.name
    }

    fn device_id(&self) -> InputDeviceId {
        self.device_id
    }

    fn physical_location(&self) -> &str {
        &self.physical
    }

    fn unique_id(&self) -> &str {
        &self.unique
    }

    fn get_event_bits(&mut self, ty: EventType, out: &mut [u8]) -> InputResult<bool> {
        match ty {
            EventType::Synchronization => {
                if let Some(first) = out.first_mut() {
                    *first |= 1 << EV_SYN_REPORT;
                }
                Ok(true)
            }
            EventType::Key => {
                let bits = hid_linux_key_bits();
                let len = out.len().min(bits.len());
                out[..len].copy_from_slice(&bits[..len]);
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn read_event(&mut self) -> InputResult<Event> {
        Err(InputError::Again)
    }
}

/// Initializes the first boot keyboard that was enumerated before devtmpfs.
///
/// The interface is claimed and switched to boot protocol before the single
/// receive worker starts. Returns `None` when no boot keyboard is present or
/// setup fails, leaving serial console input unaffected.
pub(super) fn init() -> Option<Arc<EventDev>> {
    let mut first_snapshot = true;
    let found = usbfs::wait_for_usb_device(INITIAL_DISCOVERY_TIMEOUT, |snapshots| {
        if first_snapshot {
            error!("kbd-diag: first snapshot count={}", snapshots.len());
            first_snapshot = false;
        }
        snapshots.iter().find_map(|snapshot| {
            let endpoint = probe_boot_keyboard(&snapshot.descriptor_blob)?;
            Some((snapshot.clone(), endpoint))
        })
    });
    let Some((snapshot, endpoint)) = found else {
        if first_snapshot {
            error!("kbd-diag: first snapshot count=0");
        }
        error!("kbd-diag: no boot keyboard device found");
        return None;
    };

    let (vendor, product) = DeviceDescriptor::parse(&snapshot.descriptor_blob)
        .map_or((0, 0), |descriptor| {
            (descriptor.vendor_id, descriptor.product_id)
        });
    error!(
        "kbd-diag: matched bus={} dev={} gen={} vid={:04x} pid={:04x} iface={} alt={} ep={:#04x}",
        snapshot.bus_num,
        snapshot.device_num,
        snapshot.generation,
        vendor,
        product,
        endpoint.interface,
        endpoint.alternate_setting,
        endpoint.endpoint
    );

    let handle = match usbfs::acquire_usb_device_generation_for(
        snapshot.bus_num,
        snapshot.device_num,
        snapshot.generation,
        "usbhid",
    ) {
        Ok(handle) => {
            error!(
                "kbd-diag: acquire ok bus={} dev={} gen={}",
                snapshot.bus_num, snapshot.device_num, snapshot.generation
            );
            handle
        }
        Err(err) => {
            error!(
                "kbd-diag: acquire failed bus={} dev={} gen={} err={err:?}",
                snapshot.bus_num, snapshot.device_num, snapshot.generation
            );
            return None;
        }
    };
    if let Err(err) = handle.claim_interface(endpoint.interface, endpoint.alternate_setting) {
        error!(
            "kbd-diag: claim failed iface={} alt={} err={err:?}",
            endpoint.interface, endpoint.alternate_setting
        );
        return None;
    }
    error!(
        "kbd-diag: claim ok iface={} alt={}",
        endpoint.interface, endpoint.alternate_setting
    );
    let mut no_data = [0u8; 0];
    if let Err(err) = handle.control_transfer(
        HID_REQUEST_TYPE_CLASS_INTERFACE,
        HID_REQUEST_SET_PROTOCOL,
        HID_PROTOCOL_BOOT,
        u16::from(endpoint.interface),
        &mut no_data,
    ) {
        error!("kbd-diag: set_protocol failed err={err:?}");
        return None;
    }
    error!("kbd-diag: set_protocol ok");

    let device = UsbKeyboardDevice::from_snapshot(&snapshot, endpoint);
    let event_dev = Arc::new(EventDev::new_usb_keyboard(ErasedInputDevice::new(device)));
    let sink = super::serial::console_input_sink();
    let bus_num = snapshot.bus_num;
    let device_num = snapshot.device_num;
    let worker_event_dev = event_dev.clone();
    info!(
        "usb-keyboard: receiving on bus {bus_num} device {device_num} interface {} alt {} \
         endpoint {:#04x}",
        endpoint.interface, endpoint.alternate_setting, endpoint.endpoint
    );

    if let Err(err) =
        crate::task::kernel_thread_builder("usb-keyboard".to_owned()).spawn(move || {
            error!("kbd-diag: worker started");
            if let Err(err) = run(handle, endpoint, worker_event_dev, sink) {
                error!("kbd-diag: worker error: {err:?}");
            }
        })
    {
        error!("kbd-diag: worker spawn failed: {err:?}");
        return None;
    }

    Some(event_dev)
}

fn run(
    handle: UsbDeviceHandle,
    endpoint: BootKeyboardEndpoint,
    event_dev: Arc<EventDev>,
    sink: Option<ConsoleInputSink>,
) -> StarryResult<()> {
    let mut state = KeyboardState::default();
    let mut report = [0u8; KEYBOARD_REPORT_LEN];
    let mut events = Vec::new();
    loop {
        match handle.interrupt_in(endpoint.endpoint, &mut report)? {
            KEYBOARD_REPORT_LEN => {
                events.clear();
                let key_events = state.parse_report_with_usages(&report, |usage, pressed| {
                    if let Some(code) = hid_usage_to_linux_key(usage) {
                        events.push(Event {
                            event_type: EventType::Key as u16,
                            code,
                            value: if pressed { 1 } else { 0 },
                        });
                    }
                });
                if key_events.is_empty() && events.is_empty() {
                    continue;
                }
                if !events.is_empty() {
                    events.push(Event {
                        event_type: EventType::Synchronization as u16,
                        code: EV_SYN_REPORT,
                        value: 0,
                    });
                }
                let open = event_dev.enqueue_frame(&events);
                if !open {
                    emit_console(&key_events, sink.as_ref());
                }
            }
            length => {
                debug!(
                    "usb-keyboard: ignoring report length {length} on endpoint {:#04x}",
                    endpoint.endpoint
                );
                crate::task::sleep(KEYBOARD_SHORT_REPORT_DELAY);
            }
        }
    }
}

fn emit_console(events: &[KeyEvent], sink: Option<&ConsoleInputSink>) {
    let Some(sink) = sink else {
        return;
    };
    for event in events {
        emit_event(event, sink);
    }
}

fn emit_event(event: &KeyEvent, sink: &ConsoleInputSink) {
    let KeyEvent::KeyDown { key, modifiers } = event else {
        return;
    };
    match key {
        Key::Character(text) => {
            let mut chars = text.chars();
            let Some(plain) = chars.next() else {
                return;
            };
            if chars.next().is_some() {
                return;
            }
            if modifiers.contains(Modifiers::CONTROL) && plain.is_ascii_lowercase() {
                sink.send(&[plain as u8 - b'a' + 1]);
                return;
            }
            let character = if modifiers.contains(Modifiers::SHIFT) {
                event.shifted_character().unwrap_or(plain)
            } else {
                plain
            };
            let mut buffer = [0u8; 4];
            sink.send(character.encode_utf8(&mut buffer).as_bytes());
        }
        Key::Named(NamedKey::Enter) => sink.send(b"\r"),
        Key::Named(NamedKey::Backspace) => sink.send(b"\x7f"),
        Key::Named(NamedKey::Tab) => sink.send(b"\t"),
        Key::Named(NamedKey::Escape) => sink.send(b"\x1b"),
        Key::Named(NamedKey::ArrowUp) => sink.send(b"\x1b[A"),
        Key::Named(NamedKey::ArrowDown) => sink.send(b"\x1b[B"),
        Key::Named(NamedKey::ArrowRight) => sink.send(b"\x1b[C"),
        Key::Named(NamedKey::ArrowLeft) => sink.send(b"\x1b[D"),
        _ => {}
    }
}

/// Maps a HID keyboard usage to its Linux evdev key code.
///
/// Mirrors Linux `hid_keyboard[]` including modifier usages `0xe0..=0xe7`.
fn hid_usage_to_linux_key(usage: u8) -> Option<u16> {
    let code = HID_USAGE_TO_LINUX_KEYCODE[usage as usize];
    (code != 0).then_some(code)
}

fn hid_linux_key_bits() -> [u8; 0x300usize.div_ceil(8)] {
    let mut bits = [0u8; 0x300usize.div_ceil(8)];
    for usage in 0..=u8::MAX {
        if let Some(code) = hid_usage_to_linux_key(usage) {
            let code = usize::from(code);
            if code < 0x300 {
                bits[code / 8] |= 1 << (code % 8);
            }
        }
    }
    bits
}

#[rustfmt::skip]
const HID_USAGE_TO_LINUX_KEYCODE: [u16; 256] = [
      0,   0,   0,   0,  30,  48,  46,  32,  18,  33,  34,  35,  23,  36,  37,  38,
     50,  49,  24,  25,  16,  19,  31,  20,  22,  47,  17,  45,  21,  44,   2,   3,
      4,   5,   6,   7,   8,   9,  10,  11,  28,   1,  14,  15,  57,  12,  13,  26,
     27,  43,  43,  39,  40,  41,  51,  52,  53,  58,  59,  60,  61,  62,  63,  64,
     65,  66,  67,  68,  87,  88,  99,  70, 119, 110, 102, 104, 111, 107, 109, 106,
    105, 108, 103,  69,  98,  55,  74,  78,  96,  79,  80,  81,  75,  76,  77,  71,
     72,  73,  82,  83,  86, 127, 116, 117, 183, 184, 185, 186, 187, 188, 189, 190,
    191, 192, 193, 194, 134, 138, 130, 132, 128, 129, 131, 137, 133, 135, 136, 113,
    115, 114,   0,   0,   0, 121,   0,  89,  93, 124,  92,  94,  95,   0,   0,   0,
    122, 123,  90,  91,  85,   0,   0,   0,   0,   0,   0,   0, 111,   0,   0,   0,
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
      0,   0,   0,   0,   0,   0, 179, 180,   0,   0,   0,   0,   0,   0,   0,   0,
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
      0,   0,   0,   0,   0,   0,   0,   0, 111,   0,   0,   0,   0,   0,   0,   0,
     29,  42,  56, 125,  97,  54, 100, 126, 164, 166, 165, 163, 161, 115, 114, 113,
    150, 158, 159, 128, 136, 177, 178, 176, 142, 152, 173, 140,   0,   0,   0,   0,
];
