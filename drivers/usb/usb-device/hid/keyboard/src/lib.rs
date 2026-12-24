#![no_std]

extern crate alloc;
use alloc::{string::ToString, vec::Vec};

use anyhow::bail;
use crab_usb::{
    EndpointHandle,
    device::{Device, DeviceInfo, InterfaceSession},
    err::USBError,
};
pub use keyboard_types::{Key, Modifiers, NamedKey};
use log::debug;
use usb_if::{
    descriptor::{
        Class, ConfigurationDescriptor, DeviceDescriptor, EndpointType, InterfaceDescriptor,
    },
    endpoint::TransferRequest,
    transfer::Direction,
};

const BOOT_KEYBOARD_REPORT_LEN: usize = 8;
const HID_SUBCLASS_BOOT: u8 = 1;
const HID_PROTOCOL_KEYBOARD: u8 = 1;
const ROLLOVER_USAGE: u8 = 0x01;

const MOD_LEFT_CTRL: u8 = 0x01;
const MOD_LEFT_SHIFT: u8 = 0x02;
const MOD_LEFT_ALT: u8 = 0x04;
const MOD_LEFT_GUI: u8 = 0x08;
const MOD_RIGHT_CTRL: u8 = 0x10;
const MOD_RIGHT_SHIFT: u8 = 0x20;
const MOD_RIGHT_ALT: u8 = 0x40;
const MOD_RIGHT_GUI: u8 = 0x80;

/// Keyboard input event with the modifiers active for that transition.
///
/// `Key::Character` values carry the unshifted US-layout glyph; callers that
/// need the shifted glyph can use [`KeyEvent::shifted_character`].
#[derive(Debug, Clone, PartialEq)]
pub enum KeyEvent {
    /// A key was pressed.
    KeyDown { key: Key, modifiers: Modifiers },
    /// A key was released.
    KeyUp { key: Key, modifiers: Modifiers },
}

impl KeyEvent {
    /// Returns the shifted US-layout character for this event's key.
    ///
    /// Character keys carry the unshifted glyph, so a caller translating a
    /// press to terminal input can use this helper when `SHIFT` is active.
    /// Returns `None` for named keys and non-single-character keys.
    pub fn shifted_character(&self) -> Option<char> {
        let key = match self {
            Self::KeyDown { key, .. } | Self::KeyUp { key, .. } => key,
        };
        let Key::Character(text) = key else {
            return None;
        };
        let mut chars = text.chars();
        let plain = chars.next()?;
        if chars.next().is_some() {
            return None;
        }
        shifted_us_char(plain)
    }
}

/// Tracks the previous valid USB HID boot keyboard report.
///
/// A report is eight bytes: modifier bitmap, reserved byte, and six key usage
/// slots. Short reports and key rollover reports are ignored without replacing
/// the stored state, so held keys are not replayed when valid input resumes.
#[derive(Debug, Clone, Default)]
pub struct KeyboardState {
    previous_report: [u8; BOOT_KEYBOARD_REPORT_LEN],
}

impl KeyboardState {
    /// Parses one report and returns newly pressed and released keys.
    ///
    /// Reports shorter than eight bytes and reports containing the rollover
    /// usage are ignored without changing state. Repeated usage codes within a
    /// report produce a single event. Press events carry the current report's
    /// modifiers and release events carry the previous report's modifiers.
    pub fn parse_report(&mut self, report: &[u8]) -> Vec<KeyEvent> {
        self.parse_report_with_usages(report, |_, _| {})
    }

    /// Parses one report and reports raw HID usage transitions through `emit`.
    ///
    /// `emit` is called with each changed usage and whether it is now pressed.
    /// Modifier key changes (`0xe0..=0xe7`) are reported first, in usage order,
    /// followed by ordinary key presses and releases. Short reports, rollover
    /// reports, and repeated usage codes within a report produce neither events
    /// nor callbacks.
    pub fn parse_report_with_usages(
        &mut self,
        report: &[u8],
        mut emit: impl FnMut(u8, bool),
    ) -> Vec<KeyEvent> {
        let Some(report) = report.get(..BOOT_KEYBOARD_REPORT_LEN) else {
            return Vec::new();
        };

        if report[2..].contains(&ROLLOVER_USAGE) {
            return Vec::new();
        }

        let current_modifiers = parse_modifiers(report[0]);
        let previous_modifiers = parse_modifiers(self.previous_report[0]);

        if current_modifiers != previous_modifiers {
            debug!("Modifier change: {previous_modifiers:?} -> {current_modifiers:?}");
        }

        for bit in 0..8 {
            let mask = 1 << bit;
            let pressed = report[0] & mask != 0;
            if pressed != (self.previous_report[0] & mask != 0) {
                emit(0xe0 + bit, pressed);
            }
        }

        let mut events = Vec::new();
        for (index, &scancode) in report[2..].iter().enumerate() {
            if scancode == 0
                || report[2..2 + index].contains(&scancode)
                || self.previous_report[2..].contains(&scancode)
            {
                continue;
            }
            emit(scancode, true);
            if let Some(key) = scancode_to_key(scancode) {
                events.push(KeyEvent::KeyDown {
                    key,
                    modifiers: current_modifiers,
                });
            }
        }

        for (index, &scancode) in self.previous_report[2..].iter().enumerate() {
            if scancode == 0
                || self.previous_report[2..2 + index].contains(&scancode)
                || report[2..].contains(&scancode)
            {
                continue;
            }
            emit(scancode, false);
            if let Some(key) = scancode_to_key(scancode) {
                events.push(KeyEvent::KeyUp {
                    key,
                    modifiers: previous_modifiers,
                });
            }
        }

        self.previous_report.copy_from_slice(report);
        events
    }

    /// Returns the currently pressed keys from the last valid report.
    pub fn pressed_keys(&self) -> Vec<Key> {
        let mut keys = Vec::new();
        for (index, &scancode) in self.previous_report[2..].iter().enumerate() {
            if scancode != 0
                && !self.previous_report[2..2 + index].contains(&scancode)
                && let Some(key) = scancode_to_key(scancode)
            {
                keys.push(key);
            }
        }
        keys
    }

    /// Returns the modifier state from the last valid report.
    pub fn modifiers(&self) -> Modifiers {
        parse_modifiers(self.previous_report[0])
    }
}

/// Boot keyboard interface and interrupt-IN endpoint selected from descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootKeyboardEndpoint {
    pub interface: u8,
    pub alternate_setting: u8,
    pub endpoint: u8,
}

/// Finds the HID boot keyboard interrupt-IN endpoint in the first configuration.
///
/// The blob starts with an 18-byte device descriptor followed by configuration
/// descriptors. Only the first configuration is active by default, so other
/// configurations are not considered. Interfaces and alternate settings within
/// that configuration are scanned in descriptor order.
pub fn probe_boot_keyboard(descriptor_blob: &[u8]) -> Option<BootKeyboardEndpoint> {
    let configuration_data = descriptor_blob.get(DeviceDescriptor::LEN..)?;
    let configuration = ConfigurationDescriptor::parse(configuration_data)?;
    find_boot_keyboard_endpoint(&configuration)
}

pub struct KeyBoard {
    _device: Device,
    _interface_session: InterfaceSession,
    endpoint: EndpointHandle,
    state: KeyboardState,
}

impl KeyBoard {
    /// Checks whether the device exposes a HID boot keyboard interface.
    pub fn check(info: &DeviceInfo) -> bool {
        info.configurations()
            .first()
            .and_then(find_boot_keyboard_endpoint)
            .is_some()
    }

    /// Creates a keyboard instance from an opened USB device.
    pub async fn new(mut device: Device) -> Result<Self, USBError> {
        for config in device.configurations() {
            debug!("Configuration: {config:?}");
        }

        let endpoint = {
            let configuration = device.configurations().first().ok_or(USBError::NotFound)?;
            find_boot_keyboard_endpoint(configuration).ok_or(USBError::NotFound)?
        };
        let interface_number = endpoint.interface;
        let alternate_setting = endpoint.alternate_setting;
        let endpoint_address = endpoint.endpoint;

        debug!(
            "Using interface: {interface_number}, alt: {alternate_setting}, endpoint: \
             {endpoint_address:#x}"
        );

        let interface_session = device
            .claim_interface(interface_number, alternate_setting)
            .await?;
        let endpoint = interface_session.endpoint(endpoint_address)?;

        Ok(Self {
            _device: device,
            _interface_session: interface_session,
            endpoint,
            state: KeyboardState::default(),
        })
    }

    /// Receives one interrupt-IN report and parses keyboard events.
    ///
    /// Zero-length transfers fail; short reports are ignored without changing
    /// keyboard state.
    pub async fn recv_events(&mut self) -> Result<Vec<KeyEvent>, anyhow::Error> {
        let mut buf = [0u8; BOOT_KEYBOARD_REPORT_LEN];
        let n = self
            .endpoint
            .wait(TransferRequest::interrupt_in(&mut buf))
            .await?
            .actual_length;

        if n == 0 {
            bail!("No data received from keyboard");
        }

        Ok(self.state.parse_report(&buf[..n.min(buf.len())]))
    }

    /// Returns the currently pressed keys from the last valid report.
    pub fn get_pressed_keys(&self) -> Vec<Key> {
        self.state.pressed_keys()
    }

    /// Returns the modifier state from the last valid report.
    pub fn get_modifiers(&self) -> Modifiers {
        self.state.modifiers()
    }
}

fn find_boot_keyboard_endpoint(
    configuration: &ConfigurationDescriptor,
) -> Option<BootKeyboardEndpoint> {
    configuration
        .interfaces
        .iter()
        .flat_map(|interface| &interface.alt_settings)
        .find_map(|alternate| {
            if !is_boot_keyboard_interface(alternate) {
                return None;
            }
            boot_keyboard_endpoint(alternate).map(|endpoint| BootKeyboardEndpoint {
                interface: alternate.interface_number,
                alternate_setting: alternate.alternate_setting,
                endpoint,
            })
        })
}

fn is_boot_keyboard_interface(interface: &InterfaceDescriptor) -> bool {
    matches!(interface.class(), Class::Hid)
        && interface.subclass == HID_SUBCLASS_BOOT
        && interface.protocol == HID_PROTOCOL_KEYBOARD
}

fn boot_keyboard_endpoint(interface: &InterfaceDescriptor) -> Option<u8> {
    interface.endpoints.iter().find_map(|endpoint| {
        (endpoint.transfer_type == EndpointType::Interrupt
            && endpoint.direction == Direction::In
            && (endpoint.address & 0x0f) != 0
            && usize::from(endpoint.max_packet_size) >= BOOT_KEYBOARD_REPORT_LEN)
            .then_some(endpoint.address)
    })
}

/// Maps a USB HID keyboard usage to a `Key`.
fn scancode_to_key(scancode: u8) -> Option<Key> {
    if let Some((plain, _)) = us_layout_chars(scancode) {
        return Some(Key::Character(char::from(plain).to_string()));
    }

    match scancode {
        // Special keys
        0x28 => Some(Key::Named(NamedKey::Enter)),
        0x29 => Some(Key::Named(NamedKey::Escape)),
        0x2A => Some(Key::Named(NamedKey::Backspace)),
        0x2B => Some(Key::Named(NamedKey::Tab)),

        // Function keys
        0x3A => Some(Key::Named(NamedKey::F1)),
        0x3B => Some(Key::Named(NamedKey::F2)),
        0x3C => Some(Key::Named(NamedKey::F3)),
        0x3D => Some(Key::Named(NamedKey::F4)),
        0x3E => Some(Key::Named(NamedKey::F5)),
        0x3F => Some(Key::Named(NamedKey::F6)),
        0x40 => Some(Key::Named(NamedKey::F7)),
        0x41 => Some(Key::Named(NamedKey::F8)),
        0x42 => Some(Key::Named(NamedKey::F9)),
        0x43 => Some(Key::Named(NamedKey::F10)),
        0x44 => Some(Key::Named(NamedKey::F11)),
        0x45 => Some(Key::Named(NamedKey::F12)),

        // Arrow keys
        0x4F => Some(Key::Named(NamedKey::ArrowRight)),
        0x50 => Some(Key::Named(NamedKey::ArrowLeft)),
        0x51 => Some(Key::Named(NamedKey::ArrowDown)),
        0x52 => Some(Key::Named(NamedKey::ArrowUp)),

        // Other common keys
        0x39 => Some(Key::Named(NamedKey::CapsLock)),
        0x46 => Some(Key::Named(NamedKey::PrintScreen)),
        0x47 => Some(Key::Named(NamedKey::ScrollLock)),
        0x48 => Some(Key::Named(NamedKey::Pause)),
        0x49 => Some(Key::Named(NamedKey::Insert)),
        0x4A => Some(Key::Named(NamedKey::Home)),
        0x4B => Some(Key::Named(NamedKey::PageUp)),
        0x4C => Some(Key::Named(NamedKey::Delete)),
        0x4D => Some(Key::Named(NamedKey::End)),
        0x4E => Some(Key::Named(NamedKey::PageDown)),

        _ => None,
    }
}

/// Returns the unshifted and shifted US-layout byte for a printable usage.
fn us_layout_chars(usage: u8) -> Option<(u8, u8)> {
    Some(match usage {
        0x04..=0x1D => {
            let index = usage - 0x04;
            (b'a' + index, b'A' + index)
        }
        0x1E..=0x27 => {
            const PLAIN: [u8; 10] = *b"1234567890";
            const SHIFTED: [u8; 10] = *b"!@#$%^&*()";
            let index = (usage - 0x1E) as usize;
            (PLAIN[index], SHIFTED[index])
        }
        0x2C => (b' ', b' '),
        0x2D => (b'-', b'_'),
        0x2E => (b'=', b'+'),
        0x2F => (b'[', b'{'),
        0x30 => (b']', b'}'),
        0x31 => (b'\\', b'|'),
        0x33 => (b';', b':'),
        0x34 => (b'\'', b'"'),
        0x35 => (b'`', b'~'),
        0x36 => (b',', b'<'),
        0x37 => (b'.', b'>'),
        0x38 => (b'/', b'?'),
        _ => return None,
    })
}

fn shifted_us_char(plain: char) -> Option<char> {
    let plain = u8::try_from(plain).ok()?;
    (0x04..=0x38).find_map(|usage| {
        let (unshifted, shifted) = us_layout_chars(usage)?;
        (unshifted == plain).then_some(char::from(shifted))
    })
}

/// Parses the boot keyboard modifier bitmap.
fn parse_modifiers(modifier_byte: u8) -> Modifiers {
    let mut modifiers = Modifiers::empty();

    if modifier_byte & MOD_LEFT_CTRL != 0 {
        modifiers |= Modifiers::CONTROL;
    }
    if modifier_byte & MOD_LEFT_SHIFT != 0 {
        modifiers |= Modifiers::SHIFT;
    }
    if modifier_byte & MOD_LEFT_ALT != 0 {
        modifiers |= Modifiers::ALT;
    }
    if modifier_byte & MOD_LEFT_GUI != 0 {
        modifiers |= Modifiers::META;
    }
    if modifier_byte & MOD_RIGHT_CTRL != 0 {
        modifiers |= Modifiers::CONTROL;
    }
    if modifier_byte & MOD_RIGHT_SHIFT != 0 {
        modifiers |= Modifiers::SHIFT;
    }
    if modifier_byte & MOD_RIGHT_ALT != 0 {
        modifiers |= Modifiers::ALT;
    }
    if modifier_byte & MOD_RIGHT_GUI != 0 {
        modifiers |= Modifiers::META;
    }

    modifiers
}

#[cfg(test)]
mod tests {
    use alloc::{string::ToString, vec};

    use super::*;

    const CTRL: u8 = 0x01;
    const SHIFT: u8 = 0x02;
    const RIGHT_CTRL: u8 = 0x10;

    fn report(modifiers: u8, keys: [u8; 6]) -> [u8; 8] {
        let mut report = [0; 8];
        report[0] = modifiers;
        report[2..].copy_from_slice(&keys);
        report
    }

    fn character_key(character: &str) -> Key {
        Key::Character(character.to_string())
    }

    fn key_down(key: Key, modifiers: Modifiers) -> KeyEvent {
        KeyEvent::KeyDown { key, modifiers }
    }

    fn key_up(key: Key, modifiers: Modifiers) -> KeyEvent {
        KeyEvent::KeyUp { key, modifiers }
    }

    #[test]
    fn maps_us_layout_characters_and_shifted_characters() {
        let cases = [
            (0x04, "a", 'A'),
            (0x1D, "z", 'Z'),
            (0x1E, "1", '!'),
            (0x27, "0", ')'),
            (0x2C, " ", ' '),
            (0x2D, "-", '_'),
            (0x2E, "=", '+'),
            (0x2F, "[", '{'),
            (0x30, "]", '}'),
            (0x31, "\\", '|'),
            (0x33, ";", ':'),
            (0x34, "'", '"'),
            (0x35, "`", '~'),
            (0x36, ",", '<'),
            (0x37, ".", '>'),
            (0x38, "/", '?'),
        ];

        for (usage, plain, shifted) in cases {
            let mut keyboard = KeyboardState::default();
            let events = keyboard.parse_report(&report(SHIFT, [usage, 0, 0, 0, 0, 0]));
            assert_eq!(
                events,
                vec![key_down(character_key(plain), Modifiers::SHIFT)]
            );
            assert_eq!(events[0].shifted_character(), Some(shifted));
        }

        let mut keyboard = KeyboardState::default();
        let keys = [0x04, 0x1D, 0x1E, 0x27, 0x2C, 0x34];
        let events = keyboard.parse_report(&report(0, keys));
        assert_eq!(
            events,
            vec![
                key_down(character_key("a"), Modifiers::empty()),
                key_down(character_key("z"), Modifiers::empty()),
                key_down(character_key("1"), Modifiers::empty()),
                key_down(character_key("0"), Modifiers::empty()),
                key_down(character_key(" "), Modifiers::empty()),
                key_down(character_key("'"), Modifiers::empty()),
            ]
        );
        let releases = keyboard.parse_report(&report(0, [0; 6]));
        assert_eq!(releases.len(), 6);
        assert!(
            releases
                .iter()
                .all(|event| matches!(event, KeyEvent::KeyUp { .. }))
        );
    }

    #[test]
    fn maps_named_keys() {
        let mut keyboard = KeyboardState::default();
        let events = keyboard.parse_report(&report(0, [0x28, 0x2A, 0x2B, 0x29, 0x52, 0x4F]));

        assert_eq!(
            events,
            vec![
                key_down(Key::Named(NamedKey::Enter), Modifiers::empty()),
                key_down(Key::Named(NamedKey::Backspace), Modifiers::empty()),
                key_down(Key::Named(NamedKey::Tab), Modifiers::empty()),
                key_down(Key::Named(NamedKey::Escape), Modifiers::empty()),
                key_down(Key::Named(NamedKey::ArrowUp), Modifiers::empty()),
                key_down(Key::Named(NamedKey::ArrowRight), Modifiers::empty()),
            ]
        );
        assert!(
            events
                .iter()
                .all(|event| event.shifted_character().is_none())
        );
    }

    #[test]
    fn deduplicates_held_keys_and_applies_current_modifiers() {
        let mut keyboard = KeyboardState::default();

        assert_eq!(
            keyboard.parse_report(&report(SHIFT, [0x04, 0x04, 0, 0, 0, 0])),
            vec![key_down(character_key("a"), Modifiers::SHIFT)]
        );
        assert!(
            keyboard
                .parse_report(&report(SHIFT, [0x04, 0x04, 0, 0, 0, 0]))
                .is_empty()
        );
        assert!(
            keyboard
                .parse_report(&report(0, [0x04, 0x04, 0, 0, 0, 0]))
                .is_empty()
        );
        assert_eq!(
            keyboard.parse_report(&report(0, [0; 6])),
            vec![key_up(character_key("a"), Modifiers::empty())]
        );
        assert_eq!(
            keyboard.parse_report(&report(CTRL, [0x06, 0, 0, 0, 0, 0])),
            vec![key_down(character_key("c"), Modifiers::CONTROL)]
        );
        assert!(
            keyboard
                .parse_report(&report(CTRL, [0x06, 0, 0, 0, 0, 0]))
                .is_empty()
        );
        assert_eq!(
            keyboard.parse_report(&report(0, [0; 6])),
            vec![key_up(character_key("c"), Modifiers::CONTROL)]
        );
        assert_eq!(
            keyboard.parse_report(&report(RIGHT_CTRL, [0x06, 0, 0, 0, 0, 0])),
            vec![key_down(character_key("c"), Modifiers::CONTROL)]
        );
        assert_eq!(
            keyboard.pressed_keys(),
            vec![character_key("c")],
            "pressed keys should reflect the current valid report"
        );
        assert_eq!(keyboard.modifiers(), Modifiers::CONTROL);
    }

    #[test]
    fn ignores_rollover_and_short_reports_without_replaying_held_keys() {
        let mut keyboard = KeyboardState::default();

        assert_eq!(
            keyboard.parse_report(&report(0, [0x04, 0, 0, 0, 0, 0])),
            vec![key_down(character_key("a"), Modifiers::empty())]
        );
        assert!(keyboard.parse_report(&report(0, [0x01; 6])).is_empty());
        assert!(
            keyboard
                .parse_report(&report(0, [0x04, 0, 0, 0, 0, 0])[..4])
                .is_empty()
        );
        assert_eq!(
            keyboard.parse_report(&report(0, [0x04, 0x05, 0, 0, 0, 0])),
            vec![key_down(character_key("b"), Modifiers::empty())]
        );
        assert_eq!(
            keyboard.parse_report(&report(0, [0; 6])),
            vec![
                key_up(character_key("a"), Modifiers::empty()),
                key_up(character_key("b"), Modifiers::empty()),
            ]
        );
    }

    #[test]
    fn reports_raw_usages_with_modifier_changes_first() {
        let mut keyboard = KeyboardState::default();
        let mut usages = Vec::new();

        let events = keyboard.parse_report_with_usages(
            &report(SHIFT, [0x04, 0x04, 0, 0, 0, 0]),
            |usage, pressed| usages.push((usage, pressed)),
        );
        assert_eq!(usages, vec![(0xe1, true), (0x04, true)]);
        assert_eq!(events, vec![key_down(character_key("a"), Modifiers::SHIFT)]);

        usages.clear();
        let events = keyboard.parse_report_with_usages(
            &report(RIGHT_CTRL, [0x04, 0x05, 0, 0, 0, 0]),
            |usage, pressed| usages.push((usage, pressed)),
        );
        assert_eq!(usages, vec![(0xe1, false), (0xe4, true), (0x05, true)]);
        assert_eq!(
            events,
            vec![key_down(character_key("b"), Modifiers::CONTROL)]
        );

        usages.clear();
        assert!(
            keyboard
                .parse_report_with_usages(
                    &report(RIGHT_CTRL, [0x04, 0x05, 0, 0, 0, 0]),
                    |usage, pressed| usages.push((usage, pressed)),
                )
                .is_empty()
        );
        assert!(usages.is_empty());

        assert!(
            keyboard
                .parse_report_with_usages(&report(0, [0x01; 6]), |usage, pressed| {
                    usages.push((usage, pressed));
                })
                .is_empty()
        );
        assert!(
            keyboard
                .parse_report_with_usages(
                    &report(0, [0x04, 0x05, 0, 0, 0, 0])[..4],
                    |usage, pressed| usages.push((usage, pressed)),
                )
                .is_empty()
        );
        assert!(usages.is_empty());

        let events = keyboard.parse_report_with_usages(&report(0, [0; 6]), |usage, pressed| {
            usages.push((usage, pressed))
        });
        assert_eq!(usages, vec![(0xe4, false), (0x04, false), (0x05, false)]);
        assert_eq!(
            events,
            vec![
                key_up(character_key("a"), Modifiers::CONTROL),
                key_up(character_key("b"), Modifiers::CONTROL),
            ]
        );
    }

    fn descriptor_blob(configs: &[Vec<u8>]) -> Vec<u8> {
        let mut blob = vec![
            18,
            0x01,
            0x00,
            0x02,
            0x00,
            0x00,
            0x00,
            64,
            0x34,
            0x12,
            0x78,
            0x56,
            0x00,
            0x01,
            0,
            0,
            0,
            configs.len() as u8,
        ];
        for config in configs {
            blob.extend_from_slice(config);
        }
        blob
    }

    fn config(configuration_value: u8, descriptors: &[Vec<u8>]) -> Vec<u8> {
        let total_len = 9 + descriptors.iter().map(Vec::len).sum::<usize>();
        let mut config = vec![9, 0x02];
        config.extend_from_slice(&(total_len as u16).to_le_bytes());
        config.extend_from_slice(&[1, configuration_value, 0, 0x80, 50]);
        for descriptor in descriptors {
            config.extend_from_slice(descriptor);
        }
        config
    }

    fn interface(
        number: u8,
        alternate_setting: u8,
        subclass: u8,
        protocol: u8,
        endpoints: &[[u8; 7]],
    ) -> Vec<u8> {
        let mut interface = vec![
            9,
            0x04,
            number,
            alternate_setting,
            endpoints.len() as u8,
            0x03,
            subclass,
            protocol,
            0,
        ];
        for endpoint in endpoints {
            interface.extend_from_slice(endpoint);
        }
        interface
    }

    fn endpoint(address: u8, attributes: u8) -> [u8; 7] {
        [7, 0x05, address, attributes, 64, 0, 0]
    }

    #[test]
    fn probe_boot_keyboard_searches_alternates_in_first_configuration() {
        let configuration = config(
            1,
            &[
                interface(1, 0, 1, 1, &[endpoint(0x80, 3), endpoint(0x81, 2)]),
                interface(1, 1, 1, 1, &[endpoint(0x82, 3)]),
            ],
        );
        let blob = descriptor_blob(&[configuration]);

        assert_eq!(
            probe_boot_keyboard(&blob),
            Some(BootKeyboardEndpoint {
                interface: 1,
                alternate_setting: 1,
                endpoint: 0x82,
            })
        );
    }

    #[test]
    fn probe_boot_keyboard_ignores_other_configurations() {
        let first_config = config(1, &[interface(0, 0, 0, 1, &[endpoint(0x81, 3)])]);
        let second_config = config(2, &[interface(1, 0, 1, 1, &[endpoint(0x82, 3)])]);
        let blob = descriptor_blob(&[first_config, second_config]);

        assert_eq!(probe_boot_keyboard(&blob), None);
    }
}
