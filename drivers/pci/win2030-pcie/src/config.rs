use rdif_pcie::PciAddress;

use crate::{Win2030PcieHost, atu};

const PCI_VENDOR_DEVICE_ID: usize = 0x00;
const PCI_COMMAND: usize = 0x04;
const PCI_REVISION_CLASS: usize = 0x08;
const PCI_PRIMARY_BUS: usize = 0x18;
const PCI_COMMAND_IO: u32 = 1 << 0;
const PCI_COMMAND_MEMORY: u32 = 1 << 1;
const PCI_COMMAND_MASTER: u32 = 1 << 2;
const PCI_COMMAND_SERR: u32 = 1 << 8;
const PCI_CLASS_BRIDGE_PCI: u32 = (0x06 << 24) | (0x04 << 16);
const WIN2030_VENDOR_DEVICE_ID: u32 = 0x2030_1fe1;

pub(crate) fn configure_root_bridge(host: &Win2030PcieHost) {
    let control = host.dbi.read::<u32>(super::DBI_MISC_CONTROL_1);
    host.dbi
        .write::<u32>(super::DBI_MISC_CONTROL_1, control | super::DBI_RO_WR_EN);
    host.dbi
        .write::<u32>(PCI_VENDOR_DEVICE_ID, WIN2030_VENDOR_DEVICE_ID);
    let revision = host.dbi.read::<u32>(PCI_REVISION_CLASS) & 0xff;
    host.dbi
        .write::<u32>(PCI_REVISION_CLASS, revision | PCI_CLASS_BRIDGE_PCI);
    configure_root_bus_numbers(host);
    // Do not write back PCI Status: its error bits are write-one-to-clear.
    let command = host.dbi.read::<u32>(PCI_COMMAND) & 0xffff;
    host.dbi.write::<u32>(
        PCI_COMMAND,
        command | PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER | PCI_COMMAND_SERR,
    );
    host.dbi.write::<u32>(super::DBI_MISC_CONTROL_1, control);
}

pub(crate) fn configure_root_bus_numbers(host: &Win2030PcieHost) {
    let current = host.dbi.read::<u32>(PCI_PRIMARY_BUS);
    let buses = u32::from(host.config.bus_start)
        | (u32::from(host.config.bus_start + 1) << 8)
        | (u32::from(host.config.bus_end) << 16);
    host.dbi
        .write::<u32>(PCI_PRIMARY_BUS, (current & 0xff00_0000) | buses);
}

pub(crate) fn read_config32(
    host: &mut Win2030PcieHost,
    address: PciAddress,
    offset: u16,
) -> Option<u32> {
    if !valid_access(host, address, offset) {
        return None;
    }
    if address.bus() == 0 {
        let value = host.dbi.read::<u32>(usize::from(offset));
        return Some(if usize::from(offset) == PCI_PRIMARY_BUS {
            physical_bus_register_to_logical(value, host)
        } else {
            value
        });
    }
    let physical_bus = physical_bus(address.bus(), host)?;
    if !host.link_up() {
        return None;
    }
    atu::program_config_window(
        host,
        config_target(address, physical_bus),
        address.bus() == 1,
    )
    .ok()?;
    Some(host.cfg.read::<u32>(usize::from(offset)))
}

pub(crate) fn write_config32(
    host: &mut Win2030PcieHost,
    address: PciAddress,
    offset: u16,
    value: u32,
) {
    if !valid_access(host, address, offset) {
        return;
    }
    if address.bus() == 0 {
        let value = if usize::from(offset) == PCI_PRIMARY_BUS {
            let Some(value) = logical_bus_register_to_physical(value, host) else {
                return;
            };
            value
        } else {
            value
        };
        host.dbi.write::<u32>(usize::from(offset), value);
        return;
    }
    let Some(physical_bus) = physical_bus(address.bus(), host) else {
        return;
    };
    if host.link_up()
        && atu::program_config_window(
            host,
            config_target(address, physical_bus),
            address.bus() == 1,
        )
        .is_ok()
    {
        host.cfg.write::<u32>(usize::from(offset), value);
    }
}

fn valid_access(host: &Win2030PcieHost, address: PciAddress, offset: u16) -> bool {
    if offset & 3 != 0 || usize::from(offset) >= super::CFG_SPACE_SIZE {
        return false;
    }
    match address.bus() {
        0 => address.device() == 0 && address.function() == 0,
        // A directly attached DesignWare link has only one downstream slot.
        1 => address.device() == 0,
        bus => bus <= host.config.bus_end - host.config.bus_start,
    }
}

fn physical_bus(logical_bus: u8, host: &Win2030PcieHost) -> Option<u8> {
    let bus = host.config.bus_start.checked_add(logical_bus)?;
    (bus <= host.config.bus_end).then_some(bus)
}

fn physical_bus_register_to_logical(value: u32, host: &Win2030PcieHost) -> u32 {
    let translate = |bus: u8| bus.checked_sub(host.config.bus_start).unwrap_or(u8::MAX);
    (value & 0xff00_0000)
        | u32::from(translate(value as u8))
        | (u32::from(translate((value >> 8) as u8)) << 8)
        | (u32::from(translate((value >> 16) as u8)) << 16)
}

fn logical_bus_register_to_physical(value: u32, host: &Win2030PcieHost) -> Option<u32> {
    Some(
        (value & 0xff00_0000)
            | u32::from(physical_bus(value as u8, host)?)
            | (u32::from(physical_bus((value >> 8) as u8, host)?) << 8)
            | (u32::from(physical_bus((value >> 16) as u8, host)?) << 16),
    )
}

fn config_target(address: PciAddress, physical_bus: u8) -> u32 {
    (u32::from(physical_bus) << 24)
        | (u32::from(address.device()) << 19)
        | (u32::from(address.function()) << 16)
}

#[cfg(test)]
mod tests {
    use rdif_pcie::PciAddress;

    use super::config_target;

    #[test]
    fn encodes_cfg_target_fields() {
        let address = PciAddress::new(0, 2, 5, 3);
        assert_eq!(config_target(address, 7), 0x072b_0000);
    }
}
