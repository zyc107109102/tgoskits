use alloc::{format, vec::Vec};

use fdt_edit::{PciRange, PciSpace, RegFixed};
use mmio_api::{MmioAddr, MmioRaw};
use rdrive::{probe::OnProbeError, register::FdtInfo};
use win2030_pcie::HostConfig;

pub(super) struct HostResources {
    pub dbi: RegFixed,
    pub config: RegFixed,
    pub mgmt: RegFixed,
    pub host: HostConfig,
    pub ranges: Vec<PciRange>,
}

impl HostResources {
    pub fn parse(info: &FdtInfo<'_>) -> Result<Self, OnProbeError> {
        let fdt_edit::NodeType::Pci(node) = info.node else {
            return Err(OnProbeError::NotMatch);
        };
        let raw = info.node.as_node();
        let regs = node.regs();
        let names = raw
            .get_property("reg-names")
            .ok_or_else(|| OnProbeError::other("Win2030 PCIe host has no reg-names"))?;
        let named_reg = |name: &str| {
            let index = names.as_str_iter().position(|item| item == name);
            index
                .and_then(|index| regs.get(index))
                .copied()
                .ok_or_else(|| OnProbeError::other(format!("Win2030 PCIe host has no {name} reg")))
        };
        let dbi = named_reg("dbi")?;
        let config = named_reg("config")?;
        let mgmt = named_reg("mgmt")?;
        let buses = raw
            .get_property("bus-range")
            .ok_or_else(|| OnProbeError::other("Win2030 PCIe host has no bus-range"))?;
        let mut cells = buses.get_u32_iter();
        let bus_start = cells.next().and_then(|value| u8::try_from(value).ok());
        let bus_end = cells.next().and_then(|value| u8::try_from(value).ok());
        let (Some(bus_start), Some(bus_end), None) = (bus_start, bus_end, cells.next()) else {
            return Err(OnProbeError::other("invalid Win2030 PCIe bus-range"));
        };
        if bus_start >= bus_end {
            return Err(OnProbeError::other(
                "Win2030 PCIe bus-range has no child bus",
            ));
        }
        let lanes = raw
            .get_property("num-lanes")
            .and_then(|property| property.get_u32())
            .and_then(|lanes| u8::try_from(lanes).ok())
            .ok_or_else(|| OnProbeError::other("invalid Win2030 PCIe num-lanes"))?;
        let ranges = node
            .ranges()
            .ok_or_else(|| OnProbeError::other("missing or invalid Win2030 PCIe ranges"))?;
        if !ranges
            .iter()
            .any(|range| matches!(range.space, PciSpace::Memory32 | PciSpace::Memory64))
        {
            return Err(OnProbeError::other(
                "Win2030 PCIe host has no memory aperture",
            ));
        }
        for range in &ranges {
            if matches!(range.space, PciSpace::IO) {
                continue;
            }
            // The shared BAR allocator currently exposes CPU addresses as PCI addresses.
            if range.cpu_address != range.bus_address {
                return Err(OnProbeError::Unsupported(
                    "non-identity Win2030 PCIe BAR windows are not supported",
                ));
            }
            if range.size == 0 || range.cpu_address.checked_add(range.size - 1).is_none() {
                return Err(OnProbeError::other("invalid Win2030 PCIe memory aperture"));
            }
            if matches!(range.space, PciSpace::Memory32)
                && (u32::try_from(range.cpu_address).is_err()
                    || u32::try_from(range.size).is_err()
                    || range.cpu_address + range.size - 1 > u64::from(u32::MAX))
            {
                return Err(OnProbeError::other(
                    "Win2030 PCIe Memory32 aperture exceeds 32 bits",
                ));
            }
        }
        Ok(Self {
            dbi,
            config,
            mgmt,
            host: HostConfig {
                config_phys: config.address,
                bus_start,
                bus_end,
                lanes,
            },
            ranges,
        })
    }
}

pub(super) fn map_registers(reg: RegFixed) -> Result<MmioRaw, OnProbeError> {
    let address = usize::try_from(reg.address)
        .map_err(|_| OnProbeError::other("Win2030 PCIe register address exceeds usize"))?;
    let size = reg
        .size
        .and_then(|size| usize::try_from(size).ok())
        .filter(|size| *size != 0 && address.checked_add(*size).is_some())
        .ok_or_else(|| OnProbeError::other("invalid Win2030 PCIe register size"))?;
    let virt = crate::mmio::iomap(address, size)?;
    // SAFETY: iomap provides a kernel-lifetime Device mapping for the complete
    // FDT resource. The host owns these mappings after registration.
    Ok(unsafe { MmioRaw::new(MmioAddr::from(reg.address), virt, size) })
}
