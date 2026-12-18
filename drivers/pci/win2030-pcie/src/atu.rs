use crate::{Error, Win2030PcieHost};

pub(crate) const DEFAULT_DBI_ATU_OFFSET: usize = 0x300000;
const PCIE_ATU_VIEWPORT: usize = 0x900;
pub(crate) const PCIE_ATU_VIEWPORT_BASE: usize = 0x904;
const PCIE_ATU_REGION_STRIDE: usize = 0x200;
const PCIE_ATU_CTRL1: usize = 0x00;
const PCIE_ATU_CTRL2: usize = 0x04;
const PCIE_ATU_LOWER_BASE: usize = 0x08;
const PCIE_ATU_UPPER_BASE: usize = 0x0c;
const PCIE_ATU_LIMIT: usize = 0x10;
const PCIE_ATU_LOWER_TARGET: usize = 0x14;
const PCIE_ATU_UPPER_TARGET: usize = 0x18;
pub(crate) const PCIE_ATU_UPPER_LIMIT: usize = 0x20;
const PCIE_ATU_ENABLE: u32 = 1 << 31;
const PCIE_ATU_INCREASE_REGION_SIZE: u32 = 1 << 13;
const PCIE_ATU_TYPE_MEM: u32 = 0x0;
const PCIE_ATU_TYPE_CFG0: u32 = 0x4;
const PCIE_ATU_TYPE_CFG1: u32 = 0x5;
const IATU_ENABLE_RETRIES: usize = 10_000;

/// DesignWare's two supported iATU register layouts.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IatuMode {
    Unroll,
    Viewport,
}

/// One outbound memory mapping from CPU physical space to PCI address space.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct OutboundWindow {
    pub cpu_base: u64,
    pub pci_base: u64,
    pub size: u64,
}

pub(crate) fn program_memory_window(
    host: &mut Win2030PcieHost,
    region: u8,
    window: OutboundWindow,
) -> Result<(), Error> {
    if region == 0 {
        return Err(Error::InvalidIatuRegion { region });
    }
    program_outbound(host, region, PCIE_ATU_TYPE_MEM, window)
}

pub(crate) fn program_config_window(
    host: &mut Win2030PcieHost,
    target: u32,
    config0: bool,
) -> Result<(), Error> {
    let kind = if config0 {
        PCIE_ATU_TYPE_CFG0
    } else {
        PCIE_ATU_TYPE_CFG1
    };
    program_outbound(
        host,
        0,
        kind,
        OutboundWindow {
            cpu_base: host.config.config_phys,
            pci_base: u64::from(target),
            size: host.cfg.size() as u64,
        },
    )
}

fn program_outbound(
    host: &mut Win2030PcieHost,
    region: u8,
    kind: u32,
    window: OutboundWindow,
) -> Result<(), Error> {
    let invalid = || Error::InvalidMemoryWindow {
        cpu_base: window.cpu_base,
        pci_base: window.pci_base,
        size: window.size,
    };
    let last = window.size.checked_sub(1).ok_or_else(invalid)?;
    let limit = window.cpu_base.checked_add(last).ok_or_else(invalid)?;
    window.pci_base.checked_add(last).ok_or_else(invalid)?;
    let crosses_4g = window.cpu_base >> 32 != limit >> 32;
    let has_upper_limit = host.supports_upper_limit();
    if crosses_4g && !has_upper_limit {
        return Err(Error::Unsupported64BitIatuWindow {
            version: host.dwc_version,
        });
    }
    let base = match host.iatu_mode {
        IatuMode::Unroll => DEFAULT_DBI_ATU_OFFSET + usize::from(region) * PCIE_ATU_REGION_STRIDE,
        IatuMode::Viewport => PCIE_ATU_VIEWPORT_BASE,
    };
    if base + PCIE_ATU_UPPER_LIMIT + 4 > host.dbi.size() {
        return Err(Error::InvalidIatuRegion { region });
    }
    if host.iatu_mode == IatuMode::Viewport {
        host.dbi.write::<u32>(PCIE_ATU_VIEWPORT, u32::from(region));
        if host.dbi.read::<u32>(PCIE_ATU_VIEWPORT) != u32::from(region) {
            return Err(Error::InvalidIatuRegion { region });
        }
    }
    // Exclusive host access keeps the selected viewport and CFG target stable
    // until the caller completes its configuration-space transaction.
    let write = |offset, value| host.dbi.write::<u32>(base + offset, value);
    write(PCIE_ATU_CTRL2, 0);
    // Hardwired low LIMIT bits describe this core's window granularity.
    write(PCIE_ATU_LIMIT, 0);
    let alignment =
        (u64::from(host.dbi.read::<u32>(base + PCIE_ATU_LIMIT)) + 1).next_power_of_two();
    if !window.cpu_base.is_multiple_of(alignment)
        || !window.pci_base.is_multiple_of(alignment)
        || !window.size.is_multiple_of(alignment)
    {
        return Err(invalid());
    }
    write(PCIE_ATU_LOWER_BASE, window.cpu_base as u32);
    write(PCIE_ATU_UPPER_BASE, (window.cpu_base >> 32) as u32);
    write(PCIE_ATU_LIMIT, limit as u32);
    if has_upper_limit {
        write(PCIE_ATU_UPPER_LIMIT, (limit >> 32) as u32);
    }
    write(PCIE_ATU_LOWER_TARGET, window.pci_base as u32);
    write(PCIE_ATU_UPPER_TARGET, (window.pci_base >> 32) as u32);
    write(
        PCIE_ATU_CTRL1,
        kind | if crosses_4g {
            PCIE_ATU_INCREASE_REGION_SIZE
        } else {
            0
        },
    );
    write(PCIE_ATU_CTRL2, PCIE_ATU_ENABLE);
    for _ in 0..IATU_ENABLE_RETRIES {
        let status = host.dbi.read::<u32>(base + PCIE_ATU_CTRL2);
        if status != u32::MAX && status & PCIE_ATU_ENABLE != 0 {
            return Ok(());
        }
        core::hint::spin_loop();
    }
    write(PCIE_ATU_CTRL2, 0);
    Err(Error::IatuEnableTimeout { region })
}
