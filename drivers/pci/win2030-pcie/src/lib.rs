#![no_std]

mod atu;
mod config;

pub use atu::{IatuMode, OutboundWindow};
use log::debug;
pub use mmio_api::MmioRaw;
use rdif_pcie::{DriverGeneric, Interface, PciAddress};
use thiserror::Error;

const PCIEMGMT_CTRL0: usize = 0x000;
const PCIEMGMT_STATUS0: usize = 0x100;
const PCIEMGMT_DEVICE_TYPE_MASK: u32 = 0x0f;
const PCIEMGMT_DEVICE_TYPE_RC: u32 = 0x04;
const PCIEMGMT_APP_HOLD_PHY_RST: u32 = 1 << 6;
const PCIEMGMT_APP_LTSSM_ENABLE: u32 = 1 << 5;
const PCIEMGMT_PM_SEL_AUX_CLK: u32 = 1 << 16;
const PCIEMGMT_LTSSM_STATE_MASK: u32 = 0x3f;
const PCIEMGMT_LTSSM_L0: u32 = 0x11;
const PCIEMGMT_LTSSM_L0S: u32 = 0x12;
const PCIEMGMT_LTSSM_L1: u32 = 0x14;

const DBI_VERSION_NUMBER: usize = 0x8f8;
const DBI_IATU_VIEWPORT: usize = 0x900;
const DBI_MISC_CONTROL_1: usize = 0x8bc;
const DBI_RO_WR_EN: u32 = 1;
const DWC_VERSION_460A: u32 = 0x3436_302a;
const CFG_SPACE_SIZE: usize = 0x1000;

const AUX_CLOCK_WAIT_RETRIES: usize = 50;
const AUX_CLOCK_WAIT_MS: u64 = 2;
const LINK_WAIT_RETRIES: usize = 100;
const LINK_WAIT_US: u64 = 10_000;

/// The mapped register block named in a constructor error.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MmioRegion {
    Dbi,
    Config,
    Management,
}

/// Parameters supplied by platform discovery; no board physical addresses are built in.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HostConfig {
    /// Physical base of the mapped downstream configuration aperture.
    pub config_phys: u64,
    /// First bus number from the platform's PCI bus range.
    pub bus_start: u8,
    /// Last bus number from the platform's PCI bus range, inclusive.
    pub bus_end: u8,
    /// Number of lanes wired to this host controller.
    pub lanes: u8,
}

/// Result of an explicit controller initialization or firmware-link adoption.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct LinkReport {
    /// Whether the FML management status reports the PCIe link-up state.
    pub link_up: bool,
    /// True only when the existing link was adopted rather than started here.
    pub firmware_trained: bool,
    /// Snapshot of the FML management status register.
    pub mgmt_status: u32,
    /// Detected DesignWare iATU register layout.
    pub iatu_mode: IatuMode,
}

/// Failures while validating resources or controlling the Win2030 host.
#[derive(Clone, Copy, Debug, Error, Eq, PartialEq)]
pub enum Error {
    #[error("invalid PCI bus range {start:#x}..={end:#x}")]
    InvalidBusRange { start: u8, end: u8 },
    #[error("Win2030 host requires four PCIe lanes, got {lanes}")]
    UnsupportedLaneCount { lanes: u8 },
    #[error("{region:?} MMIO block has {actual:#x} bytes; at least {minimum:#x} are required")]
    MmioRegionTooSmall {
        region: MmioRegion,
        actual: usize,
        minimum: usize,
    },
    #[error("{region:?} MMIO block is not four-byte aligned")]
    MisalignedMmioRegion { region: MmioRegion },
    #[error(
        "configuration aperture physical base mismatch: configured {configured:#x}, mapped \
         {mapped:#x}"
    )]
    ConfigPhysicalBaseMismatch { configured: u64, mapped: u64 },
    #[error("DesignWare iATU layout {mode:?} is not covered by the DBI mapping")]
    IatuLayoutUnavailable { mode: IatuMode },
    #[error("management block is not configured for root-complex mode (CTRL0={control:#x})")]
    NotRootComplex { control: u32 },
    #[error("FML auxiliary clock is not ready (STATUS0={status:#x})")]
    AuxClockUnavailable { status: u32 },
    #[error("timed out waiting for the FML auxiliary clock (STATUS0={status:#x})")]
    AuxClockTimeout { status: u32 },
    #[error("PCIe link is down (STATUS0={status:#x})")]
    LinkDown { status: u32 },
    #[error("timed out waiting for PCIe link-up (STATUS0={status:#x})")]
    LinkTimeout { status: u32 },
    #[error("iATU region {region} is reserved or outside the mapped register aperture")]
    InvalidIatuRegion { region: u8 },
    #[error("invalid memory window cpu={cpu_base:#x}, pci={pci_base:#x}, size={size:#x}")]
    InvalidMemoryWindow {
        cpu_base: u64,
        pci_base: u64,
        size: u64,
    },
    #[error("DWC version {version:#010x} does not provide 64-bit iATU limit support")]
    Unsupported64BitIatuWindow { version: u32 },
    #[error("iATU region {region} did not enable")]
    IatuEnableTimeout { region: u8 },
}

/// Delay provider used only by explicit host initialization and link polling.
pub trait Delay {
    fn delay_us(&self, us: u64);
    fn delay_ms(&self, ms: u64);
}

/// Win2030 DesignWare PCIe root-complex controller.
///
/// The host owns its MMIO views; their mappings must remain valid for this
/// controller's lifetime. Calls that program downstream configuration cycles and
/// outbound windows require exclusive access to the controller.
pub struct Win2030PcieHost {
    dbi: MmioRaw,
    cfg: MmioRaw,
    mgmt: MmioRaw,
    config: HostConfig,
    iatu_mode: IatuMode,
    dwc_version: u32,
}

/// Win2030 host resources validated without touching the DBI block.
///
/// Use this staged path when platform power or PERST sequencing must complete
/// before the host can safely access DBI registers.
pub struct Win2030PcieHostBootstrap {
    dbi: MmioRaw,
    cfg: MmioRaw,
    mgmt: MmioRaw,
    config: HostConfig,
}

/// Bootstrap state after Root Complex mode is selected in the management block.
pub struct Win2030PcieHostRootComplexPrepared {
    dbi: MmioRaw,
    cfg: MmioRaw,
    mgmt: MmioRaw,
    config: HostConfig,
}

impl Win2030PcieHostBootstrap {
    /// Validates mapped host resources without reading the DBI block.
    ///
    /// The caller may select Root Complex mode and complete platform PERST
    /// sequencing before consuming the bootstrap with
    /// [`Win2030PcieHostRootComplexPrepared::initialize_after_perst`].
    pub fn new(
        dbi: MmioRaw,
        cfg: MmioRaw,
        mgmt: MmioRaw,
        config: HostConfig,
    ) -> Result<Self, Error> {
        validate_host_resources(&dbi, &cfg, &mgmt, config)?;
        Ok(Self {
            dbi,
            cfg,
            mgmt,
            config,
        })
    }

    /// Selects Root Complex mode without accessing DBI registers.
    pub fn prepare_root_complex(self) -> Win2030PcieHostRootComplexPrepared {
        prepare_root_complex(&self.mgmt);
        Win2030PcieHostRootComplexPrepared {
            dbi: self.dbi,
            cfg: self.cfg,
            mgmt: self.mgmt,
            config: self.config,
        }
    }
}

impl Win2030PcieHostRootComplexPrepared {
    /// Detects DBI layout/version and initializes the host after external PERST release.
    pub fn initialize_after_perst(
        self,
        delay: &dyn Delay,
    ) -> Result<(Win2030PcieHost, LinkReport), Error> {
        let mut host = Win2030PcieHost::new(self.dbi, self.cfg, self.mgmt, self.config)?;
        let report = host.initialize_after_root_complex(delay)?;
        Ok((host, report))
    }
}

impl Win2030PcieHost {
    /// Creates a host controller from already mapped DBI, configuration, and management blocks.
    ///
    /// Power, bus clocks and register resets must already permit DBI/management
    /// accesses here: construction reads the iATU layout and controller version.
    /// The platform keeps the mappings valid and prepares endpoint power, PERST
    /// and the TBU before calling [`Self::initialize`].
    pub fn new(
        dbi: MmioRaw,
        cfg: MmioRaw,
        mgmt: MmioRaw,
        config: HostConfig,
    ) -> Result<Self, Error> {
        validate_host_resources(&dbi, &cfg, &mgmt, config)?;
        let (iatu_mode, dwc_version) = probe_dbi_registers(&dbi)?;
        Ok(Self {
            dbi,
            cfg,
            mgmt,
            config,
            iatu_mode,
            dwc_version,
        })
    }

    /// Starts the root complex after the platform has prepared all external resources.
    ///
    /// This method selects RC mode, releases the controller's internal PHY reset, waits for
    /// the auxiliary-clock status, configures the root bridge, enables LTSSM, and waits for
    /// the FML link-up status. It does not enable clocks, sequence external resets or PERST,
    /// power the endpoint, or configure the TBU. On a timeout the controller may remain in
    /// RC mode with LTSSM enabled; the platform must reset it before retrying.
    /// Selects Root Complex mode before the endpoint's PERST sequence.
    pub fn prepare_root_complex(&mut self) {
        prepare_root_complex(&self.mgmt);
    }

    pub fn initialize(&mut self, delay: &dyn Delay) -> Result<LinkReport, Error> {
        self.prepare_root_complex();
        self.initialize_after_root_complex(delay)
    }

    fn initialize_after_root_complex(&mut self, delay: &dyn Delay) -> Result<LinkReport, Error> {
        let control = self.read_mgmt(PCIEMGMT_CTRL0) & !PCIEMGMT_APP_HOLD_PHY_RST;
        self.write_mgmt(PCIEMGMT_CTRL0, control);
        self.wait_for_aux_clock(delay)?;

        config::configure_root_bridge(self);

        let control = self.read_mgmt(PCIEMGMT_CTRL0) | PCIEMGMT_APP_LTSSM_ENABLE;
        self.write_mgmt(PCIEMGMT_CTRL0, control);
        self.wait_for_link(delay)?;
        Ok(self.link_report(false))
    }

    /// Adopts an already trained firmware link without resetting or starting the controller.
    ///
    /// It validates RC mode, auxiliary-clock readiness, and the FML link-up state, then writes
    /// only the root bridge bus-number register so RDIF's logical root bus 0 maps to the
    /// platform's configured `bus_start`. It does not perform a cold-start fallback.
    pub fn adopt_firmware_link(&mut self) -> Result<LinkReport, Error> {
        let control = self.read_mgmt(PCIEMGMT_CTRL0);
        if control & PCIEMGMT_DEVICE_TYPE_MASK != PCIEMGMT_DEVICE_TYPE_RC {
            return Err(Error::NotRootComplex { control });
        }

        let status = self.read_mgmt(PCIEMGMT_STATUS0);
        if status & PCIEMGMT_PM_SEL_AUX_CLK != 0 {
            return Err(Error::AuxClockUnavailable { status });
        }
        if !Self::is_link_up(status) {
            return Err(Error::LinkDown { status });
        }

        config::configure_root_bus_numbers(self);
        Ok(self.link_report(true))
    }

    /// Programs an outbound memory window before endpoint DMA is enabled.
    /// The window must respect the controller's address granularity. Region 0 is
    /// reserved for PCI configuration cycles. Older cores cannot map windows
    /// crossing a 4 GiB boundary. A failed setup may leave this region disabled.
    pub fn program_memory_window(
        &mut self,
        region: u8,
        window: OutboundWindow,
    ) -> Result<(), Error> {
        atu::program_memory_window(self, region, window)
    }

    /// Returns the detected DesignWare iATU register layout.
    pub fn iatu_mode(&self) -> IatuMode {
        self.iatu_mode
    }

    /// Returns whether the FML management block currently reports link-up.
    pub fn link_up(&self) -> bool {
        Self::is_link_up(self.read_mgmt(PCIEMGMT_STATUS0))
    }

    fn wait_for_aux_clock(&self, delay: &dyn Delay) -> Result<(), Error> {
        for _ in 0..AUX_CLOCK_WAIT_RETRIES {
            let status = self.read_mgmt(PCIEMGMT_STATUS0);
            if status & PCIEMGMT_PM_SEL_AUX_CLK == 0 {
                return Ok(());
            }
            delay.delay_ms(AUX_CLOCK_WAIT_MS);
        }

        let status = self.read_mgmt(PCIEMGMT_STATUS0);
        if status & PCIEMGMT_PM_SEL_AUX_CLK == 0 {
            Ok(())
        } else {
            Err(Error::AuxClockTimeout { status })
        }
    }

    fn wait_for_link(&self, delay: &dyn Delay) -> Result<(), Error> {
        for _ in 0..LINK_WAIT_RETRIES {
            let status = self.read_mgmt(PCIEMGMT_STATUS0);
            if Self::is_link_up(status) {
                return Ok(());
            }
            delay.delay_us(LINK_WAIT_US);
        }

        let status = self.read_mgmt(PCIEMGMT_STATUS0);
        if Self::is_link_up(status) {
            Ok(())
        } else {
            Err(Error::LinkTimeout { status })
        }
    }

    fn link_report(&self, firmware_trained: bool) -> LinkReport {
        let mgmt_status = self.read_mgmt(PCIEMGMT_STATUS0);
        LinkReport {
            link_up: Self::is_link_up(mgmt_status),
            firmware_trained,
            mgmt_status,
            iatu_mode: self.iatu_mode,
        }
    }

    fn is_link_up(status: u32) -> bool {
        matches!(
            (status >> 2) & PCIEMGMT_LTSSM_STATE_MASK,
            PCIEMGMT_LTSSM_L0 | PCIEMGMT_LTSSM_L0S | PCIEMGMT_LTSSM_L1
        )
    }

    fn supports_upper_limit(&self) -> bool {
        let version = self.dwc_version.to_be_bytes();
        version[..3].iter().all(u8::is_ascii_digit)
            && version[3] == b'*'
            && self.dwc_version >= DWC_VERSION_460A
    }

    fn read_mgmt(&self, offset: usize) -> u32 {
        self.mgmt.read::<u32>(offset)
    }

    fn write_mgmt(&self, offset: usize, value: u32) {
        self.mgmt.write::<u32>(offset, value);
    }
}

fn validate_host_resources(
    dbi: &MmioRaw,
    cfg: &MmioRaw,
    mgmt: &MmioRaw,
    config: HostConfig,
) -> Result<(), Error> {
    if config.bus_start >= config.bus_end {
        return Err(Error::InvalidBusRange {
            start: config.bus_start,
            end: config.bus_end,
        });
    }
    if config.lanes != 4 {
        return Err(Error::UnsupportedLaneCount {
            lanes: config.lanes,
        });
    }

    validate_mmio(dbi, MmioRegion::Dbi, CFG_SPACE_SIZE)?;
    validate_mmio(cfg, MmioRegion::Config, CFG_SPACE_SIZE)?;
    validate_mmio(mgmt, MmioRegion::Management, PCIEMGMT_STATUS0 + 4)?;

    let mapped_cfg_phys = cfg.phys_addr().as_usize() as u64;
    if mapped_cfg_phys != config.config_phys {
        return Err(Error::ConfigPhysicalBaseMismatch {
            configured: config.config_phys,
            mapped: mapped_cfg_phys,
        });
    }

    Ok(())
}

fn probe_dbi_registers(dbi: &MmioRaw) -> Result<(IatuMode, u32), Error> {
    let dbi_phys = dbi.phys_addr().as_usize();
    debug!("Win2030 PCIe DBI {dbi_phys:#x}: read iATU viewport at {DBI_IATU_VIEWPORT:#x}");
    let viewport_value = dbi.read::<u32>(DBI_IATU_VIEWPORT);
    debug!("Win2030 PCIe DBI {dbi_phys:#x}: iATU viewport={viewport_value:#x}");
    let iatu_mode = if viewport_value == u32::MAX {
        IatuMode::Unroll
    } else {
        IatuMode::Viewport
    };
    let required_dbi_size = match iatu_mode {
        IatuMode::Unroll => {
            atu::DEFAULT_DBI_ATU_OFFSET + atu::PCIE_ATU_UPPER_LIMIT + core::mem::size_of::<u32>()
        }
        IatuMode::Viewport => {
            atu::PCIE_ATU_VIEWPORT_BASE + atu::PCIE_ATU_UPPER_LIMIT + core::mem::size_of::<u32>()
        }
    };
    if dbi.size() < required_dbi_size {
        return Err(Error::IatuLayoutUnavailable { mode: iatu_mode });
    }

    debug!("Win2030 PCIe DBI {dbi_phys:#x}: read controller version at {DBI_VERSION_NUMBER:#x}");
    let dwc_version = dbi.read::<u32>(DBI_VERSION_NUMBER);
    debug!("Win2030 PCIe DBI {dbi_phys:#x}: controller version={dwc_version:#x}");
    Ok((iatu_mode, dwc_version))
}

fn prepare_root_complex(mgmt: &MmioRaw) {
    let control = mgmt.read::<u32>(PCIEMGMT_CTRL0);
    let control = (control & !PCIEMGMT_DEVICE_TYPE_MASK) | PCIEMGMT_DEVICE_TYPE_RC;
    mgmt.write::<u32>(PCIEMGMT_CTRL0, control);
}

impl DriverGeneric for Win2030PcieHost {
    fn name(&self) -> &str {
        "Win2030 DesignWare PCIe host"
    }
}

impl Interface for Win2030PcieHost {
    fn read(&mut self, address: PciAddress, offset: u16) -> u32 {
        config::read_config32(self, address, offset).unwrap_or(u32::MAX)
    }

    fn write(&mut self, address: PciAddress, offset: u16, value: u32) {
        config::write_config32(self, address, offset, value);
    }
}

fn validate_mmio(mmio: &MmioRaw, region: MmioRegion, minimum: usize) -> Result<(), Error> {
    if mmio.size() < minimum {
        return Err(Error::MmioRegionTooSmall {
            region,
            actual: mmio.size(),
            minimum,
        });
    }
    if mmio.as_ptr() as usize & 3 != 0 || mmio.phys_addr().as_usize() & 3 != 0 {
        return Err(Error::MisalignedMmioRegion { region });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::Win2030PcieHost;

    #[test]
    fn accepts_operational_ltssm_states() {
        for state in [0x11, 0x12, 0x14] {
            assert!(Win2030PcieHost::is_link_up((state << 2) | 0x03));
        }
    }

    #[test]
    fn rejects_non_operational_ltssm_states() {
        for state in [0x00, 0x01, 0x10, 0x13, 0x15, 0x3f] {
            assert!(!Win2030PcieHost::is_link_up(state << 2));
        }
    }
}
