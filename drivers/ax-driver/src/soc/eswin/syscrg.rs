use alloc::format;

use eic770x_soc::Eic770xSyscrg;
use log::info;
use mmio_api::{MmioAddr, MmioRaw};
use rdrive::{
    DriverGeneric, KError,
    probe::OnProbeError,
    register::{ProbeFdt, ProbeKind, ProbeLevel, ProbePriority},
};

use super::EicDelay;
use crate::mmio::iomap;

crate::model_register!(
    name: "EIC7700 clock controller",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::CLK,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &["eswin,eic7700-clock"],
        on_probe: probe_clock,
    }],
);

crate::model_register!(
    name: "EIC7700 reset controller",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::CLK,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &["eswin,eic7700-reset"],
        on_probe: probe_reset,
    }],
);

fn probe_clock(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, platform) = probe.into_parts();
    let controller = Eic770xSyscrg::new(map_parent_syscrg(info.node)?)
        .map_err(|error| OnProbeError::other(format!("EIC7700 clock resource: {error}")))?;
    platform.register(rdif_clk::Clk::new(EicClock { controller }));
    info!("EIC7700 PCIe clock provider registered");
    Ok(())
}

fn probe_reset(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, platform) = probe.into_parts();
    let controller = Eic770xSyscrg::new(map_parent_syscrg(info.node)?)
        .map_err(|error| OnProbeError::other(format!("EIC7700 reset resource: {error}")))?;
    platform.register(rdif_reset::Reset::new(EicReset {
        controller,
        delay: EicDelay,
    }));
    info!("EIC7700 PCIe reset provider registered");
    Ok(())
}

struct EicClock {
    controller: Eic770xSyscrg,
}

impl DriverGeneric for EicClock {
    fn name(&self) -> &str {
        "EIC7700 PCIe clock"
    }
}

impl rdif_clk::Interface for EicClock {
    fn perper_enable(&mut self) {}

    fn enable(&mut self, id: rdif_clk::ClockId) -> Result<(), KError> {
        let id = u32::try_from(id.raw()).map_err(|_| KError::InvalidArg { name: "clock_id" })?;
        self.controller
            .set_pcie_clock(id, true)
            .map_err(|_| KError::InvalidArg { name: "clock_id" })
    }

    fn get_rate(&self, _id: rdif_clk::ClockId) -> Result<u64, KError> {
        Err(KError::Unknown(
            "EIC7700 PCIe clock rates are firmware configured",
        ))
    }

    fn set_rate(&mut self, _id: rdif_clk::ClockId, _rate: u64) -> Result<(), KError> {
        Err(KError::Unknown(
            "EIC7700 PCIe clock rates are firmware configured",
        ))
    }
}

struct EicReset {
    controller: Eic770xSyscrg,
    delay: EicDelay,
}

impl DriverGeneric for EicReset {
    fn name(&self) -> &str {
        "EIC7700 PCIe reset"
    }
}

impl rdif_reset::Interface for EicReset {
    fn assert(&mut self, id: rdif_reset::ResetId) -> Result<(), rdif_reset::ResetError> {
        let (bank, bit) = id.cells();
        self.controller
            .set_pcie_reset(bank, bit, true)
            .map_err(|_| rdif_reset::ResetError::InvalidId)
    }

    fn deassert(&mut self, id: rdif_reset::ResetId) -> Result<(), rdif_reset::ResetError> {
        let (bank, bit) = id.cells();
        self.controller
            .set_pcie_reset(bank, bit, false)
            .map_err(|_| rdif_reset::ResetError::InvalidId)
    }

    fn reset(&mut self, id: rdif_reset::ResetId) -> Result<(), rdif_reset::ResetError> {
        let (bank, bit) = id.cells();
        self.controller
            .pulse_pcie_reset(bank, bit, &self.delay)
            .map_err(|_| rdif_reset::ResetError::InvalidId)
    }
}

fn map_parent_syscrg(node: rdrive::probe::fdt::NodeType<'_>) -> Result<MmioRaw, OnProbeError> {
    let parent = node
        .parent()
        .ok_or_else(|| OnProbeError::other(format!("[{}] has no syscrg parent", node.name())))?;
    let reg = parent
        .regs()
        .into_iter()
        .next()
        .ok_or_else(|| OnProbeError::other(format!("[{}] has no syscrg reg", parent.name())))?;
    let address = usize::try_from(reg.address)
        .map_err(|_| OnProbeError::other("EIC7700 syscrg address exceeds usize"))?;
    let size = reg
        .size
        .and_then(|size| usize::try_from(size).ok())
        .filter(|size| *size != 0 && address.checked_add(*size).is_some())
        .ok_or_else(|| OnProbeError::other("invalid EIC7700 syscrg register range"))?;
    let virt = iomap(address, size)?;
    // SAFETY: the register range comes from the active FDT parent node and iomap
    // returns a Device mapping covering the complete syscrg resource.
    Ok(unsafe { MmioRaw::new(MmioAddr::from(reg.address), virt, size) })
}
