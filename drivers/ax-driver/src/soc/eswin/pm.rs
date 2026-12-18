use alloc::{format, vec, vec::Vec};

use eic770x_pm::{DomainConfig, DomainDelays, Eic770xPmu};
use fdt_edit::{NodeType, RegFixed};
use log::info;
use mmio_api::{MmioAddr, MmioRaw};
use rdif_power::{Interface as PowerInterface, PowerDomainId, PowerError};
use rdrive::{
    DriverGeneric,
    probe::{OnProbeError, fdt::child_nodes},
    register::{ProbeFdt, ProbeKind, ProbeLevel, ProbePriority},
};

use super::EicDelay;
use crate::mmio::iomap;

crate::model_register!(
    name: "EIC770x Win2030 PCIe power domain",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::CLK,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &["eswin,win2030-pmu-controller"],
        on_probe: probe_pmu,
    }],
);

fn probe_pmu(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, platform) = probe.into_parts();
    let numa_id = property_u32(info.node, "numa-node-id")?;
    let pmu_reg = first_reg(info.node)?;
    let sid_reg = info
        .find_compatible(&["eswin,win2030-scu-sys-con"])
        .into_iter()
        .find(|node| property_u32(*node, "numa-node-id").ok() == Some(numa_id))
        .map(first_reg)
        .transpose()?
        .ok_or_else(|| OnProbeError::other(format!("EIC770x die {numa_id} has no SID syscon")))?;

    let pcie_port = child_nodes(info.node)
        .into_iter()
        .find(|node| {
            node.as_node()
                .compatibles()
                .any(|compatible| compatible == "eswin,win2030-pmu-controller-port")
                && property_u32(*node, "id").ok() == Some(0)
        })
        .ok_or_else(|| OnProbeError::other("Win2030 PMU has no PCIe domain port id 0"))?;
    let domain = DomainConfig {
        id: 0,
        register_offset: property_u32(pcie_port, "reg_base")? as usize,
        always_on: property_u32(pcie_port, "power_status")? == 2,
        delays: DomainDelays {
            power: property_u32_array::<4>(pcie_port, "power_delay")?,
            clock: property_u32_array::<4>(pcie_port, "clock_delay")?,
            reset: property_u32_array::<4>(pcie_port, "reset_delay")?,
            clamp: property_u32_array::<4>(pcie_port, "clamp_delay")?,
        },
        tbuses: property_u32_list(pcie_port, "tbus"),
    };

    let pmu = Eic770xPmu::new(map_reg(pmu_reg)?, map_reg(sid_reg)?, vec![domain])
        .map_err(|error| OnProbeError::other(format!("EIC770x PMU resources: {error}")))?;
    pmu.configure_domains();
    platform.register(rdif_power::Power::new(PowerDriver {
        pmu,
        delay: EicDelay,
    }));
    info!("EIC770x PCIe power provider registered for NUMA node {numa_id}");
    Ok(())
}

struct PowerDriver {
    pmu: Eic770xPmu,
    delay: EicDelay,
}

impl DriverGeneric for PowerDriver {
    fn name(&self) -> &str {
        "EIC770x PCIe PMU"
    }
}

impl PowerInterface for PowerDriver {
    fn power_on(&mut self, id: PowerDomainId) -> Result<(), PowerError> {
        self.pmu
            .power_on(id.raw(), &self.delay)
            .map_err(map_power_error)
    }

    fn power_off(&mut self, id: PowerDomainId) -> Result<(), PowerError> {
        self.pmu
            .power_off(id.raw(), &self.delay)
            .map_err(map_power_error)
    }
}

fn map_power_error(error: eic770x_pm::Error) -> PowerError {
    match error {
        eic770x_pm::Error::UnsupportedDomain(_) | eic770x_pm::Error::UnsupportedTbu(_) => {
            PowerError::InvalidId
        }
        eic770x_pm::Error::TbuTimeout(_) => PowerError::Busy,
        _ => PowerError::Controller,
    }
}

fn property_u32(node: NodeType<'_>, name: &str) -> Result<u32, OnProbeError> {
    node.as_node()
        .get_property(name)
        .and_then(|property| property.get_u32())
        .ok_or_else(|| OnProbeError::other(format!("[{}] has invalid {name}", node.name())))
}

fn property_u32_array<const N: usize>(
    node: NodeType<'_>,
    name: &str,
) -> Result<[u32; N], OnProbeError> {
    let property = node
        .as_node()
        .get_property(name)
        .ok_or_else(|| OnProbeError::other(format!("[{}] has no {name}", node.name())))?;
    let values = property.get_u32_iter().collect::<Vec<_>>();
    values.try_into().map_err(|_| {
        OnProbeError::other(format!("[{}] {name} must contain {N} cells", node.name()))
    })
}

fn property_u32_list(node: NodeType<'_>, name: &str) -> Vec<u32> {
    node.as_node()
        .get_property(name)
        .map(|property| property.get_u32_iter().collect())
        .unwrap_or_default()
}

fn first_reg(node: NodeType<'_>) -> Result<RegFixed, OnProbeError> {
    node.regs()
        .into_iter()
        .next()
        .ok_or_else(|| OnProbeError::other(format!("[{}] has no reg", node.name())))
}

fn map_reg(reg: RegFixed) -> Result<MmioRaw, OnProbeError> {
    let address = usize::try_from(reg.address)
        .map_err(|_| OnProbeError::other("EIC770x MMIO address exceeds usize"))?;
    let size = reg
        .size
        .and_then(|size| usize::try_from(size).ok())
        .filter(|size| *size != 0 && address.checked_add(*size).is_some())
        .ok_or_else(|| OnProbeError::other("invalid EIC770x MMIO region size"))?;
    let virt = iomap(address, size)?;
    // SAFETY: the address and size come from the active FDT resource and iomap
    // returns a kernel-lifetime Device mapping covering the full range.
    Ok(unsafe { MmioRaw::new(MmioAddr::from(reg.address), virt, size) })
}
