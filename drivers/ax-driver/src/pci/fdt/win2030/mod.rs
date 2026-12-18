//! PCI registration for the EIC770x Win2030 root complex.
//!
//! rdrive powers the PMU domain before this callback. It then enables the named
//! PCIe clocks, pulses the controller resets, sequences PERST, trains the link,
//! and publishes the PCI host. NVMe DMA is a separate capability.

use alloc::format;
use core::time::Duration;

use fdt_edit::PciSpace;
use log::{debug, info};
use rdif_pcie::PcieController;
use rdrive::{
    probe::{
        OnProbeError,
        fdt::{ClockLine, ResetLine},
    },
    register::{ProbeFdt, ProbeKind, ProbeLevel, ProbePriority},
};
use win2030_pcie::{Delay as _, OutboundWindow, Win2030PcieHostBootstrap};

use super::{pci_iommu_map, set_pcie_mem_range};
use crate::binding_resolver::dma_coherency_from_fdt;

struct PcieDelay;

impl win2030_pcie::Delay for PcieDelay {
    fn delay_us(&self, us: u64) {
        axklib::time::busy_wait(Duration::from_micros(us));
    }

    fn delay_ms(&self, ms: u64) {
        axklib::time::busy_wait(Duration::from_millis(ms));
    }
}

mod resources;

use resources::{HostResources, map_registers};

crate::model_register!(
    name: "EIC770x Win2030 PCIe host",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::DEFAULT,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &["eswin,win2030-pcie"],
        on_probe: probe_firmware_host,
    }],
);

fn clock_by_name<'a>(clocks: &'a [ClockLine], name: &str) -> Result<&'a ClockLine, OnProbeError> {
    clocks
        .iter()
        .find(|clock| clock.name() == Some(name))
        .ok_or_else(|| OnProbeError::other(format!("Win2030 PCIe clock {name} is missing")))
}

fn reset_by_name<'a>(resets: &'a [ResetLine], name: &str) -> Result<&'a ResetLine, OnProbeError> {
    resets
        .iter()
        .find(|reset| reset.name() == Some(name))
        .ok_or_else(|| OnProbeError::other(format!("Win2030 PCIe reset {name} is missing")))
}

fn probe_firmware_host(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, platform) = probe.into_parts();
    let node_path = info.node.path();
    debug!("Win2030 PCIe host [{node_path}]: probe callback entered");
    debug!("Win2030 PCIe host [{node_path}]: parse FDT resources");
    let resources = HostResources::parse(&info)?;
    let host_address = resources.dbi.address;
    debug!(
        "Win2030 PCIe host {host_address:#x} [{node_path}]: FDT resources parsed: config={:#x}, \
         mgmt={:#x}, buses={:#x}..={:#x}, lanes={}",
        resources.config.address,
        resources.mgmt.address,
        resources.host.bus_start,
        resources.host.bus_end,
        resources.host.lanes
    );

    // Parse every fallible FDT input before changing clocks or reset state.
    debug!("Win2030 PCIe host {host_address:#x}: parse IOMMU mapping");
    let iommu_map = pci_iommu_map(&info)?;
    debug!("Win2030 PCIe host {host_address:#x}: IOMMU mapping parsed");

    // rdrive has already powered the referenced PMU domain before this callback.
    // Match the Linux host driver order for clocks and external resets.
    debug!("Win2030 PCIe host {host_address:#x}: read clock resources");
    let clocks = info.clock_lines()?;
    debug!("Win2030 PCIe host {host_address:#x}: clock resources ready");
    for name in ["pcie_cr_clk", "pcie_aclk", "pcie_cfg_clk", "pcie_aux_clk"] {
        debug!("Win2030 PCIe host {host_address:#x}: enable clock {name}");
        clock_by_name(&clocks, name)?.enable()?;
        debug!("Win2030 PCIe host {host_address:#x}: enabled clock {name}");
    }

    debug!("Win2030 PCIe host {host_address:#x}: read reset resources");
    let resets = info.reset_lines()?;
    debug!("Win2030 PCIe host {host_address:#x}: reset resources ready");
    for name in ["pcie_cfg", "pcie_powerup"] {
        debug!("Win2030 PCIe host {host_address:#x}: pulse reset {name}");
        reset_by_name(&resets, name)?.reset()?;
        debug!("Win2030 PCIe host {host_address:#x}: reset {name} complete");
    }

    debug!("Win2030 PCIe host {host_address:#x}: map DBI registers");
    let dbi = map_registers(resources.dbi)?;
    debug!("Win2030 PCIe host {host_address:#x}: DBI registers mapped");
    debug!("Win2030 PCIe host {host_address:#x}: map config aperture");
    let config = map_registers(resources.config)?;
    debug!("Win2030 PCIe host {host_address:#x}: config aperture mapped");
    debug!("Win2030 PCIe host {host_address:#x}: map management registers");
    let mgmt = map_registers(resources.mgmt)?;
    debug!("Win2030 PCIe host {host_address:#x}: management registers mapped");

    debug!("Win2030 PCIe host {host_address:#x}: validate mapped resources without DBI access");
    let bootstrap =
        Win2030PcieHostBootstrap::new(dbi, config, mgmt, resources.host).map_err(|error| {
            OnProbeError::other(format!(
                "Win2030 PCIe host {host_address:#x} resources: {error}"
            ))
        })?;
    debug!("Win2030 PCIe host {host_address:#x}: mapped resources validated");

    debug!("Win2030 PCIe host {host_address:#x}: prepare root-complex mode before PERST");
    let bootstrap = bootstrap.prepare_root_complex();
    debug!("Win2030 PCIe host {host_address:#x}: root-complex mode prepared");
    let perst = reset_by_name(&resets, "pcie_pwren")?;
    debug!("Win2030 PCIe host {host_address:#x}: assert PERST");
    perst.assert()?;
    debug!("Win2030 PCIe host {host_address:#x}: PERST asserted; waiting 100 ms");
    PcieDelay.delay_ms(100);
    debug!("Win2030 PCIe host {host_address:#x}: deassert PERST");
    perst.deassert()?;
    debug!("Win2030 PCIe host {host_address:#x}: PERST released");

    debug!("Win2030 PCIe host {host_address:#x}: probe DBI and initialize controller");
    let (mut host, report) = bootstrap
        .initialize_after_perst(&PcieDelay)
        .map_err(|error| {
            OnProbeError::other(format!(
                "Win2030 PCIe host {host_address:#x} initialization: {error}"
            ))
        })?;
    debug!("Win2030 PCIe host {host_address:#x}: link initialization returned {report:?}");

    // Region zero is reused for CFG0/CFG1 transactions by the host backend.
    // The shared allocator only publishes MMIO BARs, not PCI I/O ports.
    let mut region = 1;
    for range in &resources.ranges {
        if !matches!(range.space, PciSpace::Memory32 | PciSpace::Memory64) {
            continue;
        }
        debug!(
            "Win2030 PCIe host {host_address:#x}: program outbound window {region}: cpu={:#x}, \
             pci={:#x}, size={:#x}",
            range.cpu_address, range.bus_address, range.size
        );
        host.program_memory_window(
            region,
            OutboundWindow {
                cpu_base: range.cpu_address,
                pci_base: range.bus_address,
                size: range.size,
            },
        )
        .map_err(|error| {
            OnProbeError::other(format!(
                "Win2030 PCIe host {host_address:#x} memory window {region}: {error}"
            ))
        })?;
        debug!("Win2030 PCIe host {host_address:#x}: outbound window {region} programmed");
        region += 1;
    }

    let mut controller = PcieController::new(host);
    controller.set_dma_coherent(matches!(
        dma_coherency_from_fdt(&info),
        dma_api::DmaCoherency::Coherent
    ));
    if let Some(map) = iommu_map {
        controller.set_iommu_map(map);
    }
    for range in &resources.ranges {
        set_pcie_mem_range(&mut controller, range);
    }
    info!("Win2030 PCIe host {host_address:#x}: initialized, {report:?}");
    debug!("Win2030 PCIe host {host_address:#x}: publish PCIe controller");
    platform.register_pcie(controller);
    debug!("Win2030 PCIe host {host_address:#x}: controller published");
    Ok(())
}
