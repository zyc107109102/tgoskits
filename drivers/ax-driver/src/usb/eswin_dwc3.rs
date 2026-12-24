extern crate alloc;

use alloc::format;

use log::{debug, info};
use rdrive::{probe::OnProbeError, register::ProbeFdt};

use super::{ProbeFdtUsbHost, usb_device_dma, usb_runtime};
use crate::mmio::iomap;

const DRIVER_NAME: &str = "usb-eswin-dwc3-xhci";

/// ESWIN `<&hsp_sp_top_csr offset...>` property of a DWC3 node.
const HSP_SP_CSR: &str = "eswin,hsp_sp_csr";

crate::model_register!(
    name: "USB ESWIN DWC3 xHCI",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::DEFAULT,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &["snps,dwc3"],
        on_probe: probe
    }],
);

/// Takes over an ESWIN DWC3 controller as a plain xHCI host.
///
/// U-Boot has already configured the clocks and the PHY, so unlike the Rockchip
/// DWC3 path nothing is reset or reconfigured here.
fn probe(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let info = probe.info();
    let node_name = info.node.name();
    // Rockchip boards use the same `snps,dwc3` compatible and describe their PHY,
    // clocks and resets with other properties instead.
    if info.node.as_node().get_property(HSP_SP_CSR).is_none() {
        debug!("eswin-usb: skip [{node_name}] without {HSP_SP_CSR}");
        return Ok(());
    }

    let dma_coherency = crate::binding_resolver::dma_coherency_from_fdt(info);
    let base_reg = info
        .node
        .regs()
        .into_iter()
        .next()
        .ok_or_else(|| OnProbeError::other(format!("[{node_name}] has no reg")))?;

    let mmio_size = base_reg.size.unwrap_or(0x1000) as usize;
    let mmio = iomap(base_reg.address as usize, mmio_size)?;

    let host = crab_usb::USBHost::new_xhci(mmio, usb_device_dma(dma_coherency), usb_runtime())
        .map_err(|err| {
            OnProbeError::other(format!(
                "failed to create xHCI host for [{node_name}]: {err}"
            ))
        })?;

    let irq = probe.register_usb_host(DRIVER_NAME, host)?;
    info!("eswin-usb: xHCI host registered for {node_name} with irq {irq:?}");
    Ok(())
}
