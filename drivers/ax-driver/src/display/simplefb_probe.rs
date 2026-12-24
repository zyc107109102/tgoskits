//! `/chosen` `simple-framebuffer` probe and registration.
//!
//! Firmware describes the scanout it left running under `/chosen` as a
//! `simple-framebuffer` child node. The physical memory must be covered by a
//! valid, non-`no-map`, non-`reusable` `/reserved-memory` child so the
//! platform allocator never hands the firmware display RAM out. Probe maps
//! the reserved RAM through the kernel's verified direct map and registers one
//! [`SimpleFbDisplay`] via the shared GPU registry.

extern crate alloc;

use alloc::{format, string::String};

use rdif_display::DisplayController;
use rdrive::{
    Fdt,
    probe::{
        OnProbeError,
        fdt::{ProbeFdt, Status},
    },
    register::{FdtInfo, ProbeKind},
};

use super::simplefb::{SimpleFbConfig, SimpleFbDisplay};
use crate::display::PlatformDeviceGpu;

crate::model_register!(
    name: "simple-framebuffer",
    level: ProbeLevel::PostKernel,
    priority: ProbePriority::DEFAULT,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &["simple-framebuffer"],
        on_probe: probe,
    }],
);

fn probe(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let info = probe.info();
    let node = info.node.as_node();
    if matches!(node.status(), Some(Status::Disabled)) {
        return Err(OnProbeError::other(format!(
            "[{}] simple-framebuffer node is disabled",
            info.node.name()
        )));
    }
    let width = u32_property(node.get_property("width"));
    let height = u32_property(node.get_property("height"));
    let stride = u32_property(node.get_property("stride"));
    let format = node
        .get_property("format")
        .and_then(|property| property.as_str());
    let reg = framebuffer_reg(info);

    let config = SimpleFbConfig::parse(width, height, stride, format, reg).map_err(|error| {
        OnProbeError::other(format!(
            "[{}] simple-framebuffer geometry rejected: {error:?}",
            info.node.name()
        ))
    })?;
    ensure_firmware_exclusive(info, &config)?;
    let window_va = axklib::mem::map_reserved_ram(
        axklib::PhysAddr::from_usize(config.physical_start),
        config.size,
    )
    .map_err(|error| {
        OnProbeError::other(format!(
            "[{}] reserved RAM direct mapping failed for {:#x}..{:#x}: {error:?}",
            info.node.name(),
            config.physical_start,
            config.physical_start + config.size,
        ))
    })?;
    // SAFETY: `map_reserved_ram` verified that the direct-map window covers
    // the exclusive reserved framebuffer RAM with cacheable writable mappings,
    // and those mappings are process-global for the device's lifetime.
    let device = unsafe { SimpleFbDisplay::new(config, window_va.as_usize()) };
    let dma = axklib::dma::device(dma_api::DmaDeviceInfo::new(
        dma_api::DmaDomainId::Direct,
        // The scanout is RAM touched only by the CPU and the firmware display
        // pipeline, not by a guest DMA master; the platform default keeps
        // caller backings synchronized like every other platform device.
        crate::binding_resolver::platform_default_dma_coherency(),
        dma_api::DmaConstraints::new(u64::MAX),
    ));
    let binding = crate::binding_info_from_fdt(info)?;
    let outputs = device.output_count();
    let registered = probe
        .into_platform_device()
        .register_gpu_display_with_info(device, dma, binding);
    log::info!(
        "registered simple-framebuffer {}x{} stride={} phys={:#x} slot={registered:?} \
         outputs={outputs}",
        config.width,
        config.height,
        config.stride,
        config.physical_start,
    );
    Ok(())
}

/// Reads a single-cell property as u32.
fn u32_property(property: Option<&fdt_edit::Property>) -> Option<u32> {
    property.and_then(|property| property.get_u32())
}

/// Reads the framebuffer `reg` entry using the node's parent address cells.
fn framebuffer_reg(info: &FdtInfo<'_>) -> Option<(u64, Option<u64>)> {
    let entry = info.node.regs().into_iter().next()?;
    Some((entry.address, entry.size))
}

/// Why a firmware framebuffer is not exclusively reserved.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum ReservationError {
    MissingReservedMemory,
    Malformed { path: String },
    NoMap { path: String },
    Reusable { path: String },
    PartialOverlap { path: String },
    NotCovered,
}

impl ReservationError {
    fn message(&self) -> String {
        match self {
            Self::MissingReservedMemory => String::from("/reserved-memory node is missing"),
            Self::Malformed { path } => {
                format!("reserved-memory child [{path}] has a malformed reg")
            }
            Self::NoMap { path } => {
                format!("reserved-memory child [{path}] is marked no-map")
            }
            Self::Reusable { path } => {
                format!("reserved-memory child [{path}] is marked reusable")
            }
            Self::PartialOverlap { path } => {
                format!("reserved-memory child [{path}] only partially overlaps the framebuffer")
            }
            Self::NotCovered => {
                String::from("framebuffer is not covered by any /reserved-memory child")
            }
        }
    }
}

/// Verifies that the framebuffer sits entirely inside one valid reservation.
///
/// Disabled reservations do not count. A reservation that overlaps the frame
/// must cover it completely and must not be `no-map` (the OS has to map and
/// write it) or `reusable` (the allocator could take it). Malformed
/// reservation `reg` entries (missing or zero size, address overflow) are
/// rejected instead of guessed at.
fn check_firmware_exclusive(fdt: &Fdt, config: &SimpleFbConfig) -> Result<(), ReservationError> {
    let fb_start = config.physical_start;
    let fb_end = fb_start
        .checked_add(config.size)
        .ok_or_else(|| ReservationError::Malformed {
            path: String::from("/chosen framebuffer"),
        })?;
    let reserved = fdt
        .get_by_path("/reserved-memory")
        .ok_or(ReservationError::MissingReservedMemory)?;
    let reserved_id = reserved.id();
    let mut covered = false;
    for child in fdt.all_nodes() {
        if child.parent().map(|parent| parent.id()) != Some(reserved_id) {
            continue;
        }
        let node = child.as_node();
        if matches!(node.status(), Some(Status::Disabled)) {
            continue;
        }
        let path = child.path();
        let no_map = node.get_property("no-map").is_some();
        let reusable = node.get_property("reusable").is_some();
        let regs = child.regs();
        if regs.is_empty() {
            continue;
        }
        for entry in regs {
            let Some(size) = entry.size.filter(|size| *size > 0) else {
                return Err(ReservationError::Malformed { path });
            };
            let start = usize::try_from(entry.address)
                .map_err(|_| ReservationError::Malformed { path: path.clone() })?;
            let size = usize::try_from(size)
                .map_err(|_| ReservationError::Malformed { path: path.clone() })?;
            let end = start
                .checked_add(size)
                .ok_or_else(|| ReservationError::Malformed { path: path.clone() })?;
            if start >= fb_end || end <= fb_start {
                continue;
            }
            if no_map {
                return Err(ReservationError::NoMap { path });
            }
            if reusable {
                return Err(ReservationError::Reusable { path });
            }
            if start <= fb_start && end >= fb_end {
                covered = true;
            } else {
                return Err(ReservationError::PartialOverlap { path });
            }
        }
    }
    if covered {
        Ok(())
    } else {
        Err(ReservationError::NotCovered)
    }
}

/// Requires the framebuffer to sit inside a valid `/reserved-memory` child.
fn ensure_firmware_exclusive(
    info: &FdtInfo<'_>,
    config: &SimpleFbConfig,
) -> Result<(), OnProbeError> {
    match rdrive::with_fdt(|fdt| check_firmware_exclusive(fdt, config)) {
        Some(Ok(())) => Ok(()),
        Some(Err(error)) => Err(OnProbeError::other(format!(
            "[{}] {}; refusing to scan out unreserved or unusable RAM",
            info.node.name(),
            error.message(),
        ))),
        None => Err(OnProbeError::other(format!(
            "[{}] device tree is unavailable",
            info.node.name()
        ))),
    }
}

#[cfg(test)]
mod tests {
    use alloc::vec::Vec;

    use fdt_edit::{Node, Property};

    use super::*;

    const FB_PADDR: usize = 0x2000;
    const FB_WIDTH: u32 = 4;
    const FB_HEIGHT: u32 = 4;
    const FB_STRIDE: u32 = 16;
    const FB_SIZE: usize = FB_STRIDE as usize * FB_HEIGHT as usize;

    fn config() -> SimpleFbConfig {
        SimpleFbConfig {
            physical_start: FB_PADDR,
            width: FB_WIDTH,
            height: FB_HEIGHT,
            stride: FB_STRIDE,
            size: FB_SIZE,
        }
    }

    /// Builds a tree with `/reserved-memory` carrying one child with the
    /// given flags and reg entries.
    fn tree_with_reservation(properties: &[&str], regs: &[(u64, Option<u64>)]) -> Fdt {
        let mut fdt = Fdt::new();
        let root = fdt.root_id();
        let reserved = fdt.add_node(root, Node::new("reserved-memory"));
        let node = fdt.node_mut(reserved).unwrap();
        node.set_property(prop_u32s("#address-cells", &[2]));
        node.set_property(prop_u32s("#size-cells", &[2]));
        let child = fdt.add_node(reserved, Node::new("framebuffer"));
        let child = fdt.node_mut(child).unwrap();
        child.set_property(prop_reg("reg", regs));
        for property in properties {
            child.set_property(Property::new(property, Vec::new()));
        }
        fdt
    }

    #[test]
    fn covering_reservation_is_accepted() {
        let fdt = tree_with_reservation(&[], &[(FB_PADDR as u64, Some(FB_SIZE as u64))]);
        assert_eq!(check_firmware_exclusive(&fdt, &config()), Ok(()));
    }

    #[test]
    fn larger_covering_reservation_is_accepted() {
        let fdt = tree_with_reservation(
            &[],
            &[(FB_PADDR as u64 - 0x1000, Some(FB_SIZE as u64 + 0x2000))],
        );
        assert_eq!(check_firmware_exclusive(&fdt, &config()), Ok(()));
    }

    #[test]
    fn missing_reserved_memory_is_rejected() {
        let fdt = Fdt::new();
        assert_eq!(
            check_firmware_exclusive(&fdt, &config()),
            Err(ReservationError::MissingReservedMemory)
        );
    }

    #[test]
    fn no_map_and_reusable_reservations_are_rejected() {
        let no_map = tree_with_reservation(&["no-map"], &[(FB_PADDR as u64, Some(FB_SIZE as u64))]);
        assert!(matches!(
            check_firmware_exclusive(&no_map, &config()),
            Err(ReservationError::NoMap { .. })
        ));
        let reusable =
            tree_with_reservation(&["reusable"], &[(FB_PADDR as u64, Some(FB_SIZE as u64))]);
        assert!(matches!(
            check_firmware_exclusive(&reusable, &config()),
            Err(ReservationError::Reusable { .. })
        ));
    }

    #[test]
    fn disabled_reservation_is_ignored_and_leaves_frame_uncovered() {
        let mut fdt = tree_with_reservation(&[], &[(FB_PADDR as u64, Some(FB_SIZE as u64))]);
        let child = fdt.get_by_path("/reserved-memory/framebuffer").unwrap();
        let child_id = child.id();
        fdt.node_mut(child_id)
            .unwrap()
            .set_property(prop_strs("status", &["disabled"]));
        assert_eq!(
            check_firmware_exclusive(&fdt, &config()),
            Err(ReservationError::NotCovered)
        );
    }

    #[test]
    fn partial_overlap_is_rejected() {
        let fdt = tree_with_reservation(&[], &[(FB_PADDR as u64, Some(FB_SIZE as u64 / 2))]);
        assert!(matches!(
            check_firmware_exclusive(&fdt, &config()),
            Err(ReservationError::PartialOverlap { .. })
        ));
    }

    #[test]
    fn reservation_without_size_or_with_overflow_is_rejected() {
        let no_size = tree_with_reservation(&[], &[(FB_PADDR as u64, None)]);
        assert!(matches!(
            check_firmware_exclusive(&no_size, &config()),
            Err(ReservationError::Malformed { .. })
        ));
        let overflow = tree_with_reservation(&[], &[(u64::MAX, Some(0x2000))]);
        assert!(matches!(
            check_firmware_exclusive(&overflow, &config()),
            Err(ReservationError::Malformed { .. })
        ));
    }

    #[test]
    fn reserved_ram_mapping_requires_an_exact_registered_range() {
        let mut bytes = [0u8; 0x100];
        let paddr = 0x3000usize;
        crate::test_support::register_mmio_mapping(paddr, bytes.len(), bytes.as_mut_ptr() as usize);
        assert_eq!(
            axklib::mem::map_reserved_ram(axklib::PhysAddr::from_usize(paddr), bytes.len()),
            Ok(axklib::VirtAddr::from_usize(bytes.as_mut_ptr() as usize))
        );
        assert_eq!(
            axklib::mem::map_reserved_ram(axklib::PhysAddr::from_usize(paddr + 1), bytes.len()),
            Err(axklib::KlibError::Unsupported)
        );
    }

    #[test]
    fn unrelated_reservation_does_not_cover_the_frame() {
        let fdt = tree_with_reservation(&[], &[(FB_PADDR as u64 + FB_SIZE as u64, Some(0x1000))]);
        assert_eq!(
            check_firmware_exclusive(&fdt, &config()),
            Err(ReservationError::NotCovered)
        );
    }

    fn prop_u32s(name: &str, values: &[u32]) -> Property {
        let mut data = Vec::new();
        for value in values {
            data.extend_from_slice(&value.to_be_bytes());
        }
        Property::new(name, data)
    }

    fn prop_strs(name: &str, values: &[&str]) -> Property {
        let mut data = Vec::new();
        for value in values {
            data.extend_from_slice(value.as_bytes());
            data.push(0);
        }
        Property::new(name, data)
    }

    fn prop_reg(name: &str, entries: &[(u64, Option<u64>)]) -> Property {
        let mut data = Vec::new();
        for &(address, size) in entries {
            data.extend_from_slice(&address.to_be_bytes());
            let size = size.unwrap_or(0);
            data.extend_from_slice(&size.to_be_bytes());
        }
        Property::new(name, data)
    }
}
