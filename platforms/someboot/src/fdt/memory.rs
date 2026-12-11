use core::ops::Range;

use heapless::Vec;

use crate::{
    boot_payload::InitramfsRange,
    consts::PAGE_SIZE,
    fdt::fdt_base,
    mem::{MemoryDescriptor, MemoryType, add_memory_descriptor},
};

fn decode_address(bytes: &[u8]) -> Option<usize> {
    let value = match bytes.len() {
        4 => u32::from_be_bytes(bytes.try_into().ok()?) as u64,
        8 => u64::from_be_bytes(bytes.try_into().ok()?),
        _ => return None,
    };
    usize::try_from(value).ok()
}

fn initramfs_from_fdt(fdt: fdt_raw::Fdt<'_>) -> Option<Result<InitramfsRange, &'static str>> {
    let chosen = fdt.chosen()?;
    let start = chosen.find_property("linux,initrd-start");
    let end = chosen.find_property("linux,initrd-end");
    if start.is_none() && end.is_none() {
        return None;
    }
    Some((|| {
        let start = decode_address(start.ok_or("missing linux,initrd-start")?.as_slice())
            .ok_or("invalid linux,initrd-start")?;
        let end = decode_address(end.ok_or("missing linux,initrd-end")?.as_slice())
            .ok_or("invalid linux,initrd-end")?;
        let start = normalize_fdt_address(start);
        let end = normalize_fdt_address(end);
        if start >= end {
            return Err("empty or reversed initramfs range");
        }
        let reservation_start = start & !(PAGE_SIZE - 1);
        let reservation_end = end
            .checked_next_multiple_of(PAGE_SIZE)
            .ok_or("initramfs reservation alignment overflows")?;
        let contained = fdt.memory().any(|memory| {
            memory.regions().any(|region| {
                normalize_region(region.address, region.size)
                    .is_some_and(|ram| ram.start <= reservation_start && reservation_end <= ram.end)
            })
        });
        if !contained {
            return Err("initramfs reservation is outside usable RAM");
        }
        Ok(InitramfsRange {
            start,
            end,
            reclaimable: false,
        })
    })())
}

/// Visits every `reg` tuple of every `/reserved-memory` child node.
///
/// A reserved-memory node may describe more than one range; dropping all but
/// the first would hand overlapping memory to the allocator.
fn reserved_memory_regions(fdt: &fdt_raw::Fdt<'_>, mut visit: impl FnMut(usize, usize)) {
    for reserved in fdt.reserved_memory() {
        let Some(regs) = reserved.reg() else {
            continue;
        };
        for reg in regs {
            let Some(size) = reg.size else {
                continue;
            };
            if size == 0 {
                continue;
            }
            let region = normalize_region(reg.address, size).unwrap_or_else(|| {
                panic!(
                    "FDT reserved-memory range {:#x}+{:#x} is not representable",
                    reg.address, size
                )
            });
            visit(region.start, region.end - region.start);
        }
    }
}

pub fn init_memory_map() -> Option<()> {
    let fdt = super::fdt_base()?;

    #[cfg(efi)]
    let add_fdt_ram = !crate::efi_stub::is_uefi_available();
    #[cfg(not(efi))]
    let add_fdt_ram = true;
    if add_fdt_ram {
        for memory in fdt.memory() {
            for region in memory.regions() {
                if region.size == 0 {
                    continue;
                }
                let region = normalize_region(region.address, region.size).unwrap_or_else(|| {
                    panic!(
                        "FDT RAM range {:#x}+{:#x} is not representable",
                        region.address, region.size
                    )
                });

                add_memory_descriptor(MemoryDescriptor {
                    physical_start: region.start,
                    size_in_bytes: region.end - region.start,
                    memory_type: MemoryType::Free,
                })
                .unwrap();
            }
        }
    }

    for reserved in fdt.memory_reservations() {
        if reserved.size == 0 {
            continue;
        }
        let region = normalize_region(reserved.address, reserved.size).unwrap_or_else(|| {
            panic!(
                "FDT memory reservation {:#x}+{:#x} is not representable",
                reserved.address, reserved.size
            )
        });
        add_memory_descriptor(MemoryDescriptor::new_aligned(
            region.start,
            region.end - region.start,
            MemoryType::Reserved,
            PAGE_SIZE,
        ))
        .unwrap();
    }

    reserved_memory_regions(&fdt, |start, size| {
        add_memory_descriptor(MemoryDescriptor {
            physical_start: start,
            size_in_bytes: size,
            memory_type: MemoryType::Reserved,
        })
        .unwrap();
    });

    if let Some(range) = initramfs_from_fdt(fdt)
        && crate::boot_payload::boot_range().is_none()
    {
        let range = range.unwrap_or_else(|error| panic!("invalid host initramfs: {error}"));
        let reservation = MemoryDescriptor::new_aligned(
            range.start,
            range.end - range.start,
            MemoryType::Reserved,
            PAGE_SIZE,
        );
        let reclaimable = archive_reservation_was_free(crate::mem::memory_map(), &reservation);
        match add_memory_descriptor(reservation.clone()) {
            Ok(()) => {}
            Err(error) => {
                let already_reserved = crate::mem::memory_map().iter().any(|entry| {
                    entry.memory_type == MemoryType::Reserved
                        && entry.physical_start <= reservation.physical_start
                        && entry.physical_start.saturating_add(entry.size_in_bytes)
                            >= reservation
                                .physical_start
                                .saturating_add(reservation.size_in_bytes)
                });
                assert!(
                    already_reserved,
                    "failed to reserve host initramfs: {error:?}"
                );
            }
        }
        crate::boot_payload::publish(range.start, range.end, reclaimable);
    }

    Some(())
}

fn archive_reservation_was_free(
    memory_map: &[MemoryDescriptor],
    reservation: &MemoryDescriptor,
) -> bool {
    let start = reservation.physical_start;
    let Some(end) = start.checked_add(reservation.size_in_bytes) else {
        return false;
    };
    memory_map.iter().any(|entry| {
        entry.memory_type == MemoryType::Free
            && entry.physical_start <= start
            && entry
                .physical_start
                .checked_add(entry.size_in_bytes)
                .is_some_and(|free_end| end <= free_end)
    })
}

/// Capacity of the fixed FDT RAM range list.
pub const FDT_RAM_RANGE_CAPACITY: usize = 128;

/// Failure to describe the firmware RAM map without losing information.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FdtMemoryError {
    /// More non-empty `/memory` ranges than the fixed list can hold.
    Capacity,
    /// A non-empty range whose normalized end address is not representable.
    RangeOverflow,
}

/// Returns every non-empty `/memory` range as one checked list.
///
/// A range is never dropped silently: the previous iterator form discarded
/// entries past a fixed capacity and skipped invalid descriptors, which made a
/// truncated RAM map look complete to page-table setup and per-CPU placement.
pub fn memories() -> Result<Vec<Range<usize>, FDT_RAM_RANGE_CAPACITY>, FdtMemoryError> {
    match fdt_base() {
        Some(fdt) => memories_from_fdt(fdt),
        None => Ok(Vec::new()),
    }
}

fn memories_from_fdt(
    fdt: fdt_raw::Fdt<'_>,
) -> Result<Vec<Range<usize>, FDT_RAM_RANGE_CAPACITY>, FdtMemoryError> {
    let mut ranges = Vec::new();
    for memory in fdt.memory() {
        for region in memory.regions() {
            let Some(range) = normalize_region(region.address, region.size) else {
                if region.size == 0 {
                    continue;
                }
                return Err(FdtMemoryError::RangeOverflow);
            };
            ranges.push(range).map_err(|_| FdtMemoryError::Capacity)?;
        }
    }
    Ok(ranges)
}

fn normalize_region(address: u64, size: u64) -> Option<Range<usize>> {
    if size == 0 {
        return None;
    }

    let start = normalize_fdt_address(address as usize);
    let size = size as usize;
    let end = start.checked_add(size)?;
    Some(start..end)
}

fn normalize_fdt_address(address: usize) -> usize {
    <crate::arch::Arch as crate::ArchTrait>::canonicalize_paddr(address)
}

#[cfg(test)]
mod tests {
    use alloc::{format, vec::Vec};

    use fdt_edit::{Fdt, Node, Property};

    use super::*;
    use crate::consts::PAGE_SIZE;

    fn prop_u32s(name: &str, values: &[u32]) -> Property {
        let mut data = Vec::new();
        for value in values {
            data.extend_from_slice(&value.to_be_bytes());
        }
        Property::new(name, data)
    }

    fn prop_str(name: &str, value: &str) -> Property {
        let mut data = Vec::new();
        data.extend_from_slice(value.as_bytes());
        data.push(0);
        Property::new(name, data)
    }

    fn encode_ram_fdt(ranges: &[(u64, u64)]) -> Vec<u8> {
        let mut fdt = Fdt::new();
        let root = fdt.root_id();
        fdt.node_mut(root)
            .unwrap()
            .set_property(prop_u32s("#address-cells", &[2]));
        fdt.node_mut(root)
            .unwrap()
            .set_property(prop_u32s("#size-cells", &[2]));
        for (index, &(address, size)) in ranges.iter().enumerate() {
            let node = fdt.add_node(root, Node::new(&format!("memory@{index}")));
            fdt.node_mut(node)
                .unwrap()
                .set_property(prop_str("device_type", "memory"));
            fdt.node_mut(node).unwrap().set_property(prop_u32s(
                "reg",
                &[
                    (address >> 32) as u32,
                    address as u32,
                    (size >> 32) as u32,
                    size as u32,
                ],
            ));
        }
        fdt.encode().as_ref().to_vec()
    }

    fn parse(bytes: &[u8]) -> fdt_raw::Fdt<'_> {
        fdt_raw::Fdt::from_bytes(bytes).expect("parse test fdt")
    }

    fn encode_reserved_fdt(ranges: &[(u64, u64)]) -> Vec<u8> {
        let mut fdt = Fdt::new();
        let root = fdt.root_id();
        fdt.node_mut(root)
            .unwrap()
            .set_property(prop_u32s("#address-cells", &[2]));
        fdt.node_mut(root)
            .unwrap()
            .set_property(prop_u32s("#size-cells", &[2]));
        let reserved = fdt.add_node(root, Node::new("reserved-memory"));
        fdt.node_mut(reserved)
            .unwrap()
            .set_property(prop_u32s("#address-cells", &[2]));
        fdt.node_mut(reserved)
            .unwrap()
            .set_property(prop_u32s("#size-cells", &[2]));
        let region = fdt.add_node(reserved, Node::new("region@0"));
        let mut data = Vec::new();
        for &(address, size) in ranges {
            data.extend_from_slice(&((address >> 32) as u32).to_be_bytes());
            data.extend_from_slice(&(address as u32).to_be_bytes());
            data.extend_from_slice(&((size >> 32) as u32).to_be_bytes());
            data.extend_from_slice(&(size as u32).to_be_bytes());
        }
        fdt.node_mut(region)
            .unwrap()
            .set_property(Property::new("reg", data));
        fdt.encode().as_ref().to_vec()
    }

    #[test]
    fn reserved_memory_visits_every_reg_tuple() {
        let first = 0x9000_0000;
        let second = first + 2 * PAGE_SIZE;
        let bytes = encode_reserved_fdt(&[
            (first as u64, (2 * PAGE_SIZE) as u64),
            (second as u64, PAGE_SIZE as u64),
            // Zero-length tuples are not reservations.
            (0x8000_0000, 0),
        ]);

        let mut seen = Vec::new();
        reserved_memory_regions(&parse(&bytes), |start, size| seen.push((start, size)));

        assert_eq!(
            seen.as_slice(),
            &[(first, 2 * PAGE_SIZE), (second, PAGE_SIZE)][..]
        );
    }

    #[test]
    fn memories_reports_capacity_instead_of_dropping_ranges() {
        let ranges = (0..=FDT_RAM_RANGE_CAPACITY)
            .map(|index| {
                (
                    0x1_0000_0000 + index as u64 * PAGE_SIZE as u64,
                    PAGE_SIZE as u64,
                )
            })
            .collect::<Vec<_>>();
        let bytes = encode_ram_fdt(&ranges);

        assert_eq!(
            memories_from_fdt(parse(&bytes)),
            Err(FdtMemoryError::Capacity)
        );
    }

    #[test]
    fn memories_rejects_a_non_empty_range_that_cannot_be_represented() {
        let overflow_start = usize::MAX as u64 - (PAGE_SIZE as u64 - 1);
        let bytes = encode_ram_fdt(&[
            (0x8000_0000, 0),
            (0x1_0000_0000, PAGE_SIZE as u64),
            (overflow_start, 2 * PAGE_SIZE as u64),
        ]);

        assert_eq!(
            memories_from_fdt(parse(&bytes)),
            Err(FdtMemoryError::RangeOverflow)
        );
    }

    #[test]
    fn memories_skips_zero_length_ranges() {
        let bytes = encode_ram_fdt(&[(0x8000_0000, 0), (0x1_0000_0000, 2 * PAGE_SIZE as u64)]);

        let ranges = memories_from_fdt(parse(&bytes)).unwrap();
        assert_eq!(
            ranges.as_slice(),
            &[0x1_0000_0000..0x1_0000_0000 + 2 * PAGE_SIZE][..]
        );
    }

    #[test]
    fn preexisting_reservation_is_not_owned_by_the_archive() {
        let archive =
            MemoryDescriptor::new_aligned(0x2000, 0x1000, MemoryType::Reserved, PAGE_SIZE);
        let free = MemoryDescriptor {
            physical_start: 0x1000,
            size_in_bytes: 0x3000,
            memory_type: MemoryType::Free,
        };
        let reserved = MemoryDescriptor {
            memory_type: MemoryType::Reserved,
            ..free.clone()
        };
        assert!(archive_reservation_was_free(&[free], &archive));
        assert!(!archive_reservation_was_free(&[reserved], &archive));
        assert!(!archive_reservation_was_free(
            &[
                MemoryDescriptor {
                    physical_start: 0x1000,
                    size_in_bytes: 0x1000,
                    memory_type: MemoryType::Free,
                },
                archive.clone(),
                MemoryDescriptor {
                    physical_start: 0x3000,
                    size_in_bytes: 0x1000,
                    memory_type: MemoryType::Free,
                },
            ],
            &archive
        ));
    }
}
