//! [ArceOS](https://github.com/arceos-org/arceos) memory management module.

#![no_std]
#![feature(allocator_ext)]

#[macro_use]
extern crate log;
extern crate alloc;
#[cfg(test)]
extern crate std;

#[cfg(test)]
#[path = "../tests/support/host_sync.rs"]
mod host_sync;

mod aspace;
mod backend;
mod dma_memory;
mod error;
mod kernel_alloc;
mod nc_extent;
mod nc_pool;
mod nc_provider;
mod shared_buffer;
mod tlb;

use alloc::vec::Vec;
use core::ops::Range;

use ax_hal::{
    mem::{IomapAttrs, IomapDecision, IomapError, MemRegionFlags, PhysMemRegion, phys_to_virt},
    paging::{MappingFlags, PageTableRef, PagingAllocator, PagingError},
};
use ax_lazyinit::LazyInit;
use ax_memory_addr::{MemoryAddr, PAGE_SIZE_4K, PhysAddr, VirtAddr, VirtAddrRange};
use ax_sync::RawSpinLock;

#[cfg(feature = "copy")]
pub use self::aspace::RootEntryShare;
#[cfg(target_arch = "aarch64")]
pub use self::dma_memory::LoanablePages;
pub use self::{
    aspace::AddrSpace,
    dma_memory::{NonCacheablePages, NonCacheableStats, non_cacheable_stats},
    error::{MmError, MmResult},
    kernel_alloc::{
        KernelVirtualAllocation, KernelVirtualAllocationLayout, KernelVirtualQuarantineRetry,
        KernelVirtualReleaseError, retry_kernel_virtual_quarantines,
    },
    nc_pool::NonCacheableAllocation,
    nc_provider::{
        NonCacheableAllocationProvider, NonCacheableMemoryCapability, allocate_non_cacheable,
        install_non_cacheable_allocation_provider,
    },
    shared_buffer::{CpuSyncPhase, SharedBuffer},
};

static KERNEL_ASPACE: LazyInit<RawSpinLock<AddrSpace>> = LazyInit::new();

fn reg_flag_to_map_flag(f: MemRegionFlags) -> MappingFlags {
    let mut ret = MappingFlags::empty();
    if f.contains(MemRegionFlags::READ) {
        ret |= MappingFlags::READ;
    }
    if f.contains(MemRegionFlags::WRITE) {
        ret |= MappingFlags::WRITE;
    }
    if f.contains(MemRegionFlags::EXECUTE) {
        ret |= MappingFlags::EXECUTE;
    }
    if f.contains(MemRegionFlags::DEVICE) {
        ret |= MappingFlags::DEVICE;
    }
    if f.contains(MemRegionFlags::UNCACHED) {
        ret |= MappingFlags::UNCACHED;
    }
    ret
}

/// Largest block descriptor allowed for one boot direct-map region.
///
/// Allocatable RAM on the AArch64 4 KiB granule must stay mappable at 2 MiB
/// granularity. A 1 GiB root leaf could not be replaced through a shared
/// child table on Sv39. Keep the same 2 MiB ceiling on MAE platforms.
fn boot_direct_map_max_leaf_size(flags: MemRegionFlags) -> Option<usize> {
    let supports_conversion = cfg!(target_arch = "aarch64")
        || (cfg!(target_arch = "riscv64") && ax_hal::mem::has_dma_cache_maintenance());
    if supports_conversion
        && flags.intersects(MemRegionFlags::FREE | MemRegionFlags::RECLAIMABLE)
        && <ax_hal::paging::ArchPagingMeta as ax_hal::paging::TableMeta>::PAGE_SIZE == PAGE_SIZE_4K
    {
        return Some(ax_memory_addr::PAGE_SIZE_2M);
    }
    None
}

#[cfg(feature = "copy")]
/// Creates a new address space for user processes.
pub fn new_user_aspace(base: VirtAddr, size: usize) -> MmResult<AddrSpace> {
    let mut aspace = AddrSpace::new_empty(base, size)?;
    if ax_hal::mem::user_aspace_needs_kernel_mappings() {
        // SAFETY: the global kernel address space outlives every user address
        // space, whose memory areas never cover the shared kernel range.
        unsafe { aspace.share_mappings_from(&kernel_aspace().lock_irqsave())? };
    }
    Ok(aspace)
}

/// Creates a new address space for kernel itself.
///
/// The new table remains unpublished until the caller installs its root. A
/// failure drops the partially built table; the active boot table is never
/// modified.
pub fn new_kernel_aspace() -> MmResult<AddrSpace> {
    let virtual_layout = ax_hal::mem::virtual_address_space().map_err(|_| MmError::Unsupported)?;
    let kernel = virtual_layout.kernel();
    let base = kernel.start;
    let size = kernel.size();
    // SAFETY: the architecture boot code installed this root before entering
    // Rust. It stays mapped for the lifetime of the kernel address space, and
    // initialization runs before concurrent page-table mutation begins.
    let boot_page_table = unsafe {
        PageTableRef::from_paddr(ax_hal::KernelMmu::read_kernel_page_table(), PagingAllocator)
    };
    let mut aspace = AddrSpace::new_empty(base, size)?;
    let (page_size, root_entry_size) = page_table_geometry(aspace.page_table())?;
    let memory_regions: Vec<_> = ax_hal::mem::memory_regions().collect();
    let policy = boot_inherit_policy(virtual_layout, &memory_regions, page_size)?;

    map_runtime_memory_regions(&mut aspace, &memory_regions)?;
    inherit_boot_mappings(&mut aspace, &boot_page_table, &policy, root_entry_size)?;
    prepare_shared_kernel_roots(&mut aspace, base, size)?;
    validate_critical_mappings(&boot_page_table, aspace.page_table(), &policy.image)?;
    Ok(aspace)
}

/// Policy for inheriting boot mappings that the runtime inventory does not
/// rebuild itself.
#[derive(Clone, Debug)]
struct BootInheritPolicy {
    /// Kernel-image virtual window whose boot leaves must remain available.
    image: Option<Range<usize>>,
    /// Page-rounded physical ranges (for example FDT `no-map`) that must not
    /// back any inherited critical page.
    forbidden_phys: Vec<Range<usize>>,
}

impl BootInheritPolicy {
    fn validate_forbidden_physical(&self, source: &PageTableRef) -> MmResult {
        let Some(image) = &self.image else {
            return Ok(());
        };
        validate_forbidden_queries(
            |cursor| query_mapping(source, cursor, "critical boot mapping is missing"),
            image,
            &self.forbidden_phys,
        )
    }
}

fn query_mapping(
    table: &PageTableRef,
    cursor: usize,
    missing: &'static str,
) -> MmResult<(usize, usize)> {
    table
        .query(VirtAddr::from_usize(cursor))
        .map(|(paddr, _, leaf_size)| (paddr.as_usize(), leaf_size))
        .map_err(|_| MmError::BadState(missing))
}

fn validate_forbidden_queries(
    mut query: impl FnMut(usize) -> MmResult<(usize, usize)>,
    image: &Range<usize>,
    forbidden_phys: &[Range<usize>],
) -> MmResult {
    let mut cursor = image.start;
    while cursor < image.end {
        let (paddr, leaf_size) = query(cursor)?;
        let next = next_mapping_boundary(cursor, leaf_size)?;
        let step_end = image.end.min(next);
        let phys_end = paddr
            .checked_add(step_end - cursor)
            .ok_or(MmError::BadState("boot mapping physical range overflows"))?;
        let phys_range = paddr..phys_end;
        if forbidden_phys
            .iter()
            .any(|forbidden| range_intersection(&phys_range, forbidden).is_some())
        {
            return Err(MmError::BadState(
                "critical boot mapping conflicts with a forbidden range",
            ));
        }
        cursor = step_end;
    }
    Ok(())
}

fn boot_paging_error(error: PagingError) -> MmError {
    match error {
        PagingError::NoMemory => MmError::NoMemory,
        PagingError::MappingConflict { .. } => MmError::AlreadyExists,
        PagingError::NotMapped => MmError::BadAddress,
        _ => MmError::BadState("kernel page-table takeover failed"),
    }
}

fn range_intersection(a: &Range<usize>, b: &Range<usize>) -> Option<Range<usize>> {
    let start = a.start.max(b.start);
    let end = a.end.min(b.end);
    (start < end).then_some(start..end)
}

fn page_align_out(range: Range<usize>, page_size: usize) -> MmResult<Range<usize>> {
    if range.start >= range.end {
        return Ok(range);
    }
    if page_size == 0 || !page_size.is_power_of_two() {
        return Err(MmError::Unsupported);
    }
    let mask = page_size - 1;
    let start = range.start & !mask;
    let end = range
        .end
        .checked_add(mask)
        .ok_or(MmError::BadState("forbidden range overflows"))?
        & !mask;
    Ok(start..end)
}

fn merge_ranges(mut ranges: Vec<Range<usize>>) -> Vec<Range<usize>> {
    ranges.retain(|range| range.start < range.end);
    ranges.sort_unstable_by_key(|range| range.start);
    let mut merged: Vec<Range<usize>> = Vec::new();
    for range in ranges {
        if let Some(last) = merged.last_mut()
            && range.start <= last.end
        {
            last.end = last.end.max(range.end);
            continue;
        }
        merged.push(range);
    }
    merged
}

fn page_table_geometry(table: &PageTableRef) -> MmResult<(usize, usize)> {
    let page_size = table
        .mapping_size_for_level(1)
        .ok_or(MmError::BadState("page table has no leaf level"))?;
    if page_size == 0 || !page_size.is_power_of_two() {
        return Err(MmError::BadState("page table page size is invalid"));
    }
    let mut root_level = 1;
    while table.mapping_size_for_level(root_level + 1).is_some() {
        root_level += 1;
    }
    let root_entry_size = table
        .mapping_size_for_level(root_level)
        .ok_or(MmError::BadState("page table has no root level"))?;
    if root_entry_size == 0 {
        return Err(MmError::BadState("page table root entry size is invalid"));
    }
    Ok((page_size, root_entry_size))
}

fn boot_inherit_policy(
    layout: ax_hal::mem::VirtualAddressSpaceLayout,
    regions: &[PhysMemRegion],
    page_size: usize,
) -> MmResult<BootInheritPolicy> {
    let mut image = None;
    if let Some(window) = layout.boot_image() {
        let start = window.start.as_usize();
        let end = window.end.as_usize();
        if start < end {
            if !start.is_multiple_of(page_size) || !end.is_multiple_of(page_size) {
                return Err(MmError::BadState("boot image range is not page aligned"));
            }
            image = Some(start..end);
        }
    }
    let mut forbidden_phys = Vec::new();
    for region in regions {
        if !region.flags.contains(MemRegionFlags::NO_MAP) {
            continue;
        }
        let start = region.paddr.as_usize();
        let end = start
            .checked_add(region.size)
            .ok_or(MmError::BadState("no-map region overflows"))?;
        if start < end {
            forbidden_phys.push(page_align_out(start..end, page_size)?);
        }
    }
    Ok(BootInheritPolicy {
        image,
        forbidden_phys: merge_ranges(forbidden_phys),
    })
}

fn map_runtime_memory_regions(aspace: &mut AddrSpace, regions: &[PhysMemRegion]) -> MmResult {
    for r in regions {
        if r.size == 0 || r.flags.contains(MemRegionFlags::NO_MAP) {
            continue;
        }
        let start_paddr = r.paddr.as_usize();
        let end_paddr = start_paddr
            .checked_add(r.size)
            .ok_or(MmError::BadState("memory region overflows"))?;
        // Only map complete pages that are wholly inside this projected region.
        // Rounding outward could expose an adjacent no-map or non-RAM page.
        let start = checked_align_up_4k(start_paddr)?;
        let end = PhysAddr::from_usize(end_paddr & !(PAGE_SIZE_4K - 1));
        if end <= start {
            continue;
        }
        let size = end - start;
        let vaddr = phys_to_virt(start);

        // Some platforms provide a physical direct map outside the
        // page-table-backed kernel address space. Those ranges must not be
        // inserted into this address space because their low VA bits can alias
        // real page-table mappings such as vmap.
        if aspace.contains_range(vaddr, size) {
            aspace.map_boot_linear(
                vaddr,
                start,
                size,
                reg_flag_to_map_flag(r.flags),
                boot_direct_map_max_leaf_size(r.flags),
            )?;
        }
    }
    Ok(())
}

fn next_mapping_boundary(addr: usize, leaf_size: usize) -> MmResult<usize> {
    if leaf_size == 0 || !leaf_size.is_power_of_two() {
        return Err(MmError::BadState("page mapping size is invalid"));
    }
    let base = addr & !(leaf_size - 1);
    Ok(base.saturating_add(leaf_size))
}

fn compare_mapping_queries(
    mut source: impl FnMut(usize) -> MmResult<(usize, usize)>,
    mut target: impl FnMut(usize) -> MmResult<(usize, usize)>,
    range: Range<usize>,
) -> MmResult {
    let mut cursor = range.start;
    while cursor < range.end {
        let (source_paddr, source_size) = source(cursor)?;
        let (target_paddr, target_size) = target(cursor)?;
        if source_paddr != target_paddr {
            return Err(MmError::BadState(
                "critical page physical address differs from boot mapping",
            ));
        }
        let source_next = next_mapping_boundary(cursor, source_size)?;
        let target_next = next_mapping_boundary(cursor, target_size)?;
        cursor = range.end.min(source_next).min(target_next);
    }
    Ok(())
}

fn validate_critical_queries(
    source: impl FnMut(usize) -> MmResult<(usize, usize)>,
    target: impl FnMut(usize) -> MmResult<(usize, usize)>,
    image: &Option<Range<usize>>,
) -> MmResult {
    if let Some(image) = image {
        compare_mapping_queries(source, target, image.clone())?;
    }
    Ok(())
}

fn validate_critical_mappings(
    source: &PageTableRef,
    target: &PageTableRef,
    image: &Option<Range<usize>>,
) -> MmResult {
    validate_critical_queries(
        |cursor| query_mapping(source, cursor, "critical boot mapping is missing"),
        |cursor| query_mapping(target, cursor, "critical runtime mapping is missing"),
        image,
    )
}

fn inherit_boot_mappings(
    aspace: &mut AddrSpace,
    source: &PageTableRef,
    policy: &BootInheritPolicy,
    root_entry_size: usize,
) -> MmResult {
    let Some(image) = policy.image.as_ref() else {
        return Ok(());
    };
    policy.validate_forbidden_physical(source)?;
    let mut cursor = image.start;
    while cursor < image.end {
        let root_start = (cursor / root_entry_size) * root_entry_size;
        let root_end_checked = root_start.checked_add(root_entry_size);
        let root_end = root_end_checked.unwrap_or(usize::MAX);
        let part_end = image.end.min(root_end);
        let whole_root_allowed =
            root_end_checked.is_some() && image.start <= root_start && image.end >= root_end;
        let target_root_empty = whole_root_allowed && {
            aspace
                .page_table_mut()
                .walk(
                    VirtAddr::from_usize(root_start),
                    VirtAddr::from_usize(root_end),
                )
                .next()
                .is_none()
        };
        if whole_root_allowed && target_root_empty {
            aspace
                .page_table_mut()
                .clone_missing_root_entries_from(
                    source,
                    VirtAddr::from_usize(root_start),
                    root_entry_size,
                )
                .map_err(boot_paging_error)?;
        } else {
            aspace
                .page_table_mut()
                .copy_missing_leaves_from(source, VirtAddr::from_usize(cursor), part_end - cursor)
                .map_err(boot_paging_error)?;
        }
        cursor = part_end;
    }
    Ok(())
}

fn prepare_shared_kernel_roots(aspace: &mut AddrSpace, base: VirtAddr, size: usize) -> MmResult {
    if !ax_hal::mem::user_aspace_needs_kernel_mappings() {
        return Ok(());
    }
    // x86_64 and RISC-V process roots borrow the kernel half once. Keep
    // every top-level directory stable so later vmap/ioremap mutations are
    // made below shared directories, matching Linux's preallocated
    // vmalloc-directory invariant without a second address-space registry.
    aspace
        .page_table_mut()
        .preallocate_shared_root_entries(base, size)
        .map_err(boot_paging_error)
}

/// Returns the globally unique kernel address space.
pub fn kernel_aspace() -> &'static RawSpinLock<AddrSpace> {
    &KERNEL_ASPACE
}

/// Returns whether the global kernel address space has been initialized.
///
/// The direct-map attribute switch has to know this before it takes the lock,
/// because locking an uninitialized [`LazyInit`] panics.
pub(crate) fn kernel_aspace_initialized() -> bool {
    KERNEL_ASPACE.is_inited()
}

fn kernel_page_table_root() -> PhysAddr {
    KERNEL_ASPACE.lock_irqsave().page_table_root()
}

/// Initializes virtual memory management.
///
/// It mainly sets up the kernel virtual memory address space and recreate a
/// fine-grained kernel page table.
pub fn init_memory_management() {
    info!("Initialize virtual memory management...");

    let kernel_aspace = new_kernel_aspace().expect("failed to initialize kernel address space");
    debug!("kernel address space init OK: {kernel_aspace:#x?}");
    KERNEL_ASPACE.init_once(RawSpinLock::new(kernel_aspace));
    unsafe {
        ax_hal::KernelMmu::write_kernel_page_table(kernel_page_table_root());
        ax_hal::KernelMmu::flush_tlb(None);
    }
}

/// Initializes kernel paging for secondary CPUs.
pub fn init_memory_management_secondary() {
    unsafe {
        ax_hal::KernelMmu::write_kernel_page_table(kernel_page_table_root());
        ax_hal::KernelMmu::flush_tlb(None);
    }
}

/// Maps a physical memory region to virtual address space for device access.
pub fn iomap(addr: PhysAddr, size: usize) -> MmResult<VirtAddr> {
    if size == 0 {
        return Err(MmError::InvalidInput("mapping size is zero"));
    }
    addr.as_usize()
        .checked_add(size)
        .ok_or(MmError::InvalidInput("physical address range overflows"))?;
    match ax_hal::mem::prepare_iomap(addr, size, IomapAttrs::DEVICE).map_err(map_iomap_error)? {
        IomapDecision::Mapped(vaddr) => Ok(vaddr),
        IomapDecision::UseGeneric(paddr) => iomap_generic(paddr, size, MappingFlags::DEVICE),
    }
}

/// Maps CPU-owned shared RAM as Normal Write-Back memory.
///
/// This is intended for coherent shared-memory windows whose peers also use
/// cacheable Normal mappings. Device MMIO should continue to use [`iomap`].
pub fn iomap_cached(addr: PhysAddr, size: usize) -> MmResult<VirtAddr> {
    if size == 0 {
        return Err(MmError::InvalidInput("mapping size is zero"));
    }
    addr.as_usize()
        .checked_add(size)
        .ok_or(MmError::InvalidInput("physical address range overflows"))?;
    iomap_generic(addr, size, MappingFlags::empty())
}

/// Maps a physical memory region as Normal Non-cacheable memory.
///
/// This is intended for CPU-owned shared RAM, such as an inter-VM shared-memory
/// window. Device MMIO should continue to use [`iomap`].
pub fn iomap_uncached(addr: PhysAddr, size: usize) -> MmResult<VirtAddr> {
    if size == 0 {
        return Err(MmError::InvalidInput("mapping size is zero"));
    }
    addr.as_usize()
        .checked_add(size)
        .ok_or(MmError::InvalidInput("physical address range overflows"))?;
    iomap_generic(addr, size, MappingFlags::UNCACHED)
}

fn map_iomap_error(err: IomapError) -> MmError {
    match err {
        IomapError::InvalidInput => MmError::InvalidInput("platform I/O mapping request"),
        IomapError::Unsupported => MmError::Unsupported,
    }
}

fn checked_align_up_4k(addr: usize) -> MmResult<PhysAddr> {
    let aligned = addr
        .checked_add(PAGE_SIZE_4K - 1)
        .ok_or(MmError::InvalidInput("aligned physical address overflows"))?
        & !(PAGE_SIZE_4K - 1);
    Ok(PhysAddr::from_usize(aligned))
}

fn iomap_generic(addr: PhysAddr, size: usize, mem_flags: MappingFlags) -> MmResult<VirtAddr> {
    let end = addr
        .as_usize()
        .checked_add(size)
        .ok_or(MmError::InvalidInput("physical address range overflows"))?;
    let virt = phys_to_virt(addr);

    let virt_aligned = virt.align_down_4k();
    let addr_aligned = addr.align_down_4k();
    let size_aligned = checked_align_up_4k(end)? - addr_aligned;
    let offset = addr - addr_aligned;

    let flags = mem_flags | MappingFlags::READ | MappingFlags::WRITE;
    let mut tb = kernel_aspace().lock_irqsave();

    let mapped = if tb.contains_range(virt_aligned, size_aligned) {
        match tb.map_linear(virt_aligned, addr_aligned, size_aligned, flags) {
            Err(MmError::AlreadyExists) => {
                tb.map_linear_overwrite(virt_aligned, addr_aligned, size_aligned, flags)?;
            }
            Err(e) => {
                return Err(e);
            }
            Ok(_) => {}
        }
        virt_aligned
    } else {
        // On platforms where `phys_to_virt()` is a hardware direct map outside
        // the page-table-backed kernel address space, allocate a separate
        // kernel VA and map the device with PTE attributes.
        let range = VirtAddrRange::new(tb.base(), tb.end());
        let mapped = tb
            .find_free_area(tb.base(), size_aligned, range)
            .ok_or(MmError::NoMemory)?;
        tb.map_linear(mapped, addr_aligned, size_aligned, flags)?;
        mapped
    };

    Ok(mapped + offset)
}

/// Visits the active kernel table's physical frames under its IRQ-safe lock.
/// Returns `BadState` if hardware has switched to a different root. The callback
/// must not allocate, sleep, or acquire the kernel address-space lock again.
pub fn visit_active_table_frames<E>(
    visit: impl FnMut(PhysAddr, usize) -> Result<(), E>,
) -> Result<Result<(), E>, MmError> {
    let aspace = kernel_aspace().lock_irqsave();
    if aspace.page_table_root() != ax_hal::KernelMmu::read_kernel_page_table() {
        return Err(MmError::BadState("active kernel page-table root differs"));
    }
    Ok(aspace.visit_table_frames(visit))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn range(start: usize, end: usize) -> Range<usize> {
        start..end
    }

    fn leaf_query(
        leaves: &[(usize, usize, usize)],
    ) -> impl FnMut(usize) -> MmResult<(usize, usize)> + '_ {
        move |cursor| {
            leaves
                .iter()
                .find_map(|&(vaddr, paddr, size)| {
                    (cursor >= vaddr && cursor < vaddr + size)
                        .then_some((paddr + (cursor - vaddr), size))
                })
                .ok_or(MmError::BadState("unmapped test mapping"))
        }
    }

    #[test]
    fn forbidden_alignment_rounds_outward_to_whole_pages() {
        assert_eq!(
            page_align_out(range(0x1001, 0x2001), 0x1000).unwrap(),
            range(0x1000, 0x3000)
        );
        assert_eq!(
            page_align_out(range(0x1000, 0x2000), 0x1000).unwrap(),
            range(0x1000, 0x2000)
        );
    }

    #[test]
    fn overlapping_forbidden_ranges_merge_without_dropping_padding() {
        let merged = merge_ranges(Vec::from([
            range(0x3000, 0x6000),
            range(0x5000, 0x8000),
            range(0x9000, 0xa000),
        ]));
        assert_eq!(
            merged.as_slice(),
            &[range(0x3000, 0x8000), range(0x9000, 0xa000)]
        );
    }

    #[test]
    fn boot_policy_keeps_image_and_rounds_no_map_physical_ranges() {
        let image = VirtAddrRange::try_from(0xffff_ffff_8000_0000usize..0xffff_ffff_8020_0000usize)
            .unwrap();
        let layout = ax_hal::mem::VirtualAddressSpaceLayout::try_new_with_boot_image(
            VirtAddrRange::try_from(0..0x1000usize).unwrap(),
            VirtAddrRange::try_from(0xffff_8000_0000_0000usize..usize::MAX).unwrap(),
            Some(image),
        )
        .unwrap();
        let regions = [PhysMemRegion {
            paddr: PhysAddr::from_usize(0x101001),
            size: 0x1000,
            flags: MemRegionFlags::RESERVED | MemRegionFlags::NO_MAP,
            name: "no-map",
        }];

        let policy = boot_inherit_policy(layout, &regions, 0x1000).unwrap();

        assert_eq!(
            policy.image.as_ref(),
            Some(&range(0xffff_ffff_8000_0000, 0xffff_ffff_8020_0000))
        );
        assert_eq!(
            policy.forbidden_phys.as_slice(),
            &[range(0x101000, 0x103000)]
        );
    }

    #[test]
    fn critical_mapping_comparison_checks_non_first_page_across_leaf_sizes() {
        let source = [(0x4000, 0x10_0000, 0x1000), (0x5000, 0x10_1000, 0x1000)];
        let target = [(0x4000, 0x10_0000, 0x2000)];
        let image = Some(range(0x4000, 0x6000));
        assert!(
            validate_critical_queries(leaf_query(&source), leaf_query(&target), &image).is_ok(),
            "different leaf sizes must match while translations agree"
        );

        let source = [
            (0x4000, 0x10_0000, 0x1000),
            (0x5000, 0x19_0000, 0x1000),
            (0x6000, 0x19_1000, 0x1000),
        ];
        let target = [(0x4000, 0x10_0000, 0x2000), (0x6000, 0x19_1000, 0x1000)];
        let image = Some(range(0x4000, 0x7000));
        let error = validate_critical_queries(leaf_query(&source), leaf_query(&target), &image)
            .unwrap_err();
        assert_eq!(
            error,
            MmError::BadState("critical page physical address differs from boot mapping")
        );
    }

    #[test]
    fn forbidden_image_validation_rejects_non_first_page_no_map_overlap() {
        let image = range(0x4000, 0x8000);
        let source = [
            (0x4000, 0x80_0000, 0x2000),
            (0x6000, 0x90_0000, 0x1000),
            (0x7000, 0x90_1000, 0x1000),
        ];
        let safe = [range(0xa0_0000, 0xa0_1000)];
        assert!(
            validate_forbidden_queries(leaf_query(&source), &image, &safe).is_ok(),
            "unrelated no-map pages must not reject the image"
        );

        let second_page = page_align_out(range(0x80_1001, 0x80_1fff), 0x1000).unwrap();
        let error =
            validate_forbidden_queries(leaf_query(&source), &image, &[second_page]).unwrap_err();
        assert_eq!(
            error,
            MmError::BadState("critical boot mapping conflicts with a forbidden range")
        );

        let later_leaf = page_align_out(range(0x90_0001, 0x90_0fff), 0x1000).unwrap();
        let error =
            validate_forbidden_queries(leaf_query(&source), &image, &[later_leaf]).unwrap_err();
        assert_eq!(
            error,
            MmError::BadState("critical boot mapping conflicts with a forbidden range")
        );
    }
}
