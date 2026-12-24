//! Non-coherent DMA support for the FML13V03 (ESWIN EIC7702) board.
//!
//! The SiFive P670 cores of this board implement neither Svpbmt nor a
//! cache-management extension for the cacheable PMA, so the generic
//! `MappingFlags::UNCACHED` page attribute has no hardware effect and the
//! platform `dcache_range` hook only issues a memory fence. Following the
//! vendor kernel, uncached CPU access to coherent buffers uses the EIC7702
//! "sys port" alias of the same DRAM, and streaming DMA ownership changes
//! flush the SiFive composable cache (L3) through its FLUSH64 register.

use core::sync::atomic::{AtomicUsize, Ordering};

use ax_memory_addr::{PhysAddr, VirtAddr};

use crate::hal::mem::DCacheOp;

/// Die 0 memory window in the cached "memory port" address map, the size its
/// uncached "sys port" alias covers, and the start of that alias window.
const DIE0_MEM_START: usize = 0x8000_0000;
const DIE0_MEM_SIZE: usize = 0x8_0000_0000;
const DIE0_SYS_START: usize = 0xC0_0000_0000;

/// Die 1 memory window and its alias window.
const DIE1_MEM_START: usize = 0x20_0000_0000;
const DIE1_MEM_SIZE: usize = 0x8_0000_0000;
const DIE1_SYS_START: usize = 0xE0_0000_0000;

/// Interleaved dual-die memory window and its alias window.
const INTERLEAVE_MEM_START: usize = 0x40_0000_0000;
const INTERLEAVE_MEM_SIZE: usize = 0x10_0000_0000;
const INTERLEAVE_SYS_START: usize = 0x100_0000_0000;

/// Control registers of the per-die SiFive composable cache.
const CCACHE_DIE0_BASE: usize = 0x0201_0000;
const CCACHE_DIE1_BASE: usize = 0x2201_0000;
const CCACHE_MAP_SIZE: usize = 0x4000;
/// Write-only FLUSH64 register: a 64-byte aligned physical line address
/// written here is written back and invalidated from the cache hierarchy.
const CCACHE_FLUSH64: usize = 0x200;
const CCACHE_LINE_SIZE: usize = 64;
const CCACHE_LINE_MASK: usize = CCACHE_LINE_SIZE - 1;

/// Kernel virtual bases of the two mapped cache control register blocks, or 0
/// while the mapping is unavailable.
static CCACHE_VA: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];

/// Maps the cache control registers. Called once after the kernel address
/// space exists and before any DMA allocation or mapping.
pub(crate) fn init() {
    for (slot, base) in [CCACHE_DIE0_BASE, CCACHE_DIE1_BASE].into_iter().enumerate() {
        match ax_mm::iomap(PhysAddr::from_usize(base), CCACHE_MAP_SIZE) {
            Ok(va) => CCACHE_VA[slot].store(va.as_usize(), Ordering::Release),
            Err(err) => warn!("fml13v03-dma: failed to map cache control at {base:#x}: {err:?}"),
        }
    }
}

/// Returns the address the CPU must use for uncached accesses to `paddr`.
pub(crate) fn uncached_paddr(paddr: PhysAddr) -> PhysAddr {
    PhysAddr::from_usize(uncached_alias(paddr.as_usize()))
}

fn uncached_alias(addr: usize) -> usize {
    let alias = |mem_start: usize, mem_size: usize, sys_start: usize| {
        (mem_start..mem_start + mem_size)
            .contains(&addr)
            .then(|| sys_start + (addr - mem_start))
    };
    alias(DIE0_MEM_START, DIE0_MEM_SIZE, DIE0_SYS_START)
        .or_else(|| alias(DIE1_MEM_START, DIE1_MEM_SIZE, DIE1_SYS_START))
        .or_else(|| {
            alias(
                INTERLEAVE_MEM_START,
                INTERLEAVE_MEM_SIZE,
                INTERLEAVE_SYS_START,
            )
        })
        .unwrap_or(addr)
}

/// Completes a non-coherent DMA ownership change for `size` bytes at `addr`.
///
/// The cache controller has no separate clean and invalidate command: FLUSH64
/// writes back dirty lines and removes the lines from the cache hierarchy, so
/// every direction uses the same operation, as in the vendor kernel.
pub(crate) fn maintain_cache(_op: DCacheOp, addr: VirtAddr, size: usize) {
    if size == 0 {
        return;
    }
    let paddr = crate::hal::mem::virt_to_phys(addr).as_usize();
    let (start, end) = flush_range(paddr, size);
    core::sync::atomic::fence(Ordering::SeqCst);
    if in_window(start, end, DIE0_MEM_START, DIE0_MEM_SIZE) {
        flush_lines(start, end, |_| 0);
    } else if in_window(start, end, DIE1_MEM_START, DIE1_MEM_SIZE) {
        flush_lines(start, end, |_| 1);
    } else if in_window(start, end, INTERLEAVE_MEM_START, INTERLEAVE_MEM_SIZE) {
        // Each interleaved line belongs to the die selected by address bits
        // 18 and 8, as in the vendor cache driver.
        flush_lines(start, end, |line| {
            usize::from(((line & 0x4_0000) != 0) ^ ((line & 0x100) != 0))
        });
    }
    core::sync::atomic::fence(Ordering::SeqCst);
}

/// Returns whether the line range `start..end` lies inside the memory window
/// `mem_start..mem_start + mem_size`.
fn in_window(start: usize, end: usize, mem_start: usize, mem_size: usize) -> bool {
    start >= mem_start && end <= mem_start + mem_size
}

/// Returns the 64-byte aligned line range covering `size` bytes at `paddr`.
fn flush_range(paddr: usize, size: usize) -> (usize, usize) {
    let start = paddr & !CCACHE_LINE_MASK;
    let end = paddr.saturating_add(size).saturating_add(CCACHE_LINE_MASK) & !CCACHE_LINE_MASK;
    (start, end)
}

/// Flushes every 64-byte line in `start..end` through the cache control block
/// of the die returned by `select`.
fn flush_lines(start: usize, end: usize, select: impl Fn(usize) -> usize) {
    let bases = [
        CCACHE_VA[0].load(Ordering::Acquire),
        CCACHE_VA[1].load(Ordering::Acquire),
    ];
    let mut line = start;
    while line < end {
        let base = bases[select(line)];
        if base != 0 {
            // SAFETY: `base` is the mapped control block of one composable
            // cache, so `base + CCACHE_FLUSH64` is the aligned 64-bit FLUSH64
            // register. The volatile write has no register side effect on the
            // CPU beyond the flush the hardware performs for `line`.
            unsafe {
                ((base + CCACHE_FLUSH64) as *mut u64).write_volatile(line as u64);
            }
        }
        line += CCACHE_LINE_SIZE;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uncached_alias_uses_the_sys_port_window_of_each_die() {
        assert_eq!(uncached_alias(0x8000_0000), DIE0_SYS_START);
        assert_eq!(uncached_alias(0x8400_0000), 0xC0_0400_0000);
        assert_eq!(uncached_alias(0x2fdae_9000), 0xC2_7dae_9000);
        assert_eq!(uncached_alias(0x2_0000_0000), DIE1_SYS_START);
        assert_eq!(uncached_alias(0x20_0000_0001), DIE1_SYS_START + 1);
        assert_eq!(uncached_alias(0x40_0000_0000), INTERLEAVE_SYS_START);
        assert_eq!(uncached_alias(0x5900_0000), 0x5900_0000);
        assert_eq!(uncached_alias(0xC0_0400_0000), 0xC0_0400_0000);
    }

    #[test]
    fn flush_range_covers_partial_lines() {
        assert_eq!(flush_range(0x2fdae_9000, 8), (0x2fdae_9000, 0x2fdae_9040));
        assert_eq!(flush_range(0x2fdae_9008, 8), (0x2fdae_9000, 0x2fdae_9040));
        assert_eq!(flush_range(0x2fdae_9038, 1), (0x2fdae_9000, 0x2fdae_9040));
        assert_eq!(flush_range(0x2fdae_9000, 128), (0x2fdae_9000, 0x2fdae_9080));
    }
}
