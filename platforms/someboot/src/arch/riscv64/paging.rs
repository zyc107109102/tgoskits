use core::arch::asm;

use page_table_generic::MapConfig;

use crate::{
    console::print_mapping,
    mem::{
        __kimage_va, ArchLayoutConstraints, BootLayout, MemAttributes, PteConfig, page_size,
        plan_layout,
    },
    smp::PerCpuMeta,
};

pub fn enable_mmu() -> ! {
    if let Err(err) = setup_page_table() {
        panic!("failed to setup riscv64 page table: {err:?}");
    }

    let mmu_entry_phys = super::entry::mmu_entry as *const () as usize;
    // The primary record remains on the dedicated linker boot stack. The
    // runtime stack is a distinct allocation, so its existing top-of-stack ABI
    // does not need a boot-record reservation.
    let v_sp = crate::smp::primary_stack_top_virtual()
        .expect("primary reserved stack must be addressable before final per-CPU initialization");
    let v_entry = __kimage_va(mmu_entry_phys) as usize;

    println!("MMU Entry point at physical address: {:#x}", mmu_entry_phys);
    println!("Enabling MMU...");

    super::write_satp(crate::mem::mmu::boot_table_addr());

    println!("MMU enabled, jumping to {v_entry:#x}, sp={v_sp:#x}");

    unsafe {
        asm!(
            "mv sp, {sp}",
            "jr {entry}",
            sp = in(reg) v_sp,
            entry = in(reg) v_entry,
            options(noreturn)
        );
    }
}

pub fn enable_mmu_secondary(cpu_boot_info_paddr: usize) -> ! {
    // SAFETY: `_secondary_entry` constructs this record in its reserved stack
    // slot before entering Rust, and the early identity mapping keeps the
    // physical address readable across the SATP transition. Read the scalar
    // field directly because this function still runs with MMU disabled;
    // calling the validated Rust record parser would access the virtual stack
    // protector guard before the identity page table is installed.
    let cpu_meta_paddr = unsafe {
        core::ptr::read((cpu_boot_info_paddr + super::boot::CPU_META_PADDR_OFFSET) as *const usize)
    };
    let meta = unsafe { &*(cpu_meta_paddr as *const PerCpuMeta) };
    let v_sp = meta.stack_top_virt - super::boot::STACK_SIZE;
    let v_entry = meta.entry_virt;
    let trampoline_phys = super::entry::secondary_mmu_entry as *const () as usize;
    let secondary_entry_phys = crate::entry::secondary_entry as *const () as usize;
    let v_trampoline = v_entry.wrapping_add(trampoline_phys.wrapping_sub(secondary_entry_phys));

    super::write_satp(meta.boot_table_paddr);

    // SAFETY: the boot page table maps both the virtual stack and trampoline;
    // the explicit a0/a1 operands establish the trampoline's register ABI.
    unsafe {
        asm!(
            "mv sp, {sp}",
            "jr {trampoline}",
            in("a0") cpu_boot_info_paddr,
            in("a1") v_entry,
            sp = in(reg) v_sp,
            trampoline = in(reg) v_trampoline,
            options(noreturn)
        );
    }
}

fn setup_page_table() -> anyhow::Result<()> {
    println!("Mapping early memory regions...");

    let ram = crate::fdt::memories()
        .map_err(|error| anyhow::anyhow!("invalid FDT RAM description: {error:?}"))?;
    let image_mapping = crate::mem::kimage_mapping_range();
    let cpu_area_region = crate::smp::cpu_area_region();
    let constraints = ArchLayoutConstraints {
        address_space: crate::mem::virtual_address_space()
            .map_err(|error| anyhow::anyhow!("invalid RISC-V virtual-address layout: {error:?}"))?,
        page_size: page_size(),
        // The boot page table uses the Sv39 walker selected by `write_satp`.
        va_bits: 39,
        direct_map_virt_start: Some(super::addrspace::PAGE_OFFSET),
        image_virt_start: crate::consts::VM_LOAD_ADDRESS,
        cpu_area_virt_offset: None,
    };
    // Plan with the extent the boot table maps, so the image-vs-CPU-area
    // overlap check covers the page-aligned tail instead of only the bytes the
    // image occupies.
    let layout = plan_layout(
        &constraints,
        &ram,
        image_mapping.clone(),
        cpu_area_region.clone(),
    )
    .map_err(|error| anyhow::anyhow!("invalid RISC-V boot memory layout: {error}"))?;
    // Publish before the table is installed so the conversion fast paths use
    // the same description that built it. No secondary CPU is running yet.
    unsafe { crate::mem::publish_boot_layout(layout.clone()) };

    let k_start = layout.image.phys_range().start;
    let mut table = crate::mem::mmu::new_boot_table();

    let ram_pte = PteConfig {
        read: true,
        writable: true,
        executable: true,
        mem_attr: MemAttributes::Normal,
        ..Default::default()
    };

    for memory in ram.iter().cloned() {
        let start = memory.start;
        let size = memory.len();
        if size == 0 {
            continue;
        }

        print_mapping("Ram", start, start, size);

        table.map(&MapConfig {
            vaddr: start.into(),
            paddr: start.into(),
            size,
            pte: ram_pte,
            allow_huge: true,
            flush: false,
        })?;

        let high = layout
            .direct_map
            .and_then(|map| map.phys_to_virt(start))
            .ok_or_else(|| anyhow::anyhow!("RISC-V layout has no RAM direct map"))?;
        if high != start {
            print_mapping("Ram", high, start, size);
            table.map(&MapConfig {
                vaddr: high.into(),
                paddr: start.into(),
                size,
                pte: ram_pte,
                allow_huge: true,
                flush: false,
            })?;
        }
    }

    let v_start = __kimage_va(k_start) as usize;
    anyhow::ensure!(
        v_start == layout.image.virt_range().start,
        "kernel image virtual address {v_start:#x} disagrees with the planned {:#x}",
        layout.image.virt_range().start
    );
    let size = layout.image.size();

    if !is_ram_alias(&layout, v_start, k_start) {
        print_mapping("KImage", v_start, k_start, size);

        table.map(&MapConfig {
            vaddr: v_start.into(),
            paddr: k_start.into(),
            size,
            pte: ram_pte,
            allow_huge: true,
            flush: false,
        })?;
    }

    // Per-CPU data lives in RAM that is already direct-mapped above. The
    // planner proved the reservation is inside that map; keep this check
    // because a mismatch here would make every CPU-local access fault later.
    anyhow::ensure!(
        layout.cpu_area.phys_range().start == cpu_area_region.start,
        "reserved CPU area {cpu_area_region:#x?} is not covered by the planned RAM direct map"
    );

    let tb_addr = table.root_paddr();
    println!(
        "Boot page table at physical address: {:#x}",
        tb_addr.as_usize()
    );

    crate::mem::mmu::set_boot_table(table);

    Ok(())
}

fn is_ram_alias(layout: &BootLayout, vaddr: usize, paddr: usize) -> bool {
    vaddr == paddr || layout.direct_map.and_then(|map| map.phys_to_virt(paddr)) == Some(vaddr)
}
