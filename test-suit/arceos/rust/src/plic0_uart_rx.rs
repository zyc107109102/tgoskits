//! Receives one host-injected byte through the first of two QEMU PLICs.
//!
//! The dual-PLIC QEMU machine gives PLIC0 the contexts of socket 0 harts and
//! PLIC1 the contexts of socket 1 harts. The NS16550 console is attached to
//! PLIC0, while the boot CPU is chosen by firmware and may belong to socket 1.
//! This case proves that a real UART IRQ is still claimed and dispatched
//! through the PLIC0 endpoint set, that the runtime console did not fall back to
//! polling because the boot CPU had no context in that controller, and that
//! `set_affinity` moves the PLIC0 target to the requested socket0 CPU.

use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;

use ax_std::os::arceos::modules::ax_runtime::{console, serial};

pub fn run() -> crate::TestResult {
    let runtime = serial::runtimes()
        .iter()
        .find(|runtime| console::is_active(runtime))
        .expect("PLIC0 routing regression requires an active runtime console");
    assert_eq!(
        runtime.info().name,
        "NS16550 UART",
        "the QEMU case must select the NS16550 console"
    );
    assert!(
        runtime.info().irq.is_some(),
        "serial RX requires a hardware IRQ"
    );
    let binding = runtime
        .info()
        .irq
        .clone()
        .expect("serial IRQ binding checked above");
    let irq = ax_runtime::irq::resolve_binding_irq(binding).expect("resolve NS16550 IRQ");

    // The QEMU DTB enumerates interrupt-controller@c000000 (PLIC0) before
    // interrupt-controller@c600000 (PLIC1), and the NS16550 interrupt-parent is
    // the PLIC0 node. Registration order therefore identifies the controller
    // the runtime resolved from the device tree.
    let plics = somehal::irq::domains_by_kind(somehal::irq::IrqDomainKind::RiscvPlic);
    assert_eq!(
        plics.len(),
        2,
        "the dual-PLIC case requires exactly two PLIC roots"
    );
    assert_eq!(
        irq.domain, plics[0].id,
        "the NS16550 interrupt-parent must resolve to PLIC0 (the first PLIC root)"
    );

    let socket0_cpus = [
        someboot::smp::cpu_id_to_idx(0).expect("socket0 hart 0 must be discovered"),
        someboot::smp::cpu_id_to_idx(1).expect("socket0 hart 1 must be discovered"),
    ];
    let socket0_cpu_mask = socket0_cpus
        .into_iter()
        .fold(0, |mask, cpu| mask | (1usize << cpu));

    let irq_count = Arc::new(AtomicUsize::new(0));
    let irq_cpu_mask = Arc::new(AtomicUsize::new(0));
    let invalid_cpu = Arc::new(AtomicBool::new(false));
    let callback_count = Arc::clone(&irq_count);
    let callback_cpu_mask = Arc::clone(&irq_cpu_mask);
    let callback_invalid_cpu = Arc::clone(&invalid_cpu);
    let callback_socket0_cpu_mask = socket0_cpu_mask;
    let handle = axklib::irq::request_shared(irq, move |context| {
        let cpu = context.cpu.0;
        let cpu_bit = 1usize.checked_shl(cpu as u32).unwrap_or(0);
        if cpu_bit != 0 && callback_socket0_cpu_mask & cpu_bit != 0 {
            callback_cpu_mask.fetch_or(cpu_bit, Ordering::AcqRel);
        } else {
            callback_invalid_cpu.store(true, Ordering::Release);
        }
        callback_count.fetch_add(1, Ordering::AcqRel);
        // The runtime console handler owns the UART registers and consumes the
        // byte; this observer only records which CPU the PLIC delivered to.
        axklib::irq::IrqReturn::Unhandled
    })
    .expect("register PLIC0 UART IRQ observer");

    let input = console::take_input().expect("take exclusive console input");
    // Both tests move the real PLIC0 target: the second phase can only land on
    // the new CPU if the controller accepted and applied the affinity change.
    let target_cpus = [socket0_cpus[0], socket0_cpus[1]];
    assert_ne!(
        target_cpus[0], target_cpus[1],
        "the two socket0 CPUs must be distinct logical CPUs"
    );
    let mut previous_irqs = None;
    for (phase, marker, byte, target) in [
        (1, "PLIC0_SERIAL_RX_READY", b'Z', target_cpus[0]),
        (2, "PLIC0_SERIAL_RX_READY_2", b'Y', target_cpus[1]),
    ] {
        irq_cpu_mask.store(0, Ordering::Release);
        ax_hal::irq::set_affinity(
            irq,
            ax_hal::irq::IrqAffinity::Fixed(ax_hal::irq::CpuId(target)),
        )
        .unwrap_or_else(|error| {
            panic!("phase {phase}: retarget PLIC0 to logical CPU {target} failed: {error:?}")
        });

        println!("{marker}");
        let mut items = [serial::RxItem::default(); 16];
        let count = input
            .read(&mut items)
            .expect("blocking console receive through PLIC0");
        assert!(count > 0, "phase {phase} byte was not received");
        let mut wanted = serial::RxItem::default();
        if let serial::RxItem::Byte { byte: actual, .. } = &mut wanted {
            *actual = byte;
        }
        assert_eq!(
            items[0], wanted,
            "unexpected PLIC0 serial payload in phase {phase}"
        );
        let mask = irq_cpu_mask.load(Ordering::Acquire);
        assert_eq!(
            mask,
            1usize << target,
            "phase {phase}: PLIC0 IRQ mask {mask:#b} did not match the fixed target CPU {target}"
        );
        println!("phase {phase}: PLIC0 IRQ mask {mask:#b}, fixed target CPU {target}");
        let irqs = irq_count.load(Ordering::Acquire);
        match previous_irqs {
            None => previous_irqs = Some(irqs),
            Some(first) => {
                // A PLIC only re-arms the source after a successful
                // completion, so the second byte proves the first claim was
                // completed instead of being left claimed.
                assert!(
                    irqs > first,
                    "phase 2 arrived without a new PLIC0 interrupt; the first claim was not \
                     completed"
                );
            }
        }
    }

    assert!(
        irq_count.load(Ordering::Acquire) > 0,
        "the bytes arrived without a PLIC0 interrupt (polling fallback?)"
    );
    assert!(
        !invalid_cpu.load(Ordering::Acquire),
        "PLIC0 IRQ {irq:?} ran outside socket0 logical CPUs {socket0_cpus:?}"
    );
    // A CPU outside this controller's context table must be rejected instead
    // of silently being applied or falling back to another PLIC.
    let foreign_cpu = (0..someboot::smp::cpu_count())
        .find(|cpu| !socket0_cpus.contains(cpu))
        .expect("the dual-socket topology needs a CPU outside PLIC0");
    match ax_hal::irq::set_affinity(
        irq,
        ax_hal::irq::IrqAffinity::Fixed(ax_hal::irq::CpuId(foreign_cpu)),
    ) {
        Err(ax_hal::irq::IrqError::InvalidCpu) => {}
        other => panic!("PLIC0 accepted a target CPU {foreign_cpu} without a context: {other:?}"),
    }
    println!("PLIC0 rejected foreign target CPU {foreign_cpu}");
    println!("PLIC0 UART IRQ {irq:?} stayed within socket0 CPUs {socket0_cpus:?}");

    axklib::irq::disable(handle).unwrap();
    axklib::irq::free(handle).unwrap();
    println!("ARCEOS_RISCV_PLIC0_UART_PASSED");
    Ok(())
}
