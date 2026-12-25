//! Receives host-injected bytes through the first of two QEMU PLICs.
//!
//! The dual-PLIC QEMU machine gives PLIC0 the contexts of socket 0 harts and
//! PLIC1 the contexts of socket 1 harts. The NS16550 console is attached to
//! PLIC0, while the boot CPU is chosen by firmware and may belong to socket 1.
//! The runtime registers the UART with `Prefer(owner_cpu)` and its worker stays
//! pinned to that CPU; the IRQ line itself must resolve to one reachable CPU.
//! This case proves that the initial registration selects a single legal PLIC0
//! CPU without manual retargeting, that explicit `Fixed` migration through a
//! held shared registration handle moves the line and drains the old producer,
//! and that requesting a CPU outside this controller's reachable domain fails
//! without disturbing the active target.

use core::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use ax_hal::irq::{
    self, CpuId, IrqAffinity, IrqHandle, IrqPlacement, IrqRequest, IrqReturn, ShareMode,
};
use ax_std::os::arceos::{
    driver::{BindingIrq, BindingIrqSource},
    modules::ax_runtime::{console, serial},
};

fn fixed_target(handle: IrqHandle) -> usize {
    match irq::effective_affinity(handle) {
        Ok(IrqAffinity::Fixed(cpu)) => cpu.0,
        other => panic!("serial IRQ must have one fixed target, got {other:?}"),
    }
}

fn cpu_bit(cpu: usize) -> usize {
    1usize
        .checked_shl(cpu as u32)
        .expect("test CPU must fit the sampled CPU mask")
}

struct Phase {
    number: u8,
    marker: &'static str,
    byte: u8,
    target: usize,
}

struct Observer {
    handle: IrqHandle,
    count: Arc<AtomicUsize>,
    cpu_mask: Arc<AtomicUsize>,
}

impl Observer {
    fn receive(&mut self, input: &console::TaskConsoleInput, phase: Phase) {
        irq::synchronize_irq(self.handle).expect("synchronize PLIC0 observer before phase");
        self.cpu_mask.store(0, Ordering::Release);
        let previous_irqs = self.count.load(Ordering::Acquire);
        println!("{}", phase.marker);
        let mut items = [serial::RxItem::default(); 16];
        let count = input
            .read(&mut items)
            .expect("blocking console receive through PLIC0");
        assert_eq!(
            count, 1,
            "phase {} must receive exactly one console item",
            phase.number
        );
        match items[0] {
            serial::RxItem::Byte { byte, flag } => {
                assert_eq!(
                    flag,
                    serial::RxFlag::Normal,
                    "phase {} received an error flag {flag:?}",
                    phase.number
                );
                assert_eq!(
                    byte, phase.byte,
                    "unexpected PLIC0 serial payload in phase {}",
                    phase.number
                );
            }
            other => panic!(
                "phase {} expected RxItem::Byte, got {other:?}",
                phase.number
            ),
        }
        // Reading returns once the worker publishes the item; the observer
        // action may still be returning on its target CPU. Wait for the
        // complete dispatch before sampling its CPU mask and count.
        irq::synchronize_irq(self.handle).expect("synchronize PLIC0 observer");
        assert_eq!(
            fixed_target(self.handle),
            phase.target,
            "phase {}: effective PLIC0 target changed",
            phase.number
        );
        let mask = self.cpu_mask.load(Ordering::Acquire);
        assert_eq!(
            mask,
            cpu_bit(phase.target),
            "phase {}: PLIC0 IRQ mask {mask:#b} did not match the target CPU {}",
            phase.number,
            phase.target
        );
        let irqs = self.count.load(Ordering::Acquire);
        assert!(
            irqs > previous_irqs,
            "phase {} arrived without a new PLIC0 IRQ; previous count {previous_irqs}, current {irqs}",
            phase.number
        );
        println!(
            "phase {}: PLIC0 IRQ mask {mask:#b}, target CPU {}, count {irqs}",
            phase.number, phase.target
        );
    }
}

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
    let binding = runtime
        .info()
        .irq
        .clone()
        .expect("serial RX requires a hardware IRQ");
    // The firmware interrupt-parent is the controller instance identity. Do not
    // infer it from domain registration order.
    let firmware_controller = match &binding {
        BindingIrq::Source(BindingIrqSource::FdtInterrupt(spec)) => spec.controller,
        other => panic!("NS16550 must receive a firmware interrupt-parent binding, got {other:?}"),
    };
    let irq = ax_runtime::irq::resolve_binding_irq(binding).expect("resolve NS16550 IRQ");

    let plics = somehal::irq::domains_by_kind(somehal::irq::IrqDomainKind::RiscvPlic);
    assert_eq!(
        plics.len(),
        2,
        "the dual-PLIC case requires exactly two PLIC roots"
    );
    let domain =
        somehal::irq::domain_by_id(irq.domain).expect("serial IRQ domain must be registered");
    assert_eq!(
        domain.owner, firmware_controller,
        "the NS16550 interrupt-parent must own the registered serial IRQ domain"
    );

    let socket0_cpus = [
        someboot::smp::cpu_id_to_idx(0).expect("socket0 hart 0 must be discovered"),
        someboot::smp::cpu_id_to_idx(1).expect("socket0 hart 1 must be discovered"),
    ];
    assert_ne!(
        socket0_cpus[0], socket0_cpus[1],
        "the two socket0 harts must map to distinct logical CPUs"
    );
    let reachable = irq::reachable_cpus(irq).expect("query PLIC0 reachable CPUs");
    for &cpu in &socket0_cpus {
        assert!(
            reachable.contains(CpuId(cpu)),
            "PLIC0 must be able to reach socket0 logical CPU {cpu}"
        );
    }

    let irq_count = Arc::new(AtomicUsize::new(0));
    let irq_cpu_mask = Arc::new(AtomicUsize::new(0));
    let callback_count = Arc::clone(&irq_count);
    let callback_cpu_mask = Arc::clone(&irq_cpu_mask);
    // Shared actions must match the runtime UART handler's hard IRQ mode. The
    // observer uses Default placement so registration only observes the line
    // and cannot change its active target.
    let observer = IrqRequest::new(move |context| {
        let cpu_bit = 1usize.checked_shl(context.cpu.0 as u32).unwrap_or(0);
        callback_cpu_mask.fetch_or(cpu_bit, Ordering::AcqRel);
        callback_count.fetch_add(1, Ordering::AcqRel);
        // The runtime console handler owns the UART registers and consumes the
        // byte; this observer only records which CPU the PLIC delivered to.
        IrqReturn::Unhandled
    })
    .hard_handler()
    .share_mode(ShareMode::Shared)
    .placement(IrqPlacement::Default);
    let handle = irq::request_irq(irq, observer).expect("register PLIC0 UART IRQ observer");

    let initial_target = fixed_target(handle);
    assert!(
        reachable.contains(CpuId(initial_target)),
        "initial PLIC0 target CPU {initial_target} must be reachable"
    );
    assert!(
        socket0_cpus.contains(&initial_target),
        "initial PLIC0 target CPU {initial_target} must belong to socket0 {socket0_cpus:?}"
    );
    assert_eq!(
        irq::reachable_cpus(irq).expect("query PLIC0 reachable CPUs"),
        reachable,
        "observer registration must not change controller reachability"
    );

    let input = console::take_input().expect("take exclusive console input");
    let mut observer = Observer {
        handle,
        count: irq_count,
        cpu_mask: irq_cpu_mask,
    };

    // Phase 1: no manual retargeting. The registration-time placement alone
    // must have selected one reachable CPU and delivered the byte there.
    assert_eq!(fixed_target(handle), initial_target);
    observer.receive(
        &input,
        Phase {
            number: 1,
            marker: "PLIC0_SERIAL_RX_READY",
            byte: b'Z',
            target: initial_target,
        },
    );

    // Phase 2: migrate explicitly with Fixed through the shared observer's own
    // registration handle to the other socket0 CPU. The new byte must arrive
    // on the new target only, proving the controller accepted the move and the
    // old producer drained.
    let second_target = socket0_cpus
        .into_iter()
        .find(|&cpu| cpu != initial_target)
        .expect("socket0 must contain a second CPU");
    assert!(
        reachable.contains(CpuId(second_target)),
        "second PLIC0 target CPU {second_target} must be reachable"
    );
    irq::set_affinity(handle, IrqPlacement::Fixed(CpuId(second_target))).unwrap_or_else(|error| {
        panic!("migrate PLIC0 serial IRQ to logical CPU {second_target}: {error:?}")
    });
    assert_eq!(
        fixed_target(handle),
        second_target,
        "controlled migration must commit the new target"
    );
    observer.receive(
        &input,
        Phase {
            number: 2,
            marker: "PLIC0_SERIAL_RX_READY_2",
            byte: b'Y',
            target: second_target,
        },
    );

    // Phase 3: a CPU outside this controller's context table must be rejected
    // instead of silently being applied or falling back to another PLIC. The
    // rejected migration must leave the previous target and line untouched.
    let foreign_cpu = (0..someboot::smp::cpu_count())
        .find(|cpu| !socket0_cpus.contains(cpu))
        .expect("the dual-socket topology needs a CPU outside PLIC0");
    assert!(
        !reachable.contains(CpuId(foreign_cpu)),
        "foreign CPU {foreign_cpu} must not be reachable by PLIC0"
    );
    match irq::set_affinity(handle, IrqPlacement::Fixed(CpuId(foreign_cpu))) {
        Err(irq::IrqError::InvalidCpu) => {}
        other => panic!("PLIC0 accepted a target CPU {foreign_cpu} without a context: {other:?}"),
    }
    assert_eq!(
        fixed_target(handle),
        second_target,
        "a rejected migration must preserve the previous serial target"
    );
    assert_eq!(
        irq::reachable_cpus(irq).expect("query PLIC0 reachable CPUs"),
        reachable,
        "a rejected migration must not change controller reachability"
    );
    observer.receive(
        &input,
        Phase {
            number: 3,
            marker: "PLIC0_SERIAL_RX_READY_3",
            byte: b'X',
            target: second_target,
        },
    );
    println!("PLIC0 rejected foreign target CPU {foreign_cpu}");
    println!("PLIC0 UART IRQ {irq:?} stayed within socket0 CPUs {socket0_cpus:?}");

    // Restore the line target before unloading the observer registration.
    irq::set_affinity(handle, IrqPlacement::Fixed(CpuId(initial_target)))
        .expect("restore PLIC0 serial IRQ target");
    assert_eq!(
        fixed_target(handle),
        initial_target,
        "restore must return the line to its initial target"
    );
    irq::disable_irq(handle).unwrap();
    irq::free_irq(handle).unwrap();
    println!("ARCEOS_RISCV_PLIC0_UART_PASSED");
    Ok(())
}
