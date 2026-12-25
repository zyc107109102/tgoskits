//! Interrupt-domain, controller, routing, and IPI management.

pub use rdif_intc;
/// Alias for the framework IRQ identifier passed to interrupt controllers.
pub type ControllerIrqId = irq_framework::IrqId;
pub use irq_framework::{
    AcpiGsiController, AcpiGsiRoute, AcpiIrqPolarity, AcpiIrqTrigger, CpuId, HwIrq, IrqAffinity,
    IrqDomainId, IrqError, IrqId, IrqSource, IrqTrigger,
};
use rdrive::DeviceId;

use crate::{arch::Plat, common::PlatOp};

mod active;
mod control;
mod domain;
#[cfg(any(test, target_arch = "riscv64", target_arch = "aarch64"))]
pub(crate) mod endpoint;
mod route;
mod topology;

#[cfg(target_arch = "riscv64")]
pub use active::RiscvPlicClaim;
pub use active::{ActiveIrq, begin_irq};
pub use control::{
    irq_line_state, irq_reachable_cpus, set_controller_irq_affinity, set_controller_irq_enabled,
    validate_controller_irq,
};
pub(crate) use domain::with_intc_by_domain;
#[cfg(target_arch = "riscv64")]
pub(crate) use domain::with_intc_by_domain_filtered;
#[cfg(axtest)]
pub use domain::with_irq_domains_locked_for_test;
pub use domain::{
    CPU_LOCAL_IRQ_DOMAIN, IrqDomain, IrqDomainInstanceKey, IrqDomainKind, IrqDomainLookupError,
    X86_LAPIC_DOMAIN, domain_by_id, domains_by_kind, domains_by_owner, intc_by_domain,
    register_child, register_root, unique_domain,
};
#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
pub(crate) use route::{bind_irq_route, unbind_irq_route};
pub use route::{parent_irq_for_leaf, resolve_irq_route};

/// Target specification for one inter-processor interrupt delivery.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IpiTarget {
    /// Send to the current CPU.
    Current,
    /// Send to a specific CPU.
    Cpu(
        /// Logical identifier of the target CPU.
        CpuId,
    ),
}

/// Translates and configures an FDT IRQ descriptor through `irq_parent`.
pub fn irq_setup_by_fdt(irq_parent: DeviceId, irq_cell: &[u32]) -> Result<IrqId, IrqError> {
    let mut intc = rdrive::get::<rdif_intc::Intc>(irq_parent)
        .map_err(|_| IrqError::Unsupported)?
        .lock()
        .map_err(|_| IrqError::Controller)?;
    debug!("Setting up IRQ {:?}", irq_cell);
    let translation = intc.translate_fdt(irq_cell)?;
    intc.configure(&translation)?;
    Ok(translation.id)
}

/// Enables or disables `irq`, applying the operation to its parent hardware
/// line when `irq` is a routed leaf.
pub fn irq_set_enable(irq: IrqId, enable: bool) -> Result<(), IrqError> {
    debug!("Setting IRQ {:?} enable to {}", irq, enable);
    Plat::irq_set_enable(parent_irq_for_leaf(irq).unwrap_or(irq), enable)
}

/// Sets the hardware affinity of `irq`, applying it to the parent hardware line
/// when `irq` is a routed leaf.
pub fn irq_set_affinity(irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
    Plat::irq_set_affinity(parent_irq_for_leaf(irq).unwrap_or(irq), affinity)
}

/// Sends the inter-processor interrupt identified by `irq` to `target`.
pub fn send_ipi(irq: IrqId, target: IpiTarget) -> Result<(), IrqError> {
    Plat::send_ipi(irq, target)
}

/// Returns the framework IRQ identifier used for inter-processor interrupts.
pub fn ipi_irq() -> IrqId {
    Plat::ipi_irq()
}

/// Returns the framework IRQ identifier used by the system timer.
pub fn systick_irq() -> IrqId {
    Plat::systick_irq()
}

/// Boot role of the CPU whose interrupt state is being initialized.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CpuBootRole {
    /// The primary boot CPU.
    Primary,
    /// A secondary CPU released after the primary boot.
    Secondary,
}

/// Probes pre-kernel interrupt controllers and initializes boot IRQ state for
/// the primary CPU identified by logical index `cpu_id`.
///
/// If the device registry is not initialized, probes are skipped and only
/// architecture CPU state is initialized. Returns [`IrqError::Controller`] when
/// a required controller probe fails; optional MSI probe failures are ignored.
pub fn init_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
    if rdrive::is_initialized() {
        finish_boot_irq_probe_stage(
            BootIrqProbeStage::Required("CLK/INTC/TIMER"),
            rdrive::probe_pre_kernel_until(rdrive::register::ProbePriority::TIMER, true),
        )?;
        finish_boot_irq_probe_stage(
            BootIrqProbeStage::Optional("MSI"),
            rdrive::probe_pre_kernel_until(rdrive::register::ProbePriority::MSI, false),
        )?;
    } else {
        warn!("rdrive is not initialized; skip boot IRQ probe");
    }

    // Seal root domains, validate hierarchy, publish frozen endpoints and
    // routes, then initialize this CPU. The architecture opens external
    // interrupts only in the final local initialization step.
    topology::finalize_irq_topology(cpu_id)?;
    Plat::init_boot_irq_cpu(cpu_id, CpuBootRole::Primary)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum BootIrqProbeStage {
    Required(&'static str),
    Optional(&'static str),
}

fn finish_boot_irq_probe_stage(
    stage: BootIrqProbeStage,
    result: Result<(), rdrive::ProbeError>,
) -> Result<(), IrqError> {
    let Err(err) = result else {
        return Ok(());
    };

    match stage {
        BootIrqProbeStage::Required(name) => {
            warn!("failed to run required boot IRQ {name} probes: {err:?}");
            Err(IrqError::Controller)
        }
        BootIrqProbeStage::Optional(name) => {
            warn!("optional boot IRQ {name} probes failed; continuing without them: {err:?}");
            Ok(())
        }
    }
}

/// Initializes boot interrupt state for the secondary CPU at logical index
/// `cpu_id`.
pub fn init_secondary_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
    Plat::init_secondary_boot_irqs(cpu_id)
}

#[cfg(target_arch = "aarch64")]
/// Builds an IRQ identifier in the registered AArch64 GIC domain for `hwirq`.
///
/// Panics if no GIC domain has been registered.
pub fn aarch64_gic_irq_id(hwirq: HwIrq) -> IrqId {
    crate::arch::gic_irq_id(hwirq)
}

#[cfg(target_arch = "aarch64")]
/// Builds an IRQ identifier in the registered AArch64 GIC domain for `hwirq`.
///
/// Returns [`IrqError::Unsupported`] if no GIC domain has been registered.
pub fn aarch64_gic_irq_id_checked(hwirq: HwIrq) -> Result<IrqId, IrqError> {
    crate::arch::gic_irq_id_checked(hwirq)
}

/// Resolves a firmware or controller interrupt source to a framework IRQ
/// identifier in its owning domain.
pub fn resolve_irq_source(source: IrqSource) -> Result<IrqId, IrqError> {
    Plat::resolve_irq_source(source)
}

/// Sends the platform inter-processor interrupt to the logical CPU at
/// `cpu_id`.
pub fn send_ipi_to_cpu(cpu_id: usize) -> Result<(), IrqError> {
    Plat::send_ipi_to_cpu(cpu_id)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::irq::domain::TEST_LOCK;

    fn test_guard() -> std::sync::MutexGuard<'static, ()> {
        TEST_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn reset_domains() {
        domain::reset_for_test();
    }

    fn freeze_routes() {
        route::freeze_boot_routes().unwrap();
    }

    fn bind_route(physical: IrqId, logical: IrqId) -> Result<(), IrqError> {
        bind_irq_route(physical, logical, || Ok(()))
    }

    fn unbind_route(physical: IrqId, logical: IrqId) -> Result<(), IrqError> {
        unbind_irq_route(physical, logical, || Ok(()))
    }

    #[test]
    fn irq_routes_resolve_parent_lpi_to_leaf_irq_and_can_be_removed() {
        let guard = test_guard();
        reset_domains();

        let parent_domain =
            register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), parent_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();
        let parent_irq = IrqId::new(parent_domain, HwIrq(8192));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));

        let unresolved = resolve_irq_route(parent_irq);
        let bind = bind_route(parent_irq, leaf_irq);
        let resolved = resolve_irq_route(parent_irq);
        let reverse = parent_irq_for_leaf(leaf_irq);
        let idempotent = bind_route(parent_irq, leaf_irq);
        let conflict = bind_route(parent_irq, IrqId::new(leaf_domain, HwIrq(1)));
        let unbind = unbind_route(parent_irq, leaf_irq);
        let after_unbind = resolve_irq_route(parent_irq);
        let reverse_after_unbind = parent_irq_for_leaf(leaf_irq);
        let missing = unbind_route(parent_irq, leaf_irq);

        reset_domains();
        drop(guard);

        assert_eq!(unresolved, parent_irq);
        assert_eq!(bind, Ok(()));
        assert_eq!(resolved, leaf_irq);
        assert_eq!(reverse, Some(parent_irq));
        assert_eq!(idempotent, Ok(()));
        assert_eq!(conflict, Err(IrqError::Busy));
        assert_eq!(unbind, Ok(()));
        assert_eq!(after_unbind, parent_irq);
        assert_eq!(reverse_after_unbind, None);
        assert_eq!(missing, Err(IrqError::InvalidIrq));
    }

    #[test]
    fn irq_route_lookup_uses_irq_save_domain_lock() {
        let guard = test_guard();
        reset_domains();

        let parent_domain =
            register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), parent_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();
        let parent_irq = IrqId::new(parent_domain, HwIrq(8192));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));
        let bind = bind_route(parent_irq, leaf_irq);

        let resolved = resolve_irq_route(parent_irq);
        let context = crate::host_sync::last_acquire_context();

        reset_domains();
        drop(guard);

        assert_eq!(bind, Ok(()));
        assert_eq!(resolved, leaf_irq);
        assert_eq!(context, Some(ax_sync::interface::CONTEXT_PREEMPT_IRQSAVE));
    }

    #[test]
    fn irq_route_rejects_leaf_outside_parent_domain_chain() {
        let guard = test_guard();
        reset_domains();

        let gic_domain = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let plic_domain = register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), plic_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();

        let result = bind_route(
            IrqId::new(gic_domain, HwIrq(8192)),
            IrqId::new(leaf_domain, HwIrq(0)),
        );

        reset_domains();
        drop(guard);

        assert_eq!(result, Err(IrqError::InvalidIrq));
    }

    #[test]
    fn irq_route_rejects_chained_mapping_and_resolves_direct_route() {
        let guard = test_guard();
        reset_domains();

        let root_domain = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let mid_domain =
            register_child(DeviceId::new(), root_domain, IrqDomainKind::X86Msi, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), mid_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();
        let root_irq = IrqId::new(root_domain, HwIrq(8192));
        let mid_irq = IrqId::new(mid_domain, HwIrq(0));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));

        let first_bind = bind_route(root_irq, mid_irq);
        // A step between intermediate domains must not form a chain; the
        // physical entry binds directly to its final leaf.
        let chained_bind = bind_route(mid_irq, leaf_irq);
        let resolved_while_first_route_exists = resolve_irq_route(root_irq);

        let first_unbind = unbind_route(root_irq, mid_irq);
        let direct_bind = bind_route(root_irq, leaf_irq);
        let resolved_direct = resolve_irq_route(root_irq);
        let parent_of_leaf = parent_irq_for_leaf(leaf_irq);

        reset_domains();
        drop(guard);

        assert_eq!(first_bind, Ok(()));
        assert_eq!(chained_bind, Err(IrqError::Busy));
        assert_eq!(resolved_while_first_route_exists, mid_irq);
        assert_eq!(first_unbind, Ok(()));
        assert_eq!(direct_bind, Ok(()));
        assert_eq!(resolved_direct, leaf_irq);
        assert_eq!(parent_of_leaf, Some(root_irq));
    }

    #[test]
    fn irq_route_rejects_reverse_chained_mapping() {
        let guard = test_guard();
        reset_domains();

        let root_domain = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let mid_domain =
            register_child(DeviceId::new(), root_domain, IrqDomainKind::X86Msi, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), mid_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();
        let root_irq = IrqId::new(root_domain, HwIrq(8192));
        let mid_irq = IrqId::new(mid_domain, HwIrq(0));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));

        let first_bind = bind_route(mid_irq, leaf_irq);
        let reverse_chained_bind = bind_route(root_irq, mid_irq);
        let resolved_mid = resolve_irq_route(mid_irq);
        let parent_of_mid = parent_irq_for_leaf(mid_irq);

        reset_domains();
        drop(guard);

        assert_eq!(first_bind, Ok(()));
        assert_eq!(reverse_chained_bind, Err(IrqError::Busy));
        assert_eq!(resolved_mid, leaf_irq);
        assert_eq!(parent_of_mid, None);
    }

    #[test]
    fn irq_route_rejects_endpoint_numbers_denied_by_allocator() {
        let guard = test_guard();
        reset_domains();

        let parent_domain =
            register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), parent_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();
        let parent_irq = IrqId::new(parent_domain, HwIrq(8192));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));

        let bind = bind_irq_route(parent_irq, leaf_irq, || Err(IrqError::InvalidIrq));
        let resolved = resolve_irq_route(parent_irq);
        let reverse = parent_irq_for_leaf(leaf_irq);

        reset_domains();
        drop(guard);

        assert_eq!(bind, Err(IrqError::InvalidIrq));
        assert_eq!(resolved, parent_irq);
        assert_eq!(reverse, None);
    }

    #[test]
    fn frozen_boot_routes_resolve_without_a_runtime_table() {
        let guard = test_guard();
        reset_domains();

        let parent_domain =
            register_root(DeviceId::new(), IrqDomainKind::RiscvAplic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), parent_domain, IrqDomainKind::PciMsix, None).unwrap();
        let parent_irq = IrqId::new(parent_domain, HwIrq(10));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(1));

        let bind = bind_route(parent_irq, leaf_irq);
        let before_freeze = resolve_irq_route(parent_irq);
        let freeze = route::freeze_boot_routes();
        let resolved = resolve_irq_route(parent_irq);
        let reverse = parent_irq_for_leaf(leaf_irq);
        let unbind = unbind_route(parent_irq, leaf_irq);

        reset_domains();
        drop(guard);

        assert_eq!(bind, Ok(()));
        assert_eq!(before_freeze, parent_irq);
        assert_eq!(freeze, Ok(()));
        assert_eq!(resolved, leaf_irq);
        assert_eq!(reverse, Some(parent_irq));
        assert_eq!(unbind, Err(IrqError::Busy));
    }

    #[test]
    fn runtime_child_domain_is_reachable_through_reverse_lookup_after_freeze() {
        let guard = test_guard();
        reset_domains();

        let root_domain = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        freeze_routes();
        let child_domain =
            register_child(DeviceId::new(), root_domain, IrqDomainKind::PciMsix, None).unwrap();
        let parent_irq = IrqId::new(root_domain, HwIrq(8192));
        let leaf_irq = IrqId::new(child_domain, HwIrq(0));

        let bind = bind_route(parent_irq, leaf_irq);
        let resolved = resolve_irq_route(parent_irq);
        let parent = parent_irq_for_leaf(leaf_irq);
        let unbind = unbind_route(parent_irq, leaf_irq);

        reset_domains();
        drop(guard);

        assert_eq!(bind, Ok(()));
        assert_eq!(resolved, leaf_irq);
        assert_eq!(parent, Some(parent_irq));
        assert_eq!(unbind, Ok(()));
    }

    #[test]
    fn runtime_route_unbind_waits_for_dispatch_guard_release() {
        let guard = test_guard();
        reset_domains();

        let parent_domain =
            register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), parent_domain, IrqDomainKind::PciMsix, None).unwrap();
        freeze_routes();
        let parent_irq = IrqId::new(parent_domain, HwIrq(8192));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));
        let bind = bind_route(parent_irq, leaf_irq);

        let resolved_and_guard = route::resolve_irq_route_guarded(parent_irq);
        let (resolved_before, dispatch_guard) = match resolved_and_guard {
            Some((id, Some(dispatch_guard))) => (Some(id), Some(dispatch_guard)),
            _ => (None, None),
        };
        let mut closed = false;
        let mut parallel_rejected = false;
        let mut still_waiting = false;
        let mut unbind_result = None;
        let mut joined = false;

        if let Some(dispatch_guard) = dispatch_guard {
            let (tx, rx) = std::sync::mpsc::channel();
            let unbind_thread = std::thread::spawn(move || {
                let _ = tx.send(unbind_route(parent_irq, leaf_irq));
            });
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
            while !route::runtime_route_closed(parent_irq) && std::time::Instant::now() < deadline {
                std::thread::yield_now();
            }
            closed = route::runtime_route_closed(parent_irq);
            if closed {
                parallel_rejected =
                    matches!(unbind_route(parent_irq, leaf_irq), Err(IrqError::Busy));
            }
            still_waiting = matches!(rx.try_recv(), Err(std::sync::mpsc::TryRecvError::Empty));
            drop(dispatch_guard);
            unbind_result = rx.recv_timeout(std::time::Duration::from_secs(5)).ok();
            joined = unbind_thread.join().is_ok();
        }

        reset_domains();
        drop(guard);

        assert_eq!(bind, Ok(()));
        assert_eq!(resolved_before, Some(leaf_irq));
        assert!(closed);
        assert!(parallel_rejected);
        assert!(still_waiting);
        assert_eq!(unbind_result, Some(Ok(())));
        assert!(joined);
    }

    #[test]
    fn boot_irq_optional_msi_probe_failure_is_nonfatal() {
        let result = finish_boot_irq_probe_stage(
            BootIrqProbeStage::Optional("MSI"),
            Err(rdrive::ProbeError::OnProbe(
                rdrive::probe::OnProbeError::Unsupported("missing MSI controller"),
            )),
        );

        assert_eq!(result, Ok(()));
    }
}
