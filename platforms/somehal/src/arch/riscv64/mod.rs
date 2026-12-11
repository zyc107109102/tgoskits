use crate::{
    common::PlatOp,
    irq::{CPU_LOCAL_IRQ_DOMAIN, HwIrq, IrqError, IrqId, IrqSource},
};

mod plic;

use crate::irq_routing::{
    RISCV_S_SOFT_CAUSE, riscv_cpu_local_hwirq_is_runtime_irq, riscv_cpu_local_irq_from_raw,
    riscv_local_irq_raw, riscv_resolve_controller_line,
};

pub struct Plat;

/// Opaque owner of one real PLIC hardware completion.
///
/// Only the external-interrupt claim path constructs it; the wrapper in
/// [`crate::irq`] exposes nothing but the host IRQ identity.
pub(crate) type PlicClaimGuard = plic::PlicClaim;

pub(crate) fn take_plic_claim(active: &mut plic::ActiveIrq) -> Option<PlicClaimGuard> {
    active.take_plic_claim()
}

fn checked_cpu_local_irq(hwirq: HwIrq) -> Result<IrqId, IrqError> {
    if riscv_cpu_local_hwirq_is_runtime_irq(hwirq) {
        Ok(IrqId::new(CPU_LOCAL_IRQ_DOMAIN, hwirq))
    } else {
        Err(IrqError::InvalidIrq)
    }
}

impl PlatOp for Plat {
    type ActiveIrq = plic::ActiveIrq;

    fn irq_set_enable(irq: IrqId, enable: bool) -> Result<(), IrqError> {
        if irq.domain == CPU_LOCAL_IRQ_DOMAIN {
            return plic::local_irq_set_enable(riscv_local_irq_raw(irq)?.into(), enable);
        }
        if plic::is_plic_domain(irq.domain) {
            return crate::irq::set_controller_irq_enabled(irq, enable);
        }
        Err(IrqError::InvalidIrq)
    }

    fn irq_set_affinity(irq: IrqId, affinity: crate::irq::IrqAffinity) -> Result<(), IrqError> {
        if irq.domain == CPU_LOCAL_IRQ_DOMAIN {
            return Err(IrqError::Unsupported);
        }
        if plic::is_plic_domain(irq.domain) {
            return crate::irq::set_controller_irq_affinity(irq, affinity);
        }
        Err(IrqError::InvalidIrq)
    }

    fn begin_irq(raw: usize) -> Option<Self::ActiveIrq> {
        plic::begin_irq(raw)
    }

    fn active_irq_id(active: &Self::ActiveIrq) -> IrqId {
        active.id()
    }

    fn active_irq_is_guest_forwardable(active: &Self::ActiveIrq) -> bool {
        active.has_plic_claim()
    }

    fn acknowledge_ipi(_active: &mut Self::ActiveIrq) {
        // `begin_irq` clears SSIP before constructing the active token.
    }

    fn systick_irq() -> IrqId {
        riscv_cpu_local_irq_from_raw(plic::systick_irq().into())
            .expect("RISC-V systick IRQ must be a CPU-local timer cause")
    }

    fn resolve_irq_source(source: IrqSource) -> Result<IrqId, IrqError> {
        riscv_resolve_controller_line(source, || {
            matches!(
                source,
                IrqSource::ControllerLine { domain, .. } if plic::is_plic_domain(domain)
            )
        })?;
        match source {
            IrqSource::ControllerLine { domain, hwirq } if domain == CPU_LOCAL_IRQ_DOMAIN => {
                checked_cpu_local_irq(hwirq)
            }
            IrqSource::ControllerLine { domain, hwirq } => {
                let irq = IrqId::new(domain, hwirq);
                crate::irq::validate_controller_irq(irq)?;
                Ok(irq)
            }
            IrqSource::AcpiGsi(_) | IrqSource::AcpiGsiRoute(_) => unreachable!(),
        }
    }

    fn secondary_init() {}

    fn init_boot_irq_cpu(cpu_idx: usize, role: crate::irq::CpuBootRole) -> Result<(), IrqError> {
        match role {
            // The endpoint table is published and the primary context is
            // prepared before local interrupts start; SEXT opens only when
            // this CPU has a validated endpoint.
            crate::irq::CpuBootRole::Primary => plic::finish_boot_irq_probe(cpu_idx),
            crate::irq::CpuBootRole::Secondary => plic::secondary_init_intc(cpu_idx),
        }
    }

    fn send_ipi(irq: IrqId, target: crate::irq::IpiTarget) -> Result<(), IrqError> {
        if irq != Self::ipi_irq() {
            return Err(IrqError::InvalidIrq);
        }
        match target {
            crate::irq::IpiTarget::Current => {
                let cpu = crate::cpu::current_cpu_idx().ok_or(IrqError::InvalidCpu)?;
                plic::send_ipi_to_cpu(cpu)
            }
            crate::irq::IpiTarget::Cpu(cpu) => plic::send_ipi_to_cpu(cpu.0),
        }
    }

    fn ipi_irq() -> IrqId {
        IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(RISCV_S_SOFT_CAUSE as u32))
    }

    fn send_ipi_to_cpu(cpu_id: usize) -> Result<(), IrqError> {
        plic::send_ipi_to_cpu(cpu_id)
    }
}
