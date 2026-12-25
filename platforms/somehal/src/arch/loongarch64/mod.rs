//! LoongArch platform integration for CPU-local and external interrupt domains.

use irq_framework::{CpuMask, IrqLineState};
use loongArch64::iocsr::{iocsr_read_w, iocsr_write_w};
use rdif_intc::{AcpiGsiController, AcpiGsiRoute, AcpiIrqPolarity, AcpiIrqTrigger};

use crate::{
    common::PlatOp,
    irq::{CPU_LOCAL_IRQ_DOMAIN, CpuId, HwIrq, IrqError, IrqId, IrqSource},
};

mod eiointc;
mod ipi_command;
mod liointc;
mod pch_pic;

use crate::irq_routing::{RawIrq, classify_cpu_irq, cpu_local_hwirq_is_runtime_irq};

/// LoongArch platform operations used by the generic IRQ framework.
pub struct Plat;

const IOCSR_IPI_STATUS: usize = 0x1000;
const IOCSR_IPI_ENABLE: usize = 0x1004;
const IOCSR_IPI_CLEAR: usize = 0x100c;
const IOCSR_IPI_SEND: usize = 0x1040;

const EIOINTC_IRQ: usize = 3;
const IPI_IRQ: usize = 12;

/// Physical core that receives every LoongArch external interrupt. The
/// EIOINTC and LIOINTC drivers program their fixed routes for physical core
/// 0; logical CPU numbering must come from someboot's CPU identity map.
const EXTERNAL_FIXED_PHYSICAL_CORE: usize = 0;

fn external_routing_cpu() -> Result<CpuId, IrqError> {
    let cpu_count = someboot::smp::cpu_count();
    if cpu_count == 0 {
        return Err(IrqError::Unsupported);
    }
    let cpu =
        someboot::smp::cpu_id_to_idx(EXTERNAL_FIXED_PHYSICAL_CORE).ok_or(IrqError::Unsupported)?;
    if cpu >= cpu_count || cpu >= u128::BITS as usize {
        return Err(IrqError::Unsupported);
    }
    if someboot::smp::cpu_idx_to_id(cpu) != Some(EXTERNAL_FIXED_PHYSICAL_CORE) {
        return Err(IrqError::Unsupported);
    }
    Ok(CpuId(cpu))
}

fn external_reachable_cpus() -> Result<CpuMask, IrqError> {
    let cpu = external_routing_cpu()?;
    let mut mask = CpuMask::empty();
    mask.insert(cpu);
    if !mask.contains(cpu) {
        return Err(IrqError::Unsupported);
    }
    Ok(mask)
}

fn cpu_local_irq(raw: usize) -> IrqId {
    IrqId::new(CPU_LOCAL_IRQ_DOMAIN, HwIrq(raw as u32))
}

fn checked_cpu_local_irq(hwirq: HwIrq) -> Result<IrqId, IrqError> {
    let raw = hwirq.0 as usize;
    if cpu_local_hwirq_is_runtime_irq(
        raw,
        someboot::irq::systimer_irq().raw(),
        IPI_IRQ,
        EIOINTC_IRQ,
    ) {
        Ok(cpu_local_irq(raw))
    } else {
        Err(IrqError::InvalidIrq)
    }
}

fn is_loongarch_external_domain(domain: crate::irq::IrqDomainId) -> bool {
    // Each controller runtime is a frozen OnceLock singleton published during
    // its unique probe; ownership needs no repeat of the shared domain table.
    pch_pic::domain() == Some(domain)
        || eiointc::domain() == Some(domain)
        || liointc::domain() == Some(domain)
}

fn ack_pending_ipi() -> u32 {
    let status = iocsr_read_w(IOCSR_IPI_STATUS);
    if status != 0 {
        iocsr_write_w(IOCSR_IPI_CLEAR, status);
        trace!("IPI status = {status:#x}");
    }
    status
}

fn resolve_acpi_gsi(gsi: u32) -> Result<IrqId, IrqError> {
    let route = rdrive::probe::acpi::with_acpi(|system| system.routing().resolve_gsi(gsi))
        .flatten()
        .ok_or(IrqError::InvalidIrq)?;

    resolve_acpi_route(route)
}

fn resolve_acpi_route(route: AcpiGsiRoute) -> Result<IrqId, IrqError> {
    match route.controller {
        AcpiGsiController::PchPic => pch_pic::resolve_acpi_route(&route),
        AcpiGsiController::LioPic => liointc::resolve_acpi_route(&route),
        AcpiGsiController::IoApic => Err(IrqError::Unsupported),
    }
}

fn route_to_rdif(route: irq_framework::AcpiGsiRoute) -> AcpiGsiRoute {
    AcpiGsiRoute {
        gsi: route.gsi,
        vector: route.vector,
        controller: match route.controller {
            irq_framework::AcpiGsiController::IoApic => rdif_intc::AcpiGsiController::IoApic,
            irq_framework::AcpiGsiController::PchPic => rdif_intc::AcpiGsiController::PchPic,
            irq_framework::AcpiGsiController::LioPic => rdif_intc::AcpiGsiController::LioPic,
        },
        controller_id: route.controller_id,
        controller_address: route.controller_address,
        controller_input: route.controller_input,
        trigger: match route.trigger {
            irq_framework::AcpiIrqTrigger::Edge => AcpiIrqTrigger::Edge,
            irq_framework::AcpiIrqTrigger::Level => AcpiIrqTrigger::Level,
        },
        polarity: match route.polarity {
            irq_framework::AcpiIrqPolarity::ActiveHigh => AcpiIrqPolarity::ActiveHigh,
            irq_framework::AcpiIrqPolarity::ActiveLow => AcpiIrqPolarity::ActiveLow,
        },
    }
}

/// Boot-level per-line IRQ control, routed through someboot's `SystimerArch`
/// capability (LoongArch masks every CPU-local line through ECFG.LIE).
fn boot_irq_set_enable(irq: someboot::irq::IrqId, enable: bool) {
    use someboot::{SystimerArch, arch::Arch};
    Arch::irq_set_enable(irq, enable);
}

impl PlatOp for Plat {
    type ActiveIrq = ActiveIrq;

    fn irq_set_enable(irq: IrqId, enable: bool) -> Result<(), IrqError> {
        if irq.domain == CPU_LOCAL_IRQ_DOMAIN {
            let raw = irq.hwirq.0 as usize;
            if raw == someboot::irq::systimer_irq().raw() {
                boot_irq_set_enable(someboot::irq::IrqId::new(raw), enable);
                return Ok(());
            }
            if raw == IPI_IRQ {
                let value = if enable { u32::MAX } else { 0 };
                iocsr_write_w(IOCSR_IPI_ENABLE, value);
                boot_irq_set_enable(someboot::irq::IrqId::new(raw), enable);
                return Ok(());
            }
            return Err(IrqError::InvalidIrq);
        }

        if pch_pic::domain() == Some(irq.domain) {
            pch_pic::set_irq_enabled(irq, enable)
        } else if eiointc::domain() == Some(irq.domain) || liointc::domain() == Some(irq.domain) {
            crate::irq::set_controller_irq_enabled(irq, enable)
        } else {
            Err(IrqError::InvalidIrq)
        }
    }

    fn irq_set_affinity(irq: IrqId, affinity: crate::irq::IrqAffinity) -> Result<(), IrqError> {
        if irq.domain == CPU_LOCAL_IRQ_DOMAIN {
            return Err(IrqError::Unsupported);
        }
        if !is_loongarch_external_domain(irq.domain) {
            return Err(IrqError::InvalidIrq);
        }
        crate::irq::validate_controller_irq(irq)?;
        let target = external_routing_cpu()?;
        // EIOINTC routes every external vector to physical core 0 and
        // LIOINTC only exposes that core; PCH-PIC inherits the same route
        // through its EIO parent. Only the converted logical target is
        // provable, and `Any` is not a route this controller can program.
        match affinity {
            crate::irq::IrqAffinity::Fixed(cpu) if cpu == target => Ok(()),
            crate::irq::IrqAffinity::Fixed(_) => Err(IrqError::InvalidCpu),
            crate::irq::IrqAffinity::Any => Err(IrqError::Unsupported),
        }
    }

    fn irq_line_state(irq: IrqId) -> Result<IrqLineState, IrqError> {
        if irq.domain == CPU_LOCAL_IRQ_DOMAIN {
            return Err(IrqError::Unsupported);
        }
        let enabled = if pch_pic::domain() == Some(irq.domain) {
            pch_pic::line_enabled(irq)?
        } else if eiointc::domain() == Some(irq.domain) {
            eiointc::line_enabled(irq)?
        } else if liointc::domain() == Some(irq.domain) {
            liointc::line_enabled(irq)?
        } else {
            return Err(IrqError::InvalidIrq);
        };
        Ok(IrqLineState {
            affinity: crate::irq::IrqAffinity::Fixed(external_routing_cpu()?),
            enabled,
        })
    }

    fn irq_reachable_cpus(irq: IrqId) -> Result<CpuMask, IrqError> {
        if irq.domain == CPU_LOCAL_IRQ_DOMAIN {
            return Err(IrqError::Unsupported);
        }
        if !is_loongarch_external_domain(irq.domain) {
            return Err(IrqError::InvalidIrq);
        }
        crate::irq::validate_controller_irq(irq)?;
        external_reachable_cpus()
    }

    fn send_ipi(irq: IrqId, target: crate::irq::IpiTarget) -> Result<(), IrqError> {
        if irq != Self::ipi_irq() {
            return Err(IrqError::InvalidIrq);
        }
        match target {
            crate::irq::IpiTarget::Current => {
                let cpu = crate::cpu::current_cpu_idx().ok_or(IrqError::InvalidCpu)?;
                Self::send_ipi_to_cpu(cpu)
            }
            crate::irq::IpiTarget::Cpu(cpu) => Self::send_ipi_to_cpu(cpu.0),
        }
    }

    fn ipi_irq() -> IrqId {
        cpu_local_irq(IPI_IRQ)
    }

    fn begin_irq(raw: usize) -> Option<Self::ActiveIrq> {
        if liointc::is_cascade_irq(raw) {
            let Some(irq) = liointc::claim_irq(raw) else {
                debug!("Spurious LoongArch LIOINTC interrupt");
                return None;
            };
            // LIOINTC inputs are not part of the vEIO forwarding contract.
            return Some(ActiveIrq::new(irq, Completion::LioIntc { irq }, false));
        }

        match classify_cpu_irq(
            raw,
            someboot::irq::systimer_irq().raw(),
            IPI_IRQ,
            EIOINTC_IRQ,
        ) {
            RawIrq::Timer => {
                // Clear the current timer interrupt before dispatching. The
                // dispatch path reprograms the next one-shot timer; clearing
                // afterwards can drop a newly-arrived timer edge and strand
                // timer-based sleeps.
                crate::timer::ack();
                Some(ActiveIrq::new(cpu_local_irq(raw), Completion::None, false))
            }
            RawIrq::Ipi => {
                let _status = ack_pending_ipi();
                Some(ActiveIrq::new(cpu_local_irq(raw), Completion::None, false))
            }
            RawIrq::External => {
                let Some(external) = eiointc::claim_irq() else {
                    debug!("Spurious LoongArch EIOINTC interrupt");
                    return None;
                };
                let irq = if let Some(irq) = pch_pic::irq_for_external_vector(external) {
                    irq
                } else if let Some(irq) = eiointc::irq_id(external) {
                    irq
                } else {
                    warn!("EIOINTC vector {external:?} arrived before domain publication");
                    return None;
                };
                // EIOINTC claim already acknowledged this latched event. A
                // deferred clear could discard a new event during dispatch.
                Some(ActiveIrq::new(irq, Completion::None, true))
            }
            RawIrq::Unknown => {
                warn!("unrouted LoongArch CPU interrupt line {raw}");
                None
            }
        }
    }

    fn active_irq_id(active: &Self::ActiveIrq) -> IrqId {
        active.id()
    }

    fn active_irq_is_guest_forwardable(active: &Self::ActiveIrq) -> bool {
        active.guest_forwardable
    }

    fn acknowledge_ipi(_active: &mut Self::ActiveIrq) {
        // `begin_irq` clears the IOCSR IPI status before constructing the
        // active token.
    }

    fn systick_irq() -> IrqId {
        cpu_local_irq(someboot::irq::systimer_irq().raw())
    }

    fn resolve_irq_source(source: IrqSource) -> Result<IrqId, IrqError> {
        match source {
            IrqSource::ControllerLine { domain, hwirq } if domain == CPU_LOCAL_IRQ_DOMAIN => {
                checked_cpu_local_irq(hwirq)
            }
            IrqSource::ControllerLine { domain, hwirq } => {
                if !is_loongarch_external_domain(domain) {
                    return Err(IrqError::InvalidIrq);
                }
                let irq = IrqId::new(domain, hwirq);
                crate::irq::validate_controller_irq(irq)?;
                Ok(irq)
            }
            IrqSource::AcpiGsi(gsi) => resolve_acpi_gsi(gsi),
            IrqSource::AcpiGsiRoute(route) => resolve_acpi_route(route_to_rdif(route)),
        }
    }

    fn secondary_init() {}

    fn init_boot_irq_cpu(_cpu_idx: usize, _role: crate::irq::CpuBootRole) -> Result<(), IrqError> {
        Ok(())
    }

    fn send_ipi_to_cpu(cpu_id: usize) -> Result<(), IrqError> {
        if cpu_id >= someboot::smp::cpu_count() {
            return Err(IrqError::InvalidCpu);
        }
        let command = ipi_command::runtime_ipi_send_value(cpu_id).ok_or(IrqError::InvalidCpu)?;
        // The blocking command waits for transport acceptance, not for prior
        // shared-memory stores. Complete those stores before ringing the IOCSR
        // doorbell so the target cannot observe a stale payload.
        ax_cpu::barrier::data_fence();
        iocsr_write_w(IOCSR_IPI_SEND, command);
        Ok(())
    }
}

enum Completion {
    None,
    LioIntc { irq: IrqId },
}

/// An acknowledged LoongArch interrupt that completes controller state on drop.
pub struct ActiveIrq {
    irq: IrqId,
    completion: Completion,
    guest_forwardable: bool,
}

impl ActiveIrq {
    const fn new(irq: IrqId, completion: Completion, guest_forwardable: bool) -> Self {
        Self {
            irq,
            completion,
            guest_forwardable,
        }
    }

    /// Returns the framework IRQ identifier of this active interrupt.
    pub fn id(&self) -> IrqId {
        self.irq
    }
}

impl Drop for ActiveIrq {
    fn drop(&mut self) {
        match self.completion {
            Completion::None => {}
            Completion::LioIntc { irq } => liointc::complete_irq(irq),
        }
    }
}
