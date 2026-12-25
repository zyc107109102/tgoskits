use ax_plat::irq::{
    CpuId, CpuMask, IrqAffinity, IrqError, IrqId, IrqIf, IrqLineState, IrqOrigin, IrqSource,
    IrqTrigger, TrapVector, dispatch_ipi_irq_on, dispatch_irq_on,
};

#[cfg(all(target_arch = "loongarch64", feature = "hv"))]
mod loongarch64_hv;
#[cfg(all(target_arch = "riscv64", feature = "hv"))]
mod riscv64_hv;

struct IrqIfImpl;

#[impl_plat_interface]
impl IrqIf for IrqIfImpl {
    fn prepare(_vector: TrapVector) {}

    fn init_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
        somehal::irq::init_boot_irqs(cpu_id)
    }

    #[cfg(feature = "smp")]
    fn init_secondary_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
        somehal::irq::init_secondary_boot_irqs(cpu_id)
    }

    /// Enables or disables the given IRQ.
    fn set_enable(irq: IrqId, enabled: bool) -> Result<(), IrqError> {
        somehal::irq::irq_set_enable(irq, enabled)
    }

    fn set_trigger(irq: IrqId, trigger: IrqTrigger) -> Result<(), IrqError> {
        #[cfg(target_arch = "aarch64")]
        {
            let trigger = match trigger {
                IrqTrigger::Edge => somehal::irq::IrqTrigger::Edge,
                IrqTrigger::Level => somehal::irq::IrqTrigger::Level,
            };
            somehal::arch::gic::irq_set_trigger(irq, trigger)
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let _ = (irq, trigger);
            Err(IrqError::Unsupported)
        }
    }

    fn set_affinity(irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
        somehal::irq::irq_set_affinity(irq, affinity)
    }

    fn line_state(irq: IrqId) -> Result<IrqLineState, IrqError> {
        somehal::irq::irq_line_state(irq)
    }

    fn reachable_cpus(irq: IrqId) -> Result<CpuMask, IrqError> {
        somehal::irq::irq_reachable_cpus(irq)
    }

    /// Handles the IRQ.
    fn handle(vector: TrapVector, origin: IrqOrigin) -> Option<IrqId> {
        let irq = {
            let mut active = somehal::irq::begin_irq(vector.0)?;
            let irq = active.id();
            #[cfg(any(
                all(target_arch = "riscv64", feature = "hv"),
                all(target_arch = "loongarch64", feature = "hv")
            ))]
            let guest_forwardable = active.is_guest_forwardable();

            #[cfg(all(target_arch = "riscv64", feature = "hv"))]
            let mut deferred_claim = None;

            #[cfg(all(target_arch = "riscv64", feature = "hv"))]
            if guest_forwardable && let Some(claim) = active.defer_riscv_plic_completion() {
                // Either the guest binding took over the one real claim, or
                // the claim is kept here and completed when this handler
                // returns.
                match riscv64_hv::publish_claim(claim) {
                    Ok(()) => return Some(irq),
                    Err(claim) => deferred_claim = Some(claim),
                }
            }

            let cpu = current_irq_cpu();
            let outcome = if irq == somehal::irq::ipi_irq() {
                dispatch_ipi_irq_on(irq, cpu, origin, || active.acknowledge_ipi())
            } else {
                dispatch_irq_on(irq, cpu, origin)
            };
            if !outcome.handled {
                #[cfg(all(target_arch = "loongarch64", feature = "hv"))]
                if guest_forwardable && loongarch64_hv::inject_virtual_irq(irq.hwirq.0 as usize) {
                    return Some(irq);
                }

                if outcome.called == 0 {
                    warn!("Unhandled IRQ {irq:?} on CPU {}", cpu.0);
                } else {
                    debug!("Spurious IRQ {irq:?}");
                }
            }

            // The hypervisor ingress refused the claim, so host dispatch runs
            // first and the original PLIC context is completed afterwards.
            #[cfg(all(target_arch = "riscv64", feature = "hv"))]
            drop(deferred_claim);

            irq
        };
        Some(irq)
    }

    fn send_ipi(id: IrqId, target: ax_plat::irq::IpiTarget) -> Result<(), IrqError> {
        let target = match target {
            ax_plat::irq::IpiTarget::Current => somehal::irq::IpiTarget::Current,
            ax_plat::irq::IpiTarget::Cpu(cpu) => {
                if cpu.0 >= ax_plat::power::cpu_num() {
                    return Err(IrqError::InvalidCpu);
                }
                if !ax_plat::irq::is_cpu_online(cpu.0) {
                    return Err(IrqError::CpuOffline);
                }
                somehal::irq::IpiTarget::Cpu(somehal::irq::CpuId(cpu.0))
            }
        };
        somehal::irq::send_ipi(id, target)
    }

    fn ipi_irq() -> IrqId {
        somehal::irq::ipi_irq()
    }

    fn resolve_source(source: IrqSource) -> Result<IrqId, IrqError> {
        somehal::irq::resolve_irq_source(source)
    }

    fn resolve_percpu(hwirq: ax_plat::irq::HwIrq) -> Result<IrqId, IrqError> {
        #[cfg(target_arch = "aarch64")]
        {
            let parent = somehal::irq::aarch64_gic_irq_id_checked(hwirq)?;
            Ok(somehal::irq::resolve_irq_route(parent))
        }
        #[cfg(any(target_arch = "loongarch64", target_arch = "x86_64"))]
        {
            Ok(IrqId::new(somehal::irq::CPU_LOCAL_IRQ_DOMAIN, hwirq))
        }
        #[cfg(target_arch = "riscv64")]
        {
            Ok(IrqId::new(somehal::irq::CPU_LOCAL_IRQ_DOMAIN, hwirq))
        }
    }
}

fn current_irq_cpu() -> CpuId {
    CpuId(ax_plat::percpu::this_cpu_id())
}
