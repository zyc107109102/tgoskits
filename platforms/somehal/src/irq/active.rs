//! Active interrupt claims, logical identity resolution, and completion.

use irq_framework::IrqId;

use super::route::{self, RouteReadGuard};
use crate::{arch::Plat, common::PlatOp, irq::ipi_irq};

/// An acknowledged interrupt whose controller completion runs when dropped.
///
/// The claim retains the architecture's original controller transaction for
/// completion. Only [`Self::id`] exposes the logical IRQ resolved through the
/// stable route mapping; the read guard keeps the mapping alive until the
/// dispatch (including completion) finishes.
#[must_use = "dropping ActiveIrq completes the interrupt in the interrupt controller"]
pub struct ActiveIrq {
    inner: <Plat as PlatOp>::ActiveIrq,
    logical_irq: IrqId,
    _route_guard: Option<RouteReadGuard>,
}

impl ActiveIrq {
    /// Returns the framework IRQ identifier after resolving any route from the
    /// controller-visible parent IRQ to its leaf IRQ.
    pub fn id(&self) -> IrqId {
        self.logical_irq
    }

    /// Returns whether the claimed interrupt originates from a host controller
    /// whose lines the active hypervisor backend may forward to a guest.
    ///
    /// The answer comes from the claim transaction itself; it never queries the
    /// domain registry from the hard-IRQ path.
    pub fn is_guest_forwardable(&self) -> bool {
        Plat::active_irq_is_guest_forwardable(&self.inner)
    }

    /// Acknowledges the controller state that must be cleared before an IPI
    /// handler may make its logical delivery edge reusable.
    ///
    /// The remaining controller completion, if any, is still owned by this
    /// token and is performed when it is dropped.
    pub fn acknowledge_ipi(&mut self) {
        debug_assert_eq!(self.id(), ipi_irq());
        Plat::acknowledge_ipi(&mut self.inner);
    }

    /// Detaches the real RISC-V PLIC transaction from this trap acknowledgement.
    ///
    /// The returned value owns the hardware completion: it keeps the claimed
    /// domain, source and original PLIC context, may move to another CPU, and
    /// completes through the frozen register port when it is dropped. It is
    /// deliberately not `Copy`, `Clone` or splittable into a bare
    /// `(context, source)` pair, so a claim always has exactly one owner.
    #[cfg(target_arch = "riscv64")]
    pub fn defer_riscv_plic_completion(&mut self) -> Option<RiscvPlicClaim> {
        crate::arch::take_plic_claim(&mut self.inner).map(RiscvPlicClaim::new)
    }
}

/// A detached RISC-V PLIC claim whose completion may run on another CPU.
///
/// The type is opaque on purpose. Consumers can read the host IRQ identity,
/// move the value into a pre-registered slot, or drop it to complete the
/// original claim; they cannot rewrite the context/source identity.
#[cfg(target_arch = "riscv64")]
pub struct RiscvPlicClaim {
    inner: crate::arch::PlicClaimGuard,
}

#[cfg(target_arch = "riscv64")]
impl RiscvPlicClaim {
    pub(crate) const fn new(inner: crate::arch::PlicClaimGuard) -> Self {
        Self { inner }
    }

    /// Returns the complete host IRQ identity of the claimed transaction.
    pub fn id(&self) -> IrqId {
        self.inner.id()
    }

    /// Attempts the hardware completion while keeping the claim recoverable.
    ///
    /// On failure the original claim is returned so a fixed platform slot can
    /// retain it for a retry. Dropping the returned claim performs one
    /// best-effort completion through the claim's own drop path.
    pub fn complete(self) -> Result<(), Self> {
        match self.inner.try_complete() {
            Ok(()) => Ok(()),
            Err(inner) => Err(Self { inner }),
        }
    }
}

/// Claims the currently pending interrupt for the calling CPU.
///
/// `raw` is the architecture trap vector or interrupt cause supplied by the
/// trap entry. Returns `None` for a spurious or unrecognized interrupt.
pub fn begin_irq(raw: usize) -> Option<ActiveIrq> {
    let inner = Plat::begin_irq(raw)?;
    let physical = Plat::active_irq_id(&inner);
    let (logical_irq, route_guard) = route::resolve_irq_route_guarded(physical)?;
    Some(ActiveIrq {
        inner,
        logical_irq,
        _route_guard: route_guard,
    })
}
