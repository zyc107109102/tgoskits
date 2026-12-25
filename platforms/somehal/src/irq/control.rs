//! IRQ control-plane access through owning interrupt-controller devices.
//!
//! Each primitive enters [`with_intc_by_domain`] so the controller domain is
//! checked under the device lock before the typed `Intc` operation validates
//! the controller-local IRQ.

use super::{IrqAffinity, IrqError, IrqId, with_intc_by_domain};

/// Enables or disables `irq` directly through its owning interrupt controller.
///
/// Returns [`IrqError::Busy`] if the controller lock is already held.
pub fn set_controller_irq_enabled(irq: IrqId, enabled: bool) -> Result<(), IrqError> {
    with_intc_by_domain(irq.domain, |intc| intc.set_enabled(irq, enabled))
}

/// Routes one controller-owned IRQ through its registered controller capability.
///
/// Controllers whose target encoding depends on platform CPU identity tables
/// report `Unsupported` here; the platform adapter performs that routing in its
/// architecture backend instead of downcasting inside a shared helper.
pub fn set_controller_irq_affinity(irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
    with_intc_by_domain(irq.domain, |intc| intc.set_affinity(irq, affinity))
}

/// Validates one controller-owned IRQ without accessing registers.
pub fn validate_controller_irq(irq: IrqId) -> Result<(), IrqError> {
    with_intc_by_domain(irq.domain, |intc| intc.validate_irq(irq))
}

/// Reads the controller-owned target and enable state for `irq`.
///
/// Logical leaf IRQs are resolved to their physical controller line first;
/// the architecture backend reads the snapshot under the controller lock.
pub fn irq_line_state(irq: IrqId) -> Result<irq_framework::IrqLineState, IrqError> {
    let physical = super::parent_irq_for_leaf(irq).unwrap_or(irq);
    <crate::arch::Plat as crate::common::PlatOp>::irq_line_state(physical)
}

/// Returns the hardware-reachable CPUs for `irq`.
///
/// Logical leaf IRQs are resolved to their physical controller line first;
/// the architecture backend performs the read-only capability query.
pub fn irq_reachable_cpus(irq: IrqId) -> Result<irq_framework::CpuMask, IrqError> {
    let physical = super::parent_irq_for_leaf(irq).unwrap_or(irq);
    <crate::arch::Plat as crate::common::PlatOp>::irq_reachable_cpus(physical)
}
