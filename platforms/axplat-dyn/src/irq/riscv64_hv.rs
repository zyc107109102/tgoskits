//! Host PLIC completion ownership for RISC-V passthrough devices.
//!
//! The platform keeps one real `somehal` PLIC claim in a fixed host slot and
//! hands AxVM an opaque, non-copyable completion token. The token names the
//! complete host `IrqId`, the slot registration and the claim generation, so a
//! stale or mismatched completion cannot take a later claim out of a reused
//! slot.

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
use ax_plat::irq::HwIrq;
use ax_plat::irq::{
    IrqError, IrqId,
    riscv64_hv::{HostPlicBinding, RiscvPlicClaimCompletionError, RiscvPlicClaimToken},
};
#[cfg(all(target_arch = "riscv64", feature = "hv"))]
use ax_sync::RawSpinLock;

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
use super::IrqIfImpl;
#[cfg(all(target_arch = "riscv64", feature = "hv"))]
use super::RISCV_PLIC_SOURCE_COUNT;

/// One host slot's registration and claim bookkeeping.
///
/// The claim payload is generic so the state machine can be verified on the
/// host with a unit payload, while the target stores the real owning claim.
struct HostClaimSlotState<C> {
    registered: Option<IrqId>,
    /// Generation of the current registration. A token issued before a slot
    /// was re-registered must not complete the new registration's claim.
    registration: u64,
    /// Generation of the claim currently held in the slot.
    claim_generation: u64,
    /// Set once a generation counter would wrap; the slot then refuses work
    /// instead of reusing a value a live token may still carry.
    exhausted: bool,
    claim: Option<C>,
}

impl<C> HostClaimSlotState<C> {
    const fn new() -> Self {
        Self {
            registered: None,
            registration: 0,
            claim_generation: 0,
            exhausted: false,
            claim: None,
        }
    }

    /// Registers `irq` in slot `slot`, returning the binding guest owners use.
    ///
    /// Re-registering the same `IrqId` is idempotent: an already running guest
    /// route keeps a valid binding and its outstanding tokens. A different
    /// identity on the same hardware line is a real conflict.
    fn register(&mut self, irq: IrqId, slot: u16) -> Result<HostPlicBinding, IrqError> {
        if let Some(registered) = self.registered {
            return if registered == irq {
                Ok(HostPlicBinding::new(irq, slot, self.registration))
            } else {
                Err(IrqError::Busy)
            };
        }
        if self.exhausted {
            return Err(IrqError::Busy);
        }
        let Some(registration) = self.registration.checked_add(1) else {
            self.exhausted = true;
            return Err(IrqError::Busy);
        };
        self.registration = registration;
        self.registered = Some(irq);
        Ok(HostPlicBinding::new(irq, slot, registration))
    }

    /// Reserves the slot for one claim and returns the token identity.
    ///
    /// Fails without touching the slot when it has no registration, already
    /// holds a claim, or would run out of claim generations.
    fn reserve_claim(&mut self, irq: IrqId, slot: u16) -> Result<(HostPlicBinding, u64), IrqError> {
        if self.registered != Some(irq) || self.claim.is_some() || self.exhausted {
            return Err(IrqError::Busy);
        }
        let Some(generation) = self.claim_generation.checked_add(1) else {
            self.exhausted = true;
            return Err(IrqError::Busy);
        };
        self.claim_generation = generation;
        Ok((
            HostPlicBinding::new(irq, slot, self.registration),
            generation,
        ))
    }

    /// Stores the claim a successful [`Self::reserve_claim`] made room for.
    fn hold_claim(&mut self, claim: C) {
        debug_assert!(self.claim.is_none());
        self.claim = Some(claim);
    }

    /// Takes the claim a token names, or nothing for a stale/mismatched token.
    ///
    /// The slot index is part of the identity even though the caller already
    /// selected a slot array entry from the IRQ number: a forged or stale token
    /// that names another slot must not complete this registration.
    fn take_matching(&mut self, token: &RiscvPlicClaimToken, slot: u16) -> Option<C> {
        if self.registered != Some(token.irq())
            || token.binding().slot() != slot
            || self.registration != token.binding().registration()
            || self.claim_generation != token.generation()
        {
            return None;
        }
        self.claim.take()
    }
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
struct HostClaimSlot<C> {
    state: RawSpinLock<HostClaimSlotState<C>>,
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
impl<C> HostClaimSlot<C> {
    const fn new() -> Self {
        Self {
            state: RawSpinLock::new(HostClaimSlotState::new()),
        }
    }
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
static HOST_PLIC_CLAIMS: [HostClaimSlot<somehal::irq::RiscvPlicClaim>; RISCV_PLIC_SOURCE_COUNT] =
    [const { HostClaimSlot::new() }; RISCV_PLIC_SOURCE_COUNT];

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
fn host_slot(irq: IrqId) -> Option<(u16, &'static HostClaimSlot<somehal::irq::RiscvPlicClaim>)> {
    let index = irq.hwirq.0 as usize;
    if index == 0 || index >= RISCV_PLIC_SOURCE_COUNT {
        return None;
    }
    Some((index as u16, &HOST_PLIC_CLAIMS[index]))
}

/// Resolves one firmware PLIC source to its guaranteed-unique host identity.
///
/// The hypervisor passthrough path keeps its strict single-PLIC restriction:
/// an ambiguous or missing controller registration is rejected here instead of
/// being guessed from a bare source number later.
#[cfg(all(target_arch = "riscv64", feature = "hv"))]
fn resolve_source(source: u32) -> Result<IrqId, IrqError> {
    if source == 0 || source as usize >= RISCV_PLIC_SOURCE_COUNT {
        return Err(IrqError::InvalidIrq);
    }
    let domain = somehal::irq::unique_domain(somehal::irq::IrqDomainKind::RiscvPlic)
        .map_err(|_| IrqError::Unsupported)?
        .ok_or(IrqError::Unsupported)?;
    let irq = IrqId::new(domain.id, HwIrq(source));
    somehal::irq::validate_controller_irq(irq)?;
    Ok(irq)
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
fn checked_host_irq(irq: IrqId) -> Result<(), IrqError> {
    let domain = somehal::irq::unique_domain(somehal::irq::IrqDomainKind::RiscvPlic)
        .map_err(|_| IrqError::Unsupported)?
        .ok_or(IrqError::Unsupported)?;
    if irq.domain != domain.id {
        return Err(IrqError::InvalidIrq);
    }
    somehal::irq::validate_controller_irq(irq)
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
fn register_host_slot(irq: IrqId) -> Result<HostPlicBinding, IrqError> {
    checked_host_irq(irq)?;
    let (slot, host) = host_slot(irq).ok_or(IrqError::InvalidIrq)?;
    let mut state = host.state.lock_irqsave();
    state.register(irq, slot)
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
fn binding_is_live(binding: HostPlicBinding) -> bool {
    let Some((slot, host)) = host_slot(binding.irq()) else {
        return false;
    };
    let state = host.state.lock_irqsave();
    binding.slot() == slot
        && state.registered == Some(binding.irq())
        && state.registration == binding.registration()
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
fn take_claim(token: &RiscvPlicClaimToken) -> Option<somehal::irq::RiscvPlicClaim> {
    let (slot, host) = host_slot(token.irq())?;
    let mut state = host.state.lock_irqsave();
    state.take_matching(token, slot)
}

/// Publishes one detached host claim to its registered guest binding.
///
/// Returns the claim unchanged when the slot is unregistered, already holds a
/// claim, is exhausted, or the hypervisor ingress refuses the token. Every
/// failure leaves the caller holding the only claim, so it can be completed in
/// the current context without losing the hardware transaction.
#[cfg(all(target_arch = "riscv64", feature = "hv"))]
pub(super) fn publish_claim(
    claim: somehal::irq::RiscvPlicClaim,
) -> Result<(), somehal::irq::RiscvPlicClaim> {
    let irq = claim.id();
    let Some((slot, host)) = host_slot(irq) else {
        return Err(claim);
    };
    // The hard-IRQ path must never block on a slot owner. `try_lock_irqsave`
    // fails immediately when a control-side transaction is in flight.
    let Some(mut state) = host.state.try_lock_irqsave() else {
        return Err(claim);
    };
    let Ok((binding, generation)) = state.reserve_claim(irq, slot) else {
        return Err(claim);
    };
    state.hold_claim(claim);
    drop(state);

    let token = RiscvPlicClaimToken::new(binding, generation);
    match ax_plat::irq::riscv64_hv::publish_physical_plic_claim(token) {
        Ok(()) => Ok(()),
        Err(token) => {
            // The token was issued from this slot a moment ago, so it must
            // still name the claim we stored. Recover it instead of dropping
            // the only completion owner.
            let claim =
                take_claim(&token).expect("a freshly issued claim token must match its own slot");
            Err(claim)
        }
    }
}

#[cfg(all(target_arch = "riscv64", feature = "hv"))]
#[impl_plat_interface]
impl ax_plat::irq::riscv64_hv::RiscvHvIrqIf for IrqIfImpl {
    fn resolve_guest_plic_source(source: u32) -> Result<IrqId, IrqError> {
        resolve_source(source)
    }

    fn register_guest_plic_irq(irq: IrqId) -> Result<HostPlicBinding, IrqError> {
        register_host_slot(irq)
    }

    fn activate_guest_plic_irq(
        binding: HostPlicBinding,
        target_cpu: usize,
    ) -> Result<(), IrqError> {
        if !binding_is_live(binding) {
            return Err(IrqError::InvalidIrq);
        }
        let irq = binding.irq();
        somehal::irq::irq_set_affinity(
            irq,
            somehal::irq::IrqAffinity::Fixed(super::CpuId(target_cpu)),
        )?;
        if let Err(error) = somehal::irq::irq_set_enable(irq, true) {
            let _ = somehal::irq::irq_set_affinity(irq, somehal::irq::IrqAffinity::Any);
            return Err(error);
        }
        Ok(())
    }

    fn deactivate_guest_plic_irq(binding: HostPlicBinding) -> Result<(), IrqError> {
        if !binding_is_live(binding) {
            return Err(IrqError::InvalidIrq);
        }
        let irq = binding.irq();
        somehal::irq::irq_set_enable(irq, false)?;
        somehal::irq::irq_set_affinity(irq, somehal::irq::IrqAffinity::Any)
    }

    fn complete_guest_plic_claim(
        token: RiscvPlicClaimToken,
    ) -> Result<(), RiscvPlicClaimCompletionError> {
        let Some((slot, host)) = host_slot(token.irq()) else {
            return Err(RiscvPlicClaimCompletionError::new(
                token,
                IrqError::InvalidIrq,
            ));
        };
        let claim = {
            let mut state = host.state.lock_irqsave();
            state.take_matching(&token, slot)
        };
        let Some(claim) = claim else {
            return Err(RiscvPlicClaimCompletionError::new(
                token,
                IrqError::InvalidIrq,
            ));
        };
        match claim.complete() {
            Ok(()) => Ok(()),
            Err(claim) => {
                // The claim still exists in the platform slot. Put it back
                // under the same registration and generation so a later stop
                // can retry the hardware completion instead of publishing
                // `RegisteredEmpty` for an unfinished transaction.
                let mut state = host.state.lock_irqsave();
                let restorable = state.registered == Some(token.irq())
                    && state.registration == token.binding().registration()
                    && state.claim_generation == token.generation()
                    && state.claim.is_none();
                if restorable {
                    state.claim = Some(claim);
                } else {
                    // The slot was re-registered or a new claim was reserved
                    // while completion was in flight. Drop the claim, whose
                    // drop path performs one best-effort completion.
                    drop(claim);
                }
                Err(RiscvPlicClaimCompletionError::new(
                    token,
                    IrqError::Controller,
                ))
            }
        }
    }
}
