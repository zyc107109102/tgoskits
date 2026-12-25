//! RISC-V hypervisor physical-PLIC lifecycle extension.
//!
//! The platform owns the pre-registered host slot that keeps one real PLIC
//! claim alive. AxVM never receives the claim itself: it receives an opaque
//! [`RiscvPlicClaimToken`] that names the complete host IRQ, the issuing slot
//! identity, and the claim generation. The token cannot be copied, so only one
//! path can hand the claim back for completion.

use core::sync::atomic::{AtomicUsize, Ordering};

use ax_sync::RawSpinLock;

use super::{IrqError, IrqId};

/// Allocates monotonic identities for host lease registrations so a token from
/// another slot, or from a previous lease of the same slot, cannot match even
/// when both name the same host IRQ.
static NEXT_SLOT_IDENTITY: AtomicUsize = AtomicUsize::new(1);

fn next_slot_identity() -> Option<usize> {
    NEXT_SLOT_IDENTITY
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |identity| {
            identity.checked_add(1)
        })
        .ok()
}

/// Explicit guest-to-host binding for one guest-owned physical PLIC line.
///
/// The dynamic platform issues the binding from the actual host slot when a
/// guest route is registered. It names the complete host [`IrqId`], never a
/// bare source number, and carries the issuing slot identity so another slot
/// registered for the same IRQ cannot produce an equal binding or token. A
/// slot lease is renewed on every registration after release, so a binding
/// retained from an earlier run is no longer live.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HostPlicBinding {
    irq: IrqId,
    slot_identity: usize,
}

impl HostPlicBinding {
    /// Builds a binding for a platform slot or a test host implementation.
    ///
    /// A real host slot replaces the zero identity with its unique lease
    /// identity, so a binding built directly here never matches a live slot.
    #[cfg(any(test, feature = "host-test"))]
    #[doc(hidden)]
    pub const fn new(irq: IrqId) -> Self {
        Self {
            irq,
            slot_identity: 0,
        }
    }

    const fn for_slot(irq: IrqId, slot_identity: usize) -> Self {
        Self { irq, slot_identity }
    }

    /// Returns the complete host IRQ identity protected by this binding.
    pub const fn irq(&self) -> IrqId {
        self.irq
    }
}

/// One-shot completion capability for a claim held in a platform host slot.
///
/// The token is neither `Copy` nor `Clone` and does not contain the claim. It
/// is only a completion index: the platform still owns the unique claim and
/// checks the issuing slot identity, host IRQ and claim generation before
/// taking it out of the slot.
#[derive(Debug, Eq, PartialEq)]
pub struct RiscvPlicClaimToken {
    binding: HostPlicBinding,
    generation: u64,
}

impl RiscvPlicClaimToken {
    /// Builds a token for a platform slot or a test host implementation.
    ///
    /// A real host slot supplies its lease identity through the stored claim;
    /// a token built directly with [`HostPlicBinding::new`] cannot match a live
    /// platform slot.
    #[cfg(any(test, feature = "host-test"))]
    #[doc(hidden)]
    pub fn new(binding: HostPlicBinding, generation: u64) -> Self {
        assert!(
            binding.slot_identity == 0,
            "only fake tokens may use the exposed token constructor"
        );
        Self {
            binding,
            generation,
        }
    }

    /// Returns the host IRQ identity of the claim this token can complete.
    pub const fn irq(&self) -> IrqId {
        self.binding.irq
    }

    /// Returns the guest binding the token was issued for.
    pub const fn binding(&self) -> HostPlicBinding {
        self.binding
    }

    /// Returns the claim generation the token was issued for.
    #[doc(hidden)]
    pub const fn generation(&self) -> u64 {
        self.generation
    }

    /// Consumes this issued token and returns it with `error`.
    ///
    /// This only propagates a failure for a token the caller already owns; it
    /// cannot create a token or detach one from its issuing slot.
    pub fn reject(self, error: IrqError) -> RiscvPlicClaimCompletionError {
        RiscvPlicClaimCompletionError::from_slot(self, error)
    }
}

/// Failed completion of one claim token.
///
/// The token is returned to its caller so a drain or guest EOI path can keep
/// the unique completion owner instead of turning a failed stop into a later
/// successful no-op.
#[derive(Debug)]
pub struct RiscvPlicClaimCompletionError {
    token: RiscvPlicClaimToken,
    error: IrqError,
}

impl RiscvPlicClaimCompletionError {
    const fn from_slot(token: RiscvPlicClaimToken, error: IrqError) -> Self {
        Self { token, error }
    }

    /// Builds one failed completion result for an identity-zero test platform.
    #[cfg(any(test, feature = "host-test"))]
    #[doc(hidden)]
    pub const fn new(token: RiscvPlicClaimToken, error: IrqError) -> Self {
        Self::from_slot(token, error)
    }

    /// Splits the failure into the original token and its error.
    pub fn into_parts(self) -> (RiscvPlicClaimToken, IrqError) {
        (self.token, self.error)
    }
}

/// Result of offering one accepted host claim to a slot.
#[derive(Debug)]
pub enum HostClaimIssue {
    /// The claim is now the slot's active claim and this token names it.
    Token(RiscvPlicClaimToken),
    /// The previous generation is still being completed; the PLIC can deliver
    /// at most one successor for the same source, so the raw claim is retained
    /// until AxVM acknowledges that it published `Idle`.
    Deferred,
}

/// Proof that one host claim completed its hardware transaction.
///
/// Only a successful [`HostClaimSlot::complete_claim`] constructs this
/// non-copyable receipt. It carries the original completion token so an
/// acknowledgement cannot release another generation or bypass the completing
/// window with a copyable binding.
#[derive(Debug)]
pub struct HostClaimCompletion {
    token: RiscvPlicClaimToken,
}

impl HostClaimCompletion {
    fn from_slot(token: RiscvPlicClaimToken) -> Self {
        Self { token }
    }

    /// Builds a completion receipt for an identity-zero test platform.
    #[cfg(any(test, feature = "host-test"))]
    #[doc(hidden)]
    pub fn new_for_fake(token: RiscvPlicClaimToken) -> Self {
        assert!(
            token.binding().slot_identity == 0,
            "only fake receipts may use the exposed completion constructor"
        );
        Self { token }
    }

    /// Returns the host IRQ identity whose completion this receipt proves.
    pub const fn irq(&self) -> IrqId {
        self.token.irq()
    }
}

/// One host slot's registration and claim bookkeeping.
///
/// A slot lease is released explicitly by stop. Releasing keeps the claim
/// generation monotonic and causes the next registration to allocate a fresh
/// slot identity, so neither a stale token nor a stale binding can complete or
/// reactivate a later lease of the same host line.
struct HostClaimSlotState<C> {
    registered: Option<IrqId>,
    /// Number of live registrations that received the current binding. The
    /// binding is shared by idempotent registrations, and each release drops
    /// only its own reference.
    lease_refs: usize,
    /// Identity of the current lease, assigned on every fresh registration and
    /// never reused. Zero means this slot has not been registered yet.
    slot_identity: usize,
    /// Generation of the current claim. Zero means no claim has been issued.
    /// Never reset across releases, so claim generations stay unique per slot.
    claim_generation: u64,
    claim: Option<C>,
    /// True while a retained claim was withdrawn from guest publication for
    /// local teardown completion; published or in-flight claims stay false.
    claim_local: bool,
    /// At most one raw successor delivered while the previous generation is
    /// still being completed and before AxVM acknowledges `Idle`.
    successor: Option<C>,
    /// Generation of the claim whose hardware completion is in flight or
    /// waiting for AxVM's `Idle` acknowledgement.
    completing: Option<u64>,
}

impl<C> HostClaimSlotState<C> {
    /// Creates an unregistered slot with no claim.
    const fn new() -> Self {
        Self {
            registered: None,
            lease_refs: 0,
            slot_identity: 0,
            claim_generation: 0,
            claim: None,
            claim_local: false,
            successor: None,
            completing: None,
        }
    }

    /// Registers `irq` in this slot and returns the binding guest owners use.
    ///
    /// Re-registering the same `IrqId` while the lease is live is idempotent:
    /// an already running guest route keeps a valid binding. A different
    /// identity on the same hardware line is a real conflict and is rejected.
    /// Registering after a successful release starts a fresh lease identity.
    fn register(&mut self, irq: IrqId) -> Result<HostPlicBinding, IrqError> {
        if self.completing.is_some() {
            return Err(IrqError::Busy);
        }
        match self.registered {
            Some(registered) if registered != irq => Err(IrqError::Busy),
            Some(_) => {
                self.lease_refs = self.lease_refs.checked_add(1).ok_or(IrqError::Busy)?;
                Ok(HostPlicBinding::for_slot(irq, self.slot_identity))
            }
            None => {
                let slot_identity = next_slot_identity().ok_or(IrqError::Busy)?;
                self.slot_identity = slot_identity;
                self.registered = Some(irq);
                self.lease_refs = 1;
                Ok(HostPlicBinding::for_slot(irq, self.slot_identity))
            }
        }
    }

    /// Reports whether `irq` is the identity registered in this slot.
    fn is_registered(&self, irq: IrqId) -> bool {
        self.registered == Some(irq)
    }

    /// Reports whether `binding` belongs to the current live lease.
    fn is_live(&self, binding: HostPlicBinding) -> bool {
        self.registered == Some(binding.irq) && self.slot_identity == binding.slot_identity
    }

    /// Releases one live lease without discarding an outstanding claim.
    ///
    /// A stale binding or an already released lease is rejected. When a claim,
    /// successor, or completion window is active, release reports `Busy` so
    /// the caller keeps the completion owner and retries after draining it.
    fn release(&mut self, binding: HostPlicBinding) -> Result<(), IrqError> {
        if !self.is_live(binding) {
            return Err(IrqError::InvalidIrq);
        }
        if self.completing.is_some() {
            return Err(IrqError::Busy);
        }
        if self.lease_refs > 1 {
            self.lease_refs -= 1;
            return Ok(());
        }
        if self.claim.is_some() || self.successor.is_some() {
            return Err(IrqError::Busy);
        }
        self.lease_refs = 0;
        self.registered = None;
        Ok(())
    }

    /// Stores one accepted claim and either issues its token or retains it as
    /// the single raw successor while the previous generation completes.
    ///
    /// The generation is allocated only when a token is issued. Fails without
    /// touching the slot when it has no registration, already holds a claim or
    /// successor, or the generation would overflow.
    fn issue_claim(&mut self, irq: IrqId, claim: C) -> Result<HostClaimIssue, (C, IrqError)> {
        if self.registered != Some(irq) || self.claim.is_some() || self.successor.is_some() {
            return Err((claim, IrqError::Busy));
        }
        if self.completing.is_some() {
            if self.claim_generation.checked_add(1).is_none() {
                return Err((claim, IrqError::Busy));
            }
            self.successor = Some(claim);
            return Ok(HostClaimIssue::Deferred);
        }
        let Some(generation) = self.claim_generation.checked_add(1) else {
            return Err((claim, IrqError::Busy));
        };
        self.claim_generation = generation;
        self.claim = Some(claim);
        self.claim_local = false;
        Ok(HostClaimIssue::Token(RiscvPlicClaimToken {
            binding: HostPlicBinding::for_slot(irq, self.slot_identity),
            generation,
        }))
    }

    fn token_matches(&self, token: &RiscvPlicClaimToken) -> bool {
        self.registered == Some(token.irq())
            && self.slot_identity == token.binding.slot_identity
            && self.claim_generation == token.generation
    }

    /// Recovers the stored claim when an issued token is rejected downstream.
    ///
    /// A stale or foreign token is returned inside the error without changing
    /// the slot. A matching token is consumed and returns the original claim.
    fn recover_claim(
        &mut self,
        token: RiscvPlicClaimToken,
    ) -> Result<C, RiscvPlicClaimCompletionError> {
        if !self.token_matches(&token)
            || self.completing.is_some()
            || self.claim_local
            || self.successor.is_some()
        {
            return Err(token.reject(IrqError::InvalidIrq));
        }
        let Some(claim) = self.claim.take() else {
            return Err(token.reject(IrqError::InvalidIrq));
        };
        Ok(claim)
    }

    fn begin_complete(&mut self, token: &RiscvPlicClaimToken) -> Result<C, IrqError> {
        if !self.token_matches(token) || self.completing.is_some() || self.claim_local {
            return Err(IrqError::InvalidIrq);
        }
        let Some(claim) = self.claim.take() else {
            return Err(IrqError::InvalidIrq);
        };
        self.completing = Some(token.generation);
        Ok(claim)
    }

    fn complete_success(
        &mut self,
        token: RiscvPlicClaimToken,
    ) -> Result<HostClaimCompletion, RiscvPlicClaimCompletionError> {
        if self.completing != Some(token.generation)
            || self.claim_local
            || !self.token_matches(&token)
        {
            return Err(token.reject(IrqError::Busy));
        }
        Ok(HostClaimCompletion::from_slot(token))
    }

    fn complete_failure(&mut self, claim: C, generation: u64) {
        debug_assert_eq!(self.completing, Some(generation));
        debug_assert!(self.claim.is_none());
        self.claim = Some(claim);
        self.claim_local = false;
        self.completing = None;
    }

    /// Marks one rejected publication as platform-local before teardown
    /// completes it.
    fn mark_claim_local(&mut self, token: RiscvPlicClaimToken) -> Result<(), IrqError> {
        if self.completing.is_some()
            || self.claim_local
            || self.successor.is_some()
            || self.claim.is_none()
            || !self.token_matches(&token)
        {
            return Err(IrqError::InvalidIrq);
        }
        self.claim_local = true;
        Ok(())
    }

    /// Clears the completing window after AxVM publishes `Idle`.
    ///
    /// The receipt proves this is the successful completion of the exact
    /// generation that currently owns the window. If one raw successor was
    /// retained, it becomes the active claim with the next-generation token.
    fn acknowledge_complete(
        &mut self,
        receipt: HostClaimCompletion,
    ) -> Result<Option<RiscvPlicClaimToken>, IrqError> {
        let token = receipt.token;
        if !self.token_matches(&token) || self.completing != Some(token.generation) {
            return Err(IrqError::InvalidIrq);
        }
        let successor = self.successor.take();
        let Some(successor) = successor else {
            self.completing = None;
            return Ok(None);
        };
        if self.claim.is_some() {
            self.successor = Some(successor);
            return Err(IrqError::Busy);
        }
        let Some(generation) = self.claim_generation.checked_add(1) else {
            self.successor = Some(successor);
            self.completing = None;
            return Err(IrqError::Busy);
        };
        self.completing = None;
        self.claim_generation = generation;
        self.claim = Some(successor);
        self.claim_local = false;
        Ok(Some(RiscvPlicClaimToken {
            binding: HostPlicBinding::for_slot(token.irq(), self.slot_identity),
            generation,
        }))
    }

    fn take_local_claim(
        &mut self,
        binding: HostPlicBinding,
    ) -> Result<Option<(C, bool)>, IrqError> {
        if !self.is_live(binding) {
            return Err(IrqError::InvalidIrq);
        }
        if self.completing.is_some() {
            return Err(IrqError::Busy);
        }
        let item = if let Some(claim) = self.claim.take() {
            if !self.claim_local {
                self.claim = Some(claim);
                return Ok(None);
            }
            self.claim_local = false;
            Some((claim, false))
        } else {
            self.successor.take().map(|claim| (claim, true))
        };
        if item.is_some() {
            self.completing = Some(self.claim_generation);
        }
        Ok(item)
    }

    fn restore_local_claim(&mut self, claim: C, from_successor: bool) {
        self.completing = None;
        if from_successor {
            self.successor = Some(claim);
        } else {
            self.claim = Some(claim);
            self.claim_local = true;
        }
    }
}

/// One IRQ-safe host slot holding registration and at most one claim.
pub struct HostClaimSlot<C> {
    state: RawSpinLock<HostClaimSlotState<C>>,
}

impl<C> HostClaimSlot<C> {
    /// Creates an unregistered slot with no claim.
    pub const fn new() -> Self {
        Self {
            state: RawSpinLock::new(HostClaimSlotState::new()),
        }
    }

    /// Registers `irq` in this slot and returns its guest binding.
    pub fn register(&self, irq: IrqId) -> Result<HostPlicBinding, IrqError> {
        self.state.lock_irqsave().register(irq)
    }

    /// Reports whether `irq` is the identity registered in this slot.
    pub fn is_registered(&self, irq: IrqId) -> bool {
        self.state.lock_irqsave().is_registered(irq)
    }

    /// Reports whether `binding` belongs to the current live lease.
    pub fn is_live(&self, binding: HostPlicBinding) -> bool {
        self.state.lock_irqsave().is_live(binding)
    }

    /// Releases one live lease while preserving the claim generation.
    pub fn release(&self, binding: HostPlicBinding) -> Result<(), IrqError> {
        self.state.lock_irqsave().release(binding)
    }

    /// Accepts one claim and either issues its token or defers it as the one
    /// successor retained during the previous generation's completion.
    pub fn issue_claim(&self, irq: IrqId, claim: C) -> Result<HostClaimIssue, (C, IrqError)> {
        self.state.lock_irqsave().issue_claim(irq, claim)
    }

    /// Recovers the stored claim when the issued token is rejected downstream.
    pub fn recover_claim(
        &self,
        token: RiscvPlicClaimToken,
    ) -> Result<C, RiscvPlicClaimCompletionError> {
        self.state.lock_irqsave().recover_claim(token)
    }

    /// Completes one claim using `token` and returns a non-copyable receipt on
    /// success.
    ///
    /// The claim is marked completing under the slot lock and the hardware
    /// closure runs outside it. On success the slot keeps the completing
    /// window open (retaining one optional raw successor) until
    /// [`Self::acknowledge_complete`] consumes the receipt after AxVM
    /// published `Idle`. On failure the previous claim is restored and the
    /// window closes.
    pub fn complete_claim(
        &self,
        token: RiscvPlicClaimToken,
        complete: impl FnOnce(C) -> Result<(), (C, IrqError)>,
    ) -> Result<HostClaimCompletion, RiscvPlicClaimCompletionError> {
        let claim = {
            let mut state = self.state.lock_irqsave();
            match state.begin_complete(&token) {
                Ok(claim) => claim,
                Err(error) => return Err(token.reject(error)),
            }
        };
        match complete(claim) {
            Ok(()) => {
                let mut state = self.state.lock_irqsave();
                state.complete_success(token)
            }
            Err((claim, error)) => {
                let generation = token.generation();
                self.state
                    .lock_irqsave()
                    .complete_failure(claim, generation);
                Err(RiscvPlicClaimCompletionError::from_slot(token, error))
            }
        }
    }

    /// Acknowledges that AxVM published `Idle` after a successful completion.
    pub fn acknowledge_complete(
        &self,
        receipt: HostClaimCompletion,
    ) -> Result<Option<RiscvPlicClaimToken>, IrqError> {
        self.state.lock_irqsave().acknowledge_complete(receipt)
    }

    /// Marks one claim whose publication was rejected as platform-local so
    /// teardown may complete it without duplicating a guest-owned token.
    pub fn mark_claim_local(&self, token: RiscvPlicClaimToken) -> Result<(), IrqError> {
        self.state.lock_irqsave().mark_claim_local(token)
    }

    /// Completes one unpublished local claim or retained successor.
    ///
    /// Only used after guest delivery failed during teardown. The completing
    /// marker stays set while the closure runs so release cannot observe an
    /// ownerless slot. Failure restores the claim for a later retry.
    pub fn complete_local_claim(
        &self,
        binding: HostPlicBinding,
        complete: impl FnOnce(C) -> Result<(), (C, IrqError)>,
    ) -> Result<bool, IrqError> {
        let (claim, from_successor) = {
            let mut state = self.state.lock_irqsave();
            let Some(claim) = state.take_local_claim(binding)? else {
                return Ok(false);
            };
            claim
        };
        match complete(claim) {
            Ok(()) => {
                self.state.lock_irqsave().completing = None;
                Ok(true)
            }
            Err((claim, error)) => {
                self.state
                    .lock_irqsave()
                    .restore_local_claim(claim, from_successor);
                Err(error)
            }
        }
    }

    /// Completes a token in `slot`, or rejects it when the slot is absent.
    ///
    /// Keeping the missing-slot rejection inside this module ensures the
    /// completion error can only carry an already-issued token.
    pub fn complete_claim_in(
        slot: Option<&Self>,
        token: RiscvPlicClaimToken,
        complete: impl FnOnce(C) -> Result<(), (C, IrqError)>,
    ) -> Result<HostClaimCompletion, RiscvPlicClaimCompletionError> {
        match slot {
            Some(slot) => slot.complete_claim(token, complete),
            None => Err(token.reject(IrqError::InvalidIrq)),
        }
    }
}

/// Fixed IRQ-safe ingress implemented by the hypervisor runtime.
///
/// The dynamic platform invokes this interface only after it has accepted the
/// matching host PLIC claim into its slot. Implementations must perform no
/// allocation, VM lookup, ordinary-lock acquisition, or subscriber callback.
/// Returning the token unchanged is the only failure: the platform then
/// retrieves the same claim and completes it locally.
#[ax_crate_interface::def_interface]
pub trait RiscvHvIrqSink {
    /// Publishes one detached host PLIC claim to its pre-registered VM binding.
    fn publish_physical_plic_claim(token: RiscvPlicClaimToken) -> Result<(), RiscvPlicClaimToken>;
}

/// Publishes one detached host PLIC claim to the fixed hypervisor ingress.
///
/// On failure the original token is returned so the platform keeps the claim.
#[inline]
pub fn publish_physical_plic_claim(token: RiscvPlicClaimToken) -> Result<(), RiscvPlicClaimToken> {
    ax_crate_interface::call_interface!(RiscvHvIrqSink::publish_physical_plic_claim, token)
}

/// Dynamic-platform operations for guest-owned physical PLIC sources.
///
/// Every method carries the complete host identity (or the binding/token
/// derived from it); a bare source number is only accepted where firmware
/// configuration still has to resolve it once.
#[def_plat_interface]
pub trait RiscvHvIrqIf {
    /// Resolves one firmware PLIC source to its host IRQ identity.
    ///
    /// The single-PLIC restriction of the hypervisor passthrough path is
    /// enforced here: ambiguity, an unregistered domain or a source outside
    /// the controller capacity is rejected before a VM binding exists.
    fn resolve_guest_plic_source(source: u32) -> Result<IrqId, IrqError>;

    /// Registers the host slot for one resolved guest PLIC line.
    fn register_guest_plic_irq(irq: IrqId) -> Result<HostPlicBinding, IrqError>;

    /// Releases the host slot lease once teardown has drained its claims.
    fn release_guest_plic_irq(binding: HostPlicBinding) -> Result<(), IrqError>;

    /// Routes and enables one physical source after the VM binding is ready.
    fn activate_guest_plic_irq(binding: HostPlicBinding, target_cpu: usize)
    -> Result<(), IrqError>;

    /// Disables one guest-owned physical source and restores host affinity.
    fn deactivate_guest_plic_irq(binding: HostPlicBinding) -> Result<(), IrqError>;

    /// Consumes one claim token and completes the host claim it names.
    ///
    /// A stale, duplicated or mismatched token is rejected without completing
    /// any other claim, and the token is returned so the caller retains the
    /// only completion owner for a later retry.
    fn complete_guest_plic_claim(
        token: RiscvPlicClaimToken,
    ) -> Result<HostClaimCompletion, RiscvPlicClaimCompletionError>;

    /// Consumes the success receipt after AxVM published `Idle`.
    ///
    /// The platform closes the host completion window and may now issue and
    /// publish one successor claim retained for the same source.
    fn acknowledge_guest_plic_claim(receipt: HostClaimCompletion) -> Result<(), IrqError>;
}

#[cfg(test)]
mod tests {
    use super::{
        HostClaimIssue, HostClaimSlotState, HostPlicBinding, RiscvPlicClaimCompletionError,
        RiscvPlicClaimToken,
    };
    use crate::irq::{HwIrq, IrqDomainId, IrqError, IrqId};

    fn irq(source: u32) -> IrqId {
        IrqId::new(IrqDomainId(7), HwIrq(source))
    }

    fn token(issue: HostClaimIssue) -> RiscvPlicClaimToken {
        match issue {
            HostClaimIssue::Token(token) => token,
            HostClaimIssue::Deferred => panic!("expected an active claim token"),
        }
    }

    fn complete_ok(state: &mut HostClaimSlotState<u32>, token: RiscvPlicClaimToken, expected: u32) {
        let claim = state.begin_complete(&token).unwrap();
        assert_eq!(claim, expected);
        let receipt = state.complete_success(token).unwrap();
        assert!(state.acknowledge_complete(receipt).unwrap().is_none());
    }

    fn complete_err(
        state: &mut HostClaimSlotState<u32>,
        token: RiscvPlicClaimToken,
        expected: u32,
    ) -> RiscvPlicClaimCompletionError {
        let generation = token.generation();
        let claim = state.begin_complete(&token).unwrap();
        assert_eq!(claim, expected);
        state.complete_failure(claim, generation);
        token.reject(IrqError::Controller)
    }

    #[test]
    fn registration_is_idempotent_for_the_same_host_irq() {
        let mut state = HostClaimSlotState::<u32>::new();

        let first = state.register(irq(1)).unwrap();
        let second = state.register(irq(1)).unwrap();

        assert_eq!(first, second);
        assert_eq!(first.irq(), irq(1));
        assert!(state.is_registered(irq(1)));
        assert!(!state.is_registered(irq(2)));
    }

    #[test]
    fn registration_rejects_a_different_host_irq_in_one_slot() {
        let mut state = HostClaimSlotState::<u32>::new();
        state.register(irq(1)).unwrap();

        assert_eq!(state.register(irq(2)), Err(IrqError::Busy));
        assert_eq!(state.registered, Some(irq(1)));
    }

    #[test]
    fn foreign_slot_token_is_rejected_without_touching_either_claim() {
        let mut first = HostClaimSlotState::<u32>::new();
        let mut second = HostClaimSlotState::<u32>::new();
        let first_binding = first.register(irq(1)).unwrap();
        let second_binding = second.register(irq(1)).unwrap();
        assert_ne!(first_binding, second_binding);

        let token = token(first.issue_claim(irq(1), 11).unwrap());
        let error = second
            .begin_complete(&token)
            .expect_err("tokens are bound to their issuing slot");
        assert_eq!(error, IrqError::InvalidIrq);
        assert_eq!(first.claim, Some(11));
        assert!(second.claim.is_none());

        complete_ok(&mut first, token, 11);
    }

    #[test]
    fn stale_token_cannot_complete_a_newer_claim() {
        let mut state = HostClaimSlotState::<u32>::new();
        state.register(irq(1)).unwrap();

        let stale = token(state.issue_claim(irq(1), 1).unwrap());
        let old_claim = state.claim.take().expect("first claim is stored");
        assert_eq!(old_claim, 1);
        let current = token(state.issue_claim(irq(1), 2).unwrap());

        let error = state
            .begin_complete(&stale)
            .expect_err("a stale token must not complete a newer claim");
        let failure = stale.reject(error);
        let (returned, error) = failure.into_parts();
        assert_eq!(error, IrqError::InvalidIrq);
        assert_eq!(returned.irq(), irq(1));
        assert_eq!(state.claim, Some(2));

        complete_ok(&mut state, current, 2);
        assert!(state.claim.is_none());
    }

    #[test]
    fn failed_completion_retains_the_generation_for_retry() {
        let mut state = HostClaimSlotState::<u32>::new();
        state.register(irq(1)).unwrap();

        let token = token(state.issue_claim(irq(1), 1).unwrap());
        let failure = complete_err(&mut state, token, 1);
        let (token, error) = failure.into_parts();
        assert_eq!(error, IrqError::Controller);
        assert_eq!(state.claim, Some(1));
        assert_eq!(
            state.issue_claim(irq(1), 2).err(),
            Some((2, IrqError::Busy))
        );

        complete_ok(&mut state, token, 1);
        assert!(state.claim.is_none());
    }

    #[test]
    fn release_clears_live_lease_and_invalidates_stale_binding_and_token() {
        let mut state = HostClaimSlotState::<u32>::new();
        let first_binding = state.register(irq(1)).unwrap();
        let token = token(state.issue_claim(irq(1), 1).unwrap());
        let failure = complete_err(&mut state, token, 1);
        let (token, _) = failure.into_parts();

        assert_eq!(state.release(first_binding), Err(IrqError::Busy));
        assert_eq!(
            state.release(HostPlicBinding::new(irq(1))),
            Err(IrqError::InvalidIrq)
        );

        complete_ok(&mut state, token, 1);
        assert_eq!(state.release(first_binding), Ok(()));
        assert!(!state.is_registered(irq(1)));
        assert!(!state.is_live(first_binding));

        let second_binding = state.register(irq(1)).unwrap();
        assert_ne!(first_binding, second_binding);
        assert!(state.is_live(second_binding));
        assert!(!state.is_live(first_binding));
    }

    #[test]
    fn idempotent_registration_shares_one_lease_until_every_owner_releases() {
        let mut state = HostClaimSlotState::<u32>::new();
        let first = state.register(irq(1)).unwrap();
        let second = state.register(irq(1)).unwrap();
        assert_eq!(first, second);

        state.release(first).unwrap();
        assert!(state.is_live(second));
        assert_eq!(state.release(second), Ok(()));
        assert!(!state.is_live(first));

        let renewed = state.register(irq(1)).unwrap();
        assert_ne!(renewed, first);
    }

    #[test]
    fn claim_generation_stays_monotonic_across_release_and_reuse() {
        let mut state = HostClaimSlotState::<u32>::new();
        let first_binding = state.register(irq(1)).unwrap();
        let old_token = token(state.issue_claim(irq(1), 1).unwrap());
        assert_eq!(state.claim.take(), Some(1));
        state.release(first_binding).unwrap();

        let second_binding = state.register(irq(1)).unwrap();
        assert_ne!(first_binding, second_binding);
        let new_token = token(state.issue_claim(irq(1), 2).unwrap());
        assert!(new_token.generation() > 1);

        let error = state
            .begin_complete(&old_token)
            .expect_err("a previous lease token must be rejected");
        let failure = old_token.reject(error);
        let (_, error) = failure.into_parts();
        assert_eq!(error, IrqError::InvalidIrq);

        complete_ok(&mut state, new_token, 2);
    }

    #[test]
    fn completing_window_defers_successor_until_receipt_acknowledgement() {
        let mut state = HostClaimSlotState::<u32>::new();
        let binding = state.register(irq(1)).unwrap();
        let first = token(state.issue_claim(irq(1), 1).unwrap());
        let claim = state.begin_complete(&first).unwrap();
        assert_eq!(claim, 1);
        assert!(matches!(
            state.issue_claim(irq(1), 2),
            Ok(HostClaimIssue::Deferred)
        ));
        assert_eq!(state.release(binding), Err(IrqError::Busy));

        let receipt = state.complete_success(first).unwrap();
        let second = state
            .acknowledge_complete(receipt)
            .unwrap()
            .expect("successor must receive the next token");
        assert!(second.generation() > 1);
        assert_eq!(state.claim, Some(2));

        complete_ok(&mut state, second, 2);
        assert_eq!(state.release(binding), Ok(()));
    }

    #[test]
    fn generation_overflow_refuses_a_new_claim() {
        let mut state = HostClaimSlotState::<u32>::new();
        state.register(irq(1)).unwrap();
        state.claim_generation = u64::MAX;

        assert_eq!(
            state.issue_claim(irq(1), 1).err(),
            Some((1, IrqError::Busy))
        );

        state.completing = Some(u64::MAX);
        assert_eq!(
            state.issue_claim(irq(1), 2).err(),
            Some((2, IrqError::Busy))
        );
        assert!(state.successor.is_none());
    }
}
