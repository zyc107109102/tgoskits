//! Host PLIC completion ownership for RISC-V passthrough devices.
//!
//! The platform keeps one real `somehal` PLIC claim in a fixed host slot and
//! hands AxVM an opaque, non-copyable completion token. The token names the
//! complete host `IrqId`, the issuing slot lease identity, and the claim
//! generation, so a stale token cannot complete a later claim or lease that
//! reuses the same host line.

use ax_plat::irq::{
    HwIrq, IrqError, IrqId, IrqLineState,
    riscv64_hv::{
        HostClaimCompletion, HostClaimIssue, HostClaimSlot, HostPlicBinding,
        RiscvPlicClaimCompletionError, RiscvPlicClaimToken,
    },
};
use ax_riscv_plic::SOURCE_COUNT as RISCV_PLIC_SOURCE_COUNT;

use super::IrqIfImpl;

static HOST_PLIC_CLAIMS: [HostClaimSlot<somehal::irq::RiscvPlicClaim>; RISCV_PLIC_SOURCE_COUNT] =
    [const { HostClaimSlot::new() }; RISCV_PLIC_SOURCE_COUNT];

fn host_slot(irq: IrqId) -> Option<&'static HostClaimSlot<somehal::irq::RiscvPlicClaim>> {
    let source = ax_riscv_plic::SourceId::new(irq.hwirq.0).ok()?;
    Some(&HOST_PLIC_CLAIMS[source.get() as usize])
}

/// Returns the single registered PLIC domain, rejecting ambiguous topology.
///
/// The hypervisor passthrough path supports exactly one host PLIC. A missing
/// or ambiguous controller registration is rejected here instead of being
/// guessed from a bare source number later.
fn unique_host_domain() -> Result<somehal::irq::IrqDomainId, IrqError> {
    match somehal::irq::unique_domain(somehal::irq::IrqDomainKind::RiscvPlic) {
        Ok(Some(domain)) => Ok(domain.id),
        Ok(None) | Err(_) => Err(IrqError::Unsupported),
    }
}

/// Resolves one firmware PLIC source to its guaranteed-unique host identity.
fn resolve_source(source: u32) -> Result<IrqId, IrqError> {
    let source = ax_riscv_plic::SourceId::new(source).map_err(|_| IrqError::InvalidIrq)?;
    let domain = unique_host_domain()?;
    let irq = IrqId::new(domain, HwIrq(source.get()));
    somehal::irq::validate_controller_irq(irq)?;
    Ok(irq)
}

/// Validates one host identity against the single-PLIC passthrough topology.
fn checked_host_irq(irq: IrqId) -> Result<(), IrqError> {
    if irq.domain != unique_host_domain()? {
        return Err(IrqError::InvalidIrq);
    }
    somehal::irq::validate_controller_irq(irq)
}

fn register_host_slot(irq: IrqId) -> Result<HostPlicBinding, IrqError> {
    checked_host_irq(irq)?;
    let host = host_slot(irq).ok_or(IrqError::InvalidIrq)?;
    host.register(irq)
}

fn binding_is_live(binding: HostPlicBinding) -> bool {
    host_slot(binding.irq()).is_some_and(|host| host.is_live(binding))
}

fn restore_line_state(irq: IrqId, previous: IrqLineState) -> Result<(), IrqError> {
    if !previous.enabled {
        somehal::irq::irq_set_enable(irq, false)?;
    }
    somehal::irq::irq_set_affinity(irq, previous.affinity)?;
    if previous.enabled {
        somehal::irq::irq_set_enable(irq, true)?;
    }
    Ok(())
}

/// Publishes one detached host claim to its registered guest binding.
///
/// Returns the claim unchanged when the slot is unregistered, already holds a
/// claim, or the hypervisor ingress refuses the token. Every failure leaves the
/// caller holding the only claim, so it can be completed in the current
/// context without losing the hardware transaction.
pub(super) fn publish_claim(
    claim: somehal::irq::RiscvPlicClaim,
) -> Result<(), somehal::irq::RiscvPlicClaim> {
    let irq = claim.id();
    let Some(host) = host_slot(irq) else {
        return Err(claim);
    };
    // Store the claim and issue its generation while holding the slot lock;
    // drop that lock before invoking AxVM.
    let token = match host.issue_claim(irq, claim) {
        Ok(HostClaimIssue::Token(token)) => token,
        Ok(HostClaimIssue::Deferred) => return Ok(()),
        Err((claim, _)) => return Err(claim),
    };
    match ax_plat::irq::riscv64_hv::publish_physical_plic_claim(token) {
        Ok(()) => Ok(()),
        Err(token) => {
            // The token was issued from this slot a moment ago, so it must
            // still name the claim we stored. Recover it instead of dropping
            // the only completion owner.
            let claim = host
                .recover_claim(token)
                .expect("a freshly issued claim token must match its own slot");
            Err(claim)
        }
    }
}

#[impl_plat_interface]
impl ax_plat::irq::riscv64_hv::RiscvHvIrqIf for IrqIfImpl {
    fn resolve_guest_plic_source(source: u32) -> Result<IrqId, IrqError> {
        resolve_source(source)
    }

    fn register_guest_plic_irq(irq: IrqId) -> Result<HostPlicBinding, IrqError> {
        register_host_slot(irq)
    }

    fn release_guest_plic_irq(binding: HostPlicBinding) -> Result<(), IrqError> {
        let host = host_slot(binding.irq()).ok_or(IrqError::InvalidIrq)?;
        loop {
            let done = host.complete_local_claim(binding, |claim| {
                claim
                    .complete()
                    .map_err(|claim| (claim, IrqError::Controller))
            })?;
            if !done {
                break;
            }
        }
        host.release(binding)
    }

    fn activate_guest_plic_irq(
        binding: HostPlicBinding,
        target_cpu: usize,
    ) -> Result<(), IrqError> {
        if !binding_is_live(binding) {
            return Err(IrqError::InvalidIrq);
        }
        let irq = binding.irq();
        let previous = somehal::irq::irq_line_state(irq)?;
        let configured = somehal::irq::irq_set_affinity(
            irq,
            somehal::irq::IrqAffinity::Fixed(super::CpuId(target_cpu)),
        )
        .and_then(|()| somehal::irq::irq_set_enable(irq, true));
        if let Err(error) = configured {
            return match restore_line_state(irq, previous) {
                Ok(()) => Err(error),
                Err(rollback) => {
                    warn!(
                        "failed to restore RISC-V guest PLIC source {:?} after activation failure \
                         {error:?}: {rollback:?}",
                        binding.irq()
                    );
                    Err(IrqError::Recovery {
                        source: error.into(),
                        rollback: rollback.into(),
                    })
                }
            };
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
    ) -> Result<HostClaimCompletion, RiscvPlicClaimCompletionError> {
        HostClaimSlot::complete_claim_in(host_slot(token.irq()), token, |claim| {
            claim
                .complete()
                .map_err(|claim| (claim, IrqError::Controller))
        })
    }

    fn acknowledge_guest_plic_claim(receipt: HostClaimCompletion) -> Result<(), IrqError> {
        let host = host_slot(receipt.irq()).ok_or(IrqError::InvalidIrq)?;
        let Some(token) = host.acknowledge_complete(receipt)? else {
            return Ok(());
        };
        match ax_plat::irq::riscv64_hv::publish_physical_plic_claim(token) {
            Ok(()) => Ok(()),
            Err(token) => {
                let binding = token.binding();
                host.mark_claim_local(token)?;
                match host.complete_local_claim(binding, |claim| {
                    claim
                        .complete()
                        .map_err(|claim| (claim, IrqError::Controller))
                }) {
                    Ok(true) => Ok(()),
                    Ok(false) => Err(IrqError::Controller),
                    Err(error) => Err(error),
                }
            }
        }
    }
}
