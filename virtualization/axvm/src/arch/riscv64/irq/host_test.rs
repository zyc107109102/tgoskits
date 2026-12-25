//! Deterministic host-lease operations for RISC-V AxVM library tests.
//!
//! The platform interface is a single crate-interface implementation for the
//! test binary. Each source keeps its own counter and failure controls so
//! tests that use different host lines remain independent.

use std::{
    collections::BTreeMap,
    sync::{Mutex, MutexGuard, OnceLock},
};

use ax_plat::irq::{
    HwIrq, IrqDomainId, IrqError, IrqId, RiscvHvIrqIf,
    riscv64_hv::{
        HostClaimCompletion, HostPlicBinding, RiscvPlicClaimCompletionError, RiscvPlicClaimToken,
    },
};

const DEFAULT_HOST_DOMAIN: u16 = 2;

/// Calls and failure switches for one complete host IRQ identity.
#[derive(Clone, Debug)]
pub(crate) struct LineState {
    pub(crate) register_fail: bool,
    pub(crate) activate_fail: bool,
    pub(crate) activate_recovery: bool,
    pub(crate) deactivate_fail: bool,
    pub(crate) complete_fail: bool,
    pub(crate) release_fail: bool,
    pub(crate) register_calls: usize,
    pub(crate) release_calls: usize,
    pub(crate) activate_calls: usize,
    pub(crate) deactivate_calls: usize,
    pub(crate) complete_calls: usize,
    pub(crate) complete_failures: usize,
    pub(crate) ack_calls: usize,
    pub(crate) ack_publish_calls: usize,
    pub(crate) ack_publish_failures: usize,
}

impl Default for LineState {
    fn default() -> Self {
        // Existing state-machine regressions rely on the old test platform
        // refusing deactivation and completion. New lifecycle tests enable
        // those operations explicitly for their own host lines.
        Self {
            register_fail: false,
            activate_fail: false,
            activate_recovery: false,
            deactivate_fail: true,
            complete_fail: true,
            release_fail: false,
            register_calls: 0,
            release_calls: 0,
            activate_calls: 0,
            deactivate_calls: 0,
            complete_calls: 0,
            complete_failures: 0,
            ack_calls: 0,
            ack_publish_calls: 0,
            ack_publish_failures: 0,
        }
    }
}

#[derive(Default)]
struct FakeState {
    lines: BTreeMap<(u16, u32), LineState>,
    resolved: BTreeMap<u32, Result<IrqId, IrqError>>,
    ack_tokens: BTreeMap<(u16, u32), RiscvPlicClaimToken>,
}

fn key(irq: IrqId) -> (u16, u32) {
    (irq.domain.0, irq.hwirq.0)
}

fn fake_state() -> MutexGuard<'static, FakeState> {
    static STATE: OnceLock<Mutex<FakeState>> = OnceLock::new();
    STATE
        .get_or_init(|| Mutex::new(FakeState::default()))
        .lock()
        .unwrap_or_else(|error| error.into_inner())
}

/// Overrides the host identity resolved for one firmware source.
pub(crate) fn override_resolved_irq(source: u32, domain: u16, hwirq: u32) {
    fake_state()
        .resolved
        .insert(source, Ok(IrqId::new(IrqDomainId(domain), HwIrq(hwirq))));
}

/// Makes one firmware source resolution fail with `error`.
pub(crate) fn reject_resolved_irq(source: u32, error: IrqError) {
    fake_state().resolved.insert(source, Err(error));
}

/// Updates one host line's controls and counters.
pub(crate) fn update_line(irq: IrqId, update: impl FnOnce(&mut LineState)) {
    update(fake_state().lines.entry(key(irq)).or_default());
}

/// Makes deactivation and completion succeed for one host line.
pub(crate) fn allow_line(irq: IrqId) {
    update_line(irq, |line| {
        line.deactivate_fail = false;
        line.complete_fail = false;
    });
}

/// Returns a snapshot of one host line's controls and counters.
pub(crate) fn line(irq: IrqId) -> LineState {
    fake_state()
        .lines
        .get(&key(irq))
        .cloned()
        .unwrap_or_default()
}

/// Queues one successor token that the next completion acknowledgement will
/// publish to AxVM, exercising the post-Idle transfer path.
pub(crate) fn queue_ack_publication(irq: IrqId, token: RiscvPlicClaimToken) {
    fake_state().ack_tokens.insert(key(irq), token);
}

/// Removes all recorded state for one host line.
pub(crate) fn reset_line(irq: IrqId) {
    let mut state = fake_state();
    state.lines.remove(&key(irq));
    state.ack_tokens.remove(&key(irq));
}

/// Removes one source's resolved host identity override.
pub(crate) fn reset_source(source: u32) {
    fake_state().resolved.remove(&source);
}

struct FakeRiscvHvIrqIf;

#[ax_plat::impl_plat_interface]
impl RiscvHvIrqIf for FakeRiscvHvIrqIf {
    fn resolve_guest_plic_source(source: u32) -> Result<IrqId, IrqError> {
        match fake_state().resolved.get(&source).copied() {
            Some(result) => result,
            None => Ok(IrqId::new(IrqDomainId(DEFAULT_HOST_DOMAIN), HwIrq(source))),
        }
    }

    fn register_guest_plic_irq(irq: IrqId) -> Result<HostPlicBinding, IrqError> {
        let fail = {
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            line.register_calls += 1;
            line.register_fail
        };
        if fail {
            return Err(IrqError::Controller);
        }
        Ok(HostPlicBinding::new(irq))
    }

    fn release_guest_plic_irq(binding: HostPlicBinding) -> Result<(), IrqError> {
        let irq = binding.irq();
        let fail = {
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            line.release_calls += 1;
            line.release_fail
        };
        if fail {
            return Err(IrqError::Controller);
        }
        Ok(())
    }

    fn activate_guest_plic_irq(
        binding: HostPlicBinding,
        _target_cpu: usize,
    ) -> Result<(), IrqError> {
        let irq = binding.irq();
        let (fail, recovery) = {
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            line.activate_calls += 1;
            (line.activate_fail, line.activate_recovery)
        };
        if fail {
            if recovery {
                return Err(IrqError::Recovery {
                    source: IrqError::Controller.into(),
                    rollback: IrqError::Controller.into(),
                });
            }
            return Err(IrqError::Controller);
        }
        Ok(())
    }

    fn deactivate_guest_plic_irq(binding: HostPlicBinding) -> Result<(), IrqError> {
        let irq = binding.irq();
        let fail = {
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            line.deactivate_calls += 1;
            line.deactivate_fail
        };
        if fail {
            return Err(IrqError::Controller);
        }
        Ok(())
    }

    fn complete_guest_plic_claim(
        token: RiscvPlicClaimToken,
    ) -> Result<HostClaimCompletion, RiscvPlicClaimCompletionError> {
        let irq = token.irq();
        let fail = {
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            line.complete_calls += 1;
            if line.complete_fail {
                line.complete_failures += 1;
            }
            line.complete_fail
        };
        if fail {
            return Err(RiscvPlicClaimCompletionError::new(
                token,
                IrqError::Controller,
            ));
        }
        Ok(HostClaimCompletion::new_for_fake(token))
    }

    fn acknowledge_guest_plic_claim(receipt: HostClaimCompletion) -> Result<(), IrqError> {
        let irq = receipt.irq();
        let successor = {
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            line.ack_calls += 1;
            state.ack_tokens.remove(&key(irq))
        };
        if let Some(token) = successor {
            let published = ax_plat::irq::riscv64_hv::publish_physical_plic_claim(token).is_ok();
            let mut state = fake_state();
            let line = state.lines.entry(key(irq)).or_default();
            if published {
                line.ack_publish_calls += 1;
            } else {
                line.ack_publish_failures += 1;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use ax_plat::irq::riscv64_hv::{HostClaimIssue, HostClaimSlot};

    use super::*;

    fn active_token(issue: HostClaimIssue) -> RiscvPlicClaimToken {
        match issue {
            HostClaimIssue::Token(token) => token,
            HostClaimIssue::Deferred => panic!("expected an active claim token"),
        }
    }

    #[test]
    fn slot_completion_defers_and_ack_promotes_successor() {
        let slot = HostClaimSlot::<u32>::new();
        let irq = IrqId::new(IrqDomainId(7), HwIrq(1));
        let binding = slot.register(irq).unwrap();
        let first = active_token(slot.issue_claim(irq, 5).unwrap());
        let first_generation = first.generation();
        assert!(
            !slot
                .complete_local_claim(binding, |_| panic!(
                    "an active guest-owned token must not complete locally"
                ))
                .unwrap(),
            "complete_local_claim must refuse a published active token"
        );

        let first_receipt = slot
            .complete_claim(first, |claim| {
                assert_eq!(claim, 5);
                assert!(
                    matches!(slot.issue_claim(irq, 6), Ok(HostClaimIssue::Deferred)),
                    "successor claim must be retained as one raw deferred claim"
                );
                assert_eq!(slot.release(binding), Err(IrqError::Busy));
                assert_eq!(slot.register(irq), Err(IrqError::Busy));
                Ok(())
            })
            .unwrap();
        assert_eq!(
            slot.release(binding),
            Err(IrqError::Busy),
            "completion window stays open until AxVM publishes Idle"
        );

        let second = slot
            .acknowledge_complete(first_receipt)
            .unwrap()
            .expect("retained successor must receive the next-generation token");
        assert!(second.generation() > first_generation);

        let second_receipt = slot
            .complete_claim(second, |claim| {
                assert_eq!(claim, 6);
                Ok(())
            })
            .unwrap();
        assert!(slot.acknowledge_complete(second_receipt).unwrap().is_none());

        let third = active_token(slot.issue_claim(irq, 7).unwrap());
        let third_receipt = slot
            .complete_claim(third, |claim| {
                assert_eq!(claim, 7);
                assert!(matches!(
                    slot.issue_claim(irq, 8),
                    Ok(HostClaimIssue::Deferred)
                ));
                Ok(())
            })
            .unwrap();
        let rejected = slot
            .acknowledge_complete(third_receipt)
            .unwrap()
            .expect("retained successor token");
        slot.mark_claim_local(rejected).unwrap();
        assert_eq!(
            slot.complete_local_claim(binding, |claim| {
                assert_eq!(claim, 8);
                Err((claim, IrqError::Controller))
            })
            .expect_err("hardware completion failure must stay retryable"),
            IrqError::Controller
        );
        assert_eq!(slot.release(binding), Err(IrqError::Busy));
        assert!(
            slot.complete_local_claim(binding, |claim| {
                assert_eq!(claim, 8);
                Ok(())
            })
            .unwrap()
        );
        assert_eq!(slot.release(binding), Ok(()));
    }

    #[test]
    fn slot_completion_failure_preserves_previous_and_successor() {
        let slot = HostClaimSlot::<u32>::new();
        let irq = IrqId::new(IrqDomainId(7), HwIrq(1));
        let binding = slot.register(irq).unwrap();
        let first = active_token(slot.issue_claim(irq, 5).unwrap());

        let failure = slot
            .complete_claim(first, |claim| {
                assert_eq!(claim, 5);
                assert!(matches!(
                    slot.issue_claim(irq, 6),
                    Ok(HostClaimIssue::Deferred)
                ));
                assert_eq!(slot.release(binding), Err(IrqError::Busy));
                assert_eq!(slot.register(irq), Err(IrqError::Busy));
                Err((claim, IrqError::Controller))
            })
            .expect_err("the failed closure must return its token");
        let (first, error) = failure.into_parts();
        assert_eq!(error, IrqError::Controller);

        let retry_receipt = slot
            .complete_claim(first, |claim| {
                assert_eq!(claim, 5);
                Ok(())
            })
            .unwrap();
        assert_eq!(slot.release(binding), Err(IrqError::Busy));

        let second = slot
            .acknowledge_complete(retry_receipt)
            .unwrap()
            .expect("failed completion must not discard the retained successor");
        assert!(second.generation() > 1);
        let second_receipt = slot
            .complete_claim(second, |claim| {
                assert_eq!(claim, 6);
                Ok(())
            })
            .unwrap();
        assert!(slot.acknowledge_complete(second_receipt).unwrap().is_none());

        let third = active_token(slot.issue_claim(irq, 7).unwrap());
        let third_receipt = slot
            .complete_claim(third, |claim| {
                assert_eq!(claim, 7);
                assert!(matches!(
                    slot.issue_claim(irq, 8),
                    Ok(HostClaimIssue::Deferred)
                ));
                Ok(())
            })
            .unwrap();
        let rejected = slot
            .acknowledge_complete(third_receipt)
            .unwrap()
            .expect("retained successor token");
        slot.mark_claim_local(rejected).unwrap();
        assert_eq!(
            slot.complete_local_claim(binding, |claim| {
                assert_eq!(claim, 8);
                Err((claim, IrqError::Controller))
            })
            .expect_err("hardware completion failure must stay retryable"),
            IrqError::Controller
        );
        assert_eq!(slot.release(binding), Err(IrqError::Busy));
        assert!(
            slot.complete_local_claim(binding, |claim| {
                assert_eq!(claim, 8);
                Ok(())
            })
            .unwrap()
        );
        assert_eq!(slot.release(binding), Ok(()));
    }
}
