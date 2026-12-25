use alloc::boxed::Box;
use core::{
    ptr,
    sync::atomic::{AtomicUsize, Ordering},
};

use crate::{
    CpuId, CpuMask, IrqAffinity, IrqError, IrqRequest, IrqScope, ShareMode, action::Action,
    threaded::PendingDispatch,
};

/// Short-lived mutation state of one IRQ descriptor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum DescriptorState {
    /// No control-plane mutation is in progress.
    Idle,
    /// A registration or migration owns the descriptor and its target CPUs.
    Changing {
        /// CPUs reserved as the old or new target for `close_global_target`.
        reserved: CpuMask,
        /// Whether dispatch readers must wait until the transaction commits.
        block_dispatch: bool,
    },
    /// The controller state cannot be trusted until recovery. Keep both
    /// possible destinations out of CPU-offline admission.
    Faulted { error: IrqError, reserved: CpuMask },
}

impl DescriptorState {
    pub(crate) fn check_idle(self) -> Result<(), IrqError> {
        match self {
            Self::Idle => Ok(()),
            Self::Changing { .. } => Err(IrqError::Busy),
            Self::Faulted { error, .. } => Err(error),
        }
    }

    pub(crate) const fn reserved(self) -> CpuMask {
        match self {
            Self::Changing { reserved, .. } | Self::Faulted { reserved, .. } => reserved,
            Self::Idle => CpuMask::empty(),
        }
    }

    pub(crate) const fn blocks_dispatch(self) -> bool {
        matches!(
            self,
            Self::Changing {
                block_dispatch: true,
                ..
            } | Self::Faulted { .. }
        )
    }
}

pub(crate) struct Descriptor {
    pub(crate) irq: crate::IrqId,
    pub(crate) share_mode: ShareMode,
    pub(crate) global_affinity: IrqAffinity,
    pub(crate) hard_handler: bool,
    pub(crate) in_flight: AtomicUsize,
    line_desired: bool,
    line_applied: bool,
    percpu_line_desired: CpuMask,
    percpu_line_applied: CpuMask,
    pub(crate) head: *mut Action,
    pub(crate) pending: Option<PendingDispatch>,
    pub(crate) next_ready: Option<usize>,
    pub(crate) state: DescriptorState,
    pub(crate) deferred_target: Option<CpuId>,
}

impl Descriptor {
    pub(crate) fn new(irq: crate::IrqId) -> Self {
        Self {
            irq,
            share_mode: ShareMode::Exclusive,
            global_affinity: IrqAffinity::Any,
            hard_handler: false,
            in_flight: AtomicUsize::new(0),
            line_desired: false,
            line_applied: false,
            percpu_line_desired: CpuMask::empty(),
            percpu_line_applied: CpuMask::empty(),
            head: ptr::null_mut(),
            pending: None,
            next_ready: None,
            state: DescriptorState::Idle,
            deferred_target: None,
        }
    }

    pub(crate) fn allow_dispatch(&mut self) {
        if let DescriptorState::Changing { block_dispatch, .. } = &mut self.state {
            *block_dispatch = false;
        }
    }

    pub(crate) fn block_dispatch(&mut self) {
        if let DescriptorState::Changing { block_dispatch, .. } = &mut self.state {
            *block_dispatch = true;
        }
    }

    pub(crate) fn configure_request(&mut self, request: &IrqRequest) {
        self.share_mode = request.share_mode;
        self.hard_handler = request.hard_handler;
    }

    /// Only the metadata lock holder may follow these links. Each entry is
    /// owned by the descriptor from installation to quiescent removal.
    pub(crate) fn actions(&self) -> impl Iterator<Item = &Action> {
        // SAFETY: linked boxes remain pinned for this entire descriptor borrow.
        core::iter::successors(unsafe { self.head.as_ref() }, |action| {
            // SAFETY: the same lock protects every next pointer in this chain.
            unsafe { action.next.as_ref() }
        })
    }

    pub(crate) fn action(&self, id: u64) -> Result<&Action, IrqError> {
        self.actions()
            .find(|action| action.id == id && !action.detached.load(Ordering::Acquire))
            .ok_or(IrqError::NotFound)
    }

    pub(crate) fn install(&mut self, mut action: Box<Action>) {
        let scope = action.scope;
        action.next = self.head;
        self.head = Box::into_raw(action);
        recompute_scope_line_desired(self, scope);
    }

    /// Check quiescence and unlink under the same metadata lock so a reader
    /// can never see an entry between the zero count and removal.
    pub(crate) fn try_remove(&mut self, id: u64) -> Result<Box<Action>, IrqError> {
        if self.in_flight.load(Ordering::Acquire) != 0 {
            return Err(IrqError::Busy);
        }
        let mut link = &mut self.head;
        while !link.is_null() {
            // SAFETY: the metadata lock excludes list writers and new readers,
            // and no retained dispatch can still borrow this boxed node.
            let action = unsafe { &mut **link };
            if action.id == id {
                let removed = core::mem::replace(link, action.next);
                // SAFETY: install transferred this allocation to the list,
                // and unlinking above returned exclusive ownership to us.
                return Ok(unsafe { Box::from_raw(removed) });
            }
            link = &mut action.next;
        }
        Err(IrqError::NotFound)
    }

    pub(crate) fn line_desired(&self, cpu: Option<CpuId>) -> bool {
        match cpu {
            Some(cpu) => self.percpu_line_desired.contains(cpu),
            None => self.line_desired,
        }
    }

    pub(crate) fn line_applied(&self, cpu: Option<CpuId>) -> bool {
        match cpu {
            Some(cpu) => self.percpu_line_applied.contains(cpu),
            None => self.line_applied,
        }
    }

    pub(crate) fn percpu_line_applied_mask(&self) -> CpuMask {
        self.percpu_line_applied
    }

    pub(crate) fn set_line_desired(&mut self, cpu: Option<CpuId>, enabled: bool) {
        match cpu {
            Some(cpu) => {
                if enabled {
                    self.percpu_line_desired.insert(cpu);
                } else {
                    self.percpu_line_desired.remove(cpu);
                }
            }
            None => self.line_desired = enabled,
        }
    }

    pub(crate) fn set_line_applied(&mut self, cpu: Option<CpuId>, enabled: bool) {
        match cpu {
            Some(cpu) => {
                if enabled {
                    self.percpu_line_applied.insert(cpu);
                } else {
                    self.percpu_line_applied.remove(cpu);
                }
            }
            None => self.line_applied = enabled,
        }
    }

    fn recompute_line_desired(&mut self, cpu: Option<CpuId>) {
        let desired = self.actions().any(|action| {
            !action.detached.load(Ordering::Acquire)
                && action.enabled.load(Ordering::Acquire)
                && cpu.is_none_or(|cpu| action_matches_cpu(action.scope, cpu))
        });
        self.set_line_desired(cpu, desired);
    }
}

pub(crate) fn action_matches_cpu(scope: IrqScope, cpu: CpuId) -> bool {
    match scope {
        IrqScope::Global => true,
        IrqScope::PerCpu { cpus } => cpus.contains(cpu),
    }
}

pub(crate) fn scope_compatible(existing: IrqScope, requested: IrqScope) -> bool {
    matches!(
        (existing, requested),
        (IrqScope::Global, IrqScope::Global) | (IrqScope::PerCpu { .. }, IrqScope::PerCpu { .. })
    )
}

pub(crate) fn recompute_scope_line_desired(descriptor: &mut Descriptor, scope: IrqScope) {
    match scope {
        IrqScope::Global => descriptor.recompute_line_desired(None),
        IrqScope::PerCpu { cpus } => {
            for cpu in cpus.iter() {
                descriptor.recompute_line_desired(Some(cpu));
            }
        }
    }
}
