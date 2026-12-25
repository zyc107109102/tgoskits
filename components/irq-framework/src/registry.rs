use alloc::{boxed::Box, vec::Vec};
use core::{
    cell::UnsafeCell,
    ptr,
    sync::atomic::{AtomicU64, Ordering},
};

use crate::{
    AutoEnable, CpuId, CpuMask, IrqAffinity, IrqContext, IrqError, IrqExecution, IrqHandle, IrqId,
    IrqLineState, IrqOps, IrqOrigin, IrqOutcome, IrqPlacement, IrqRequest, IrqReturn, IrqScope,
    IrqStatus, ShareMode,
    action::Action,
    descriptor::{
        Descriptor, DescriptorState, action_matches_cpu, recompute_scope_line_desired,
        scope_compatible,
    },
    lock::MetadataLock,
    threaded::{DeferredActivation, DispatchQueue, MAX_DISPATCH_CPUS, PendingDispatch},
};

/// Dynamic IRQ registry.
pub struct Registry<O: IrqOps> {
    ops: O,
    lock: MetadataLock,
    next_id: AtomicU64,
    state: UnsafeCell<RegistryState>,
    housekeeping: Option<HousekeepingIrqs>,
}

// SAFETY: every linked box owns a Send handler. Moving the registry transfers
// the entire list, and retained dispatches borrow the registry.
unsafe impl<O: IrqOps + Send> Send for Registry<O> {}
// SAFETY: the metadata lock protects the lists, placement and pending masks.
// Dispatch pins the list and only reads immutable links and atomics. FnMut
// calls are serialized by ActionRunGuard, and concurrent handlers require Sync.
unsafe impl<O: IrqOps + Sync> Sync for Registry<O> {}

struct RegistryState {
    descriptors: Vec<Descriptor>,
    descriptor_ids: Vec<usize>,
    ready: [DispatchQueue; MAX_DISPATCH_CPUS],
    unavailable_global_targets: CpuMask,
    ever_online: CpuMask,
}

impl RegistryState {
    fn new() -> Self {
        Self {
            descriptors: Vec::new(),
            descriptor_ids: Vec::new(),
            ready: core::array::from_fn(|_| DispatchQueue::default()),
            unavailable_global_targets: CpuMask::empty(),
            ever_online: CpuMask::empty(),
        }
    }

    fn descriptor_index(&self, irq: IrqId) -> Option<usize> {
        self.descriptor_ids
            .binary_search_by(|&index| self.descriptors[index].irq.cmp(&irq))
            .ok()
            .map(|position| self.descriptor_ids[position])
    }

    fn descriptor(&self, irq: IrqId) -> Option<&Descriptor> {
        self.descriptor_index(irq)
            .map(|index| &self.descriptors[index])
    }

    fn descriptor_mut(&mut self, irq: IrqId) -> Option<&mut Descriptor> {
        let index = self.descriptor_index(irq)?;
        self.descriptors.get_mut(index)
    }

    fn swap_storage(
        &mut self,
        mut descriptors: Vec<Descriptor>,
        mut descriptor_ids: Vec<usize>,
    ) -> (Vec<Descriptor>, Vec<usize>) {
        descriptors.append(&mut self.descriptors);
        descriptor_ids.append(&mut self.descriptor_ids);
        core::mem::swap(&mut self.descriptors, &mut descriptors);
        core::mem::swap(&mut self.descriptor_ids, &mut descriptor_ids);
        (descriptors, descriptor_ids)
    }

    fn push_ready(&mut self, cpu: CpuId, index: usize) {
        let ready = &mut self.ready[cpu.0];
        if let Some(last) = ready.last {
            self.descriptors[last].next_ready = Some(index);
        } else {
            ready.first = Some(index);
        }
        ready.last = Some(index);
    }

    fn pop_ready(&mut self, cpu: CpuId) -> Option<usize> {
        let ready = self.ready.get_mut(cpu.0)?;
        let index = ready.first?;
        ready.first = self.descriptors[index].next_ready.take();
        if ready.first.is_none() {
            ready.last = None;
        }
        Some(index)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct HousekeepingIrqs {
    cpus: CpuMask,
    default_cpu: CpuId,
}

#[derive(Clone, Copy)]
struct Candidates {
    reachable: CpuMask,
    online: CpuMask,
}

#[derive(Clone, Copy)]
struct Target {
    affinity: IrqAffinity,
    deferred: Option<CpuId>,
}

impl Target {
    fn current(descriptor: &Descriptor) -> Self {
        Self {
            affinity: descriptor.global_affinity,
            deferred: descriptor.deferred_target,
        }
    }

    fn active(affinity: IrqAffinity) -> Self {
        Self {
            affinity,
            deferred: None,
        }
    }
}

fn targets(affinity: IrqAffinity) -> CpuMask {
    match affinity {
        IrqAffinity::Fixed(cpu) => CpuMask::from_cpu(cpu),
        // An Any target can route to any logical CPU; reservations must cover
        // every possible destination until a fixed target is committed.
        IrqAffinity::Any => CpuMask::first_n(u128::BITS as usize),
    }
}

fn changed_cpu_mask(old: CpuMask, current: CpuMask) -> CpuMask {
    old.union(current).difference(old.intersect(current))
}

fn descriptor_capacity(len: usize) -> Result<usize, IrqError> {
    let required = len.checked_add(1).ok_or(IrqError::NoMemory)?;
    let doubled = len.checked_mul(2).ok_or(IrqError::NoMemory)?;
    Ok(doubled.max(required).max(4))
}

fn reserve_descriptor_storage(len: usize) -> Result<(Vec<Descriptor>, Vec<usize>), IrqError> {
    let capacity = descriptor_capacity(len)?;
    let mut descriptors = Vec::new();
    descriptors
        .try_reserve_exact(capacity)
        .map_err(|_| IrqError::NoMemory)?;
    let mut descriptor_ids = Vec::new();
    descriptor_ids
        .try_reserve_exact(capacity)
        .map_err(|_| IrqError::NoMemory)?;
    Ok((descriptors, descriptor_ids))
}

/// A reserved global line. An append never reprograms an existing target.
enum Change {
    First(Box<Action>),
    Append(Box<Action>),
    Migrate(IrqPlacement),
}

enum ReserveStep {
    Reserved((Target, Target), Option<(Vec<Descriptor>, Vec<usize>)>),
    Grow(usize),
}

enum OnlineStep {
    Done,
    Skip,
    Wait,
    Pending(IrqId, bool),
    Deferred(IrqId, bool),
}

struct Reservation {
    handle: IrqHandle,
    previous: Target,
    target: Target,
    change: Change,
}

impl<O: IrqOps> Registry<O> {
    /// Creates an empty registry.
    pub fn new(ops: O) -> Self {
        Self {
            ops,
            lock: MetadataLock::new(),
            next_id: AtomicU64::new(1),
            state: UnsafeCell::new(RegistryState::new()),
            housekeeping: None,
        }
    }

    /// Creates a registry with global hardware routes confined to housekeeping.
    pub fn with_housekeeping(ops: O, cpus: CpuMask, default_cpu: CpuId) -> Result<Self, IrqError> {
        if !cpus.contains(default_cpu) {
            return Err(IrqError::InvalidCpu);
        }
        let mut registry = Self::new(ops);
        registry.housekeeping = Some(HousekeepingIrqs { cpus, default_cpu });
        Ok(registry)
    }

    fn with_state<R>(&self, f: impl FnOnce(&RegistryState) -> R) -> R {
        let irq_state = self.lock.lock(&self.ops);
        // SAFETY: the metadata lock exclusively owns registry state while held.
        let result = f(unsafe { &*self.state.get() });
        self.lock.unlock(&self.ops, irq_state);
        result
    }

    fn with_state_mut<R>(&self, f: impl FnOnce(&mut RegistryState) -> R) -> R {
        let irq_state = self.lock.lock(&self.ops);
        // SAFETY: the metadata lock exclusively owns registry state while held.
        let result = f(unsafe { &mut *self.state.get() });
        self.lock.unlock(&self.ops, irq_state);
        result
    }

    /// Returns the CPUs the controller can reach, independently of online state.
    pub fn reachable_cpus(&self, irq: IrqId) -> Result<CpuMask, IrqError> {
        self.ops.reachable_cpus(irq)
    }

    /// Returns the effective hardware target of a live global registration.
    pub fn effective_affinity(&self, handle: IrqHandle) -> Result<IrqAffinity, IrqError> {
        self.with_state(|state| {
            let descriptor = state.descriptor(handle.irq).ok_or(IrqError::NotFound)?;
            if descriptor.action(handle.id)?.scope != IrqScope::Global {
                return Err(IrqError::InvalidCpu);
            }
            if let DescriptorState::Faulted { error, .. } = descriptor.state {
                return Err(error);
            }
            Ok(descriptor.global_affinity)
        })
    }

    /// Closes admission under the same lock that reserves both migration targets.
    pub fn close_global_target(&self, cpu: CpuId) -> Result<(), IrqError> {
        if cpu.0 >= u128::BITS as usize {
            return Err(IrqError::InvalidCpu);
        }
        self.with_state_mut(|state| {
            if self.housekeeping.is_some_and(|hk| hk.default_cpu == cpu)
                || state.descriptors.iter().any(|line| {
                    line.state.reserved().contains(cpu)
                        || (line.global_affinity == IrqAffinity::Fixed(cpu) && !line.head.is_null())
                })
            {
                return Err(IrqError::Busy);
            }
            state.unavailable_global_targets.insert(cpu);
            Ok(())
        })
    }

    /// Reopens global route admission on a bootstrapped CPU.
    pub fn reopen_global_target(&self, cpu: CpuId) {
        self.with_state_mut(|state| state.unavailable_global_targets.remove(cpu));
    }

    /// Registers an action, including its requested initial enable transition.
    pub fn request(&self, irq: IrqId, mut request: IrqRequest) -> Result<IrqHandle, IrqError> {
        if request.execution == IrqExecution::Concurrent && !request.supports_concurrent() {
            return Err(IrqError::Busy);
        }
        if let IrqScope::PerCpu { cpus } = request.scope
            && (cpus.is_empty() || request.placement != IrqPlacement::Default)
        {
            return Err(IrqError::InvalidCpu);
        }
        let handle = IrqHandle {
            irq,
            id: self.next_id.fetch_add(1, Ordering::Relaxed),
        };
        let action = Box::new(Action::new(handle.id, &mut request));
        // Only a first global registration needs a placement decision. Recheck
        // compatibility when reserving, even if the line changed during probing.
        let shared = self.with_state(|state| {
            state
                .descriptor(irq)
                .map_or(Ok(false), |line| Self::check_request(line, &request))
        })?;
        let candidates = if !shared && request.scope == IrqScope::Global {
            self.candidates(irq, request.placement)?
        } else {
            None
        };
        let (previous, target) = self.reserve_request(irq, &request, shared, candidates)?;
        if matches!(request.scope, IrqScope::PerCpu { .. }) {
            self.install_percpu(handle, action)?;
        } else {
            let change = if shared {
                Change::Append(action)
            } else {
                Change::First(action)
            };
            self.change_global(Reservation {
                handle,
                previous,
                target,
                change,
            })?;
        }
        Ok(handle)
    }

    fn check_request(line: &Descriptor, request: &IrqRequest) -> Result<bool, IrqError> {
        line.state.check_idle()?;
        let Some(first) = line.actions().next() else {
            return Ok(false);
        };
        if !scope_compatible(first.scope, request.scope) {
            return Err(IrqError::InvalidIrq);
        }
        if line.share_mode != ShareMode::Shared
            || request.share_mode != ShareMode::Shared
            || line.hard_handler != request.hard_handler
        {
            return Err(IrqError::Busy);
        }
        match (line.global_affinity, request.placement) {
            (_, IrqPlacement::Default) | (IrqAffinity::Fixed(_), IrqPlacement::Prefer(_)) => {
                Ok(true)
            }
            (IrqAffinity::Fixed(cpu), IrqPlacement::Fixed(want)) if cpu == want => Ok(true),
            _ => Err(IrqError::Busy),
        }
    }

    fn reserve_request(
        &self,
        irq: IrqId,
        request: &IrqRequest,
        shared: bool,
        candidates: Option<Candidates>,
    ) -> Result<(Target, Target), IrqError> {
        let mut spare: Option<(Vec<Descriptor>, Vec<usize>)> = None;
        loop {
            let outcome = self.with_state_mut(|state| -> Result<ReserveStep, IrqError> {
                let search = state
                    .descriptor_ids
                    .binary_search_by(|&index| state.descriptors[index].irq.cmp(&irq));
                let existing_index = search.ok().map(|position| state.descriptor_ids[position]);
                let existing = existing_index.map(|index| &state.descriptors[index]);
                if existing.map_or(Ok(false), |line| Self::check_request(line, request))? != shared
                {
                    return Err(IrqError::Busy);
                }
                let previous = existing.map_or(Target::active(IrqAffinity::Any), Target::current);
                let target = if shared {
                    if previous.deferred.is_some()
                        && matches!(request.placement, IrqPlacement::Fixed(_))
                    {
                        return Err(IrqError::CpuOffline);
                    }
                    previous
                } else if request.scope == IrqScope::Global {
                    self.resolve_placement(
                        state,
                        request.placement,
                        candidates,
                        request.auto_enable == AutoEnable::No,
                    )?
                } else {
                    Target::active(IrqAffinity::Any)
                };
                let mut displaced: Option<(Vec<Descriptor>, Vec<usize>)> = None;
                let index = match existing_index {
                    Some(index) => index,
                    None => {
                        let insert_position = match search {
                            Err(position) => position,
                            Ok(_) => unreachable!("descriptor index missing from sorted ids"),
                        };
                        let len = state.descriptors.len();
                        let needs_growth = len == state.descriptors.capacity()
                            || state.descriptor_ids.len() == state.descriptor_ids.capacity();
                        if needs_growth {
                            let capacity_ok = spare.as_ref().is_some_and(|(descriptors, ids)| {
                                descriptors.capacity() > len && ids.capacity() > len
                            });
                            if !capacity_ok {
                                return Ok(ReserveStep::Grow(len));
                            }
                            let (descriptors, ids) = spare.take().expect("checked spare capacity");
                            displaced = Some(state.swap_storage(descriptors, ids));
                        }
                        let new_index = state.descriptors.len();
                        state.descriptors.push(Descriptor::new(irq));
                        state.descriptor_ids.insert(insert_position, new_index);
                        new_index
                    }
                };
                let line = &mut state.descriptors[index];
                if !shared {
                    line.configure_request(request);
                }
                let reserved = match request.scope {
                    IrqScope::Global => targets(target.affinity),
                    IrqScope::PerCpu { cpus } => cpus,
                };
                line.state = DescriptorState::Changing {
                    reserved,
                    block_dispatch: !shared,
                };
                Ok(ReserveStep::Reserved((previous, target), displaced))
            });
            match outcome? {
                ReserveStep::Reserved(value, displaced) => {
                    drop(spare);
                    drop(displaced);
                    return Ok(value);
                }
                ReserveStep::Grow(len) => {
                    drop(spare.take());
                    spare = Some(reserve_descriptor_storage(len)?);
                }
            }
        }
    }

    /// Replaces just the caller's policy. All other fixed constraints remain in force.
    pub fn set_affinity(&self, handle: IrqHandle, policy: IrqPlacement) -> Result<(), IrqError> {
        if self.ops.in_irq_context() {
            return Err(IrqError::InIrqContext);
        }
        self.with_state(|state| {
            let line = state.descriptor(handle.irq).ok_or(IrqError::NotFound)?;
            line.state.check_idle()?;
            if line.action(handle.id)?.scope != IrqScope::Global {
                return Err(IrqError::InvalidCpu);
            }
            Ok(())
        })?;
        let candidates = self.candidates(handle.irq, policy)?;
        let reservation = self.with_state_mut(|state| {
            let line = state.descriptor(handle.irq).ok_or(IrqError::NotFound)?;
            line.state.check_idle()?;
            let caller = line.action(handle.id)?;
            let previous = Target::current(line);
            let constrained = line.actions().any(|other| {
                other.id != handle.id && matches!(other.placement.get(), IrqPlacement::Fixed(_))
            });
            let target = if constrained {
                if let IrqPlacement::Fixed(cpu) = policy
                    && previous.affinity != IrqAffinity::Fixed(cpu)
                {
                    return Err(IrqError::Busy);
                }
                previous
            } else if candidates.is_none() {
                previous
            } else {
                self.resolve_placement(state, policy, candidates, false)?
            };
            if target.affinity == previous.affinity && previous.deferred.is_none() {
                caller.placement.set(policy);
                return Ok(None);
            }
            let line = state.descriptor_mut(handle.irq).ok_or(IrqError::NotFound)?;
            line.state = DescriptorState::Changing {
                reserved: targets(previous.affinity).union(targets(target.affinity)),
                block_dispatch: true,
            };
            Ok(Some(Reservation {
                handle,
                previous,
                target,
                change: Change::Migrate(policy),
            }))
        })?;
        if let Some(reservation) = reservation {
            self.change_global(reservation)?;
        }
        Ok(())
    }

    // Controller access and online queries happen outside the metadata lock.
    fn candidates(&self, irq: IrqId, policy: IrqPlacement) -> Result<Option<Candidates>, IrqError> {
        if policy == IrqPlacement::Default && self.housekeeping.is_none() {
            return Ok(None);
        }
        if let IrqPlacement::Fixed(cpu) = policy
            && cpu.0 >= u128::BITS as usize
        {
            return Err(IrqError::InvalidCpu);
        }
        let mut reachable = self.ops.reachable_cpus(irq)?;
        if let Some(hk) = self.housekeeping {
            reachable = reachable.intersect(hk.cpus);
        }
        let mut online = CpuMask::empty();
        for cpu in reachable.iter().filter(|&cpu| self.ops.cpu_online(cpu)) {
            online.insert(cpu);
        }
        Ok(Some(Candidates { reachable, online }))
    }

    fn resolve_placement(
        &self,
        state: &RegistryState,
        policy: IrqPlacement,
        candidates: Option<Candidates>,
        allow_deferred: bool,
    ) -> Result<Target, IrqError> {
        let Some(Candidates { reachable, online }) = candidates else {
            return Ok(Target::active(IrqAffinity::Any));
        };
        let available = reachable.difference(state.unavailable_global_targets);
        let online = online.intersect(available);
        if let IrqPlacement::Fixed(cpu) = policy {
            if !reachable.contains(cpu) {
                return Err(IrqError::InvalidCpu);
            }
            if !online.contains(cpu) {
                return Err(IrqError::CpuOffline);
            }
            return Ok(Target::active(IrqAffinity::Fixed(cpu)));
        }
        if reachable.is_empty() {
            return Err(IrqError::InvalidCpu);
        }
        let deferred = online.is_empty()
            && allow_deferred
            && matches!(policy, IrqPlacement::Prefer(_))
            && reachable.intersect(state.ever_online).is_empty();
        let candidates = if deferred { available } else { online };
        let preferred = match policy {
            IrqPlacement::Prefer(cpu) => Some(cpu),
            _ => None,
        };
        let cpu = preferred
            .filter(|&cpu| candidates.contains(cpu))
            .or_else(|| {
                self.housekeeping
                    .map(|hk| hk.default_cpu)
                    .filter(|&cpu| candidates.contains(cpu))
            })
            .or_else(|| candidates.first())
            .ok_or(IrqError::CpuOffline)?;
        Ok(Target {
            affinity: IrqAffinity::Fixed(cpu),
            deferred: deferred.then_some(cpu),
        })
    }

    // A reservation pins the descriptor and its actions against other control
    // operations. No metadata lock is held across a controller call or a wait.
    fn change_global(&self, reservation: Reservation) -> Result<(), IrqError> {
        let Reservation {
            handle,
            previous,
            mut target,
            change,
        } = reservation;
        let irq = handle.irq;
        let append = matches!(change, Change::Append(_));
        let old = match self.snapshot_global(irq, &change, &mut target) {
            Ok(state) => state,
            Err(error) => return self.failed(irq, error, Ok(())),
        };
        let retarget = old.affinity != target.affinity;
        if !append {
            if let Err(error) = self.ops.set_enabled(irq, None, false) {
                if error == IrqError::Unsupported && self.line_state_matches(irq, old) {
                    if matches!(&change, Change::First(_)) {
                        self.with_reserved(irq, |line| {
                            line.global_affinity = old.affinity;
                            line.deferred_target = previous.deferred;
                            line.set_line_applied(None, old.enabled);
                            line.allow_dispatch();
                        });
                    }
                    return self.failed(irq, error, Ok(()));
                }
                return self.failed(irq, error, Err(IrqError::StateUnknown));
            }
            self.wait_for_readers(irq);
            if retarget && let Err(error) = self.ops.set_affinity(irq, target.affinity) {
                let rollback = self.restore_global(irq, previous, old, true);
                return self.failed(irq, error, rollback);
            }
        }

        // A synchronous interrupt during unmask must see the new target and
        // handler. Commit the caller's policy only after the last fallible IO.
        let policy = self.with_reserved(irq, |line| {
            let policy = match change {
                Change::First(action) | Change::Append(action) => {
                    line.install(action);
                    None
                }
                Change::Migrate(policy) => Some(policy),
            };
            line.global_affinity = target.affinity;
            line.deferred_target = target.deferred;
            line.set_line_applied(None, append && old.enabled);
            line.allow_dispatch();
            policy
        });
        let keep_enabled = old.enabled;
        if let Err(error) = self.resume_global(irq, keep_enabled, policy.map(|p| (handle.id, p))) {
            self.with_reserved(irq, Descriptor::block_dispatch);
            if self.ops.set_enabled(irq, None, false).is_err() {
                // A newly installed handler may still be in use. The fault
                // owns it and blocks further dispatch and reconfiguration.
                return self.failed(irq, error, Err(IrqError::StateUnknown));
            }
            self.wait_for_readers(irq);
            let rollback = (|| {
                if policy.is_none() {
                    self.remove_action(handle)?;
                }
                self.restore_global(irq, previous, old, retarget)
            })();
            return self.failed(irq, error, rollback);
        }
        Ok(())
    }

    fn snapshot_global(
        &self,
        irq: IrqId,
        change: &Change,
        target: &mut Target,
    ) -> Result<IrqLineState, IrqError> {
        if matches!(change, Change::Append(_)) {
            return Ok(self.with_reserved(irq, |line| IrqLineState {
                affinity: line.global_affinity,
                enabled: line.line_applied(None),
            }));
        }
        let old = match self.ops.line_state(irq) {
            Ok(snapshot) => snapshot,
            // A platform without affinity control can still preserve its own
            // default route if the request will never write the destination.
            // Affinity remains platform-default Any and enabled must be read
            // directly, never guessed from framework metadata.
            Err(IrqError::Unsupported) if target.affinity == IrqAffinity::Any => IrqLineState {
                affinity: IrqAffinity::Any,
                enabled: self.ops.is_enabled(irq, None)?,
            },
            Err(error) => return Err(error),
        };
        if target.affinity == IrqAffinity::Any {
            target.affinity = old.affinity;
        }
        if let IrqAffinity::Fixed(cpu) = old.affinity
            && cpu.0 >= u128::BITS as usize
        {
            return Err(IrqError::Unsupported);
        }
        self.with_state_mut(|state| {
            if let IrqAffinity::Fixed(cpu) = old.affinity
                && state.unavailable_global_targets.contains(cpu)
            {
                return Err(IrqError::CpuOffline);
            }
            let line = state.descriptor_mut(irq).expect("reserved IRQ");
            if let DescriptorState::Changing { reserved, .. } = &mut line.state {
                *reserved = reserved.union(targets(old.affinity));
            }
            Ok(())
        })?;
        Ok(old)
    }

    fn restore_global(
        &self,
        irq: IrqId,
        previous: Target,
        old: IrqLineState,
        retarget: bool,
    ) -> Result<(), IrqError> {
        if retarget {
            self.ops.set_affinity(irq, old.affinity)?;
        }
        self.with_reserved(irq, |line| {
            line.global_affinity = old.affinity;
            line.deferred_target = previous.deferred;
            line.set_line_applied(None, false);
            line.allow_dispatch();
        });
        if old.enabled {
            self.ops.set_enabled(irq, None, true)?;
            self.with_reserved(irq, |line| line.set_line_applied(None, true));
        }
        Ok(())
    }

    fn with_reserved<R>(&self, irq: IrqId, f: impl FnOnce(&mut Descriptor) -> R) -> R {
        self.with_state_mut(|state| {
            // Descriptors are never removed. The caller holds Changing across
            // unlocked controller operations, excluding all competing writers.
            let line = state.descriptor_mut(irq).expect("reserved IRQ");
            debug_assert!(matches!(line.state, DescriptorState::Changing { .. }));
            f(line)
        })
    }

    fn failed(
        &self,
        irq: IrqId,
        source: IrqError,
        rollback: Result<(), IrqError>,
    ) -> Result<(), IrqError> {
        let error = self.with_reserved(irq, |line| match rollback {
            Ok(()) => {
                line.state = DescriptorState::Idle;
                source
            }
            Err(rollback) => {
                let error = IrqError::Recovery {
                    source: source.into(),
                    rollback: rollback.into(),
                };
                line.state = DescriptorState::Faulted {
                    error,
                    reserved: line.state.reserved(),
                };
                error
            }
        });
        Err(error)
    }

    fn install_percpu(&self, handle: IrqHandle, action: Box<Action>) -> Result<(), IrqError> {
        let irq = handle.irq;
        let IrqScope::PerCpu { cpus } = action.scope else {
            unreachable!("install_percpu requires a per-CPU action");
        };
        let scope = action.scope;
        let enabled = action.enabled.load(Ordering::Relaxed);
        let snapshot = match self.snapshot_and_disable_percpu_lines(irq, cpus) {
            Ok(snapshot) => snapshot,
            Err(failure) => return self.failed(irq, failure.source, failure.rollback),
        };
        self.with_reserved(irq, |line| {
            line.install(action);
            line.allow_dispatch();
        });
        let result = if enabled {
            self.apply_enabled(handle, scope, true).0
        } else {
            self.restore_percpu_snapshot(irq, &snapshot)
        };
        if let Err(error) = result {
            self.with_reserved(irq, Descriptor::block_dispatch);
            let rollback = self
                .remove_action(handle)
                .and_then(|()| self.restore_percpu_snapshot(irq, &snapshot));
            return self.failed(irq, error, rollback);
        }
        self.with_reserved(irq, |line| line.state = DescriptorState::Idle);
        Ok(())
    }

    fn wait_for_readers(&self, irq: IrqId) {
        while self.with_state(|state| {
            state
                .descriptor(irq)
                .is_some_and(|line| line.in_flight.load(Ordering::Acquire) != 0)
        }) {
            self.ops.wait_for_dispatch();
        }
    }

    fn remove_action(&self, handle: IrqHandle) -> Result<(), IrqError> {
        loop {
            let result = self.with_reserved(handle.irq, |line| {
                let action = line.try_remove(handle.id)?;
                recompute_scope_line_desired(line, action.scope);
                Ok(action)
            });
            match result {
                Err(IrqError::Busy) => self.ops.wait_for_dispatch(),
                // The handler's destructor may call back into the registry.
                result => return result.map(drop),
            }
        }
    }

    /// Frees an IRQ action after every dispatch that could see it has left.
    pub fn free(&self, handle: IrqHandle) -> Result<(), IrqError> {
        if self.ops.in_irq_context() {
            return Err(IrqError::InIrqContext);
        }
        self.update_action(handle, false, true)
    }

    /// Enables an IRQ action and its backing line.
    pub fn enable(&self, handle: IrqHandle) -> Result<(), IrqError> {
        self.update_action(handle, true, false)
    }

    /// Disables an IRQ action and its backing line.
    pub fn disable(&self, handle: IrqHandle) -> Result<(), IrqError> {
        self.update_action(handle, false, false)
    }

    fn update_action(
        &self,
        handle: IrqHandle,
        enabled: bool,
        detach: bool,
    ) -> Result<(), IrqError> {
        let irq = handle.irq;
        let (scope, old_enabled, old_pending, old_applied, old_affinity, old_percpu_applied) = self
            .with_state_mut(|state| {
                let line = state.descriptor_mut(irq).ok_or(IrqError::NotFound)?;
                line.state.check_idle()?;
                let action = line.action(handle.id)?;
                let scope = action.scope;
                let old_enabled = action.enabled.swap(enabled, Ordering::AcqRel);
                let old_pending = action.pending_enable.replace(CpuMask::empty());
                action.detached.store(detach, Ordering::Release);
                recompute_scope_line_desired(line, scope);
                let old_affinity = line.global_affinity;
                let old_percpu_applied = match scope {
                    IrqScope::Global => CpuMask::empty(),
                    IrqScope::PerCpu { .. } => line.percpu_line_applied_mask(),
                };
                let reserved = match scope {
                    IrqScope::Global => targets(old_affinity),
                    IrqScope::PerCpu { cpus } => cpus,
                };
                line.state = DescriptorState::Changing {
                    reserved,
                    block_dispatch: false,
                };
                Ok((
                    scope,
                    old_enabled,
                    old_pending,
                    line.line_applied(None),
                    old_affinity,
                    old_percpu_applied,
                ))
            })?;
        let scope_cpus = match scope {
            IrqScope::Global => CpuMask::empty(),
            IrqScope::PerCpu { cpus } => cpus,
        };
        let (result, failed_cpu) = match scope {
            IrqScope::Global if detach => {
                let result = if self.with_reserved(irq, |line| line.deferred_target.is_some()) {
                    Ok(())
                } else {
                    self.apply_line_state(irq, None)
                };
                (result, None)
            }
            IrqScope::Global => (self.resume_global(irq, false, None), None),
            IrqScope::PerCpu { .. } if detach => self.apply_scope_line_state(irq, scope),
            IrqScope::PerCpu { .. } => self.apply_enabled(handle, scope, enabled),
        };
        if let Err(error) = result {
            let changed = self.with_reserved(irq, |line| {
                let changed = changed_cpu_mask(old_percpu_applied, line.percpu_line_applied_mask())
                    .intersect(scope_cpus);
                let action = line
                    .actions()
                    .find(|action| action.id == handle.id)
                    .expect("reserved action");
                action.detached.store(false, Ordering::Release);
                action.enabled.store(old_enabled, Ordering::Release);
                action.pending_enable.set(old_pending);
                recompute_scope_line_desired(line, scope);
                changed
            });
            let mut touched = changed;
            if let Some(cpu) = failed_cpu {
                touched.insert(cpu);
            }
            let rollback = match scope {
                IrqScope::Global
                    if error == IrqError::Unsupported
                        && self.line_state_matches(
                            irq,
                            IrqLineState {
                                affinity: old_affinity,
                                enabled: old_applied,
                            },
                        ) =>
                {
                    Ok(())
                }
                IrqScope::Global if !enabled => Err(IrqError::StateUnknown),
                IrqScope::Global => self.ops.set_enabled(irq, None, old_applied),
                IrqScope::PerCpu { .. } => {
                    self.rollback_percpu_update(irq, touched, old_percpu_applied, error, enabled)
                }
            };
            return self.failed(irq, error, rollback);
        }
        if detach {
            self.remove_action(handle)?;
            if scope == IrqScope::Global {
                if self.with_reserved(irq, |line| line.head.is_null()) {
                    self.with_reserved(irq, |line| line.deferred_target = None);
                }
                if let Err(error) = self.resume_global(irq, false, None) {
                    return self.failed(irq, error, Err(IrqError::StateUnknown));
                }
            }
        }
        if matches!(scope, IrqScope::PerCpu { .. }) {
            self.with_reserved(irq, |line| line.state = DescriptorState::Idle);
        }
        Ok(())
    }

    /// Waits until no handler is in flight for this IRQ descriptor.
    pub fn synchronize(&self, handle: IrqHandle) -> Result<(), IrqError> {
        if self.ops.in_irq_context() {
            return Err(IrqError::InIrqContext);
        }
        self.with_action(handle, |_| ())?;
        self.wait_for_readers(handle.irq);
        Ok(())
    }

    /// Returns a status snapshot for an IRQ action.
    pub fn status(&self, handle: IrqHandle) -> Result<IrqStatus, IrqError> {
        let (scope, action_enabled, action_running, in_flight) = self.with_state(|state| {
            let line = state.descriptor(handle.irq).ok_or(IrqError::NotFound)?;
            let action = line.action(handle.id)?;
            Ok((
                action.scope,
                action.enabled.load(Ordering::Acquire),
                action.running.load(Ordering::Acquire),
                line.in_flight.load(Ordering::Acquire),
            ))
        })?;
        let cpu = status_cpu(scope, self.ops.current_cpu());
        let line_enabled = match self.ops.is_enabled(handle.irq, cpu) {
            Ok(enabled) => enabled,
            Err(IrqError::Unsupported) => self.framework_line_enabled(handle.irq, cpu)?,
            Err(err) => return Err(err),
        };
        let pending = match self.ops.is_pending(handle.irq, cpu) {
            Ok(pending) => pending,
            Err(IrqError::Unsupported) => false,
            Err(err) => return Err(err),
        };
        let in_service = match self.ops.is_in_service(handle.irq, cpu) {
            Ok(in_service) => in_service,
            Err(IrqError::Unsupported) => false,
            Err(err) => return Err(err),
        };
        Ok(IrqStatus {
            action_enabled,
            line_enabled,
            pending,
            in_service,
            in_flight,
            action_running,
        })
    }

    /// Dispatches an IRQ on the given CPU.
    pub fn dispatch(&self, irq: IrqId, cpu: CpuId, origin: IrqOrigin) -> IrqOutcome {
        let Some(head) = self.begin_dispatch(irq) else {
            return IrqOutcome::default();
        };
        let _guard = DispatchGuard {
            registry: self,
            irq,
        };
        Self::dispatch_actions(head, IrqContext { irq, cpu, origin })
    }

    /// Publishes one IRQ occurrence without allocating.
    pub fn publish_threaded(
        &self,
        irq: IrqId,
        cpu: CpuId,
        activation: DeferredActivation,
    ) -> Result<ThreadedRoute<ThreadedIrq<'_, O>>, IrqError> {
        if cpu.0 >= MAX_DISPATCH_CPUS {
            return Err(IrqError::InvalidCpu);
        }
        self.with_state_mut(|state| {
            let Some(index) = state.descriptor_index(irq) else {
                return Ok(ThreadedRoute::Unclaimed);
            };
            let descriptor = &mut state.descriptors[index];
            if descriptor.state.blocks_dispatch() {
                return Ok(ThreadedRoute::Unclaimed);
            }
            if descriptor.head.is_null() {
                return Ok(ThreadedRoute::Unclaimed);
            }
            if descriptor.hard_handler {
                descriptor.in_flight.fetch_add(1, Ordering::AcqRel);
                return Ok(ThreadedRoute::Immediate(self.retain_dispatch(
                    IrqContext {
                        irq,
                        cpu,
                        origin: IrqOrigin::Kernel,
                    },
                    descriptor.head.expose_provenance(),
                )));
            }
            if let Some(pending) = &mut descriptor.pending {
                if pending.activation != DeferredActivation::Message
                    || activation != DeferredActivation::Message
                {
                    return Err(IrqError::Busy);
                }
                pending.count = pending.count.checked_add(1).ok_or(IrqError::Busy)?;
                return Ok(ThreadedRoute::Queued(pending.cpu));
            }
            descriptor.in_flight.fetch_add(1, Ordering::AcqRel);
            descriptor.pending = Some(PendingDispatch {
                activation,
                cpu,
                head: descriptor.head.expose_provenance(),
                count: 1,
            });
            state.push_ready(cpu, index);
            Ok(ThreadedRoute::Queued(cpu))
        })
    }

    /// Claims one callback and its retained activation on the current CPU.
    pub fn take_threaded(&self, cpu: CpuId) -> Option<(ThreadedIrq<'_, O>, DeferredActivation)> {
        assert_eq!(cpu, self.ops.current_cpu());
        self.with_state_mut(|state| {
            let index = state.pop_ready(cpu)?;
            let descriptor = &mut state.descriptors[index];
            let mut pending = descriptor
                .pending
                .take()
                .expect("queued IRQ has an activation");
            let irq = descriptor.irq;
            pending.count -= 1;
            if pending.count != 0 {
                descriptor.in_flight.fetch_add(1, Ordering::AcqRel);
                descriptor.pending = Some(pending);
                state.push_ready(cpu, index);
            }
            Some((
                self.retain_dispatch(
                    IrqContext {
                        irq,
                        cpu,
                        origin: IrqOrigin::Kernel,
                    },
                    pending.head,
                ),
                pending.activation,
            ))
        })
    }

    fn retain_dispatch(&self, context: IrqContext, head: usize) -> ThreadedIrq<'_, O> {
        ThreadedIrq {
            ran: false,
            _reservation: DispatchGuard {
                registry: self,
                irq: context.irq,
            },
            head,
            context,
        }
    }

    fn dispatch_actions(head: *mut Action, ctx: IrqContext) -> IrqOutcome {
        let mut outcome = IrqOutcome::default();
        let mut next = head;
        while !next.is_null() {
            // SAFETY: the dispatch reservation pins every existing link
            // until the walker and controller completion have both returned.
            let action = unsafe { &*next };
            next = action.next;
            if action.detached.load(Ordering::Acquire)
                || !action.enabled.load(Ordering::Acquire)
                || !action_matches_cpu(action.scope, ctx.cpu)
            {
                continue;
            }
            let Some(_guard) = ActionRunGuard::enter(action) else {
                continue;
            };
            outcome.called += 1;
            match action.call(ctx) {
                IrqReturn::Unhandled => {}
                IrqReturn::Handled => outcome.handled = true,
                IrqReturn::Wake => {
                    outcome.handled = true;
                    outcome.wake = true;
                }
            }
        }
        outcome
    }

    // The last check for a deferred enable and the transition back to Idle
    // share the lock with cpu_online. Whichever side runs last owns activation.
    fn resume_global(
        &self,
        irq: IrqId,
        keep_enabled: bool,
        policy: Option<(u64, IrqPlacement)>,
    ) -> Result<(), IrqError> {
        let finish = |line: &mut Descriptor| {
            if let Some((id, policy)) = policy {
                line.action(id)
                    .expect("reserved migration owner")
                    .placement
                    .set(policy);
            }
            line.state = DescriptorState::Idle;
        };
        let write = self.with_state_mut(|state| {
            let online = state.ever_online;
            let line = state.descriptor_mut(irq).expect("reserved IRQ");
            let ready = line.deferred_target.is_none_or(|cpu| online.contains(cpu));
            let desired = ready && (line.line_desired(None) || keep_enabled);
            if line.line_applied(None) == desired {
                if ready {
                    line.deferred_target = None;
                }
                finish(line);
                None
            } else {
                Some((desired, ready))
            }
        });
        if let Some((enabled, ready)) = write {
            self.ops.set_enabled(irq, None, enabled)?;
            self.with_reserved(irq, |line| {
                line.set_line_applied(None, enabled);
                if ready {
                    line.deferred_target = None;
                }
                finish(line);
            });
        }
        Ok(())
    }

    /// Marks a CPU online and applies pending per-CPU and boot-time global enables.
    pub fn cpu_online(&self, cpu: CpuId) -> Result<(), IrqError> {
        if cpu.0 >= u128::BITS as usize {
            return Err(IrqError::InvalidCpu);
        }
        if !self.ops.cpu_online(cpu) {
            return Err(IrqError::CpuOffline);
        }
        self.with_state_mut(|state| state.ever_online.insert(cpu));
        let mut index = 0;
        loop {
            let step = self.with_state_mut(|state| {
                let Some(line) = state.descriptors.get_mut(index) else {
                    return OnlineStep::Done;
                };
                let pending = line.actions().any(|action| {
                    !action.detached.load(Ordering::Acquire)
                        && action.pending_enable.get().contains(cpu)
                        && action_matches_cpu(action.scope, cpu)
                });
                let deferred = line.deferred_target == Some(cpu);
                match line.state {
                    DescriptorState::Idle => {
                        if pending {
                            let old_applied = line.line_applied(Some(cpu));
                            line.state = DescriptorState::Changing {
                                reserved: CpuMask::from_cpu(cpu),
                                block_dispatch: false,
                            };
                            OnlineStep::Pending(line.irq, old_applied)
                        } else if deferred {
                            let old_applied = line.line_applied(None);
                            line.state = DescriptorState::Changing {
                                reserved: CpuMask::from_cpu(cpu),
                                block_dispatch: false,
                            };
                            OnlineStep::Deferred(line.irq, old_applied)
                        } else {
                            OnlineStep::Skip
                        }
                    }
                    DescriptorState::Changing { reserved, .. } => {
                        if pending || deferred || reserved.contains(cpu) {
                            OnlineStep::Wait
                        } else {
                            OnlineStep::Skip
                        }
                    }
                    DescriptorState::Faulted { .. } => OnlineStep::Skip,
                }
            });
            match step {
                OnlineStep::Done => break,
                OnlineStep::Skip => index += 1,
                OnlineStep::Wait => self.ops.relax(),
                OnlineStep::Pending(irq, old_applied) => {
                    self.activate_online_pending(irq, cpu, old_applied)?;
                    index += 1;
                }
                OnlineStep::Deferred(irq, old_applied) => {
                    self.activate_online_deferred(irq, cpu, old_applied)?;
                    index += 1;
                }
            }
        }
        Ok(())
    }

    fn activate_online_pending(
        &self,
        irq: IrqId,
        cpu: CpuId,
        old_applied: bool,
    ) -> Result<(), IrqError> {
        let old_mask = if old_applied {
            CpuMask::from_cpu(cpu)
        } else {
            CpuMask::empty()
        };
        if let Err(error) = self.apply_line_state(irq, Some(cpu)) {
            let rollback =
                self.rollback_percpu_update(irq, CpuMask::from_cpu(cpu), old_mask, error, true);
            return self.failed(irq, error, rollback);
        }
        if self.ops.cpu_online(cpu) {
            self.clear_pending_enable_for_cpu(irq, cpu);
        }
        self.with_reserved(irq, |line| line.state = DescriptorState::Idle);
        Ok(())
    }

    fn activate_online_deferred(
        &self,
        irq: IrqId,
        cpu: CpuId,
        old_applied: bool,
    ) -> Result<(), IrqError> {
        if let Err(error) = self.resume_global(irq, false, None) {
            self.with_reserved(irq, |line| line.deferred_target = Some(cpu));
            let rollback = self.ops.set_enabled(irq, None, old_applied);
            return self.failed(irq, error, rollback);
        }
        Ok(())
    }

    /// Marks a CPU offline from the framework's perspective.
    pub fn cpu_offline(&self, cpu: CpuId) -> Result<(), IrqError> {
        if self.ops.cpu_online(cpu) {
            return Err(IrqError::Unsupported);
        }
        Ok(())
    }

    fn apply_enabled(
        &self,
        handle: IrqHandle,
        scope: IrqScope,
        enabled: bool,
    ) -> (Result<(), IrqError>, Option<CpuId>) {
        match scope {
            IrqScope::Global => (self.apply_line_state(handle.irq, None), None),
            IrqScope::PerCpu { cpus } => {
                for cpu in cpus.iter() {
                    if let Err(error) = self.apply_percpu_enabled(handle, cpu, enabled) {
                        return (Err(error), Some(cpu));
                    }
                }
                (Ok(()), None)
            }
        }
    }

    fn apply_percpu_enabled(
        &self,
        handle: IrqHandle,
        cpu: CpuId,
        enabled: bool,
    ) -> Result<(), IrqError> {
        if self.ops.cpu_online(cpu) {
            self.apply_line_state(handle.irq, Some(cpu))?;
        } else if enabled {
            self.with_action(handle, |action| {
                let mut pending = action.pending_enable.get();
                pending.insert(cpu);
                action.pending_enable.set(pending);
            })?;
            if self.ops.cpu_online(cpu) {
                self.apply_line_state(handle.irq, Some(cpu))?;
                self.clear_pending_enable_for_cpu(handle.irq, cpu);
            }
        }
        Ok(())
    }

    fn apply_scope_line_state(
        &self,
        irq: IrqId,
        scope: IrqScope,
    ) -> (Result<(), IrqError>, Option<CpuId>) {
        match scope {
            IrqScope::Global => (self.apply_line_state(irq, None), None),
            IrqScope::PerCpu { cpus } => {
                for cpu in cpus.iter() {
                    if let Err(error) = self.apply_line_state(irq, Some(cpu)) {
                        return (Err(error), Some(cpu));
                    }
                }
                (Ok(()), None)
            }
        }
    }

    fn snapshot_and_disable_percpu_lines(
        &self,
        irq: IrqId,
        cpus: CpuMask,
    ) -> Result<Vec<(CpuId, bool)>, SnapshotFailure> {
        let mut snapshot = Vec::new();
        if snapshot.try_reserve(cpus.iter().count()).is_err() {
            return Err(SnapshotFailure {
                source: IrqError::NoMemory,
                rollback: Ok(()),
            });
        }
        for cpu in cpus.iter() {
            if !self.ops.cpu_online(cpu) {
                continue;
            }
            match self.snapshot_and_disable_line(irq, cpu) {
                Ok(was_enabled) => snapshot.push((cpu, was_enabled)),
                Err(failure) => {
                    let rollback = match self.restore_percpu_snapshot(irq, &snapshot) {
                        Ok(()) if failure.untouched => Ok(()),
                        Ok(()) => Err(IrqError::StateUnknown),
                        Err(rollback) => Err(rollback),
                    };
                    return Err(SnapshotFailure {
                        source: failure.error,
                        rollback,
                    });
                }
            }
        }
        Ok(snapshot)
    }

    fn snapshot_and_disable_line(
        &self,
        irq: IrqId,
        cpu: CpuId,
    ) -> Result<bool, LineDisableFailure> {
        let was_enabled = match self.controller_line_enabled(irq, Some(cpu)) {
            Ok(enabled) => enabled,
            Err(error) => {
                return Err(LineDisableFailure {
                    error,
                    untouched: true,
                });
            }
        };
        if let Err(error) = self.set_controller_enabled(irq, Some(cpu), false) {
            let untouched = error == IrqError::Unsupported
                && self.line_enabled_matches(irq, Some(cpu), was_enabled);
            if untouched {
                self.set_line_applied_if_present(irq, Some(cpu), was_enabled);
            }
            return Err(LineDisableFailure { error, untouched });
        }
        self.set_line_applied_if_present(irq, Some(cpu), false);
        Ok(was_enabled)
    }

    fn restore_percpu_snapshot(
        &self,
        irq: IrqId,
        snapshot: &[(CpuId, bool)],
    ) -> Result<(), IrqError> {
        for &(cpu, was_enabled) in snapshot {
            self.restore_line_snapshot(irq, cpu, was_enabled)?;
        }
        Ok(())
    }

    fn restore_line_snapshot(
        &self,
        irq: IrqId,
        cpu: CpuId,
        was_enabled: bool,
    ) -> Result<(), IrqError> {
        self.set_controller_enabled(irq, Some(cpu), was_enabled)?;
        self.set_line_applied_if_present(irq, Some(cpu), was_enabled);
        Ok(())
    }

    fn controller_line_enabled(&self, irq: IrqId, cpu: Option<CpuId>) -> Result<bool, IrqError> {
        match self.ops.is_enabled(irq, cpu) {
            Ok(enabled) => Ok(enabled),
            Err(IrqError::Unsupported) => {
                Ok(self.framework_line_enabled(irq, cpu).unwrap_or(false))
            }
            Err(err) => Err(err),
        }
    }

    fn apply_line_state(&self, irq: IrqId, cpu: Option<CpuId>) -> Result<(), IrqError> {
        loop {
            if let Some(cpu) = cpu
                && !self.ops.cpu_online(cpu)
            {
                return Ok(());
            }
            let Some((desired, applied)) = self.line_state_pair(irq, cpu) else {
                return Err(IrqError::NotFound);
            };
            if desired == applied {
                return Ok(());
            }
            self.set_controller_enabled(irq, cpu, desired)?;
            self.set_line_applied_if_present(irq, cpu, desired);
        }
    }

    fn set_controller_enabled(
        &self,
        irq: IrqId,
        cpu: Option<CpuId>,
        enabled: bool,
    ) -> Result<(), IrqError> {
        match cpu {
            None => self.ops.set_enabled(irq, None, enabled),
            Some(cpu) if cpu == self.ops.current_cpu() => {
                self.ops.set_enabled(irq, Some(cpu), enabled)
            }
            Some(cpu) => {
                if self.ops.in_irq_context() {
                    return Err(IrqError::InIrqContext);
                }
                let mut request = RemoteEnable {
                    registry: self as *const Self as *mut (),
                    irq,
                    cpu,
                    enabled,
                    result: Ok(()),
                };
                self.ops.run_on_cpu_sync(
                    cpu,
                    remote_enable_thunk::<O>,
                    (&mut request as *mut RemoteEnable).cast(),
                )?;
                request.result
            }
        }
    }

    fn begin_dispatch(&self, irq: IrqId) -> Option<*mut Action> {
        self.with_state_mut(|state| {
            let descriptor = state.descriptor_mut(irq)?;
            if descriptor.head.is_null() || descriptor.state.blocks_dispatch() {
                return None;
            }
            descriptor.in_flight.fetch_add(1, Ordering::AcqRel);
            Some(descriptor.head)
        })
    }

    fn end_dispatch(&self, irq: IrqId) {
        self.with_state_mut(|state| {
            if let Some(descriptor) = state.descriptor_mut(irq) {
                descriptor.in_flight.fetch_sub(1, Ordering::AcqRel);
            }
        });
    }

    fn rollback_percpu_update(
        &self,
        irq: IrqId,
        touched: CpuMask,
        old_applied: CpuMask,
        source: IrqError,
        was_enable: bool,
    ) -> Result<(), IrqError> {
        if source == IrqError::Unsupported && self.percpu_line_matches(irq, touched, old_applied) {
            return Ok(());
        }
        let restore = self.restore_percpu_applied(irq, touched, old_applied);
        match restore {
            Ok(()) if !was_enable => Err(IrqError::StateUnknown),
            Ok(()) if source == IrqError::Unsupported => Err(IrqError::StateUnknown),
            Ok(()) => Ok(()),
            Err(rollback) => Err(rollback),
        }
    }

    fn percpu_line_matches(&self, irq: IrqId, cpus: CpuMask, expected: CpuMask) -> bool {
        cpus.iter().all(|cpu| {
            !self.ops.cpu_online(cpu)
                || self.line_enabled_matches(irq, Some(cpu), expected.contains(cpu))
        })
    }

    fn restore_percpu_applied(
        &self,
        irq: IrqId,
        cpus: CpuMask,
        old_applied: CpuMask,
    ) -> Result<(), IrqError> {
        for cpu in cpus.iter() {
            if !self.ops.cpu_online(cpu) {
                continue;
            }
            let was_enabled = old_applied.contains(cpu);
            if self.line_enabled_matches(irq, Some(cpu), was_enabled) {
                self.set_line_applied_if_present(irq, Some(cpu), was_enabled);
                continue;
            }
            self.set_controller_enabled(irq, Some(cpu), was_enabled)?;
            self.set_line_applied_if_present(irq, Some(cpu), was_enabled);
        }
        Ok(())
    }

    fn clear_pending_enable_for_cpu(&self, irq: IrqId, cpu: CpuId) {
        self.with_state(|state| {
            if let Some(descriptor) = state.descriptor(irq) {
                for action in descriptor.actions() {
                    if action_matches_cpu(action.scope, cpu) {
                        let mut pending = action.pending_enable.get();
                        pending.remove(cpu);
                        action.pending_enable.set(pending);
                    }
                }
            }
        });
    }

    fn line_state_pair(&self, irq: IrqId, cpu: Option<CpuId>) -> Option<(bool, bool)> {
        self.with_state(|state| {
            state
                .descriptor(irq)
                .map(|descriptor| (descriptor.line_desired(cpu), descriptor.line_applied(cpu)))
        })
    }

    fn set_line_applied_if_present(&self, irq: IrqId, cpu: Option<CpuId>, enabled: bool) {
        self.with_state_mut(|state| {
            if let Some(descriptor) = state.descriptor_mut(irq) {
                descriptor.set_line_applied(cpu, enabled);
            }
        });
    }

    fn framework_line_enabled(&self, irq: IrqId, cpu: Option<CpuId>) -> Result<bool, IrqError> {
        self.with_state(|state| {
            state
                .descriptor(irq)
                .map(|descriptor| descriptor.line_applied(cpu))
                .ok_or(IrqError::NotFound)
        })
    }

    fn line_state_matches(&self, irq: IrqId, expected: IrqLineState) -> bool {
        matches!(self.ops.line_state(irq), Ok(state) if state == expected)
    }

    fn line_enabled_matches(&self, irq: IrqId, cpu: Option<CpuId>, expected: bool) -> bool {
        matches!(self.ops.is_enabled(irq, cpu), Ok(enabled) if enabled == expected)
    }

    fn with_action<T>(
        &self,
        handle: IrqHandle,
        f: impl FnOnce(&Action) -> T,
    ) -> Result<T, IrqError> {
        self.with_state(|state| {
            let descriptor = state.descriptor(handle.irq).ok_or(IrqError::NotFound)?;
            let action = descriptor.action(handle.id)?;
            Ok(f(action))
        })
    }
}

struct SnapshotFailure {
    source: IrqError,
    rollback: Result<(), IrqError>,
}

struct LineDisableFailure {
    error: IrqError,
    untouched: bool,
}

/// Owners selected by the controller's task-capable dispatcher.
pub enum ThreadedRoute<D> {
    /// The source has no registered action.
    Unclaimed,
    /// The scheduler must notify this CPU to run the pending callback.
    Queued(CpuId),
    /// An audited hard handler must capture this IRQ before returning.
    Immediate(D),
}

/// A pinned dispatch generation reserved for an IRQ worker.
#[must_use = "dispatch the acknowledgement before releasing its reservation"]
pub struct ThreadedIrq<'a, O: IrqOps> {
    _reservation: DispatchGuard<'a, O>,
    ran: bool,
    head: usize,
    context: IrqContext,
}

impl<O: IrqOps> ThreadedIrq<'_, O> {
    /// Returns the callback's registered interrupt.
    pub const fn irq(&self) -> IrqId {
        self.context.irq
    }

    /// Runs the selected action generation on its owning CPU, then completes
    /// the physical activation before allowing registration teardown.
    pub fn run<E>(
        mut self,
        complete: impl FnOnce() -> Result<(), E>,
    ) -> Result<IrqOutcome, (Self, E)> {
        assert_eq!(
            self.context.cpu,
            self._reservation.registry.ops.current_cpu()
        );
        let outcome = if self.ran {
            IrqOutcome::default()
        } else {
            self.ran = true;
            let head = ptr::with_exposed_provenance_mut(self.head);
            Registry::<O>::dispatch_actions(head, self.context)
        };
        match complete() {
            Ok(()) => Ok(outcome),
            Err(error) => Err((self, error)),
        }
    }
}

struct DispatchGuard<'a, O: IrqOps> {
    registry: &'a Registry<O>,
    irq: IrqId,
}

struct ActionRunGuard<'a> {
    action: &'a Action,
}

impl<'a> ActionRunGuard<'a> {
    fn enter(action: &'a Action) -> Option<Self> {
        match action.execution {
            IrqExecution::Concurrent => Some(Self { action }),
            IrqExecution::NonReentrant => action
                .running
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .ok()
                .map(|_| Self { action }),
        }
    }
}

impl Drop for ActionRunGuard<'_> {
    fn drop(&mut self) {
        if self.action.execution == IrqExecution::NonReentrant {
            self.action.running.store(false, Ordering::Release);
        }
    }
}

impl<O: IrqOps> Drop for DispatchGuard<'_, O> {
    fn drop(&mut self) {
        self.registry.end_dispatch(self.irq);
    }
}

struct RemoteEnable {
    registry: *mut (),
    irq: IrqId,
    cpu: CpuId,
    enabled: bool,
    result: Result<(), IrqError>,
}

unsafe fn remote_enable_thunk<O: IrqOps>(arg: *mut ()) {
    let request = unsafe { &mut *arg.cast::<RemoteEnable>() };
    let registry = unsafe { &*(request.registry as *const Registry<O>) };
    request.result = registry
        .ops
        .set_enabled(request.irq, Some(request.cpu), request.enabled);
}

fn status_cpu(scope: IrqScope, current: CpuId) -> Option<CpuId> {
    match scope {
        IrqScope::Global => None,
        IrqScope::PerCpu { .. } => Some(current),
    }
}
