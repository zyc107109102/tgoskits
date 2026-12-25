//! Deferred physical PLIC claims backing guest-owned vPLIC sources.

use std::{
    boxed::Box,
    hint::spin_loop,
    mem,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    vec::Vec,
};

use ax_plat::irq::{
    IrqError, IrqId,
    riscv64_hv::{HostPlicBinding, RiscvPlicClaimToken},
};
use ax_std::os::arceos::sync::RawSpinLock;
use axvm_types::InterruptTriggerMode;
use riscv_vplic::{PLIC_NUM_SOURCES, VPlicGlobal};

use super::RunKickBinding;
use crate::{
    AxVmError, AxVmResult, ThreadHandle, ax_err, host::task::IrqNotification, sync::MutexExt,
};

#[cfg(not(all(test, feature = "host-test")))]
const PHYSICAL_IRQ_WORKER_STACK_SIZE: usize = 0x20_000;

static PHYSICAL_PLIC_ROUTES: [PhysicalRouteSlot; PLIC_NUM_SOURCES] =
    [const { PhysicalRouteSlot::new() }; PLIC_NUM_SOURCES];

/// Offers one host claim token to the bridge registered for its host line.
///
/// The dynamic platform calls this from hard-IRQ context. A missing route, a
/// mismatched binding, or an occupied claim phase returns
/// the original token so the platform keeps and completes its own claim.
pub(super) fn publish_physical_claim_from_irq(
    token: RiscvPlicClaimToken,
) -> Result<(), RiscvPlicClaimToken> {
    let index = token.irq().hwirq.0 as usize;
    let Some(route) = PHYSICAL_PLIC_ROUTES
        .get(index)
        .and_then(PhysicalRouteSlot::read)
    else {
        return Err(token);
    };
    route.binding().publish_from_irq(token)
}

/// One source's host-claim ownership.
///
/// The token moves `Idle -> Pending -> Injecting -> Delivered -> Completing ->
/// Idle`; a failed completion enters `Retry`. Teardown can take `Pending`,
/// `Delivered` or `Retry`. `Injecting` and `Completing` belong to the one local
/// executor currently holding the token, so a concurrent guest EOI or stop
/// drain cannot take the same token twice.
enum ClaimPhase {
    /// No host claim is owned.
    Idle,
    /// The platform token was accepted from hard IRQ context; the vPLIC input
    /// is not visible to the guest yet.
    Pending(RiscvPlicClaimToken),
    /// The worker owns the token while it updates the sleepable vPLIC.
    /// A running vCPU can complete the input before that update returns.
    Injecting { eoi: bool },
    /// The vPLIC input is visible; the guest owns the completion path.
    Delivered(RiscvPlicClaimToken),
    /// One task-context path has taken the token to complete the host claim.
    Completing,
    /// Host completion failed; the returned token is retained for a retry.
    Retry(RiscvPlicClaimToken),
}

impl ClaimPhase {
    #[cfg(test)]
    fn is_pending(&self) -> bool {
        matches!(self, Self::Pending(_))
    }

    #[cfg(test)]
    fn is_delivered(&self) -> bool {
        matches!(self, Self::Delivered(_))
    }

    #[cfg(test)]
    fn is_retry(&self) -> bool {
        matches!(self, Self::Retry(_))
    }
}

/// A token taken out of a [`ClaimPhase`] for one completion path.
struct ClaimOwner {
    token: RiscvPlicClaimToken,
    delivered: bool,
}

/// Control and claim ownership of one guest physical source.
///
/// The IRQ-save lock protects only token transfers and short state changes.
/// Guest callbacks, hardware completion and platform lease operations run
/// outside it.
struct SourceState {
    host: Option<HostPlicBinding>,
    accepting: bool,
    /// True after ingress was opened for this run until its virtual input has
    /// been cleared during retirement.
    input_owned: bool,
    enabled: bool,
    claim: ClaimPhase,
}

impl SourceState {
    const fn new() -> Self {
        Self {
            host: None,
            accepting: false,
            input_owned: false,
            enabled: false,
            claim: ClaimPhase::Idle,
        }
    }

    /// Moves a token out of the phase when the requested owner path may take
    /// it, and leaves `Completing` in place until the caller finishes.
    fn take_claim(&mut self, from_pending: bool, from_delivered: bool) -> Option<ClaimOwner> {
        match mem::replace(&mut self.claim, ClaimPhase::Completing) {
            ClaimPhase::Pending(token) if from_pending => Some(ClaimOwner {
                token,
                delivered: false,
            }),
            ClaimPhase::Delivered(token) if from_delivered => Some(ClaimOwner {
                token,
                delivered: true,
            }),
            other => {
                self.claim = other;
                None
            }
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum LifecycleState {
    Stopped,
    Starting,
    Running,
    Stopping,
    /// A start rollback or stop failed while resources may still be retained;
    /// only a stop retry may proceed.
    NeedsStop,
}

pub(super) struct PhysicalIrqBridge {
    shared: Arc<PhysicalBridgeShared>,
    bindings: Box<[Arc<PhysicalSourceBinding>]>,
    registrations: Mutex<Vec<PhysicalRouteRegistration>>,
    worker: Mutex<Option<ThreadHandle>>,
    lifecycle: Mutex<LifecycleState>,
}

impl PhysicalIrqBridge {
    pub(super) fn new(
        vm_id: usize,
        vplic: Arc<VPlicGlobal>,
        kick: Arc<RunKickBinding>,
        vcpu_count: usize,
        routes: &[crate::config::PassthroughInterrupt],
        target_cpu: usize,
    ) -> AxVmResult<Arc<Self>> {
        let shared = Arc::new(PhysicalBridgeShared {
            vm_id,
            vplic,
            kick,
            vcpu_count,
            notify: IrqNotification::new(),
            stopping: AtomicBool::new(false),
        });
        let mut bindings = Vec::with_capacity(routes.len());
        for route in routes {
            let source = route.source as usize;
            if source == 0 || source >= PLIC_NUM_SOURCES {
                return ax_err!(
                    InvalidInput,
                    std::format!(
                        "RISC-V physical PLIC source {} is outside 1..{PLIC_NUM_SOURCES}",
                        route.source
                    )
                );
            }
            if bindings
                .iter()
                .any(|binding: &Arc<PhysicalSourceBinding>| binding.guest_source == source)
            {
                return ax_err!(
                    AlreadyExists,
                    std::format!("RISC-V physical PLIC source {source} is configured twice")
                );
            }
            bindings.push(Arc::new(PhysicalSourceBinding {
                guest_source: source,
                trigger: route.trigger,
                target_cpu,
                shared: shared.clone(),
                state: RawSpinLock::new(SourceState::new()),
            }));
        }
        Ok(Arc::new(Self {
            shared,
            bindings: bindings.into_boxed_slice(),
            registrations: Mutex::new(Vec::new()),
            worker: Mutex::new(None),
            lifecycle: Mutex::new(LifecycleState::Stopped),
        }))
    }

    /// Starts one execution period's physical IRQ bridge.
    ///
    /// A successful stop returns the bridge to the startable state, so a VM
    /// reset (stop followed by start) can install the next run's routes. An
    /// empty passthrough list needs no worker because no physical claim can
    /// enter the bridge.
    pub(super) fn start(self: &Arc<Self>) -> AxVmResult {
        {
            let mut lifecycle = self.lifecycle.lock_unpoisoned();
            match *lifecycle {
                LifecycleState::Running => return Ok(()),
                LifecycleState::NeedsStop => {
                    return Err(AxVmError::resource_conflict(
                        "RISC-V physical IRQ bridge",
                        "a previous start or stop failed; retry stop first",
                    ));
                }
                LifecycleState::Starting | LifecycleState::Stopping => {
                    return Err(AxVmError::resource_conflict(
                        "RISC-V physical IRQ bridge",
                        "another start or stop is in progress",
                    ));
                }
                LifecycleState::Stopped => *lifecycle = LifecycleState::Starting,
            }
        }
        let result = self.start_once();
        let mut lifecycle = self.lifecycle.lock_unpoisoned();
        match result {
            Ok(()) => {
                *lifecycle = LifecycleState::Running;
                Ok(())
            }
            Err(error) => {
                *lifecycle = if matches!(error, AxVmError::LifecycleRollback { .. }) {
                    LifecycleState::NeedsStop
                } else {
                    LifecycleState::Stopped
                };
                Err(error)
            }
        }
    }

    fn start_once(self: &Arc<Self>) -> AxVmResult {
        let mappings = self.resolve_host_mappings()?;
        if let Err(error) = self.install_and_activate_routes_for(&mappings) {
            // A failed start retires exactly the stages it completed, in
            // reverse order. A retry sees the same state path.
            return match self.retire_once() {
                Ok(()) => Err(error),
                Err(rollback) => Err(AxVmError::lifecycle_rollback(
                    "start RISC-V physical IRQ bridge",
                    error,
                    rollback,
                )),
            };
        }
        Ok(())
    }

    pub(super) fn stop(&self) -> AxVmResult {
        {
            let mut lifecycle = self.lifecycle.lock_unpoisoned();
            match *lifecycle {
                LifecycleState::Starting | LifecycleState::Stopping => {
                    return Err(AxVmError::resource_conflict(
                        "RISC-V physical IRQ bridge",
                        "another start or stop is in progress",
                    ));
                }
                LifecycleState::Stopped | LifecycleState::Running | LifecycleState::NeedsStop => {
                    *lifecycle = LifecycleState::Stopping
                }
            }
        }
        let result = self.retire_once();
        let mut lifecycle = self.lifecycle.lock_unpoisoned();
        *lifecycle = if result.is_ok() {
            LifecycleState::Stopped
        } else {
            LifecycleState::NeedsStop
        };
        result
    }

    #[cfg(test)]
    fn is_running(&self) -> bool {
        matches!(*self.lifecycle.lock_unpoisoned(), LifecycleState::Running)
    }

    #[cfg(test)]
    fn requires_stop_retry(&self) -> bool {
        matches!(*self.lifecycle.lock_unpoisoned(), LifecycleState::NeedsStop)
    }

    /// Runs the retirement steps; `running` is cleared only when every step
    /// succeeded, so a failed stop stays retryable instead of reporting a
    /// second call as a successful no-op.
    ///
    /// Only bindings whose route this bridge installed are masked. A source
    /// that conflicted with another VM was resolved and registered (slot
    /// registration is idempotent and shared by host identity), but this
    /// bridge never owned its route or enabled it, so disabling it would stop
    /// the other VM's source.
    fn retire_once(&self) -> AxVmResult {
        // Close ingress before masking or removing any route.
        for binding in &self.bindings {
            binding.set_accepting(false);
        }

        let mut first_error = None;
        for binding in self.bindings.iter().rev() {
            if !binding.is_enabled() {
                continue;
            }
            let Some(host) = binding.host_binding() else {
                continue;
            };
            match ax_plat::irq::riscv64_hv::deactivate_guest_plic_irq(host) {
                Ok(()) => binding.set_enabled(false),
                Err(error) => {
                    if first_error.is_none() {
                        first_error = Some(AxVmError::interrupt(
                            "deactivate RISC-V guest PLIC source",
                            std::format!("{error:?}"),
                        ));
                    }
                }
            }
        }
        // Let every accepted route reader leave before stopping the worker
        // and draining the claims it may be injecting.
        self.synchronize_route_readers();
        if let Err(error) = self.stop_worker() {
            // The worker may still be running; do not race it with the claim
            // drain. Keep routes, tokens and phases for a retry.
            return Err(first_error.unwrap_or(error));
        }
        if let Err(error) = self.release_outstanding_claims() {
            if first_error.is_none() {
                first_error = Some(error);
            }
        } else if let Err(error) = self.clear_virtual_inputs()
            && first_error.is_none()
        {
            first_error = Some(error);
        }
        if let Some(error) = first_error {
            // A failed retirement keeps the route and claim state reachable so
            // the management owner can retry instead of seeing a successful
            // no-op.
            return Err(error);
        }
        self.registrations.lock_unpoisoned().clear();
        self.release_host_leases()?;
        Ok(())
    }

    pub(super) fn complete_source(&self, source: usize) {
        let Some(binding) = self
            .bindings
            .iter()
            .find(|binding| binding.guest_source == source)
        else {
            return;
        };
        binding.complete_source();
    }

    fn start_worker(self: &Arc<Self>) -> AxVmResult {
        self.shared.stopping.store(false, Ordering::Release);
        if let Some(worker) = self.spawn_worker()? {
            *self.worker.lock_unpoisoned() = Some(worker);
        }
        Ok(())
    }

    /// Worker generation boundary. Host-test builds replace only this spawn
    /// while the production start/stop lifecycle and rollback stay shared.
    #[cfg(not(all(test, feature = "host-test")))]
    fn spawn_worker(self: &Arc<Self>) -> AxVmResult<Option<ThreadHandle>> {
        let bridge = self.clone();
        let worker = {
            // SAFETY: no OS extension or affinity capability is transferred;
            // the worker closure and bridge reference move exactly once.
            crate::host::task::builder(std::format!("VM[{}]-plic-physical", self.shared.vm_id))
                .stack_size(PHYSICAL_IRQ_WORKER_STACK_SIZE)
                .spawn(move || bridge.run_worker())
        }
        .map_err(|error| AxVmError::host("start RISC-V physical IRQ worker", error))?;
        Ok(Some(worker))
    }

    #[cfg(all(test, feature = "host-test"))]
    fn spawn_worker(self: &Arc<Self>) -> AxVmResult<Option<ThreadHandle>> {
        let _ = self;
        Ok(None)
    }

    /// Resolves every guest source and validates that one bridge can represent
    /// the complete host mapping with the single-PLIC lease.
    fn resolve_host_mappings(&self) -> AxVmResult<Vec<IrqId>> {
        let mut mappings = Vec::with_capacity(self.bindings.len());
        let mut host_domain = None;
        for binding in &self.bindings {
            let irq =
                ax_plat::irq::riscv64_hv::resolve_guest_plic_source(binding.guest_source as u32)
                    .map_err(|error| {
                        AxVmError::interrupt(
                            "resolve RISC-V guest PLIC source",
                            std::format!("{error:?}"),
                        )
                    })?;
            let hwirq = irq.hwirq.0 as usize;
            if hwirq == 0 || hwirq >= PLIC_NUM_SOURCES {
                return Err(AxVmError::invalid_input(
                    "resolve RISC-V guest PLIC source",
                    std::format!(
                        "host line {} of guest source {} is outside 1..{PLIC_NUM_SOURCES}",
                        irq.hwirq.0,
                        binding.guest_source
                    ),
                ));
            }
            match host_domain {
                None => host_domain = Some(irq.domain),
                Some(domain) if domain != irq.domain => {
                    return Err(AxVmError::Unsupported {
                        operation: "start RISC-V physical IRQ bridge",
                        detail: std::format!(
                            "a single-PLIC lease cannot represent multiple host domains: guest \
                             source {} resolved to {:?}, while earlier mappings use domain {:?}",
                            binding.guest_source,
                            irq,
                            domain
                        ),
                    });
                }
                Some(_) => {}
            }
            if mappings.contains(&irq) {
                return Err(AxVmError::resource_conflict(
                    "RISC-V physical PLIC route",
                    std::format!(
                        "host line {:?} is mapped by more than one guest source",
                        irq
                    ),
                ));
            }
            mappings.push(irq);
        }
        Ok(mappings)
    }

    fn install_and_activate_routes_for(self: &Arc<Self>, mappings: &[IrqId]) -> AxVmResult {
        // Acquire every host lease before publishing any route or enabling a
        // source, so an early edge cannot arrive without a binding.
        for (binding, irq) in self.bindings.iter().zip(mappings.iter().copied()) {
            let lease =
                ax_plat::irq::riscv64_hv::register_guest_plic_irq(irq).map_err(|error| {
                    AxVmError::interrupt(
                        "register RISC-V guest PLIC source",
                        std::format!("{error:?}"),
                    )
                })?;
            if let Err(error) = binding.set_host(lease) {
                return match ax_plat::irq::riscv64_hv::release_guest_plic_irq(lease) {
                    Ok(()) => Err(error),
                    Err(rollback) => Err(AxVmError::lifecycle_rollback(
                        "start RISC-V physical IRQ bridge",
                        error,
                        std::format!("release unused host lease failed: {rollback:?}"),
                    )),
                };
            }
            if lease.irq() != irq {
                return Err(AxVmError::resource_conflict(
                    "register RISC-V guest PLIC source",
                    std::format!(
                        "lease {:?} does not match resolved host {:?}",
                        lease.irq(),
                        irq
                    ),
                ));
            }
        }

        {
            let mut registrations = self.registrations.lock_unpoisoned();
            for binding in &self.bindings {
                let host = binding
                    .host_binding()
                    .expect("every binding has a host slot before route install");
                registrations.push(PhysicalRouteRegistration::install(binding, host.irq())?);
            }
        }

        if !self.bindings.is_empty() {
            self.start_worker()?;
        }
        for binding in &self.bindings {
            binding.open_ingress();
        }
        for binding in &self.bindings {
            let host = binding
                .host_binding()
                .expect("every binding has a host slot before activation");
            match ax_plat::irq::riscv64_hv::activate_guest_plic_irq(host, binding.target_cpu) {
                Ok(()) => binding.set_enabled(true),
                Err(error) => {
                    if matches!(error, IrqError::Recovery { .. } | IrqError::StateUnknown) {
                        // Hardware restoration failed; keep the source in the
                        // rollback mask set so stop can retry masking and the
                        // lease/route are retained until the mask succeeds.
                        binding.set_enabled(true);
                    }
                    return Err(AxVmError::interrupt(
                        "activate RISC-V guest PLIC source",
                        std::format!("{error:?}"),
                    ));
                }
            }
        }
        Ok(())
    }

    fn synchronize_route_readers(&self) {
        let host_irqs: Vec<IrqId> = self
            .registrations
            .lock_unpoisoned()
            .iter()
            .map(|registration| registration.host_irq)
            .collect();
        for irq in host_irqs {
            let Some(route) = PHYSICAL_PLIC_ROUTES.get(irq.hwirq.0 as usize) else {
                continue;
            };
            route.wait_for_readers();
        }
    }

    fn clear_virtual_inputs(&self) -> AxVmResult {
        let mut first_error = None;
        for binding in &self.bindings {
            if let Err(error) = binding.clear_owned_virtual_input()
                && first_error.is_none()
            {
                first_error = Some(error);
            }
        }
        first_error.map_or(Ok(()), Err)
    }

    fn release_host_leases(&self) -> AxVmResult {
        let mut first_error = None;
        for binding in &self.bindings {
            if let Err(error) = binding.release_host()
                && first_error.is_none()
            {
                first_error = Some(error);
            }
        }
        first_error.map_or(Ok(()), Err)
    }

    fn stop_worker(&self) -> AxVmResult {
        self.shared.stopping.store(true, Ordering::Release);
        self.shared.notify.notify();
        let worker = self.worker.lock_unpoisoned().as_ref().cloned();
        let Some(worker) = worker else {
            return Ok(());
        };
        worker
            .join()
            .map(|_exit_code| {
                *self.worker.lock_unpoisoned() = None;
            })
            .map_err(|error| AxVmError::host("join RISC-V physical IRQ worker", error))
    }

    #[cfg(not(all(test, feature = "host-test")))]
    fn run_worker(&self) {
        loop {
            self.shared.notify.wait();
            if self.shared.stopping.load(Ordering::Acquire) {
                break;
            }
            for binding in &self.bindings {
                binding.drain_ingress();
            }
        }
    }

    /// Drains every claim the platform still owns for this bridge.
    ///
    /// A claim can only be released through its token; the bare guest source
    /// number never identifies a host claim. A claim already owned by another
    /// completion path makes the stop fail and retry instead of reporting a
    /// completed retirement.
    fn release_outstanding_claims(&self) -> AxVmResult {
        let mut first_error = None;
        for binding in &self.bindings {
            if let Err(error) = binding.drain_for_stop()
                && first_error.is_none()
            {
                first_error = Some(error);
            }
        }
        first_error.map_or(Ok(()), Err)
    }

    #[cfg(test)]
    pub(super) fn drain_ingress_for_test(&self) {
        for binding in &self.bindings {
            binding.drain_ingress();
        }
    }
}

impl Drop for PhysicalIrqBridge {
    fn drop(&mut self) {
        if let Ok(lifecycle) = self.lifecycle.get_mut()
            && !matches!(*lifecycle, LifecycleState::Stopped)
        {
            warn!(
                "VM[{}] physical PLIC bridge dropped while active",
                self.shared.vm_id
            );
        }
    }
}

struct PhysicalBridgeShared {
    vm_id: usize,
    vplic: Arc<VPlicGlobal>,
    kick: Arc<RunKickBinding>,
    vcpu_count: usize,
    notify: IrqNotification,
    stopping: AtomicBool,
}

struct PhysicalSourceBinding {
    /// Guest PLIC source this binding injects and completes.
    guest_source: usize,
    trigger: InterruptTriggerMode,
    target_cpu: usize,
    shared: Arc<PhysicalBridgeShared>,
    state: RawSpinLock<SourceState>,
}

impl PhysicalSourceBinding {
    /// Accepts one host claim token into this binding.
    ///
    /// A transient control-side borrow must not discard an edge.
    fn publish_from_irq(&self, token: RiscvPlicClaimToken) -> Result<(), RiscvPlicClaimToken> {
        let mut state = self.state.lock_irqsave();
        if !state.accepting || state.host != Some(token.binding()) {
            return Err(token);
        }
        if !matches!(state.claim, ClaimPhase::Idle) {
            return Err(token);
        }
        state.claim = ClaimPhase::Pending(token);
        drop(state);
        self.shared.notify.notify();
        Ok(())
    }

    fn set_accepting(&self, accepting: bool) {
        self.state.lock_irqsave().accepting = accepting;
    }

    fn open_ingress(&self) {
        let mut state = self.state.lock_irqsave();
        state.accepting = true;
        state.input_owned = true;
    }

    fn set_enabled(&self, enabled: bool) {
        self.state.lock_irqsave().enabled = enabled;
    }

    fn is_enabled(&self) -> bool {
        self.state.lock_irqsave().enabled
    }

    fn set_host(&self, host: HostPlicBinding) -> AxVmResult {
        let mut state = self.state.lock_irqsave();
        if !matches!(state.claim, ClaimPhase::Idle) {
            return Err(AxVmError::resource_conflict(
                "start RISC-V physical IRQ bridge",
                "a host claim from the previous run is still owned",
            ));
        }
        state.host = Some(host);
        Ok(())
    }

    fn host_binding(&self) -> Option<HostPlicBinding> {
        self.state.lock_irqsave().host
    }

    fn begin_injection(&self) -> Option<ClaimOwner> {
        let mut state = self.state.lock_irqsave();
        let owner = state.take_claim(true, false)?;
        state.claim = ClaimPhase::Injecting { eoi: false };
        Some(owner)
    }

    /// Publishes the pending physical claim to the guest vPLIC.
    fn inject_source(&self) -> riscv_vplic::VplicResult<()> {
        match self.trigger {
            InterruptTriggerMode::EdgeTriggered => self.shared.vplic.set_pending(self.guest_source),
            InterruptTriggerMode::LevelTriggered => self
                .shared
                .vplic
                .set_irq_line_level(self.guest_source, true)
                .map(|_| ()),
        }
    }

    /// Publishes a deferred claim to the guest as its vPLIC input.
    fn drain_ingress(&self) {
        let Some(owner) = self.begin_injection() else {
            return;
        };
        if let Err(error) = self.inject_source() {
            // The claim never became visible to the guest. Move it to the one
            // completion owner; if host completion fails it is retained in
            // `Retry` for a later stop to retry.
            {
                let mut state = self.state.lock_irqsave();
                debug_assert!(matches!(state.claim, ClaimPhase::Injecting { .. }));
                state.claim = ClaimPhase::Completing;
            }
            if let Err(completion) = self.finish_claim(owner) {
                warn!(
                    "VM[{}] failed to complete physical PLIC source {} after a vPLIC injection \
                     failure: {completion}",
                    self.shared.vm_id, self.guest_source
                );
            }
            warn!(
                "VM[{}] failed to publish physical PLIC source {} into vPLIC: {error}",
                self.shared.vm_id, self.guest_source
            );
            return;
        }

        self.finish_injection(owner);
    }

    fn finish_injection(&self, mut owner: ClaimOwner) {
        owner.delivered = true;
        {
            let mut state = self.state.lock_irqsave();
            if matches!(state.claim, ClaimPhase::Injecting { eoi: true }) {
                state.claim = ClaimPhase::Completing;
                drop(state);
                self.finish_delivery(owner);
                return;
            }
            state.claim = ClaimPhase::Delivered(owner.token);
        }
        for vcpu_id in 0..self.shared.vcpu_count {
            // The vPLIC pending state is visible before this task-context wake.
            if let Err(error) = self.shared.kick.kick(vcpu_id) {
                warn!(
                    "VM[{}] failed to wake vCPU {vcpu_id} for physical PLIC source {}: {error:?}",
                    self.shared.vm_id, self.guest_source
                );
            }
        }
    }

    /// Finishes the one claim the guest completed through the vPLIC.
    fn complete_source(&self) {
        let owner = {
            let mut state = self.state.lock_irqsave();
            if let ClaimPhase::Injecting { eoi } = &mut state.claim {
                *eoi = true;
                return;
            }
            state.take_claim(false, true)
        };
        let Some(owner) = owner else {
            return;
        };
        self.finish_delivery(owner);
    }

    fn finish_delivery(&self, owner: ClaimOwner) {
        // A retired level source must not keep the vPLIC line asserted while
        // the host claim is being completed.
        self.lower_virtual_input();
        if let Err(error) = self.finish_claim(owner) {
            warn!(
                "VM[{}] failed to complete the host claim of physical PLIC source {}: {error}",
                self.shared.vm_id, self.guest_source
            );
        }
    }

    /// Takes and completes any claim teardown still owns.
    fn drain_for_stop(&self) -> AxVmResult {
        let owner = {
            let mut state = self.state.lock_irqsave();
            match mem::replace(&mut state.claim, ClaimPhase::Completing) {
                ClaimPhase::Pending(token) => ClaimOwner {
                    token,
                    delivered: false,
                },
                ClaimPhase::Retry(token) => ClaimOwner {
                    token,
                    delivered: false,
                },
                ClaimPhase::Delivered(token) => ClaimOwner {
                    token,
                    delivered: true,
                },
                other => {
                    let busy =
                        matches!(other, ClaimPhase::Completing | ClaimPhase::Injecting { .. });
                    state.claim = other;
                    if busy {
                        return Err(AxVmError::resource_conflict(
                            "drain RISC-V guest PLIC claim",
                            "another completion path still owns the host claim",
                        ));
                    }
                    return Ok(());
                }
            }
        };

        if owner.delivered
            && let Err(error) = self.clear_virtual_input()
        {
            self.restore_claim(owner);
            return Err(error);
        }
        self.finish_claim(owner).map_err(|error| {
            AxVmError::interrupt(
                "drain RISC-V guest PLIC claim",
                std::format!("physical PLIC source {}: {error}", self.guest_source),
            )
        })
    }

    /// Completes the host claim and publishes `Idle` only after success.
    ///
    /// Host completion runs outside the source lock while the phase remains
    /// `Completing`. On failure the returned token moves to `Retry`, so the
    /// next stop retries the same host transaction without dropping the only
    /// completion owner.
    fn finish_claim(&self, owner: ClaimOwner) -> AxVmResult {
        let ClaimOwner { token, .. } = owner;
        match ax_plat::irq::riscv64_hv::complete_guest_plic_claim(token) {
            Ok(receipt) => {
                {
                    let mut state = self.state.lock_irqsave();
                    debug_assert!(matches!(state.claim, ClaimPhase::Completing));
                    state.claim = ClaimPhase::Idle;
                }
                // AxVM has now published Idle; the platform may transfer one
                // successor retained during the completion window. This runs
                // without the AxVM source lock, so the accepted successor can
                // be published as Pending and wake the worker normally.
                ax_plat::irq::riscv64_hv::acknowledge_guest_plic_claim(receipt).map_err(
                    |error| {
                        AxVmError::interrupt(
                            "acknowledge RISC-V guest PLIC claim",
                            std::format!("{error:?}"),
                        )
                    },
                )?;
                Ok(())
            }
            Err(failure) => {
                let (token, error) = failure.into_parts();
                let mut state = self.state.lock_irqsave();
                debug_assert!(matches!(state.claim, ClaimPhase::Completing));
                state.claim = ClaimPhase::Retry(token);
                drop(state);
                Err(AxVmError::interrupt(
                    "complete RISC-V guest PLIC claim",
                    std::format!("{error:?}"),
                ))
            }
        }
    }

    fn restore_claim(&self, owner: ClaimOwner) {
        let mut state = self.state.lock_irqsave();
        debug_assert!(matches!(state.claim, ClaimPhase::Completing));
        state.claim = if owner.delivered {
            ClaimPhase::Delivered(owner.token)
        } else {
            ClaimPhase::Pending(owner.token)
        };
    }

    fn lower_virtual_input(&self) {
        if self.trigger == InterruptTriggerMode::LevelTriggered
            && let Err(error) = self
                .shared
                .vplic
                .set_irq_line_level(self.guest_source, false)
        {
            warn!(
                "VM[{}] failed to lower completed physical PLIC source {}: {error}",
                self.shared.vm_id, self.guest_source
            );
        }
    }

    fn release_host(&self) -> AxVmResult {
        let Some(host) = self.host_binding() else {
            return Ok(());
        };
        ax_plat::irq::riscv64_hv::release_guest_plic_irq(host).map_err(|error| {
            AxVmError::interrupt(
                "release RISC-V guest PLIC source",
                std::format!("physical source {}: {error:?}", self.guest_source),
            )
        })?;
        let mut state = self.state.lock_irqsave();
        if state.host == Some(host) {
            state.host = None;
        }
        Ok(())
    }

    fn clear_owned_virtual_input(&self) -> AxVmResult {
        if !self.state.lock_irqsave().input_owned {
            return Ok(());
        }
        self.clear_virtual_input()?;
        self.state.lock_irqsave().input_owned = false;
        Ok(())
    }

    fn clear_virtual_input(&self) -> AxVmResult {
        self.shared
            .vplic
            .reset_source(self.guest_source)
            .map_err(|error| {
                AxVmError::interrupt(
                    "clear virtual PLIC input during teardown",
                    std::format!("physical source {}: {error}", self.guest_source),
                )
            })
    }
}

struct PhysicalRouteSlotState {
    binding: Option<Arc<PhysicalSourceBinding>>,
    readers: usize,
}

impl PhysicalRouteSlotState {
    const fn new() -> Self {
        Self {
            binding: None,
            readers: 0,
        }
    }
}

struct PhysicalRouteSlot {
    state: RawSpinLock<PhysicalRouteSlotState>,
}

impl PhysicalRouteSlot {
    const fn new() -> Self {
        Self {
            state: RawSpinLock::new(PhysicalRouteSlotState::new()),
        }
    }

    /// Borrows the published binding and registers one reader under the same
    /// lock that removes the binding.
    fn read(&self) -> Option<RouteReadGuard<'_>> {
        let mut state = self.state.lock_irqsave();
        let binding = state.binding.clone()?;
        state.readers += 1;
        drop(state);
        Some(RouteReadGuard {
            slot: self,
            binding: Some(binding),
        })
    }

    fn wait_for_readers(&self) {
        loop {
            if self.state.lock_irqsave().readers == 0 {
                return;
            }
            spin_loop();
        }
    }
}

struct RouteReadGuard<'a> {
    slot: &'a PhysicalRouteSlot,
    binding: Option<Arc<PhysicalSourceBinding>>,
}

impl RouteReadGuard<'_> {
    fn binding(&self) -> &PhysicalSourceBinding {
        self.binding
            .as_deref()
            .expect("route reader holds its binding until drop")
    }
}

impl Drop for RouteReadGuard<'_> {
    fn drop(&mut self) {
        // Drop the reader reference before decrementing the reader count so a
        // concurrent route removal always holds the last reference until it
        // reclaims the route in task context.
        drop(self.binding.take());
        let mut state = self.slot.state.lock_irqsave();
        state.readers = state.readers.saturating_sub(1);
    }
}

struct PhysicalRouteRegistration {
    host_irq: IrqId,
    binding: Arc<PhysicalSourceBinding>,
}

impl PhysicalRouteRegistration {
    fn install(binding: &Arc<PhysicalSourceBinding>, host_irq: IrqId) -> AxVmResult<Self> {
        let host_hwirq = host_irq.hwirq.0 as usize;
        if host_hwirq == 0 || host_hwirq >= PLIC_NUM_SOURCES {
            return Err(AxVmError::invalid_input(
                "install RISC-V physical PLIC route",
                std::format!("host line {host_hwirq} is outside the PLIC source range"),
            ));
        }
        let route = &PHYSICAL_PLIC_ROUTES[host_hwirq];
        {
            let mut state = route.state.lock_irqsave();
            if state.binding.is_some() {
                return Err(AxVmError::resource_conflict(
                    "RISC-V physical PLIC route",
                    std::format!("host line {:?} is already assigned to another VM", host_irq),
                ));
            }
            state.binding = Some(binding.clone());
        }
        Ok(Self {
            host_irq,
            binding: binding.clone(),
        })
    }
}

impl Drop for PhysicalRouteRegistration {
    fn drop(&mut self) {
        let host_hwirq = self.host_irq.hwirq.0 as usize;
        let route = &PHYSICAL_PLIC_ROUTES[host_hwirq];
        let removed = {
            let mut state = route.state.lock_irqsave();
            let current_matches = state
                .binding
                .as_ref()
                .is_some_and(|current| Arc::ptr_eq(current, &self.binding));
            if current_matches {
                state.binding.take()
            } else {
                if state.binding.is_some() {
                    warn!(
                        "RISC-V physical PLIC route {:?} changed before its owner released it",
                        self.host_irq
                    );
                }
                None
            }
        };
        let Some(removed) = removed else {
            return;
        };
        route.wait_for_readers();
        // This task-context owner retains the removed reference while readers
        // drain, so the last Arc is never dropped in hard-IRQ context.
        drop(removed);
    }
}

#[cfg(test)]
mod tests {
    use axvm_types::{AccessWidth, GuestPhysAddr};

    #[cfg(feature = "host-test")]
    use super::super::host_test as test_host;
    use super::*;

    fn bridge_with_sources(
        sources: &[u32],
        trigger: InterruptTriggerMode,
    ) -> Arc<PhysicalIrqBridge> {
        let vcpu_count = sources.len().max(1);
        let contexts_num = vcpu_count * 2;
        let routes: Vec<crate::config::PassthroughInterrupt> = sources
            .iter()
            .map(|&source| crate::config::PassthroughInterrupt { source, trigger })
            .collect();
        let vplic = Arc::new(
            VPlicGlobal::new(
                GuestPhysAddr::from(0x0c00_0000),
                Some(0x60_0000),
                contexts_num,
            )
            .unwrap(),
        );
        PhysicalIrqBridge::new(
            7,
            vplic,
            Arc::new(RunKickBinding::new()),
            vcpu_count,
            &routes,
            0,
        )
        .unwrap()
    }

    fn bridge(trigger: InterruptTriggerMode) -> Arc<PhysicalIrqBridge> {
        bridge_with_sources(&[8], trigger)
    }

    fn bridge_without_routes() -> Arc<PhysicalIrqBridge> {
        bridge_with_sources(&[], InterruptTriggerMode::EdgeTriggered)
    }

    #[cfg(feature = "host-test")]
    struct GuestPlicFixture {
        vplic: Arc<VPlicGlobal>,
        claim_addr: GuestPhysAddr,
        source: usize,
    }

    #[cfg(feature = "host-test")]
    impl GuestPlicFixture {
        fn new(vplic: Arc<VPlicGlobal>, source: usize) -> Self {
            let base = 0x0c00_0000usize;
            let context = 1usize;
            vplic
                .write_register(
                    GuestPhysAddr::from(base + riscv_vplic::PLIC_PRIORITY_OFFSET + source * 4),
                    AccessWidth::Dword,
                    1,
                )
                .unwrap();
            vplic
                .write_register(
                    GuestPhysAddr::from(
                        base + riscv_vplic::PLIC_ENABLE_OFFSET
                            + context * riscv_vplic::PLIC_ENABLE_STRIDE
                            + (source / 32) * 4,
                    ),
                    AccessWidth::Dword,
                    1usize << (source % 32),
                )
                .unwrap();
            let claim_addr = GuestPhysAddr::from(
                base + riscv_vplic::PLIC_CONTEXT_CTRL_OFFSET
                    + context * riscv_vplic::PLIC_CONTEXT_STRIDE
                    + riscv_vplic::PLIC_CONTEXT_CLAIM_COMPLETE_OFFSET,
            );
            Self {
                vplic,
                claim_addr,
                source,
            }
        }

        fn claim(&self) -> usize {
            self.vplic
                .read_register(self.claim_addr, AccessWidth::Dword)
                .unwrap()
        }

        fn complete(&self) -> Option<riscv_vplic::VplicCompletion> {
            self.vplic
                .write_register_with_completion(self.claim_addr, AccessWidth::Dword, self.source)
                .unwrap()
        }
    }

    fn test_irq(hwirq: u32) -> ax_plat::irq::IrqId {
        ax_plat::irq::IrqId::new(ax_plat::irq::IrqDomainId(2), ax_plat::irq::HwIrq(hwirq))
    }

    #[cfg(feature = "host-test")]
    fn test_irq_in(domain: u16, hwirq: u32) -> ax_plat::irq::IrqId {
        ax_plat::irq::IrqId::new(
            ax_plat::irq::IrqDomainId(domain),
            ax_plat::irq::HwIrq(hwirq),
        )
    }

    #[cfg(feature = "host-test")]
    struct ScopedHostLines {
        irqs: Vec<ax_plat::irq::IrqId>,
        sources: Vec<u32>,
    }

    #[cfg(feature = "host-test")]
    impl ScopedHostLines {
        fn new(irqs: &[ax_plat::irq::IrqId], sources: &[u32]) -> Self {
            for irq in irqs {
                test_host::reset_line(*irq);
            }
            for source in sources {
                test_host::reset_source(*source);
            }
            Self {
                irqs: irqs.to_vec(),
                sources: sources.to_vec(),
            }
        }
    }

    #[cfg(feature = "host-test")]
    impl Drop for ScopedHostLines {
        fn drop(&mut self) {
            for irq in &self.irqs {
                test_host::reset_line(*irq);
            }
            for source in &self.sources {
                test_host::reset_source(*source);
            }
        }
    }

    fn has_ingress_claim(binding: &PhysicalSourceBinding) -> bool {
        binding.state.lock_irqsave().claim.is_pending()
    }

    fn has_delivered_claim(binding: &PhysicalSourceBinding) -> bool {
        binding.state.lock_irqsave().claim.is_delivered()
    }

    fn has_retry_claim(binding: &PhysicalSourceBinding) -> bool {
        binding.state.lock_irqsave().claim.is_retry()
    }

    #[test]
    fn a_completed_stop_does_not_permanently_close_the_bridge() {
        let bridge = bridge_without_routes();

        // Retiring an idle bridge has no worker or claim to stop. The same
        // lifecycle object must still accept the next run afterwards.
        bridge.stop().unwrap();
        bridge.start().unwrap();
        bridge.stop().unwrap();
    }

    #[test]
    fn hard_irq_publication_only_sets_preallocated_ingress_state() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        let lease = test_lease(8);
        binding.set_host(lease).unwrap();
        binding.set_accepting(true);

        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        assert!(!bridge.shared.vplic.is_pending(8).unwrap());
        assert!(has_ingress_claim(binding));

        // The binding owns one claim at a time: a second token is refused and
        // returned to the platform.
        assert!(binding.publish_from_irq(test_token(lease)).is_err());

        bridge.drain_ingress_for_test();
        assert!(bridge.shared.vplic.is_pending(8).unwrap());
        assert!(has_delivered_claim(binding));
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn eoi_during_injection_is_retained_by_the_worker() {
        let source = 42;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::LevelTriggered);
        let fixture = GuestPlicFixture::new(bridge.shared.vplic.clone(), source as usize);
        let binding = &bridge.bindings[0];
        let lease = test_lease(source);
        binding.set_host(lease).unwrap();
        binding.set_accepting(true);
        binding.publish_from_irq(test_token(lease)).unwrap();
        let owner = binding.begin_injection().unwrap();
        binding.inject_source().unwrap();
        assert_eq!(fixture.claim(), source as usize);
        let completion = fixture.complete().expect("claimed source EOI");
        assert!(!bridge.shared.vplic.is_pending(source as usize).unwrap());
        assert!(binding.drain_for_stop().is_err());
        bridge.complete_source(completion.source());
        bridge.complete_source(completion.source());
        binding.finish_injection(owner);
        assert!(!bridge.shared.vplic.is_pending(source as usize).unwrap());
        assert_eq!(test_host::line(irq).complete_calls, 1);
        // The host-test platform refuses completion. Retain the token for stop.
        assert!(has_retry_claim(binding));
    }

    #[test]
    fn a_completion_in_progress_refuses_new_ingress_and_stop() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        let lease = test_lease(8);
        binding.set_host(lease).unwrap();
        binding.set_accepting(true);
        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        bridge.drain_ingress_for_test();

        let owner = {
            let mut state = binding.state.lock_irqsave();
            state
                .take_claim(false, true)
                .expect("the delivered claim has one owner")
        };
        // A token arriving while the host completion owns the claim must go
        // back to the platform; it cannot be cached behind the completion.
        assert!(binding.publish_from_irq(test_token(lease)).is_err());
        // Teardown must report a retryable stop, not a completed retirement.
        assert!(binding.drain_for_stop().is_err());

        binding.restore_claim(owner);
        assert!(has_delivered_claim(binding));
    }

    #[test]
    fn stop_after_partial_start_does_not_report_success() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        // Simulate a start that installed the route and enabled the source but
        // never reached `running = true` because a later step failed.
        binding.set_host(test_lease(8)).unwrap();
        binding.set_enabled(true);
        bridge
            .registrations
            .lock_unpoisoned()
            .push(PhysicalRouteRegistration::install(binding, test_irq(12)).unwrap());

        assert!(bridge.stop().is_err());
        assert!(!bridge.is_running());
        assert!(bridge.requires_stop_retry());

        bridge.registrations.lock_unpoisoned().clear();
        assert!(PHYSICAL_PLIC_ROUTES[12].read().is_none());
    }

    #[test]
    fn failed_completion_keeps_the_token_for_a_retried_stop() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        let lease = test_lease(8);
        binding.set_host(lease).unwrap();
        binding.set_accepting(true);
        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        bridge.drain_ingress_for_test();
        assert!(has_delivered_claim(binding));

        // The test platform interface rejects completion, so guest EOI must
        // keep the token in Retry instead of dropping the only completion
        // owner.
        bridge.complete_source(8);
        assert!(has_retry_claim(binding));

        // A drain attempt fails too, but the token remains for a later stop;
        // the failed drain must not look like a successful retirement.
        assert!(bridge.release_outstanding_claims().is_err());
        assert!(has_retry_claim(binding));

        // The management owner retries the whole stop: completion still fails,
        // so the retry must report an error again instead of turning the failed
        // first attempt into a successful no-op.
        assert!(bridge.stop().is_err());
        assert!(!bridge.is_running());
        assert!(bridge.requires_stop_retry());
        assert!(bridge.start().is_err());
        assert!(has_retry_claim(binding));
    }

    #[test]
    fn route_publication_requires_a_matching_host_lease() {
        let bridge = bridge(InterruptTriggerMode::LevelTriggered);
        let binding = &bridge.bindings[0];
        binding.set_accepting(true);

        // No host lease yet: the claim stays with the platform.
        assert!(binding.publish_from_irq(test_token(test_lease(8))).is_err());

        let lease = test_lease(8);
        binding.set_host(lease).unwrap();
        let other = test_lease(9);
        assert!(binding.publish_from_irq(test_token(other)).is_err());

        // The same hardware number in another domain must be returned
        // unchanged; only the registered PLIC domain is accepted.
        let cpu_local_irq = IrqId::new(ax_plat::irq::CPU_LOCAL_IRQ_DOMAIN, ax_plat::irq::HwIrq(8));
        let returned = binding
            .publish_from_irq(test_token(HostPlicBinding::new(cpu_local_irq)))
            .expect_err("CPU-local domain must not borrow a PLIC host line");
        assert_eq!(returned.irq(), cpu_local_irq);

        let other_domain_irq = IrqId::new(ax_plat::irq::IrqDomainId(9), ax_plat::irq::HwIrq(8));
        let returned = binding
            .publish_from_irq(test_token(HostPlicBinding::new(other_domain_irq)))
            .expect_err("another domain must not borrow a PLIC host line");
        assert_eq!(returned.irq(), other_domain_irq);

        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
    }

    #[test]
    fn route_slot_waits_for_readers_and_releases_the_exact_binding() {
        let bridge = bridge(InterruptTriggerMode::LevelTriggered);
        let binding = bridge.bindings[0].clone();
        let registration = PhysicalRouteRegistration::install(&binding, test_irq(8)).unwrap();

        assert!(PHYSICAL_PLIC_ROUTES[8].read().is_some());
        drop(registration);
        assert!(PHYSICAL_PLIC_ROUTES[8].read().is_none());
    }

    #[test]
    fn failed_retirement_keeps_the_installed_route_for_retry() {
        let bridge = bridge(InterruptTriggerMode::LevelTriggered);
        let binding = bridge.bindings[0].clone();
        binding.set_host(test_lease(8)).unwrap();
        binding.set_enabled(true);
        let registration = PhysicalRouteRegistration::install(&binding, test_irq(11)).unwrap();
        bridge.registrations.lock_unpoisoned().push(registration);

        // The test platform interface rejects deactivation, so the retirement
        // cannot finish. The route must stay published: clearing it first would
        // leave an enabled physical source whose IRQ can no longer find the
        // binding, turning every retry into a successful-looking no-op. The
        // retained registration also keeps this binding in the owned prefix
        // that the retried retirement may mask.
        assert!(bridge.stop().is_err());
        assert!(PHYSICAL_PLIC_ROUTES[11].read().is_some());

        bridge.registrations.lock_unpoisoned().clear();
        assert!(PHYSICAL_PLIC_ROUTES[11].read().is_none());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn full_start_stop_start_releases_lease_and_routes() {
        let source = 30;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];

        bridge.start().unwrap();
        let started = test_host::line(irq);
        assert_eq!(started.register_calls, 1);
        assert_eq!(started.activate_calls, 1);
        assert_eq!(started.deactivate_calls, 0);
        assert!(binding.host_binding().is_some());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_some());

        bridge.stop().unwrap();
        let stopped = test_host::line(irq);
        assert_eq!(stopped.deactivate_calls, 1);
        assert_eq!(stopped.release_calls, 1);
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
        assert!(
            binding.host_binding().is_none(),
            "a successful stop must release the acquired host lease"
        );

        bridge.start().unwrap();
        assert_eq!(test_host::line(irq).register_calls, 2);
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_some());
        bridge.stop().unwrap();
        assert!(binding.host_binding().is_none());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn failed_start_rolls_back_only_completed_stages_and_retries() {
        let source = 31;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        test_host::update_line(irq, |line| line.activate_fail = true);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];

        assert!(bridge.start().is_err());
        let failed = test_host::line(irq);
        assert_eq!(failed.register_calls, 1);
        assert_eq!(failed.activate_calls, 1);
        assert_eq!(failed.release_calls, 1);
        assert_eq!(
            failed.deactivate_calls, 0,
            "a source whose activation failed was never enabled and must not be deactivated"
        );
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
        assert!(
            binding.host_binding().is_none(),
            "a failed start must release its acquired host lease"
        );

        test_host::update_line(irq, |line| line.activate_fail = false);
        bridge.start().unwrap();
        assert_eq!(test_host::line(irq).activate_calls, 2);
        bridge.stop().unwrap();
        assert!(binding.host_binding().is_none());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn failed_start_rollback_requires_stop_retry_before_next_start() {
        let source = 39;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        test_host::update_line(irq, |line| {
            line.activate_fail = true;
            line.release_fail = true;
        });
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];

        let error = bridge.start().unwrap_err();
        assert!(
            matches!(error, AxVmError::LifecycleRollback { .. }),
            "lease release failure must surface as a rollback failure: {error:?}"
        );
        assert!(bridge.requires_stop_retry());
        assert!(!bridge.is_running());
        assert!(binding.host_binding().is_some());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
        assert_eq!(test_host::line(irq).release_calls, 1);

        let start_error = bridge.start().unwrap_err();
        assert!(
            matches!(start_error, AxVmError::ResourceConflict { .. }),
            "start must not overwrite a retained lease: {start_error:?}"
        );
        assert!(binding.host_binding().is_some());
        assert_eq!(test_host::line(irq).release_calls, 1);

        test_host::update_line(irq, |line| line.release_fail = false);
        bridge.stop().unwrap();
        assert!(binding.host_binding().is_none());
        assert!(!bridge.requires_stop_retry());

        test_host::update_line(irq, |line| line.activate_fail = false);
        bridge.start().unwrap();
        assert!(bridge.is_running());
        bridge.stop().unwrap();
        assert!(!bridge.is_running());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn activation_recovery_failure_keeps_lease_for_mask_retry() {
        let source = 41;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        test_host::update_line(irq, |line| {
            line.activate_fail = true;
            line.activate_recovery = true;
            line.deactivate_fail = true;
        });
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];

        let error = bridge.start().unwrap_err();
        assert!(matches!(error, AxVmError::LifecycleRollback { .. }));
        assert!(bridge.requires_stop_retry());
        assert!(binding.host_binding().is_some());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_some());
        assert_eq!(test_host::line(irq).deactivate_calls, 1);

        test_host::update_line(irq, |line| line.deactivate_fail = false);
        bridge.stop().unwrap();
        assert!(binding.host_binding().is_none());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn partial_activation_rollback_deactivates_only_enabled_sources() {
        let first = 32;
        let second = 33;
        let first_irq = test_irq(first);
        let second_irq = test_irq(second);
        let _scope = ScopedHostLines::new(&[first_irq, second_irq], &[]);
        test_host::allow_line(first_irq);
        test_host::allow_line(second_irq);
        test_host::update_line(second_irq, |line| line.activate_fail = true);
        let bridge = bridge_with_sources(&[first, second], InterruptTriggerMode::EdgeTriggered);

        assert!(bridge.start().is_err());
        let first_line = test_host::line(first_irq);
        let second_line = test_host::line(second_irq);
        assert_eq!(first_line.activate_calls, 1);
        assert_eq!(first_line.release_calls, 1);
        assert_eq!(
            first_line.deactivate_calls, 1,
            "the already enabled source must be disabled during rollback"
        );
        assert_eq!(second_line.activate_calls, 1);
        assert_eq!(second_line.release_calls, 1);
        assert_eq!(
            second_line.deactivate_calls, 0,
            "the source whose activation failed must not be deactivated"
        );
        assert!(PHYSICAL_PLIC_ROUTES[first as usize].read().is_none());
        assert!(PHYSICAL_PLIC_ROUTES[second as usize].read().is_none());
        assert!(bridge.bindings.iter().all(|b| b.host_binding().is_none()));
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn failed_completion_keeps_route_and_lease_until_retry_succeeds() {
        let source = 34;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        test_host::update_line(irq, |line| line.complete_fail = true);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        let lease = test_lease(source);
        binding.set_host(lease).unwrap();
        binding.set_accepting(true);
        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        bridge.drain_ingress_for_test();
        assert!(has_delivered_claim(binding));
        let registration = PhysicalRouteRegistration::install(binding, test_irq(source)).unwrap();
        bridge.registrations.lock_unpoisoned().push(registration);

        // Guest EOI fails; the token must remain owned for a later retry.
        bridge.complete_source(source as usize);
        let first = test_host::line(irq);
        assert_eq!(first.complete_calls, 1);
        assert_eq!(first.complete_failures, 1);

        assert!(bridge.stop().is_err());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_some());
        assert!(binding.host_binding().is_some());
        assert_eq!(test_host::line(irq).complete_failures, 2);
        assert_eq!(test_host::line(irq).release_calls, 0);

        test_host::update_line(irq, |line| line.complete_fail = false);
        bridge.stop().unwrap();
        let retried = test_host::line(irq);
        assert_eq!(retried.complete_calls, 3);
        assert_eq!(retried.complete_failures, 2);
        assert_eq!(retried.release_calls, 1);
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
        assert!(
            binding.host_binding().is_none(),
            "a retried stop that succeeds must release the retained host lease"
        );
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn early_eoi_during_injection_is_consumed_once_after_injection() {
        let source = 35;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::LevelTriggered);
        let fixture = GuestPlicFixture::new(bridge.shared.vplic.clone(), source as usize);
        let binding = &bridge.bindings[0];
        let lease = test_lease(source);
        binding.set_host(lease).unwrap();
        binding.set_accepting(true);
        binding.publish_from_irq(test_token(lease)).unwrap();
        let owner = binding.begin_injection().unwrap();
        binding.inject_source().unwrap();
        assert_eq!(fixture.claim(), source as usize);
        let completion = fixture.complete().expect("claimed source EOI");
        assert!(!bridge.shared.vplic.is_pending(source as usize).unwrap());
        assert!(binding.drain_for_stop().is_err());
        bridge.complete_source(completion.source());
        bridge.complete_source(completion.source());
        binding.finish_injection(owner);
        assert!(!bridge.shared.vplic.is_pending(source as usize).unwrap());
        assert_eq!(test_host::line(irq).complete_calls, 1);
        assert_eq!(test_host::line(irq).ack_calls, 1);

        // Successful completion returned the source to Idle, so a new claim can
        // enter the binding.
        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        assert!(has_ingress_claim(binding));
        assert!(binding.drain_for_stop().is_ok());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn unsupported_multi_domain_host_mappings_fail_before_route_install() {
        let first_source = 37;
        let second_source = 38;
        let first_irq = test_irq_in(3, 37);
        let second_irq = test_irq_in(4, 37);
        let retry_irq = test_irq_in(3, 38);
        let _scope = ScopedHostLines::new(
            &[first_irq, second_irq, retry_irq],
            &[first_source, second_source],
        );
        test_host::override_resolved_irq(first_source, 3, 37);
        test_host::override_resolved_irq(second_source, 4, 37);
        test_host::allow_line(first_irq);
        test_host::allow_line(second_irq);
        test_host::allow_line(retry_irq);
        let bridge = bridge_with_sources(
            &[first_source, second_source],
            InterruptTriggerMode::EdgeTriggered,
        );

        let error = bridge.start().unwrap_err();
        assert!(
            matches!(error, AxVmError::Unsupported { .. }),
            "a single-PLIC lease cannot represent two host domains: {error:?}"
        );
        for irq in [first_irq, second_irq, retry_irq] {
            let line = test_host::line(irq);
            assert_eq!(line.register_calls, 0);
            assert_eq!(line.activate_calls, 0);
            assert_eq!(line.release_calls, 0);
            assert_eq!(line.deactivate_calls, 0);
        }
        assert!(PHYSICAL_PLIC_ROUTES[37].read().is_none());
        assert!(bridge.bindings.iter().all(|b| b.host_binding().is_none()));

        // A platform resolution failure (such as ambiguous/missing host PLIC
        // domains) must preserve the platform's explicit Unsupported kind.
        test_host::reject_resolved_irq(first_source, ax_plat::irq::IrqError::Unsupported);
        test_host::override_resolved_irq(second_source, 3, 38);
        let error = bridge.start().unwrap_err();
        assert!(
            matches!(error, AxVmError::Unsupported { .. }),
            "platform Unsupported resolution must remain Unsupported: {error:?}"
        );
        for irq in [first_irq, second_irq, retry_irq] {
            let line = test_host::line(irq);
            assert_eq!(line.register_calls, 0);
            assert_eq!(line.activate_calls, 0);
            assert_eq!(line.release_calls, 0);
            assert_eq!(line.deactivate_calls, 0);
        }
        assert!(PHYSICAL_PLIC_ROUTES[37].read().is_none());
        assert!(PHYSICAL_PLIC_ROUTES[38].read().is_none());
        assert!(bridge.bindings.iter().all(|b| b.host_binding().is_none()));

        // Restoring one host domain makes the same bridge start and stop cleanly.
        test_host::override_resolved_irq(first_source, 3, 37);
        bridge.start().unwrap();
        assert_eq!(test_host::line(first_irq).register_calls, 1);
        assert_eq!(test_host::line(retry_irq).register_calls, 1);
        assert_eq!(test_host::line(first_irq).activate_calls, 1);
        assert_eq!(test_host::line(retry_irq).activate_calls, 1);
        assert!(PHYSICAL_PLIC_ROUTES[37].read().is_some());
        assert!(PHYSICAL_PLIC_ROUTES[38].read().is_some());
        bridge.stop().unwrap();
        assert!(PHYSICAL_PLIC_ROUTES[37].read().is_none());
        assert!(PHYSICAL_PLIC_ROUTES[38].read().is_none());
        assert!(bridge.bindings.iter().all(|b| b.host_binding().is_none()));
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn successor_claim_is_transferred_after_completion_publishes_idle() {
        let source = 40;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        bridge.start().unwrap();
        let lease = test_lease(source);

        assert!(publish_physical_claim_from_irq(test_token_with_generation(lease, 1)).is_ok());
        bridge.drain_ingress_for_test();
        assert!(has_delivered_claim(binding));

        test_host::queue_ack_publication(irq, test_token_with_generation(lease, 2));
        bridge.complete_source(source as usize);
        let first_line = test_host::line(irq);
        assert_eq!(first_line.complete_calls, 1);
        assert_eq!(first_line.ack_calls, 1);
        assert_eq!(first_line.ack_publish_calls, 1);
        assert_eq!(first_line.ack_publish_failures, 0);
        assert!(
            has_ingress_claim(binding),
            "successor claim must become Pending only after Idle is published"
        );

        bridge.drain_ingress_for_test();
        assert!(has_delivered_claim(binding));
        bridge.complete_source(source as usize);
        let second_line = test_host::line(irq);
        assert_eq!(second_line.complete_calls, 2);
        assert_eq!(second_line.ack_calls, 2);
        assert_eq!(second_line.ack_publish_calls, 1);

        bridge.stop().unwrap();
        assert!(binding.host_binding().is_none());
        assert!(PHYSICAL_PLIC_ROUTES[source as usize].read().is_none());
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn stop_start_resets_claimed_uncompleted_guest_source() {
        let source = 6;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::EdgeTriggered);
        let fixture = GuestPlicFixture::new(bridge.shared.vplic.clone(), source as usize);

        bridge.start().unwrap();
        let lease = test_lease(source);
        assert!(publish_physical_claim_from_irq(test_token_with_generation(lease, 1)).is_ok());
        bridge.drain_ingress_for_test();
        assert!(has_delivered_claim(&bridge.bindings[0]));
        assert_eq!(fixture.claim(), source as usize);

        bridge.stop().unwrap();
        bridge.start().unwrap();
        assert_eq!(test_host::line(irq).complete_calls, 1);

        assert!(
            fixture.complete().is_none(),
            "stale EOI after restart must not complete an unclaimed source"
        );
        assert_eq!(test_host::line(irq).complete_calls, 1);

        assert!(publish_physical_claim_from_irq(test_token_with_generation(lease, 2)).is_ok());
        bridge.drain_ingress_for_test();
        assert_eq!(fixture.claim(), source as usize);
        let completion = fixture
            .complete()
            .expect("new generation claim must complete");
        bridge.complete_source(completion.source());
        assert_eq!(test_host::line(irq).complete_calls, 2);
        assert_eq!(test_host::line(irq).ack_calls, 2);
        bridge.stop().unwrap();
    }

    #[cfg(feature = "host-test")]
    #[test]
    fn level_completion_does_not_repend_or_lose_successor_token() {
        let source = 7;
        let irq = test_irq(source);
        let _scope = ScopedHostLines::new(&[irq], &[]);
        test_host::allow_line(irq);
        let bridge = bridge_with_sources(&[source], InterruptTriggerMode::LevelTriggered);
        let fixture = GuestPlicFixture::new(bridge.shared.vplic.clone(), source as usize);
        bridge.start().unwrap();
        let lease = test_lease(source);

        assert!(publish_physical_claim_from_irq(test_token_with_generation(lease, 1)).is_ok());
        bridge.drain_ingress_for_test();
        assert!(has_delivered_claim(&bridge.bindings[0]));
        assert_eq!(fixture.claim(), source as usize);
        let completion = fixture.complete().expect("claimed source EOI");

        // Before the old EOI reaches the bridge, the completed level source
        // must be neither pending nor claimable by another context.
        assert!(!bridge.shared.vplic.is_pending(source as usize).unwrap());
        assert_eq!(fixture.claim(), 0);

        bridge.complete_source(completion.source());
        assert!(publish_physical_claim_from_irq(test_token_with_generation(lease, 2)).is_ok());
        bridge.drain_ingress_for_test();
        assert_eq!(fixture.claim(), source as usize);
        let successor = fixture
            .complete()
            .expect("successor token must be claimable and complete");
        bridge.complete_source(successor.source());
        let line = test_host::line(irq);
        assert_eq!(line.complete_calls, 2);
        assert_eq!(line.ack_calls, 2);
        assert!(!bridge.shared.vplic.is_pending(source as usize).unwrap());
        bridge.stop().unwrap();
    }

    fn test_lease(hwirq: u32) -> HostPlicBinding {
        HostPlicBinding::new(test_irq(hwirq))
    }

    fn test_token_with_generation(lease: HostPlicBinding, generation: u64) -> RiscvPlicClaimToken {
        RiscvPlicClaimToken::new(lease, generation)
    }

    fn test_token(lease: HostPlicBinding) -> RiscvPlicClaimToken {
        test_token_with_generation(lease, 1)
    }
}
