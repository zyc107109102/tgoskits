//! Deferred physical PLIC claims backing guest-owned vPLIC sources.

use std::{
    boxed::Box,
    hint::spin_loop,
    ptr,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicUsize, Ordering},
    },
    vec::Vec,
};

use ax_plat::irq::riscv64_hv::{HostPlicBinding, RiscvPlicClaimToken};
use axvm_types::InterruptTriggerMode;
use riscv_vplic::{PLIC_NUM_SOURCES, VPlicGlobal};

use super::RunKickBinding;
use crate::{
    AxVmError, AxVmResult, ThreadHandle, ax_err, host::task::IrqNotification, sync::MutexExt,
};

const PHYSICAL_IRQ_WORKER_STACK_SIZE: usize = 0x20_000;
const CLAIM_IDLE: u8 = 0;
const CLAIM_INGRESS: u8 = 1;
const CLAIM_ACTIVE: u8 = 2;

static PHYSICAL_PLIC_ROUTES: [PhysicalRouteSlot; PLIC_NUM_SOURCES] =
    [const { PhysicalRouteSlot::new() }; PLIC_NUM_SOURCES];

/// Offers one host claim token to the bridge registered for its host line.
///
/// The dynamic platform calls this from hard-IRQ context. A missing route, a
/// mismatched binding or an occupied claim slot returns the original token so
/// the platform keeps and completes its own claim.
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
    route.binding.publish_from_irq(token)
}

pub(super) struct PhysicalIrqBridge {
    shared: Arc<PhysicalBridgeShared>,
    bindings: Box<[Arc<PhysicalSourceBinding>]>,
    registrations: Mutex<Vec<PhysicalRouteRegistration>>,
    worker: Mutex<Option<ThreadHandle>>,
    running: AtomicBool,
    stopping: AtomicBool,
    stopped: AtomicBool,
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
                accepting: AtomicBool::new(false),
                claim_state: AtomicU8::new(CLAIM_IDLE),
                host_hwirq: AtomicUsize::new(0),
                host: Mutex::new(None),
                token: Mutex::new(None),
                completion: Mutex::new(()),
            }));
        }
        Ok(Arc::new(Self {
            shared,
            bindings: bindings.into_boxed_slice(),
            registrations: Mutex::new(Vec::new()),
            worker: Mutex::new(None),
            running: AtomicBool::new(false),
            stopping: AtomicBool::new(false),
            stopped: AtomicBool::new(false),
        }))
    }

    pub(super) fn start(self: &Arc<Self>) -> AxVmResult {
        if self.stopped.load(Ordering::Acquire) {
            return Err(AxVmError::invalid_input(
                "start RISC-V physical IRQ bridge",
                "the bridge was already stopped",
            ));
        }
        if self.running.load(Ordering::Acquire) {
            return Ok(());
        }
        if self.stopping.load(Ordering::Acquire) {
            return Err(AxVmError::resource_conflict(
                "RISC-V physical IRQ bridge",
                "start conflicts with an in-progress stop",
            ));
        }
        self.start_worker()?;
        if let Err(error) = self.install_and_activate_routes() {
            return match self.rollback_start() {
                Ok(()) => Err(error),
                Err(rollback) => Err(AxVmError::lifecycle_rollback(
                    "start RISC-V physical IRQ bridge",
                    error,
                    rollback,
                )),
            };
        }
        self.running.store(true, Ordering::Release);
        Ok(())
    }

    pub(super) fn stop(&self) -> AxVmResult {
        if self.stopped.load(Ordering::Acquire) {
            return Ok(());
        }
        // A bridge that never reached `Running`, or whose `start` rolled back
        // only partially, may still own registered slots or outstanding
        // claims. `stop_once` is therefore still run: it is a no-op for a
        // bridge with no routes, and otherwise retires the partial state.
        if self.stopping.swap(true, Ordering::AcqRel) {
            return Err(AxVmError::resource_conflict(
                "RISC-V physical IRQ bridge",
                "stop is already in progress",
            ));
        }
        let result = self.stop_once();
        self.stopping.store(false, Ordering::Release);
        if result.is_ok() {
            self.stopped.store(true, Ordering::Release);
            self.running.store(false, Ordering::Release);
        }
        result
    }

    /// Runs the retirement steps; `Stopped` is published only when every step
    /// succeeded, so a failed stop stays retryable instead of reporting a
    /// second call as a successful no-op.
    fn stop_once(&self) -> AxVmResult {
        for binding in &self.bindings {
            binding.accepting.store(false, Ordering::Release);
        }

        let mut first_error = None;
        for binding in &self.bindings {
            let Some(host) = *binding.host.lock_unpoisoned() else {
                continue;
            };
            if let Err(error) = ax_plat::irq::riscv64_hv::deactivate_guest_plic_irq(host)
                && first_error.is_none()
            {
                first_error = Some(AxVmError::interrupt(
                    "deactivate RISC-V guest PLIC source",
                    std::format!("{error:?}"),
                ));
            }
        }
        // New ingress is rejected above and the physical source is masked, so
        // the worker can be joined before outstanding claims are drained.
        if let Err(error) = self.stop_worker() {
            // The worker may still be running; do not race it with the claim
            // drain. Keep routes, tokens and generations for a retry.
            return Err(first_error.unwrap_or(error));
        }
        if let Err(error) = self.release_outstanding_claims()
            && first_error.is_none()
        {
            first_error = Some(error);
        }
        if let Some(error) = first_error {
            // A failed stop keeps the route and claim state reachable so the
            // management owner can retry instead of seeing a successful no-op.
            return Err(error);
        }
        self.registrations.lock_unpoisoned().clear();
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
        // Guest completion and VM teardown both replace the same single claim;
        // one gate prevents them from taking the token twice or leaving it
        // behind after `Stopped` is published.
        let _gate = binding.completion.lock_unpoisoned();
        if binding.claim_state.load(Ordering::Acquire) != CLAIM_ACTIVE {
            return;
        }
        let Some(token) = binding.take_token() else {
            // Completing the host claim requires the token the platform issued
            // for it. Without one the active state is kept so teardown can
            // still drain the claim instead of silently dropping it.
            warn!(
                "VM[{}] cannot complete physical PLIC source {source} without its host claim token",
                self.shared.vm_id
            );
            return;
        };
        binding.lower_virtual_input();
        match ax_plat::irq::riscv64_hv::complete_guest_plic_claim(token) {
            Ok(()) => binding.claim_state.store(CLAIM_IDLE, Ordering::Release),
            Err(failure) => {
                // Keep the token and the active state: the completion owner is
                // still the platform slot, so VM teardown can retry instead of
                // observing a successful no-op after a failed stop.
                let (token, error) = failure.into_parts();
                binding.restore_token(token);
                warn!(
                    "VM[{}] failed to complete the host claim of physical PLIC source {source}: \
                     {error:?}",
                    self.shared.vm_id
                );
            }
        }
    }

    fn start_worker(self: &Arc<Self>) -> AxVmResult {
        self.shared.stopping.store(false, Ordering::Release);
        let bridge = self.clone();
        let worker = {
            // SAFETY: no OS extension or affinity capability is transferred;
            // the worker closure and bridge reference move exactly once.
            crate::host::task::builder(std::format!("VM[{}]-plic-physical", self.shared.vm_id))
                .stack_size(PHYSICAL_IRQ_WORKER_STACK_SIZE)
                .spawn(move || bridge.run_worker())
        }
        .map_err(|error| AxVmError::host("start RISC-V physical IRQ worker", error))?;
        *self.worker.lock_unpoisoned() = Some(worker);
        Ok(())
    }

    fn install_and_activate_routes(&self) -> AxVmResult {
        // Resolve and register every host slot before any physical source is
        // enabled, so an early edge cannot arrive without a binding.
        for binding in &self.bindings {
            let irq =
                ax_plat::irq::riscv64_hv::resolve_guest_plic_source(binding.guest_source as u32)
                    .map_err(|error| {
                        AxVmError::interrupt(
                            "resolve RISC-V guest PLIC source",
                            std::format!("{error:?}"),
                        )
                    })?;
            let lease =
                ax_plat::irq::riscv64_hv::register_guest_plic_irq(irq).map_err(|error| {
                    AxVmError::interrupt(
                        "register RISC-V guest PLIC source",
                        std::format!("{error:?}"),
                    )
                })?;
            binding
                .host_hwirq
                .store(irq.hwirq.0 as usize, Ordering::Release);
            *binding.host.lock_unpoisoned() = Some(lease);
        }

        {
            let mut registrations = self.registrations.lock_unpoisoned();
            for binding in &self.bindings {
                registrations.push(PhysicalRouteRegistration::install(binding)?);
            }
        }

        for binding in &self.bindings {
            let Some(host) = *binding.host.lock_unpoisoned() else {
                return Err(AxVmError::interrupt(
                    "activate RISC-V guest PLIC source",
                    "host slot was not registered",
                ));
            };
            binding.accepting.store(true, Ordering::Release);
            if let Err(error) =
                ax_plat::irq::riscv64_hv::activate_guest_plic_irq(host, binding.target_cpu)
            {
                binding.accepting.store(false, Ordering::Release);
                return Err(AxVmError::interrupt(
                    "activate RISC-V guest PLIC source",
                    std::format!("{error:?}"),
                ));
            }
        }
        Ok(())
    }

    fn rollback_start(&self) -> AxVmResult {
        let mut first_error = None;
        for binding in &self.bindings {
            binding.accepting.store(false, Ordering::Release);
            let Some(host) = *binding.host.lock_unpoisoned() else {
                continue;
            };
            if let Err(error) = ax_plat::irq::riscv64_hv::deactivate_guest_plic_irq(host)
                && first_error.is_none()
            {
                first_error = Some(AxVmError::interrupt(
                    "deactivate RISC-V guest PLIC source during start rollback",
                    std::format!("{error:?}"),
                ));
            }
        }
        // Keep the routes installed until the worker is joined and every claim
        // is drained. A failed rollback must remain retryable through the same
        // registration instead of leaving an enabled source with no route.
        if let Err(error) = self.stop_worker() {
            return Err(first_error.unwrap_or(error));
        }
        if let Err(error) = self.release_outstanding_claims()
            && first_error.is_none()
        {
            first_error = Some(error);
        }
        if let Some(error) = first_error {
            return Err(error);
        }
        self.registrations.lock_unpoisoned().clear();
        Ok(())
    }

    fn stop_worker(&self) -> AxVmResult {
        self.shared.stopping.store(true, Ordering::Release);
        self.shared.notify.notify();
        let worker = self.worker.lock_unpoisoned().take();
        worker
            .map_or(Ok(0), |worker| worker.join())
            .map(|_exit_code| ())
            .map_err(|error| AxVmError::host("join RISC-V physical IRQ worker", error))
    }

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
    /// number never identifies a host claim. Claims that were never published
    /// (for example because the ingress refused the token) are completed by
    /// the platform in the interrupt path and are not visible here.
    fn release_outstanding_claims(&self) -> AxVmResult {
        let mut first_error = None;
        for binding in &self.bindings {
            let _gate = binding.completion.lock_unpoisoned();
            let previous = binding.claim_state.swap(CLAIM_IDLE, Ordering::AcqRel);
            let Some(token) = binding.take_token() else {
                if previous != CLAIM_IDLE {
                    // An active claim without its token cannot be completed or
                    // cleared safely. Keep the active state so a retry does not
                    // turn this into a silent success.
                    binding.claim_state.store(CLAIM_ACTIVE, Ordering::Release);
                    if first_error.is_none() {
                        first_error = Some(AxVmError::interrupt(
                            "drain RISC-V guest PLIC claim",
                            std::format!(
                                "active physical PLIC source {} has no completion token",
                                binding.guest_source
                            ),
                        ));
                    }
                }
                continue;
            };
            if previous != CLAIM_IDLE
                && let Err(error) = binding.clear_virtual_input()
            {
                // Keep both the claim state and the token so the retried stop
                // clears the same virtual input and completes the same host
                // claim instead of losing the failed operation's state.
                binding.restore_token(token);
                binding.claim_state.store(CLAIM_ACTIVE, Ordering::Release);
                if first_error.is_none() {
                    first_error = Some(error);
                }
                continue;
            }
            if let Err(failure) = ax_plat::irq::riscv64_hv::complete_guest_plic_claim(token) {
                // Keep the token so a retried stop drains the same claim. The
                // stop must fail instead of publishing `Stopped` with an
                // untracked claim.
                let (token, error) = failure.into_parts();
                binding.restore_token(token);
                // The host claim still exists, so the binding must stay active:
                // a guest EOI or a retried drain can look for the same token.
                binding.claim_state.store(CLAIM_ACTIVE, Ordering::Release);
                if first_error.is_none() {
                    first_error = Some(AxVmError::interrupt(
                        "drain RISC-V guest PLIC claim",
                        std::format!("physical PLIC source {}: {error:?}", binding.guest_source),
                    ));
                }
                warn!(
                    "VM[{}] failed to drain the host claim of physical PLIC source {}: {error:?}",
                    self.shared.vm_id, binding.guest_source
                );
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
        if self.running.load(Ordering::Acquire) {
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
    accepting: AtomicBool,
    claim_state: AtomicU8,
    /// Host hardware line, written before the route is published.
    host_hwirq: AtomicUsize,
    /// Platform-issued host slot lease, set during `start`.
    host: Mutex<Option<HostPlicBinding>>,
    /// Completion token of the claim the platform currently holds.
    token: Mutex<Option<RiscvPlicClaimToken>>,
    /// Serializes guest completion against VM teardown for this binding.
    completion: Mutex<()>,
}

impl PhysicalSourceBinding {
    /// Accepts one host claim token into this binding.
    ///
    /// Runs in hard-IRQ context: the token lock is only tried, never waited
    /// for, and the ingress state transition is a single compare-exchange.
    fn publish_from_irq(&self, token: RiscvPlicClaimToken) -> Result<(), RiscvPlicClaimToken> {
        // Serialize publication against guest completion and teardown. The
        // stop path holds this gate while draining, so a claim that arrives
        // during drain is refused and completed by the platform instead of
        // being stored after `Stopped` was published. The acceptance flag is
        // re-read under the gate: a stop that cleared it must not be bypassed
        // by a decision taken before the gate was acquired.
        let Ok(_completion) = self.completion.try_lock() else {
            return Err(token);
        };
        if !self.accepting.load(Ordering::Acquire) {
            return Err(token);
        }
        let Ok(host) = self.host.try_lock() else {
            return Err(token);
        };
        let expected = *host;
        drop(host);
        if expected != Some(token.binding()) {
            return Err(token);
        }
        let Ok(mut slot) = self.token.try_lock() else {
            return Err(token);
        };
        if slot.is_some()
            || self
                .claim_state
                .compare_exchange(
                    CLAIM_IDLE,
                    CLAIM_INGRESS,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_err()
        {
            return Err(token);
        }
        *slot = Some(token);
        drop(slot);
        self.shared.notify.notify();
        Ok(())
    }

    fn take_token(&self) -> Option<RiscvPlicClaimToken> {
        self.token.lock_unpoisoned().take()
    }

    /// Returns a token whose completion failed to this binding.
    ///
    /// Callers hold the completion gate, which also excludes hard-IRQ
    /// publication, so the slot cannot be occupied by a newer claim.
    fn restore_token(&self, token: RiscvPlicClaimToken) {
        let mut slot = self.token.lock_unpoisoned();
        debug_assert!(slot.is_none());
        *slot = Some(token);
    }

    fn drain_ingress(&self) {
        let _gate = self.completion.lock_unpoisoned();
        if self
            .claim_state
            .compare_exchange(
                CLAIM_INGRESS,
                CLAIM_ACTIVE,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_err()
        {
            return;
        }
        let inject_result = match self.trigger {
            InterruptTriggerMode::EdgeTriggered => self.shared.vplic.set_pending(self.guest_source),
            InterruptTriggerMode::LevelTriggered => self
                .shared
                .vplic
                .set_irq_line_level(self.guest_source, true)
                .map(|_| ()),
        };
        if let Err(error) = inject_result {
            self.claim_state.store(CLAIM_IDLE, Ordering::Release);
            if let Some(token) = self.take_token() {
                match ax_plat::irq::riscv64_hv::complete_guest_plic_claim(token) {
                    Ok(()) => {}
                    Err(failure) => {
                        // The claim still belongs to the platform slot. Keep
                        // the token so a later stop can drain it.
                        let (token, completion_error) = failure.into_parts();
                        self.restore_token(token);
                        warn!(
                            "VM[{}] failed to complete physical PLIC source {} after a vPLIC \
                             injection failure: {completion_error:?}",
                            self.shared.vm_id, self.guest_source
                        );
                    }
                }
            }
            warn!(
                "VM[{}] failed to publish physical PLIC source {} into vPLIC: {error}",
                self.shared.vm_id, self.guest_source
            );
            return;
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

    fn clear_virtual_input(&self) -> AxVmResult {
        let result = match self.trigger {
            InterruptTriggerMode::EdgeTriggered => {
                self.shared.vplic.clear_pending(self.guest_source)
            }
            InterruptTriggerMode::LevelTriggered => self
                .shared
                .vplic
                .set_irq_line_level(self.guest_source, false)
                .map(|_| ()),
        };
        result.map_err(|error| {
            AxVmError::interrupt(
                "clear virtual PLIC input during teardown",
                std::format!("physical source {}: {error}", self.guest_source),
            )
        })
    }
}

struct PhysicalRouteSlot {
    binding: AtomicPtr<PhysicalSourceBinding>,
    readers: AtomicUsize,
}

impl PhysicalRouteSlot {
    const fn new() -> Self {
        Self {
            binding: AtomicPtr::new(ptr::null_mut()),
            readers: AtomicUsize::new(0),
        }
    }

    /// Borrows the published binding while keeping its route-owned reference
    /// alive.
    fn read(&self) -> Option<RouteReadGuard<'_>> {
        self.readers.fetch_add(1, Ordering::Acquire);
        let binding = self.binding.load(Ordering::Acquire);
        if binding.is_null() {
            self.readers.fetch_sub(1, Ordering::Release);
            return None;
        }
        // SAFETY: route removal first clears `binding`, then waits for this
        // reader count to reach zero before dropping the route-owned Arc.
        Some(RouteReadGuard {
            slot: self,
            binding: unsafe { &*binding },
        })
    }
}

struct RouteReadGuard<'a> {
    slot: &'a PhysicalRouteSlot,
    binding: &'a PhysicalSourceBinding,
}

impl Drop for RouteReadGuard<'_> {
    fn drop(&mut self) {
        self.slot.readers.fetch_sub(1, Ordering::Release);
    }
}

struct PhysicalRouteRegistration {
    host_hwirq: usize,
    binding: usize,
}

impl PhysicalRouteRegistration {
    fn install(binding: &Arc<PhysicalSourceBinding>) -> AxVmResult<Self> {
        let host_hwirq = binding.host_hwirq.load(Ordering::Acquire);
        if host_hwirq == 0 || host_hwirq >= PLIC_NUM_SOURCES {
            return Err(AxVmError::invalid_input(
                "install RISC-V physical PLIC route",
                std::format!("host line {host_hwirq} is outside the PLIC source range"),
            ));
        }
        let raw = Arc::into_raw(binding.clone()) as *mut PhysicalSourceBinding;
        if PHYSICAL_PLIC_ROUTES[host_hwirq]
            .binding
            .compare_exchange(ptr::null_mut(), raw, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            // SAFETY: this raw pointer came from `Arc::into_raw` above and was
            // not published because the compare-exchange failed.
            drop(unsafe { Arc::from_raw(raw) });
            return Err(AxVmError::resource_conflict(
                "RISC-V physical PLIC route",
                std::format!("host line {host_hwirq} is already assigned to another VM"),
            ));
        }
        Ok(Self {
            host_hwirq,
            binding: raw as usize,
        })
    }
}

impl Drop for PhysicalRouteRegistration {
    fn drop(&mut self) {
        let route = &PHYSICAL_PLIC_ROUTES[self.host_hwirq];
        let expected = self.binding as *mut PhysicalSourceBinding;
        if route
            .binding
            .compare_exchange(
                expected,
                ptr::null_mut(),
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_err()
        {
            warn!(
                "RISC-V physical PLIC route {} changed before its owner released it",
                self.host_hwirq
            );
            return;
        }
        while route.readers.load(Ordering::Acquire) != 0 {
            spin_loop();
        }
        // SAFETY: installation transferred exactly one strong reference into
        // this route. The pointer is now unpublished and all readers exited.
        drop(unsafe { Arc::from_raw(expected) });
    }
}

#[cfg(test)]
mod tests {
    use axvm_types::GuestPhysAddr;

    use super::*;

    fn bridge(trigger: InterruptTriggerMode) -> Arc<PhysicalIrqBridge> {
        let vplic = Arc::new(
            VPlicGlobal::new(GuestPhysAddr::from(0x0c00_0000), Some(0x60_0000), 2).unwrap(),
        );
        PhysicalIrqBridge::new(
            7,
            vplic,
            Arc::new(RunKickBinding::new()),
            1,
            &[crate::config::PassthroughInterrupt { source: 8, trigger }],
            0,
        )
        .unwrap()
    }

    #[test]
    fn hard_irq_publication_only_sets_preallocated_ingress_state() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        let lease = test_lease(8);
        *binding.host.lock_unpoisoned() = Some(lease);
        binding.accepting.store(true, Ordering::Release);

        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        assert!(!bridge.shared.vplic.is_pending(8).unwrap());
        assert_eq!(binding.claim_state.load(Ordering::Acquire), CLAIM_INGRESS);

        // The binding owns one claim at a time: a second token is refused and
        // returned to the platform.
        assert!(binding.publish_from_irq(test_token(lease)).is_err());

        bridge.drain_ingress_for_test();
        assert!(bridge.shared.vplic.is_pending(8).unwrap());
        assert_eq!(binding.claim_state.load(Ordering::Acquire), CLAIM_ACTIVE);
    }

    #[test]
    fn stop_after_partial_start_does_not_report_success() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        // Simulate a start that registered the host slot but never reached
        // `running = true` because a later step failed.
        *binding.host.lock_unpoisoned() = Some(test_lease(8));

        assert!(bridge.stop().is_err());
        assert!(!bridge.stopped.load(Ordering::Acquire));
    }

    #[test]
    fn failed_completion_keeps_the_token_for_a_retried_stop() {
        let bridge = bridge(InterruptTriggerMode::EdgeTriggered);
        let binding = &bridge.bindings[0];
        let lease = test_lease(8);
        *binding.host.lock_unpoisoned() = Some(lease);
        binding.accepting.store(true, Ordering::Release);
        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
        bridge.drain_ingress_for_test();
        assert_eq!(binding.claim_state.load(Ordering::Acquire), CLAIM_ACTIVE);

        // The test platform interface rejects completion, so guest EOI must
        // keep the token and the active state instead of dropping the only
        // completion owner.
        bridge.complete_source(8);
        assert_eq!(binding.claim_state.load(Ordering::Acquire), CLAIM_ACTIVE);
        assert!(binding.token.lock_unpoisoned().is_some());

        // A drain attempt fails too, but the token remains for a later stop;
        // the failed drain must not look like a successful retirement.
        assert!(bridge.release_outstanding_claims().is_err());
        assert!(binding.token.lock_unpoisoned().is_some());

        // The management owner retries the whole stop: completion still fails,
        // so the retry must report an error again instead of turning the failed
        // first attempt into a successful no-op.
        assert!(bridge.stop().is_err());
        assert!(!bridge.stopped.load(Ordering::Acquire));
        assert_eq!(binding.claim_state.load(Ordering::Acquire), CLAIM_ACTIVE);
        assert!(binding.token.lock_unpoisoned().is_some());
    }

    #[test]
    fn route_publication_requires_a_matching_host_lease() {
        let bridge = bridge(InterruptTriggerMode::LevelTriggered);
        let binding = &bridge.bindings[0];
        binding.accepting.store(true, Ordering::Release);

        // No host lease yet: the claim stays with the platform.
        assert!(binding.publish_from_irq(test_token(test_lease(8))).is_err());

        let lease = test_lease(8);
        *binding.host.lock_unpoisoned() = Some(lease);
        let other = test_lease(9);
        assert!(binding.publish_from_irq(test_token(other)).is_err());
        assert!(binding.publish_from_irq(test_token(lease)).is_ok());
    }

    #[test]
    fn route_slot_waits_for_readers_and_releases_the_exact_binding() {
        let bridge = bridge(InterruptTriggerMode::LevelTriggered);
        let binding = bridge.bindings[0].clone();
        binding.host_hwirq.store(8, Ordering::Release);
        let registration = PhysicalRouteRegistration::install(&binding).unwrap();

        assert!(PHYSICAL_PLIC_ROUTES[8].read().is_some());
        drop(registration);
        assert!(PHYSICAL_PLIC_ROUTES[8].read().is_none());
    }

    #[test]
    fn failed_start_rollback_keeps_the_installed_route_for_retry() {
        let bridge = bridge(InterruptTriggerMode::LevelTriggered);
        let binding = bridge.bindings[0].clone();
        *binding.host.lock_unpoisoned() = Some(test_lease(8));
        binding.host_hwirq.store(11, Ordering::Release);
        let registration = PhysicalRouteRegistration::install(&binding).unwrap();
        bridge.registrations.lock_unpoisoned().push(registration);

        // The test platform interface rejects deactivation, so the rollback
        // cannot finish. The route must stay published: clearing it first would
        // leave an enabled physical source whose IRQ can no longer find the
        // binding, turning every retry into a successful-looking no-op.
        assert!(bridge.rollback_start().is_err());
        assert!(PHYSICAL_PLIC_ROUTES[11].read().is_some());

        bridge.registrations.lock_unpoisoned().clear();
        assert!(PHYSICAL_PLIC_ROUTES[11].read().is_none());
    }

    fn test_lease(hwirq: u32) -> HostPlicBinding {
        HostPlicBinding::new(
            ax_plat::irq::IrqId::new(ax_plat::irq::IrqDomainId(2), ax_plat::irq::HwIrq(hwirq)),
            hwirq as u16,
            1,
        )
    }

    fn test_token(lease: HostPlicBinding) -> RiscvPlicClaimToken {
        RiscvPlicClaimToken::new(lease, 1)
    }
}
