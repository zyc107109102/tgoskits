use std::{
    sync::{
        Arc, Barrier, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc,
    },
    thread,
    time::Duration,
};

use irq_framework::{
    AutoEnable, CpuId, CpuMask, HwIrq, IrqAffinity, IrqDomainId, IrqError, IrqErrorKind,
    IrqExecution, IrqId, IrqLineState, IrqOps, IrqOrigin, IrqPlacement, IrqRequest, IrqReturn,
    IrqScope, Registry, ShareMode,
};

const TEST_DOMAIN: IrqDomainId = IrqDomainId(1);
const TEST_DOMAIN_A: IrqDomainId = IrqDomainId(2);
const TEST_DOMAIN_B: IrqDomainId = IrqDomainId(3);

fn domain_irq(domain: IrqDomainId, hwirq: u32) -> IrqId {
    IrqId::new(domain, HwIrq(hwirq))
}

fn raw_irq(irq: IrqId) -> usize {
    irq.hwirq.0 as usize
}

fn irq(raw: usize) -> IrqId {
    let hwirq = u32::try_from(raw).expect("test IRQ number exceeds hwirq width");
    domain_irq(TEST_DOMAIN, hwirq)
}

fn count_request(counter: &AtomicUsize) -> IrqRequest {
    let counter = counter as *const AtomicUsize as usize;
    IrqRequest::new(move |ctx| {
        assert!(ctx.irq.hwirq.0 > 0);
        let counter = unsafe { &*(counter as *const AtomicUsize) };
        counter.fetch_add(1, Ordering::SeqCst);
        IrqReturn::Handled
    })
}

fn wake_request(counter: &AtomicUsize) -> IrqRequest {
    let counter = counter as *const AtomicUsize as usize;
    IrqRequest::new(move |_| {
        let counter = unsafe { &*(counter as *const AtomicUsize) };
        counter.fetch_add(1, Ordering::SeqCst);
        IrqReturn::Wake
    })
}

#[derive(Clone, Default)]
struct MockOps {
    inner: Arc<MockInner>,
}

#[derive(Default)]
struct MockInner {
    current_cpu: AtomicUsize,
    in_irq: AtomicBool,
    unsupported_status: AtomicBool,
    cpu_count: usize,
    online: Mutex<Vec<bool>>,
    reachable: Mutex<Vec<(usize, CpuMask)>>,
    line_enabled: Mutex<Vec<(usize, Option<usize>, bool)>>,
    affinity_targets: Mutex<Vec<(usize, IrqAffinity)>>,
    calls: Mutex<Vec<OpCall>>,
    fail_set_enabled: Mutex<Vec<(usize, Option<usize>, bool, IrqError)>>,
    fail_next_set_enabled: Mutex<Vec<(usize, Option<usize>, bool, IrqError)>>,
    fail_set_enabled_after_write: Mutex<Vec<(usize, Option<usize>, bool, IrqError)>>,
    fail_set_affinity: AtomicBool,
    fail_next_set_affinity: Mutex<Vec<(usize, IrqAffinity)>>,
    fail_reachable_cpus: AtomicBool,
    fail_line_state: AtomicBool,
    unsupported_line_state: AtomicBool,
    gates: Mutex<Vec<OpGate>>,
    relax_probe: Mutex<Option<mpsc::Sender<TestWake>>>,
    remote_calls: AtomicUsize,
}

#[derive(Debug)]
enum TestWake {
    Relax,
    Done(Result<(), IrqError>),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum OpGateKind {
    SetEnabled {
        irq: usize,
        cpu: Option<usize>,
        enabled: bool,
    },
}

struct OpGate {
    op: OpGateKind,
    entered: Arc<Barrier>,
    release: Arc<Barrier>,
}

struct Gate {
    entered: Arc<Barrier>,
    release: Arc<Barrier>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum OpCall {
    SetEnabled {
        irq: usize,
        cpu: Option<usize>,
        enabled: bool,
    },
    SetAffinity {
        irq: usize,
        affinity: IrqAffinity,
    },
    IsEnabled {
        irq: usize,
        cpu: Option<usize>,
    },
    IsPending {
        irq: usize,
        cpu: Option<usize>,
    },
    IsInService {
        irq: usize,
        cpu: Option<usize>,
    },
    ReachableCpus {
        irq: usize,
    },
    LineState {
        irq: usize,
    },
}

impl MockOps {
    fn with_cpus(count: usize) -> Self {
        Self {
            inner: Arc::new(MockInner {
                cpu_count: count,
                online: Mutex::new(vec![true; count]),
                ..MockInner::default()
            }),
        }
    }

    fn set_current_cpu(&self, cpu: usize) {
        self.inner.current_cpu.store(cpu, Ordering::SeqCst);
    }

    fn set_online(&self, cpu: usize, online: bool) {
        self.inner.online.lock().unwrap()[cpu] = online;
    }

    fn set_in_irq(&self, in_irq: bool) {
        self.inner.in_irq.store(in_irq, Ordering::SeqCst);
    }

    fn set_unsupported_status(&self, unsupported: bool) {
        self.inner
            .unsupported_status
            .store(unsupported, Ordering::SeqCst);
    }

    fn fail_set_enabled(&self, irq: usize, cpu: Option<usize>, enabled: bool) {
        self.fail_set_enabled_with(irq, cpu, enabled, IrqError::Controller);
    }

    fn fail_set_enabled_with(
        &self,
        irq: usize,
        cpu: Option<usize>,
        enabled: bool,
        error: IrqError,
    ) {
        self.inner
            .fail_set_enabled
            .lock()
            .unwrap()
            .push((irq, cpu, enabled, error));
    }

    fn fail_next_set_enabled(&self, irq: usize, cpu: Option<usize>, enabled: bool) {
        self.fail_next_set_enabled_with(irq, cpu, enabled, IrqError::Controller);
    }

    fn fail_next_set_enabled_with(
        &self,
        irq: usize,
        cpu: Option<usize>,
        enabled: bool,
        error: IrqError,
    ) {
        self.inner
            .fail_next_set_enabled
            .lock()
            .unwrap()
            .push((irq, cpu, enabled, error));
    }

    fn fail_set_enabled_after_write_with(
        &self,
        irq: usize,
        cpu: Option<usize>,
        enabled: bool,
        error: IrqError,
    ) {
        self.inner
            .fail_set_enabled_after_write
            .lock()
            .unwrap()
            .push((irq, cpu, enabled, error));
    }

    fn fail_set_affinity(&self) {
        self.inner.fail_set_affinity.store(true, Ordering::SeqCst);
    }

    fn fail_next_set_affinity(&self, irq: usize, affinity: IrqAffinity) {
        self.inner
            .fail_next_set_affinity
            .lock()
            .unwrap()
            .push((irq, affinity));
    }

    fn fail_reachable_cpus(&self, fail: bool) {
        self.inner.fail_reachable_cpus.store(fail, Ordering::SeqCst);
    }

    fn fail_line_state(&self, fail: bool) {
        self.inner.fail_line_state.store(fail, Ordering::SeqCst);
    }

    fn set_line_state_unsupported(&self, unsupported: bool) {
        self.inner
            .unsupported_line_state
            .store(unsupported, Ordering::SeqCst);
    }

    fn set_reachable(&self, irq: usize, mask: CpuMask) {
        let mut reachable = self.inner.reachable.lock().unwrap();
        if let Some((_, entry)) = reachable
            .iter_mut()
            .find(|(entry_irq, _)| *entry_irq == irq)
        {
            *entry = mask;
        } else {
            reachable.push((irq, mask));
        }
    }

    fn reachable_mask(&self, irq: usize) -> CpuMask {
        self.inner
            .reachable
            .lock()
            .unwrap()
            .iter()
            .find(|(entry_irq, _)| *entry_irq == irq)
            .map(|(_, mask)| *mask)
            .unwrap_or_else(|| CpuMask::first_n(self.inner.cpu_count))
    }

    fn gate_set_enabled(&self, irq: usize, cpu: Option<usize>, enabled: bool) -> Gate {
        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        self.inner.gates.lock().unwrap().push(OpGate {
            op: OpGateKind::SetEnabled { irq, cpu, enabled },
            entered: entered.clone(),
            release: release.clone(),
        });
        Gate { entered, release }
    }

    fn take_gate(&self, op: OpGateKind) -> Option<Gate> {
        let mut gates = self.inner.gates.lock().unwrap();
        let index = gates.iter().position(|gate| gate.op == op)?;
        let gate = gates.remove(index);
        Some(Gate {
            entered: gate.entered,
            release: gate.release,
        })
    }

    fn set_target_affinity(&self, irq: usize, affinity: IrqAffinity) {
        let mut targets = self.inner.affinity_targets.lock().unwrap();
        if let Some((_, target)) = targets.iter_mut().find(|(entry_irq, _)| *entry_irq == irq) {
            *target = affinity;
        } else {
            targets.push((irq, affinity));
        }
    }

    fn target_affinity(&self, irq: usize) -> Option<IrqAffinity> {
        self.inner
            .affinity_targets
            .lock()
            .unwrap()
            .iter()
            .find(|(entry_irq, _)| *entry_irq == irq)
            .map(|(_, affinity)| *affinity)
    }

    fn write_calls(&self) -> Vec<OpCall> {
        self.calls()
            .into_iter()
            .filter(|call| matches!(call, OpCall::SetEnabled { .. } | OpCall::SetAffinity { .. }))
            .collect()
    }

    fn set_line_enabled(&self, irq: usize, cpu: Option<usize>, enabled: bool) {
        let mut states = self.inner.line_enabled.lock().unwrap();
        if let Some((_, _, state)) = states
            .iter_mut()
            .find(|(entry_irq, entry_cpu, _)| *entry_irq == irq && *entry_cpu == cpu)
        {
            *state = enabled;
        } else {
            states.push((irq, cpu, enabled));
        }
    }

    fn hardware_line_enabled(&self, irq: usize, cpu: Option<usize>) -> bool {
        self.inner
            .line_enabled
            .lock()
            .unwrap()
            .iter()
            .find(|(entry_irq, entry_cpu, _)| *entry_irq == irq && *entry_cpu == cpu)
            .map(|(_, _, enabled)| *enabled)
            .unwrap_or(true)
    }

    fn calls(&self) -> Vec<OpCall> {
        self.inner.calls.lock().unwrap().clone()
    }

    fn clear_calls(&self) {
        self.inner.calls.lock().unwrap().clear();
    }

    fn set_relax_probe(&self, sender: mpsc::Sender<TestWake>) {
        *self.inner.relax_probe.lock().unwrap() = Some(sender);
    }

    fn set_line_state_from_calls(&self, irq: usize, cpu: Option<usize>, enabled: bool) {
        let mut states = self.inner.line_enabled.lock().unwrap();
        if let Some((_, _, state)) = states
            .iter_mut()
            .find(|(entry_irq, entry_cpu, _)| *entry_irq == irq && *entry_cpu == cpu)
        {
            *state = enabled;
        } else {
            states.push((irq, cpu, enabled));
        }
    }
}

impl IrqOps for MockOps {
    type LocalIrqState = ();

    fn current_cpu(&self) -> CpuId {
        CpuId(self.inner.current_cpu.load(Ordering::SeqCst))
    }

    fn cpu_online(&self, cpu: CpuId) -> bool {
        self.inner
            .online
            .lock()
            .unwrap()
            .get(cpu.0)
            .copied()
            .unwrap_or(false)
    }

    fn in_irq_context(&self) -> bool {
        self.inner.in_irq.load(Ordering::SeqCst)
    }

    fn local_irq_save(&self) -> Self::LocalIrqState {}

    fn local_irq_restore(&self, _state: Self::LocalIrqState) {}

    fn run_on_cpu_sync(
        &self,
        cpu: CpuId,
        f: unsafe fn(*mut ()),
        arg: *mut (),
    ) -> Result<(), IrqError> {
        self.inner.remote_calls.fetch_add(1, Ordering::SeqCst);
        let old = self.current_cpu();
        self.set_current_cpu(cpu.0);
        unsafe { f(arg) };
        self.set_current_cpu(old.0);
        Ok(())
    }

    fn set_enabled(&self, irq: IrqId, cpu: Option<CpuId>, enabled: bool) -> Result<(), IrqError> {
        let raw_irq = raw_irq(irq);
        let cpu = cpu.map(|cpu| cpu.0);
        self.inner.calls.lock().unwrap().push(OpCall::SetEnabled {
            irq: raw_irq,
            cpu,
            enabled,
        });
        if let Some(gate) = self.take_gate(OpGateKind::SetEnabled {
            irq: raw_irq,
            cpu,
            enabled,
        }) {
            gate.entered.wait();
            gate.release.wait();
        }
        let fail_once = {
            let mut failures = self.inner.fail_next_set_enabled.lock().unwrap();
            failures
                .iter()
                .position(|entry| (entry.0, entry.1, entry.2) == (raw_irq, cpu, enabled))
                .map(|index| failures.remove(index).3)
        };
        let persistent = self
            .inner
            .fail_set_enabled
            .lock()
            .unwrap()
            .iter()
            .find(|entry| (entry.0, entry.1, entry.2) == (raw_irq, cpu, enabled))
            .map(|entry| entry.3);
        if let Some(error) = fail_once.or(persistent) {
            return Err(error);
        }
        self.set_line_state_from_calls(raw_irq, cpu, enabled);
        let fail_after_write = {
            let mut failures = self.inner.fail_set_enabled_after_write.lock().unwrap();
            failures
                .iter()
                .position(|entry| (entry.0, entry.1, entry.2) == (raw_irq, cpu, enabled))
                .map(|index| failures.remove(index).3)
        };
        if let Some(error) = fail_after_write {
            return Err(error);
        }
        Ok(())
    }

    fn set_affinity(&self, irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner.calls.lock().unwrap().push(OpCall::SetAffinity {
            irq: raw_irq,
            affinity,
        });
        let fail_once = {
            let mut failures = self.inner.fail_next_set_affinity.lock().unwrap();
            if let Some(index) = failures
                .iter()
                .position(|entry| *entry == (raw_irq, affinity))
            {
                failures.remove(index);
                true
            } else {
                false
            }
        };
        if fail_once || self.inner.fail_set_affinity.load(Ordering::SeqCst) {
            return Err(IrqError::Controller);
        }
        self.set_target_affinity(raw_irq, affinity);
        Ok(())
    }

    fn reachable_cpus(&self, irq: IrqId) -> Result<CpuMask, IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner
            .calls
            .lock()
            .unwrap()
            .push(OpCall::ReachableCpus { irq: raw_irq });
        if self.inner.fail_reachable_cpus.load(Ordering::SeqCst) {
            return Err(IrqError::Controller);
        }
        Ok(self.reachable_mask(raw_irq))
    }

    fn line_state(&self, irq: IrqId) -> Result<IrqLineState, IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner
            .calls
            .lock()
            .unwrap()
            .push(OpCall::LineState { irq: raw_irq });
        if self.inner.fail_line_state.load(Ordering::SeqCst) {
            return Err(IrqError::Controller);
        }
        if self.inner.unsupported_line_state.load(Ordering::SeqCst) {
            return Err(IrqError::Unsupported);
        }
        Ok(IrqLineState {
            affinity: self.target_affinity(raw_irq).unwrap_or(IrqAffinity::Any),
            enabled: self.hardware_line_enabled(raw_irq, None),
        })
    }

    fn is_enabled(&self, irq: IrqId, cpu: Option<CpuId>) -> Result<bool, IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner.calls.lock().unwrap().push(OpCall::IsEnabled {
            irq: raw_irq,
            cpu: cpu.map(|cpu| cpu.0),
        });
        if self.inner.unsupported_status.load(Ordering::SeqCst) {
            return Err(IrqError::Unsupported);
        }
        Ok(self.hardware_line_enabled(raw_irq, cpu.map(|cpu| cpu.0)))
    }

    fn is_pending(&self, irq: IrqId, cpu: Option<CpuId>) -> Result<bool, IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner.calls.lock().unwrap().push(OpCall::IsPending {
            irq: raw_irq,
            cpu: cpu.map(|cpu| cpu.0),
        });
        if self.inner.unsupported_status.load(Ordering::SeqCst) {
            return Err(IrqError::Unsupported);
        }
        Ok(false)
    }

    fn is_in_service(&self, irq: IrqId, cpu: Option<CpuId>) -> Result<bool, IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner.calls.lock().unwrap().push(OpCall::IsInService {
            irq: raw_irq,
            cpu: cpu.map(|cpu| cpu.0),
        });
        if self.inner.unsupported_status.load(Ordering::SeqCst) {
            return Err(IrqError::Unsupported);
        }
        Ok(false)
    }

    fn relax(&self) {
        let probe = self.inner.relax_probe.lock().unwrap().take();
        if let Some(probe) = probe {
            let _ = probe.send(TestWake::Relax);
        }
        thread::yield_now();
    }
}

#[test]
fn request_restores_enabled_line_without_hal_enable() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry.request(irq(30), count_request(&counter)).unwrap();

    assert_eq!(
        ops.calls(),
        vec![
            OpCall::LineState { irq: 30 },
            OpCall::SetEnabled {
                irq: 30,
                cpu: None,
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 30,
                cpu: None,
                enabled: true,
            },
        ]
    );
    ops.set_unsupported_status(true);
    let status = registry.status(handle).unwrap();
    assert!(status.action_enabled);
    assert!(status.line_enabled);
    assert_eq!(
        registry
            .dispatch(irq(30), CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );
}

#[test]
fn request_auto_enable_yes_enables_disabled_line() {
    let ops = MockOps::with_cpus(1);
    ops.set_line_enabled(31, None, false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry.request(irq(31), count_request(&counter)).unwrap();

    assert_eq!(
        ops.calls(),
        vec![
            OpCall::LineState { irq: 31 },
            OpCall::SetEnabled {
                irq: 31,
                cpu: None,
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 31,
                cpu: None,
                enabled: true,
            },
        ]
    );
    ops.set_unsupported_status(true);
    let status = registry.status(handle).unwrap();
    assert!(status.action_enabled);
    assert!(status.line_enabled);
    assert_eq!(
        registry
            .dispatch(irq(31), CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );
}

#[test]
fn request_auto_enable_no_restores_line_but_keeps_action_disabled() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(irq(32), count_request(&counter).auto_enable(AutoEnable::No))
        .unwrap();

    assert_eq!(
        ops.calls(),
        vec![
            OpCall::LineState { irq: 32 },
            OpCall::SetEnabled {
                irq: 32,
                cpu: None,
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 32,
                cpu: None,
                enabled: true,
            },
        ]
    );
    ops.set_unsupported_status(true);
    let status = registry.status(handle).unwrap();
    assert!(!status.action_enabled);
    assert!(status.line_enabled);
    assert_eq!(
        registry
            .dispatch(irq(32), CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
}

#[test]
fn irq_request_exposes_auto_enable_mode() {
    let counter = AtomicUsize::new(0);

    assert_eq!(count_request(&counter).auto_enable_mode(), AutoEnable::Yes);
    assert_eq!(
        count_request(&counter)
            .auto_enable(AutoEnable::No)
            .auto_enable_mode(),
        AutoEnable::No
    );
    assert_eq!(
        IrqRequest::new(|_| IrqReturn::Handled).auto_enable_mode(),
        AutoEnable::Yes
    );
}

#[test]
fn boxed_callback_persists_captured_state() {
    let registry = Registry::new(MockOps::with_cpus(1));
    let calls = Arc::new(AtomicUsize::new(0));
    let callback_calls = calls.clone();

    registry
        .request(
            irq(46),
            IrqRequest::new(move |ctx| {
                assert_eq!(ctx.irq, irq(46));
                callback_calls.fetch_add(1, Ordering::SeqCst);
                IrqReturn::Wake
            }),
        )
        .unwrap();

    let first = registry.dispatch(irq(46), CpuId(0), IrqOrigin::Kernel);
    let second = registry.dispatch(irq(46), CpuId(0), IrqOrigin::Kernel);

    assert!(first.handled);
    assert!(first.wake);
    assert_eq!(first.called, 1);
    assert!(second.handled);
    assert!(second.wake);
    assert_eq!(second.called, 1);
    assert_eq!(calls.load(Ordering::SeqCst), 2);
}

#[test]
fn boxed_callback_rejects_concurrent_execution() {
    let registry = Registry::new(MockOps::with_cpus(1));

    let err = registry
        .request(
            irq(47),
            IrqRequest::new(|_| IrqReturn::Handled).execution(IrqExecution::Concurrent),
        )
        .unwrap_err();

    assert_eq!(err, IrqError::Busy);
}

#[test]
fn boxed_callback_is_non_reentrant() {
    let registry = Arc::new(Registry::new(MockOps::with_cpus(1)));
    let entered = Arc::new(Barrier::new(2));
    let release = Arc::new(Barrier::new(2));
    let calls = Arc::new(AtomicUsize::new(0));
    let callback_entered = entered.clone();
    let callback_release = release.clone();
    let callback_calls = calls.clone();

    registry
        .request(
            irq(48),
            IrqRequest::new(move |_| {
                callback_calls.fetch_add(1, Ordering::SeqCst);
                callback_entered.wait();
                callback_release.wait();
                IrqReturn::Handled
            }),
        )
        .unwrap();

    let dispatch_registry = registry.clone();
    let dispatch_thread =
        thread::spawn(move || dispatch_registry.dispatch(irq(48), CpuId(0), IrqOrigin::Kernel));
    entered.wait();

    let nested = registry.dispatch(irq(48), CpuId(0), IrqOrigin::Kernel);
    assert!(!nested.handled);
    assert_eq!(nested.called, 0);
    assert_eq!(calls.load(Ordering::SeqCst), 1);

    release.wait();
    let outcome = dispatch_thread.join().unwrap();
    assert!(outcome.handled);
    assert_eq!(outcome.called, 1);
}

#[test]
fn shared_request_append_does_not_reconfigure_or_toggle_line() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let first = AtomicUsize::new(0);
    let second = AtomicUsize::new(0);

    registry
        .request(irq(33), count_request(&first).share_mode(ShareMode::Shared))
        .unwrap();
    ops.clear_calls();

    registry
        .request(
            irq(33),
            count_request(&second).share_mode(ShareMode::Shared),
        )
        .unwrap();

    assert!(
        ops.write_calls().is_empty(),
        "shared append wrote hardware: {:?}",
        ops.calls()
    );
    let outcome = registry.dispatch(irq(33), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert_eq!(outcome.called, 2);

    // Appending another disabled action to an already enabled shared line
    // whose desired state stayed false must not toggle the line.
    let disabled_ops = MockOps::with_cpus(1);
    let disabled_registry = Registry::new(disabled_ops.clone());
    let first_disabled_calls = AtomicUsize::new(0);
    let second_disabled_calls = AtomicUsize::new(0);
    let disabled_target = irq(88);
    let first_disabled = disabled_registry
        .request(
            disabled_target,
            count_request(&first_disabled_calls)
                .share_mode(ShareMode::Shared)
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    assert!(disabled_ops.hardware_line_enabled(raw_irq(disabled_target), None));
    assert!(
        !disabled_registry
            .status(first_disabled)
            .unwrap()
            .action_enabled
    );
    disabled_ops.clear_calls();

    let second_disabled = disabled_registry
        .request(
            disabled_target,
            count_request(&second_disabled_calls)
                .share_mode(ShareMode::Shared)
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    assert!(
        disabled_ops.write_calls().is_empty(),
        "disabled shared append toggled an enabled line: {:?}",
        disabled_ops.calls()
    );
    assert!(disabled_ops.hardware_line_enabled(raw_irq(disabled_target), None));
    assert!(
        disabled_registry
            .status(second_disabled)
            .unwrap()
            .line_enabled
    );
    assert_eq!(
        disabled_registry
            .dispatch(disabled_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
}

#[test]
fn failed_request_restores_line_and_drops_new_action() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let first = AtomicUsize::new(0);
    let rejected = AtomicUsize::new(0);

    registry.request(irq(34), count_request(&first)).unwrap();
    ops.clear_calls();

    let err = registry
        .request(
            irq(34),
            count_request(&rejected).share_mode(ShareMode::Shared),
        )
        .unwrap_err();

    assert_eq!(err, IrqError::Busy);
    assert!(
        ops.calls().is_empty(),
        "rejected registration wrote hardware: {:?}",
        ops.calls()
    );
    assert_eq!(
        registry
            .dispatch(irq(34), CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );
    assert_eq!(first.load(Ordering::SeqCst), 1);
    assert_eq!(rejected.load(Ordering::SeqCst), 0);
}

#[test]
fn failed_restore_after_request_drops_new_action() {
    let ops = MockOps::with_cpus(1);
    ops.fail_set_enabled(36, None, true);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let err = registry
        .request(irq(36), count_request(&counter))
        .unwrap_err();

    assert_eq!(
        err,
        IrqError::Recovery {
            source: IrqErrorKind::Controller,
            rollback: IrqErrorKind::Controller,
        }
    );
    assert_eq!(
        ops.calls(),
        vec![
            OpCall::LineState { irq: 36 },
            OpCall::SetEnabled {
                irq: 36,
                cpu: None,
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 36,
                cpu: None,
                enabled: true,
            },
            OpCall::SetEnabled {
                irq: 36,
                cpu: None,
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 36,
                cpu: None,
                enabled: true,
            },
        ]
    );
    assert_eq!(
        registry
            .dispatch(irq(36), CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
}

#[test]
fn failed_percpu_snapshot_restores_already_disabled_cpu_lines() {
    let ops = MockOps::with_cpus(2);
    ops.fail_set_enabled(37, Some(1), false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let mut cpus = CpuMask::empty();
    cpus.insert(CpuId(0));
    cpus.insert(CpuId(1));

    let err = registry
        .request(
            irq(37),
            count_request(&counter).scope(IrqScope::PerCpu { cpus }),
        )
        .unwrap_err();

    assert_eq!(
        err,
        IrqError::Recovery {
            source: IrqErrorKind::Controller,
            rollback: IrqErrorKind::StateUnknown,
        }
    );
    assert_eq!(
        ops.calls(),
        vec![
            OpCall::IsEnabled {
                irq: 37,
                cpu: Some(0),
            },
            OpCall::SetEnabled {
                irq: 37,
                cpu: Some(0),
                enabled: false,
            },
            OpCall::IsEnabled {
                irq: 37,
                cpu: Some(1),
            },
            OpCall::SetEnabled {
                irq: 37,
                cpu: Some(1),
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 37,
                cpu: Some(0),
                enabled: true,
            },
        ]
    );
    assert_eq!(
        registry
            .dispatch(irq(37), CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        registry
            .dispatch(irq(37), CpuId(1), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(registry.close_global_target(CpuId(0)), Err(IrqError::Busy));
    assert_eq!(registry.close_global_target(CpuId(1)), Err(IrqError::Busy));

    // A confirmed no-write Unsupported refusal is different from a real mask
    // failure: restoring the prior CPUs is enough and the line stays usable.
    let rejected_ops = MockOps::with_cpus(2);
    let rejected_target = irq(86);
    rejected_ops.fail_next_set_enabled_with(
        raw_irq(rejected_target),
        Some(1),
        false,
        IrqError::Unsupported,
    );
    let rejected_registry = Registry::new(rejected_ops.clone());
    assert_eq!(
        rejected_registry.request(
            rejected_target,
            count_request(&counter).scope(IrqScope::PerCpu { cpus }),
        ),
        Err(IrqError::Unsupported)
    );
    assert!(rejected_ops.hardware_line_enabled(raw_irq(rejected_target), Some(0)));
    assert!(rejected_ops.hardware_line_enabled(raw_irq(rejected_target), Some(1)));
    assert_eq!(
        rejected_registry
            .dispatch(rejected_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        rejected_registry
            .dispatch(rejected_target, CpuId(1), IrqOrigin::Kernel)
            .called,
        0
    );
    let retry = rejected_registry
        .request(
            rejected_target,
            count_request(&counter)
                .scope(IrqScope::PerCpu { cpus })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    assert!(!rejected_registry.status(retry).unwrap().action_enabled);

    // A failed rollback after a partial mask must preserve both errors and
    // isolate the line instead of reporting Idle.
    let fault_ops = MockOps::with_cpus(2);
    let fault_target = irq(80);
    fault_ops.fail_set_enabled_with(raw_irq(fault_target), Some(1), false, IrqError::Timeout);
    fault_ops.fail_set_enabled(raw_irq(fault_target), Some(0), true);
    let fault_registry = Registry::new(fault_ops.clone());
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Timeout,
        rollback: IrqErrorKind::Controller,
    };
    assert_eq!(
        fault_registry.request(
            fault_target,
            count_request(&counter).scope(IrqScope::PerCpu { cpus }),
        ),
        Err(expected)
    );
    assert!(!fault_ops.hardware_line_enabled(raw_irq(fault_target), Some(0)));
    assert!(fault_ops.hardware_line_enabled(raw_irq(fault_target), Some(1)));
    assert_eq!(
        fault_registry
            .dispatch(fault_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        fault_registry
            .dispatch(fault_target, CpuId(1), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        fault_registry.close_global_target(CpuId(0)),
        Err(IrqError::Busy)
    );
    assert_eq!(
        fault_registry.close_global_target(CpuId(1)),
        Err(IrqError::Busy)
    );
    let calls = fault_ops.calls();
    assert_eq!(
        fault_registry.request(
            fault_target,
            count_request(&counter).scope(IrqScope::PerCpu { cpus }),
        ),
        Err(expected)
    );
    assert_eq!(fault_ops.calls(), calls);
}

#[test]
fn percpu_request_temporarily_disables_and_restores_online_target_cpu_line() {
    let ops = MockOps::with_cpus(4);
    ops.set_current_cpu(0);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    registry
        .request(
            irq(35),
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(2)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    assert_eq!(
        ops.calls(),
        vec![
            OpCall::IsEnabled {
                irq: 35,
                cpu: Some(2),
            },
            OpCall::SetEnabled {
                irq: 35,
                cpu: Some(2),
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: 35,
                cpu: Some(2),
                enabled: true,
            },
        ]
    );
    assert_eq!(ops.inner.remote_calls.load(Ordering::SeqCst), 2);
    assert_eq!(
        registry
            .dispatch(irq(35), CpuId(2), IrqOrigin::Kernel)
            .called,
        0
    );
}

#[test]
fn same_hwirq_in_different_domains_are_independent_descriptors() {
    let registry = Registry::new(MockOps::with_cpus(1));
    let first = AtomicUsize::new(0);
    let second = AtomicUsize::new(0);
    let irq_a = domain_irq(TEST_DOMAIN_A, 5);
    let irq_b = domain_irq(TEST_DOMAIN_B, 5);

    // Request in descending IrqId order to cover sorted-id insertion.
    registry.request(irq_b, count_request(&second)).unwrap();
    registry.request(irq_a, count_request(&first)).unwrap();

    assert_eq!(
        registry.dispatch(irq_a, CpuId(0), IrqOrigin::Kernel).called,
        1
    );
    assert_eq!(
        registry.dispatch(irq_b, CpuId(0), IrqOrigin::Kernel).called,
        1
    );
    assert_eq!(first.load(Ordering::SeqCst), 1);
    assert_eq!(second.load(Ordering::SeqCst), 1);
}

#[test]
fn dynamic_shared_actions_all_dispatch() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops);
    let mut counters = Vec::new();

    for _ in 0..64 {
        counters.push(Box::new(AtomicUsize::new(0)));
        let counter = counters.last().unwrap();
        registry
            .request(irq(7), count_request(counter).share_mode(ShareMode::Shared))
            .unwrap();
    }

    let outcome = registry.dispatch(irq(7), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert!(!outcome.wake);
    assert_eq!(outcome.called, 64);
    assert!(
        counters
            .iter()
            .all(|counter| counter.load(Ordering::SeqCst) == 1)
    );
}

#[test]
fn shared_dispatch_does_not_short_circuit_on_handled() {
    let registry = Registry::new(MockOps::with_cpus(1));
    let handled_counter = AtomicUsize::new(0);
    let wake_counter = AtomicUsize::new(0);

    registry
        .request(
            irq(22),
            count_request(&handled_counter).share_mode(ShareMode::Shared),
        )
        .unwrap();
    registry
        .request(
            irq(22),
            wake_request(&wake_counter).share_mode(ShareMode::Shared),
        )
        .unwrap();

    let outcome = registry.dispatch(irq(22), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert!(outcome.wake);
    assert_eq!(outcome.called, 2);
    assert_eq!(handled_counter.load(Ordering::SeqCst), 1);
    assert_eq!(wake_counter.load(Ordering::SeqCst), 1);
}

#[test]
fn disabled_or_freed_shared_action_is_skipped_but_peers_run() {
    let registry = Registry::new(MockOps::with_cpus(1));
    let disabled_or_freed = AtomicUsize::new(0);
    let peer = AtomicUsize::new(0);

    let disabled_or_freed_handle = registry
        .request(
            irq(23),
            count_request(&disabled_or_freed).share_mode(ShareMode::Shared),
        )
        .unwrap();
    registry
        .request(irq(23), count_request(&peer).share_mode(ShareMode::Shared))
        .unwrap();

    registry.disable(disabled_or_freed_handle).unwrap();
    let outcome = registry.dispatch(irq(23), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert!(!outcome.wake);
    assert_eq!(outcome.called, 1);
    assert_eq!(disabled_or_freed.load(Ordering::SeqCst), 0);
    assert_eq!(peer.load(Ordering::SeqCst), 1);

    registry.free(disabled_or_freed_handle).unwrap();
    let outcome = registry.dispatch(irq(23), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert!(!outcome.wake);
    assert_eq!(outcome.called, 1);
    assert_eq!(disabled_or_freed.load(Ordering::SeqCst), 0);
    assert_eq!(peer.load(Ordering::SeqCst), 2);
}

#[test]
fn exclusive_and_shared_conflict() {
    let registry = Registry::new(MockOps::with_cpus(1));
    let counter = AtomicUsize::new(0);

    registry
        .request(irq(3), count_request(&counter).auto_enable(AutoEnable::No))
        .unwrap();

    let err = registry
        .request(
            irq(3),
            count_request(&counter)
                .share_mode(ShareMode::Shared)
                .auto_enable(AutoEnable::No),
        )
        .unwrap_err();

    assert_eq!(err, IrqError::Busy);
}

#[test]
fn fixed_affinity_is_set_before_restoring_enabled_line() {
    let ops = MockOps::with_cpus(2);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    registry
        .request(
            irq(41),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(1))),
        )
        .unwrap();

    assert_eq!(
        ops.calls(),
        vec![
            OpCall::ReachableCpus { irq: 41 },
            OpCall::LineState { irq: 41 },
            OpCall::SetEnabled {
                irq: 41,
                cpu: None,
                enabled: false,
            },
            OpCall::SetAffinity {
                irq: 41,
                affinity: IrqAffinity::Fixed(CpuId(1)),
            },
            OpCall::SetEnabled {
                irq: 41,
                cpu: None,
                enabled: true,
            },
        ]
    );
}

#[test]
fn fixed_affinity_rejects_offline_cpu_and_controller_failure() {
    let ops = MockOps::with_cpus(2);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    ops.set_online(1, false);
    assert_eq!(
        registry.request(
            irq(42),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(1))),
        ),
        Err(IrqError::CpuOffline)
    );

    ops.set_online(1, true);
    ops.fail_set_affinity();
    assert_eq!(
        registry.request(
            irq(42),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(1))),
        ),
        Err(IrqError::Recovery {
            source: IrqErrorKind::Controller,
            rollback: IrqErrorKind::Controller,
        })
    );
}

#[test]
fn global_shared_actions_may_use_distinct_line_affinity_preferences() {
    let registry = Registry::new(MockOps::with_cpus(2));
    let first = AtomicUsize::new(0);
    let second = AtomicUsize::new(0);

    registry
        .request(
            irq(43),
            count_request(&first)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0)))
                .execution(IrqExecution::NonReentrant),
        )
        .unwrap();

    registry
        .request(
            irq(43),
            count_request(&second)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Default)
                .execution(IrqExecution::NonReentrant),
        )
        .unwrap();

    let outcome = registry.dispatch(irq(43), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert_eq!(outcome.called, 2);
    assert_eq!(first.load(Ordering::SeqCst), 1);
    assert_eq!(second.load(Ordering::SeqCst), 1);
}

#[test]
fn global_shared_actions_keep_independent_execution_contracts() {
    let registry = Registry::new(MockOps::with_cpus(2));
    let first = AtomicUsize::new(0);
    let second = AtomicUsize::new(0);

    registry
        .request(irq(44), count_request(&first).share_mode(ShareMode::Shared))
        .unwrap();

    let second_address = (&second as *const AtomicUsize) as usize;
    registry
        .request(
            irq(44),
            IrqRequest::new_concurrent(move |_| {
                let counter = unsafe { &*(second_address as *const AtomicUsize) };
                counter.fetch_add(1, Ordering::SeqCst);
                IrqReturn::Handled
            })
            .share_mode(ShareMode::Shared),
        )
        .unwrap();

    let outcome = registry.dispatch(irq(44), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert_eq!(outcome.called, 2);
    assert_eq!(first.load(Ordering::SeqCst), 1);
    assert_eq!(second.load(Ordering::SeqCst), 1);
}

#[test]
fn free_waits_for_inflight_dispatch_and_detaches_action() {
    struct Blocker {
        entered: Arc<Barrier>,
        release: Arc<Barrier>,
        calls: AtomicUsize,
    }

    let registry = Arc::new(Registry::new(MockOps::with_cpus(1)));
    let blocker = Arc::new(Blocker {
        entered: Arc::new(Barrier::new(2)),
        release: Arc::new(Barrier::new(2)),
        calls: AtomicUsize::new(0),
    });
    let handler_blocker = blocker.clone();
    let handle = registry
        .request(
            irq(11),
            IrqRequest::new(move |_| {
                handler_blocker.calls.fetch_add(1, Ordering::SeqCst);
                handler_blocker.entered.wait();
                handler_blocker.release.wait();
                IrqReturn::Handled
            }),
        )
        .unwrap();

    let dispatch_registry = registry.clone();
    let dispatch_thread =
        thread::spawn(move || dispatch_registry.dispatch(irq(11), CpuId(0), IrqOrigin::Kernel));

    blocker.entered.wait();

    let free_registry = registry.clone();
    let free_thread = thread::spawn(move || free_registry.free(handle));

    thread::sleep(std::time::Duration::from_millis(30));
    assert!(!free_thread.is_finished());

    blocker.release.wait();
    assert!(dispatch_thread.join().unwrap().handled);
    free_thread.join().unwrap().unwrap();

    let outcome = registry.dispatch(irq(11), CpuId(0), IrqOrigin::Kernel);
    assert!(!outcome.handled);
    assert_eq!(outcome.called, 0);
    assert_eq!(blocker.calls.load(Ordering::SeqCst), 1);
}

#[test]
fn non_reentrant_action_skips_nested_dispatch() {
    struct Blocker {
        entered: Arc<Barrier>,
        release: Arc<Barrier>,
        calls: AtomicUsize,
    }

    let registry = Arc::new(Registry::new(MockOps::with_cpus(1)));
    let blocker = Arc::new(Blocker {
        entered: Arc::new(Barrier::new(2)),
        release: Arc::new(Barrier::new(2)),
        calls: AtomicUsize::new(0),
    });
    let handler_blocker = blocker.clone();
    registry
        .request(
            irq(44),
            IrqRequest::new(move |_| {
                handler_blocker.calls.fetch_add(1, Ordering::SeqCst);
                handler_blocker.entered.wait();
                handler_blocker.release.wait();
                IrqReturn::Handled
            })
            .execution(IrqExecution::NonReentrant),
        )
        .unwrap();

    let dispatch_registry = registry.clone();
    let dispatch_thread =
        thread::spawn(move || dispatch_registry.dispatch(irq(44), CpuId(0), IrqOrigin::Kernel));
    blocker.entered.wait();

    let nested = registry.dispatch(irq(44), CpuId(0), IrqOrigin::Kernel);
    assert!(!nested.handled);
    assert_eq!(nested.called, 0);
    assert_eq!(blocker.calls.load(Ordering::SeqCst), 1);

    blocker.release.wait();
    let outcome = dispatch_thread.join().unwrap();
    assert!(outcome.handled);
    assert_eq!(outcome.called, 1);
}

#[test]
fn synchronize_waits_for_inflight_dispatch() {
    struct Blocker {
        entered: Arc<Barrier>,
        release: Arc<Barrier>,
    }

    let registry = Arc::new(Registry::new(MockOps::with_cpus(1)));
    let blocker = Arc::new(Blocker {
        entered: Arc::new(Barrier::new(2)),
        release: Arc::new(Barrier::new(2)),
    });
    let handler_blocker = blocker.clone();
    let handle = registry
        .request(
            irq(45),
            IrqRequest::new(move |_| {
                handler_blocker.entered.wait();
                handler_blocker.release.wait();
                IrqReturn::Handled
            }),
        )
        .unwrap();

    let dispatch_registry = registry.clone();
    let dispatch_thread =
        thread::spawn(move || dispatch_registry.dispatch(irq(45), CpuId(0), IrqOrigin::Kernel));
    blocker.entered.wait();

    let sync_registry = registry.clone();
    let sync_thread = thread::spawn(move || sync_registry.synchronize(handle));
    thread::sleep(std::time::Duration::from_millis(30));
    assert!(!sync_thread.is_finished());

    blocker.release.wait();
    dispatch_thread.join().unwrap();
    sync_thread.join().unwrap().unwrap();
}

#[test]
fn per_cpu_action_dispatches_only_on_matching_cpu() {
    let registry = Registry::new(MockOps::with_cpus(4));
    let counter = AtomicUsize::new(0);
    let cpus = CpuMask::from_cpu(CpuId(2));

    registry
        .request(
            irq(9),
            count_request(&counter).scope(IrqScope::PerCpu { cpus }),
        )
        .unwrap();

    assert_eq!(
        registry
            .dispatch(irq(9), CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        registry
            .dispatch(irq(9), CpuId(2), IrqOrigin::Kernel)
            .called,
        1
    );
    assert_eq!(counter.load(Ordering::SeqCst), 1);
}

#[test]
fn per_cpu_concurrent_action_allows_parallel_dispatch_on_different_cpus() {
    struct Blocker {
        entered: std::sync::mpsc::Sender<CpuId>,
        release: Barrier,
        calls: AtomicUsize,
    }

    let registry = Arc::new(Registry::new(MockOps::with_cpus(4)));
    let (entered_tx, entered_rx) = std::sync::mpsc::channel();
    let blocker = Arc::new(Blocker {
        entered: entered_tx,
        release: Barrier::new(3),
        calls: AtomicUsize::new(0),
    });
    let mut cpus = CpuMask::empty();
    cpus.insert(CpuId(1));
    cpus.insert(CpuId(2));
    let handler_blocker = blocker.clone();

    registry
        .request(
            irq(49),
            IrqRequest::new_concurrent(move |ctx| {
                handler_blocker.calls.fetch_add(1, Ordering::SeqCst);
                handler_blocker.entered.send(ctx.cpu).unwrap();
                handler_blocker.release.wait();
                IrqReturn::Handled
            })
            .scope(IrqScope::PerCpu { cpus }),
        )
        .unwrap();

    let dispatch_registry = registry.clone();
    let first =
        thread::spawn(move || dispatch_registry.dispatch(irq(49), CpuId(1), IrqOrigin::Kernel));
    assert_eq!(entered_rx.recv().unwrap(), CpuId(1));

    let dispatch_registry = registry.clone();
    let second =
        thread::spawn(move || dispatch_registry.dispatch(irq(49), CpuId(2), IrqOrigin::Kernel));
    assert_eq!(
        entered_rx.recv_timeout(Duration::from_millis(100)).unwrap(),
        CpuId(2)
    );
    blocker.release.wait();
    let first = first.join().unwrap();
    let second = second.join().unwrap();

    assert_eq!(first.called, 1);
    assert_eq!(second.called, 1);
    assert_eq!(blocker.calls.load(Ordering::SeqCst), 2);
}

#[test]
fn remote_per_cpu_enable_uses_run_on_cpu_sync() {
    let ops = MockOps::with_cpus(4);
    ops.set_current_cpu(0);
    ops.set_line_enabled(12, Some(2), false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(
            irq(12),
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(2)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    ops.inner.remote_calls.store(0, Ordering::SeqCst);
    ops.clear_calls();

    registry.enable(handle).unwrap();

    assert_eq!(ops.inner.remote_calls.load(Ordering::SeqCst), 1);
    assert!(ops.calls().contains(&OpCall::SetEnabled {
        irq: 12,
        cpu: Some(2),
        enabled: true,
    }));
}

#[test]
fn remote_per_cpu_enable_from_irq_context_is_rejected_without_ipi() {
    let ops = MockOps::with_cpus(4);
    ops.set_current_cpu(0);
    ops.set_line_enabled(13, Some(2), false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(
            irq(13),
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(2)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    ops.inner.remote_calls.store(0, Ordering::SeqCst);
    ops.clear_calls();

    ops.set_in_irq(true);
    assert_eq!(registry.enable(handle), Err(IrqError::InIrqContext));
    ops.set_in_irq(false);

    assert_eq!(ops.inner.remote_calls.load(Ordering::SeqCst), 0);
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: 13,
        cpu: Some(2),
        enabled: true,
    }));
}

#[test]
fn failed_per_cpu_enable_rolls_back_action_state() {
    let ops = MockOps::with_cpus(4);
    ops.set_current_cpu(0);
    ops.set_line_enabled(18, Some(2), false);
    ops.fail_set_enabled(18, Some(2), true);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(
            irq(18),
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(2)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    assert_eq!(registry.enable(handle), Err(IrqError::Controller));
    assert_eq!(
        registry
            .dispatch(irq(18), CpuId(2), IrqOrigin::Kernel)
            .called,
        0
    );
    ops.set_unsupported_status(true);
    let status = registry.status(handle).unwrap();
    assert!(!status.action_enabled);
    assert!(!status.line_enabled);

    // Enabling CPU 0 succeeds before CPU 1 fails. Rollback must actively mask
    // CPU 0 again even though its snapshot was originally disabled.
    let multi_ops = MockOps::with_cpus(2);
    multi_ops.set_current_cpu(0);
    multi_ops.set_line_enabled(17, Some(0), false);
    multi_ops.set_line_enabled(17, Some(1), false);
    multi_ops.fail_set_enabled(17, Some(1), true);
    let multi_registry = Registry::new(multi_ops.clone());
    let mut cpus = CpuMask::empty();
    cpus.insert(CpuId(0));
    cpus.insert(CpuId(1));
    assert_eq!(
        multi_registry.request(
            irq(17),
            count_request(&counter).scope(IrqScope::PerCpu { cpus }),
        ),
        Err(IrqError::Controller)
    );
    assert!(!multi_ops.hardware_line_enabled(raw_irq(irq(17)), Some(0)));
    assert!(!multi_ops.hardware_line_enabled(raw_irq(irq(17)), Some(1)));
    assert_eq!(
        multi_registry
            .dispatch(irq(17), CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        multi_registry
            .dispatch(irq(17), CpuId(1), IrqOrigin::Kernel)
            .called,
        0
    );

    // The controller can write the new enable state and still report an
    // error. Rollback must write back the old per-CPU applied state instead
    // of trusting the stale cached bit.
    let after_enable_ops = MockOps::with_cpus(3);
    after_enable_ops.set_current_cpu(0);
    let after_enable_target = irq(89);
    after_enable_ops.set_line_enabled(raw_irq(after_enable_target), Some(2), false);
    let after_enable_registry = Registry::new(after_enable_ops.clone());
    let after_enable_handle = after_enable_registry
        .request(
            after_enable_target,
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(2)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    after_enable_ops.fail_set_enabled_after_write_with(
        raw_irq(after_enable_target),
        Some(2),
        true,
        IrqError::Controller,
    );
    assert_eq!(
        after_enable_registry.enable(after_enable_handle),
        Err(IrqError::Controller)
    );
    assert!(!after_enable_ops.hardware_line_enabled(raw_irq(after_enable_target), Some(2)));
    assert_eq!(
        after_enable_registry
            .dispatch(after_enable_target, CpuId(2), IrqOrigin::Kernel)
            .called,
        0
    );
    after_enable_ops.set_current_cpu(2);
    let status = after_enable_registry.status(after_enable_handle).unwrap();
    assert!(!status.action_enabled);
    assert!(!status.line_enabled);

    // A real mask write failure that wrote the line still reports an error.
    // Restoring the old applied bit restores the line and keeps the action.
    let mask_ops = MockOps::with_cpus(3);
    mask_ops.set_current_cpu(0);
    let mask_target = irq(90);
    mask_ops.set_line_enabled(raw_irq(mask_target), Some(2), false);
    let mask_registry = Registry::new(mask_ops.clone());
    let mask_counter = AtomicUsize::new(0);
    let mask_handle = mask_registry
        .request(
            mask_target,
            count_request(&mask_counter).scope(IrqScope::PerCpu {
                cpus: CpuMask::from_cpu(CpuId(2)),
            }),
        )
        .unwrap();
    mask_ops.fail_set_enabled_after_write_with(
        raw_irq(mask_target),
        Some(2),
        false,
        IrqError::Controller,
    );
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::StateUnknown,
    };
    assert_eq!(mask_registry.disable(mask_handle), Err(expected));
    assert!(mask_ops.hardware_line_enabled(raw_irq(mask_target), Some(2)));
    assert_eq!(
        mask_registry
            .dispatch(mask_target, CpuId(2), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        mask_registry.close_global_target(CpuId(2)),
        Err(IrqError::Busy)
    );
    assert_eq!(mask_registry.free(mask_handle), Err(expected));

    // If restoring the old state also fails, keep the object and isolate it.
    let isolate_ops = MockOps::with_cpus(3);
    isolate_ops.set_current_cpu(0);
    let isolate_target = irq(91);
    isolate_ops.set_line_enabled(raw_irq(isolate_target), Some(2), false);
    let isolate_registry = Registry::new(isolate_ops.clone());
    let isolate_counter = AtomicUsize::new(0);
    let isolate_handle = isolate_registry
        .request(
            isolate_target,
            count_request(&isolate_counter).scope(IrqScope::PerCpu {
                cpus: CpuMask::from_cpu(CpuId(2)),
            }),
        )
        .unwrap();
    isolate_ops.fail_set_enabled_after_write_with(
        raw_irq(isolate_target),
        Some(2),
        false,
        IrqError::Controller,
    );
    isolate_ops.fail_set_enabled(raw_irq(isolate_target), Some(2), true);
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::Controller,
    };
    assert_eq!(isolate_registry.disable(isolate_handle), Err(expected));
    assert_eq!(
        isolate_registry
            .dispatch(isolate_target, CpuId(2), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        isolate_registry.close_global_target(CpuId(2)),
        Err(IrqError::Busy)
    );
    assert_eq!(isolate_registry.free(isolate_handle), Err(expected));

    // If the controller cannot confirm the old state after restore, isolate
    // the line and keep the action object.
    let unknown_ops = MockOps::with_cpus(3);
    unknown_ops.set_current_cpu(0);
    let unknown_target = irq(92);
    unknown_ops.set_line_enabled(raw_irq(unknown_target), Some(2), false);
    let unknown_registry = Registry::new(unknown_ops.clone());
    let unknown_counter = AtomicUsize::new(0);
    let unknown_handle = unknown_registry
        .request(
            unknown_target,
            count_request(&unknown_counter).scope(IrqScope::PerCpu {
                cpus: CpuMask::from_cpu(CpuId(2)),
            }),
        )
        .unwrap();
    unknown_ops.fail_set_enabled_after_write_with(
        raw_irq(unknown_target),
        Some(2),
        false,
        IrqError::Controller,
    );
    unknown_ops.set_unsupported_status(true);
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::StateUnknown,
    };
    assert_eq!(unknown_registry.disable(unknown_handle), Err(expected));
    assert!(unknown_ops.hardware_line_enabled(raw_irq(unknown_target), Some(2)));
    assert_eq!(
        unknown_registry
            .dispatch(unknown_target, CpuId(2), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        unknown_registry.close_global_target(CpuId(2)),
        Err(IrqError::Busy)
    );

    // Faulted descriptors must not have pending per-CPU enables replayed by a
    // later cpu_online call.
    let faulted_ops = MockOps::with_cpus(3);
    faulted_ops.set_current_cpu(0);
    faulted_ops.set_online(1, false);
    let faulted_target = irq(94);
    faulted_ops.set_line_enabled(raw_irq(faulted_target), Some(1), false);
    faulted_ops.set_line_enabled(raw_irq(faulted_target), Some(2), false);
    let faulted_registry = Registry::new(faulted_ops.clone());
    let mut faulted_cpus = CpuMask::empty();
    faulted_cpus.insert(CpuId(1));
    faulted_cpus.insert(CpuId(2));
    let faulted_handle = faulted_registry
        .request(
            faulted_target,
            count_request(&counter)
                .scope(IrqScope::PerCpu { cpus: faulted_cpus })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    faulted_registry.enable(faulted_handle).unwrap();
    faulted_ops.fail_set_enabled_after_write_with(
        raw_irq(faulted_target),
        Some(2),
        false,
        IrqError::Controller,
    );
    faulted_ops.fail_set_enabled(raw_irq(faulted_target), Some(2), true);
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::Controller,
    };
    assert_eq!(faulted_registry.disable(faulted_handle), Err(expected));
    assert!(!faulted_ops.hardware_line_enabled(raw_irq(faulted_target), Some(2)));
    faulted_ops.set_online(1, true);
    faulted_registry.cpu_online(CpuId(1)).unwrap();
    assert!(!faulted_ops.hardware_line_enabled(raw_irq(faulted_target), Some(1)));
}

#[test]
fn offline_cpu_enable_is_applied_when_cpu_comes_online() {
    let target = irq(13);
    let ops = MockOps::with_cpus(4);
    ops.set_current_cpu(0);
    ops.set_online(3, false);
    ops.set_line_enabled(raw_irq(target), Some(3), false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(
            target,
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(3)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    registry.enable(handle).unwrap();
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: 13,
        cpu: Some(3),
        enabled: true,
    }));

    // cpu_online can observe a write-after-error while applying a pending
    // enable: restore the old disabled state, keep the pending bit, and allow
    // the retry to complete.
    ops.fail_set_enabled_after_write_with(raw_irq(target), Some(3), true, IrqError::Controller);
    ops.set_online(3, true);
    assert_eq!(registry.cpu_online(CpuId(3)), Err(IrqError::Controller));
    assert!(!ops.hardware_line_enabled(raw_irq(target), Some(3)));

    registry.cpu_online(CpuId(3)).unwrap();
    assert!(ops.calls().contains(&OpCall::SetEnabled {
        irq: 13,
        cpu: Some(3),
        enabled: true,
    }));
    assert!(ops.hardware_line_enabled(raw_irq(target), Some(3)));

    registry.disable(handle).unwrap();
    assert!(!ops.hardware_line_enabled(raw_irq(target), Some(3)));

    // If restoring the old state also fails, isolate the line and retain the
    // action object.
    let rollback_target = irq(95);
    let rollback_ops = MockOps::with_cpus(4);
    rollback_ops.set_current_cpu(0);
    rollback_ops.set_online(3, false);
    rollback_ops.set_line_enabled(raw_irq(rollback_target), Some(3), false);
    let rollback_registry = Registry::new(rollback_ops.clone());
    let rollback_counter = AtomicUsize::new(0);
    let rollback_handle = rollback_registry
        .request(
            rollback_target,
            count_request(&rollback_counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(3)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    rollback_registry.enable(rollback_handle).unwrap();
    rollback_ops.fail_set_enabled_after_write_with(
        raw_irq(rollback_target),
        Some(3),
        true,
        IrqError::Controller,
    );
    rollback_ops.fail_set_enabled(raw_irq(rollback_target), Some(3), false);
    rollback_ops.set_online(3, true);
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::Controller,
    };
    assert_eq!(rollback_registry.cpu_online(CpuId(3)), Err(expected));
    assert_eq!(
        rollback_registry
            .dispatch(rollback_target, CpuId(3), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        rollback_registry.close_global_target(CpuId(3)),
        Err(IrqError::Busy)
    );
    assert_eq!(rollback_registry.free(rollback_handle), Err(expected));
}

#[test]
fn pending_enable_is_tracked_per_cpu() {
    let ops = MockOps::with_cpus(4);
    ops.set_current_cpu(0);
    ops.set_online(2, false);
    ops.set_online(3, false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let mut cpus = CpuMask::empty();
    cpus.insert(CpuId(2));
    cpus.insert(CpuId(3));

    let handle = registry
        .request(
            irq(19),
            count_request(&counter)
                .scope(IrqScope::PerCpu { cpus })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    registry.enable(handle).unwrap();
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: 19,
        cpu: Some(2),
        enabled: true,
    }));
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: 19,
        cpu: Some(3),
        enabled: true,
    }));

    ops.set_online(2, true);
    registry.cpu_online(CpuId(2)).unwrap();
    assert!(ops.calls().contains(&OpCall::SetEnabled {
        irq: 19,
        cpu: Some(2),
        enabled: true,
    }));
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: 19,
        cpu: Some(3),
        enabled: true,
    }));

    ops.set_online(3, true);
    registry.cpu_online(CpuId(3)).unwrap();
    assert!(ops.calls().contains(&OpCall::SetEnabled {
        irq: 19,
        cpu: Some(3),
        enabled: true,
    }));

    // Concurrent AP online: CPU 1 activation is gated while CPU 2 waits on
    // the Changing descriptor. CPU 1 must not enable CPU 2 remotely; if CPU 1
    // fails after writing, its old state is restored, pending remains, and
    // CPU 2 still completes on its own CPU.
    let ap_target = irq(96);
    let ap_ops = MockOps::with_cpus(3);
    ap_ops.set_current_cpu(0);
    ap_ops.set_online(1, false);
    ap_ops.set_online(2, false);
    ap_ops.set_line_enabled(raw_irq(ap_target), Some(1), false);
    ap_ops.set_line_enabled(raw_irq(ap_target), Some(2), false);
    let ap_registry = Arc::new(Registry::new(ap_ops.clone()));
    let ap_counter = AtomicUsize::new(0);
    let mut ap_cpus = CpuMask::empty();
    ap_cpus.insert(CpuId(1));
    ap_cpus.insert(CpuId(2));
    let ap_handle = ap_registry
        .request(
            ap_target,
            count_request(&ap_counter)
                .scope(IrqScope::PerCpu { cpus: ap_cpus })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    ap_registry.enable(ap_handle).unwrap();
    ap_ops.set_online(1, true);
    ap_ops.set_online(2, true);
    ap_ops.fail_set_enabled_after_write_with(
        raw_irq(ap_target),
        Some(1),
        true,
        IrqError::Controller,
    );
    let gate = ap_ops.gate_set_enabled(raw_irq(ap_target), Some(1), true);
    let (wake_tx, wake_rx) = mpsc::channel();
    ap_ops.set_relax_probe(wake_tx.clone());
    let first_registry = ap_registry.clone();
    let first = thread::spawn(move || first_registry.cpu_online(CpuId(1)));
    gate.entered.wait();
    let second_registry = ap_registry.clone();
    let second = thread::spawn(move || {
        let result = second_registry.cpu_online(CpuId(2));
        let _ = wake_tx.send(TestWake::Done(result));
        result
    });
    let (waited, early_result) = match wake_rx.recv().unwrap() {
        TestWake::Relax => (true, None),
        TestWake::Done(result) => (false, Some(result)),
    };
    let cross_written = ap_ops.calls().contains(&OpCall::SetEnabled {
        irq: raw_irq(ap_target),
        cpu: Some(2),
        enabled: true,
    });
    gate.release.wait();
    let first_result = first.join().unwrap();
    let second_result = if let Some(result) = early_result {
        result
    } else {
        second.join().unwrap()
    };
    assert!(
        waited,
        "CPU 2 bypassed the Changing activation: {second_result:?}"
    );
    assert!(!cross_written, "CPU 1 activated CPU 2 before CPU 2 ran");
    assert_eq!(first_result, Err(IrqError::Controller));
    second_result.unwrap();
    assert!(!ap_ops.hardware_line_enabled(raw_irq(ap_target), Some(1)));
    assert!(ap_ops.hardware_line_enabled(raw_irq(ap_target), Some(2)));
    ap_registry.cpu_online(CpuId(1)).unwrap();
    assert!(ap_ops.hardware_line_enabled(raw_irq(ap_target), Some(1)));
    ap_registry.disable(ap_handle).unwrap();
    assert!(!ap_ops.hardware_line_enabled(raw_irq(ap_target), Some(1)));
    assert!(!ap_ops.hardware_line_enabled(raw_irq(ap_target), Some(2)));
}

#[test]
fn freeing_per_cpu_action_disables_target_cpu_line() {
    let ops = MockOps::with_cpus(2);
    ops.set_current_cpu(0);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(
            irq(17),
            count_request(&counter)
                .scope(IrqScope::PerCpu {
                    cpus: CpuMask::from_cpu(CpuId(0)),
                })
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    registry.enable(handle).unwrap();
    registry.free(handle).unwrap();

    assert!(ops.calls().contains(&OpCall::SetEnabled {
        irq: 17,
        cpu: Some(0),
        enabled: false,
    }));
}

#[test]
fn status_queries_controller_state() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(irq(14), count_request(&counter).auto_enable(AutoEnable::No))
        .unwrap();

    let status = registry.status(handle).unwrap();
    assert!(!status.action_enabled);
    assert!(status.line_enabled);
    assert!(!status.pending);
    assert!(!status.in_service);
    assert_eq!(status.in_flight, 0);
    assert!(
        ops.calls()
            .contains(&OpCall::IsEnabled { irq: 14, cpu: None })
    );
    assert!(
        ops.calls()
            .contains(&OpCall::IsPending { irq: 14, cpu: None })
    );
    assert!(
        ops.calls()
            .contains(&OpCall::IsInService { irq: 14, cpu: None })
    );
}

#[test]
fn status_uses_framework_line_state_when_controller_status_is_unsupported() {
    let ops = MockOps::with_cpus(1);
    ops.set_unsupported_status(true);
    ops.set_line_enabled(20, None, false);
    let registry = Registry::new(ops);
    let counter = AtomicUsize::new(0);

    let handle = registry
        .request(irq(20), count_request(&counter).auto_enable(AutoEnable::No))
        .unwrap();

    let status = registry.status(handle).unwrap();
    assert!(!status.action_enabled);
    assert!(!status.line_enabled);
    assert!(!status.pending);
    assert!(!status.in_service);

    registry.enable(handle).unwrap();
    let status = registry.status(handle).unwrap();
    assert!(status.action_enabled);
    assert!(status.line_enabled);
    assert!(!status.pending);
    assert!(!status.in_service);
}

#[derive(Clone)]
struct BlockingLineOps {
    inner: Arc<BlockingLineInner>,
}

struct BlockingLineInner {
    false_entered: Barrier,
    false_release: Barrier,
    block_false_once: AtomicBool,
    line_enabled: AtomicBool,
    calls: Mutex<Vec<OpCall>>,
}

impl BlockingLineOps {
    fn new() -> Self {
        Self {
            inner: Arc::new(BlockingLineInner {
                false_entered: Barrier::new(2),
                false_release: Barrier::new(2),
                block_false_once: AtomicBool::new(false),
                line_enabled: AtomicBool::new(false),
                calls: Mutex::new(Vec::new()),
            }),
        }
    }

    fn block_next_disable(&self) {
        self.inner.block_false_once.store(true, Ordering::SeqCst);
    }
}

impl IrqOps for BlockingLineOps {
    type LocalIrqState = ();

    fn current_cpu(&self) -> CpuId {
        CpuId(0)
    }

    fn cpu_online(&self, cpu: CpuId) -> bool {
        cpu.0 == 0
    }

    fn in_irq_context(&self) -> bool {
        false
    }

    fn local_irq_save(&self) -> Self::LocalIrqState {}

    fn local_irq_restore(&self, _state: Self::LocalIrqState) {}

    fn run_on_cpu_sync(
        &self,
        _cpu: CpuId,
        _f: unsafe fn(*mut ()),
        _arg: *mut (),
    ) -> Result<(), IrqError> {
        unreachable!("test only uses the current CPU")
    }

    fn set_enabled(&self, irq: IrqId, cpu: Option<CpuId>, enabled: bool) -> Result<(), IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner.calls.lock().unwrap().push(OpCall::SetEnabled {
            irq: raw_irq,
            cpu: cpu.map(|cpu| cpu.0),
            enabled,
        });
        if !enabled && self.inner.block_false_once.swap(false, Ordering::SeqCst) {
            self.inner.false_entered.wait();
            self.inner.false_release.wait();
        }
        self.inner.line_enabled.store(enabled, Ordering::SeqCst);
        Ok(())
    }

    fn set_affinity(&self, irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
        let raw_irq = raw_irq(irq);
        self.inner.calls.lock().unwrap().push(OpCall::SetAffinity {
            irq: raw_irq,
            affinity,
        });
        Ok(())
    }

    fn reachable_cpus(&self, _irq: IrqId) -> Result<CpuMask, IrqError> {
        Ok(CpuMask::from_cpu(CpuId(0)))
    }

    fn line_state(&self, _irq: IrqId) -> Result<IrqLineState, IrqError> {
        Ok(IrqLineState {
            affinity: IrqAffinity::Any,
            enabled: self.inner.line_enabled.load(Ordering::SeqCst),
        })
    }

    fn is_enabled(&self, _irq: IrqId, _cpu: Option<CpuId>) -> Result<bool, IrqError> {
        Err(IrqError::Unsupported)
    }

    fn is_pending(&self, _irq: IrqId, _cpu: Option<CpuId>) -> Result<bool, IrqError> {
        Err(IrqError::Unsupported)
    }

    fn is_in_service(&self, _irq: IrqId, _cpu: Option<CpuId>) -> Result<bool, IrqError> {
        Err(IrqError::Unsupported)
    }

    fn relax(&self) {
        thread::yield_now();
    }
}

#[test]
fn stale_disable_does_not_override_concurrent_enable() {
    let ops = BlockingLineOps::new();
    let registry = Arc::new(Registry::new(ops.clone()));
    let first = AtomicUsize::new(0);
    let second = AtomicUsize::new(0);

    let first = registry
        .request(irq(21), count_request(&first).share_mode(ShareMode::Shared))
        .unwrap();
    registry.enable(first).unwrap();
    let second = registry
        .request(
            irq(21),
            count_request(&second)
                .share_mode(ShareMode::Shared)
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    ops.block_next_disable();
    let disable_registry = registry.clone();
    let disable_thread = thread::spawn(move || disable_registry.disable(first));
    ops.inner.false_entered.wait();

    // The in-progress disable owns the descriptor reservation. A competing
    // enable must fail fast, and the test must release the gate before
    // asserting so a contract violation cannot deadlock the disable thread.
    let enable_result = registry.enable(second);
    ops.inner.false_release.wait();
    let disable_result = disable_thread.join().unwrap();

    assert_eq!(enable_result, Err(IrqError::Busy));
    disable_result.unwrap();
    assert!(!ops.inner.line_enabled.load(Ordering::SeqCst));

    registry.enable(second).unwrap();
    assert!(ops.inner.line_enabled.load(Ordering::SeqCst));
}

#[test]
fn disabling_one_shared_action_keeps_line_enabled_until_last_action() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let first = AtomicUsize::new(0);
    let second = AtomicUsize::new(0);

    let first = registry
        .request(irq(16), count_request(&first).share_mode(ShareMode::Shared))
        .unwrap();
    let second = registry
        .request(
            irq(16),
            count_request(&second).share_mode(ShareMode::Shared),
        )
        .unwrap();
    ops.clear_calls();

    registry.disable(first).unwrap();
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: 16,
        cpu: None,
        enabled: false,
    }));

    registry.disable(second).unwrap();
    assert!(ops.calls().contains(&OpCall::SetEnabled {
        irq: 16,
        cpu: None,
        enabled: false,
    }));
}

#[test]
fn handler_can_report_wake_outcome() {
    let registry = Registry::new(MockOps::with_cpus(1));
    let counter = AtomicUsize::new(0);

    registry
        .request(
            irq(15),
            wake_request(&counter).share_mode(ShareMode::Shared),
        )
        .unwrap();

    let outcome = registry.dispatch(irq(15), CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert!(outcome.wake);
    assert_eq!(outcome.called, 1);
}

#[test]
fn free_from_irq_context_is_rejected() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let handle = registry
        .request(irq(16), count_request(&counter).auto_enable(AutoEnable::No))
        .unwrap();

    ops.set_in_irq(true);
    assert_eq!(registry.free(handle), Err(IrqError::InIrqContext));
    ops.set_in_irq(false);
    registry.free(handle).unwrap();
}

#[test]
fn shared_observer_cannot_rewrite_global_target() {
    let ops = MockOps::with_cpus(2);
    let registry = Registry::new(ops.clone());
    let owner_calls = AtomicUsize::new(0);
    let observer_calls = AtomicUsize::new(0);
    let target = irq(50);

    let owner = registry
        .request(
            target,
            count_request(&owner_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );
    ops.clear_calls();

    let err = registry
        .request(
            target,
            count_request(&observer_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(1))),
        )
        .unwrap_err();
    assert_eq!(err, IrqError::Busy);
    assert!(
        ops.write_calls().is_empty(),
        "conflicting shared observer wrote hardware: {:?}",
        ops.calls()
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    ops.clear_calls();
    let observer = registry
        .request(
            target,
            count_request(&observer_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    assert!(
        ops.write_calls().is_empty(),
        "same-target shared observer wrote hardware: {:?}",
        ops.calls()
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    let outcome = registry.dispatch(target, CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert_eq!(outcome.called, 2);
    assert_eq!(owner_calls.load(Ordering::SeqCst), 1);
    assert_eq!(observer_calls.load(Ordering::SeqCst), 1);
    registry.free(observer).unwrap();
    registry.free(owner).unwrap();

    // An Any-route shared line only accepts Default observers; requesting a
    // single target must fail before touching hardware.
    let any_ops = MockOps::with_cpus(2);
    let any_registry = Registry::new(any_ops.clone());
    let any_calls = AtomicUsize::new(0);
    let any_target = irq(93);
    let any_owner = any_registry
        .request(
            any_target,
            count_request(&any_calls).share_mode(ShareMode::Shared),
        )
        .unwrap();
    assert_eq!(
        any_registry.effective_affinity(any_owner),
        Ok(IrqAffinity::Any)
    );
    any_ops.clear_calls();
    for placement in [
        IrqPlacement::Fixed(CpuId(0)),
        IrqPlacement::Prefer(CpuId(0)),
    ] {
        assert_eq!(
            any_registry.request(
                any_target,
                count_request(&any_calls)
                    .share_mode(ShareMode::Shared)
                    .placement(placement),
            ),
            Err(IrqError::Busy)
        );
    }
    assert!(
        any_ops.calls().is_empty(),
        "single-target observer on Any line touched hardware: {:?}",
        any_ops.calls()
    );
    assert_eq!(
        any_registry.effective_affinity(any_owner),
        Ok(IrqAffinity::Any)
    );
}

#[test]
fn housekeeping_default_observer_keeps_existing_shared_target() {
    let ops = MockOps::with_cpus(2);
    let mut housekeeping_cpus = CpuMask::empty();
    housekeeping_cpus.insert(CpuId(0));
    housekeeping_cpus.insert(CpuId(1));
    let registry = Registry::with_housekeeping(ops.clone(), housekeeping_cpus, CpuId(1)).unwrap();
    let owner_calls = AtomicUsize::new(0);
    let observer_calls = AtomicUsize::new(0);
    let target = irq(51);

    let owner = registry
        .request(
            target,
            count_request(&owner_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    ops.clear_calls();

    let observer = registry
        .request(
            target,
            count_request(&observer_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Default),
        )
        .unwrap();
    assert!(
        ops.write_calls().is_empty(),
        "housekeeping observer rewrote the existing shared target: {:?}",
        ops.calls()
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    let outcome = registry.dispatch(target, CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert_eq!(outcome.called, 2);
    assert_eq!(owner_calls.load(Ordering::SeqCst), 1);
    assert_eq!(observer_calls.load(Ordering::SeqCst), 1);
    registry.free(observer).unwrap();
    registry.free(owner).unwrap();
}

#[test]
fn conflicting_registration_is_rejected_before_hardware_writes() {
    let ops = MockOps::with_cpus(1);
    let registry = Registry::new(ops.clone());
    let owner_calls = AtomicUsize::new(0);
    let rejected_calls = AtomicUsize::new(0);
    let target = irq(52);

    let owner = registry
        .request(target, count_request(&owner_calls))
        .unwrap();
    ops.clear_calls();

    let err = registry
        .request(
            target,
            count_request(&rejected_calls).share_mode(ShareMode::Shared),
        )
        .unwrap_err();
    assert_eq!(err, IrqError::Busy);
    assert!(
        ops.write_calls().is_empty(),
        "conflicting registration wrote hardware before rejecting: {:?}",
        ops.calls()
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));

    let outcome = registry.dispatch(target, CpuId(0), IrqOrigin::Kernel);
    assert!(outcome.handled);
    assert_eq!(outcome.called, 1);
    assert_eq!(owner_calls.load(Ordering::SeqCst), 1);
    assert_eq!(rejected_calls.load(Ordering::SeqCst), 0);
    registry.free(owner).unwrap();
}

#[test]
fn failed_hardware_restore_does_not_disturb_existing_shared_line() {
    let ops = MockOps::with_cpus(2);
    let registry = Registry::new(ops.clone());
    let owner_calls = AtomicUsize::new(0);
    let observer_calls = AtomicUsize::new(0);
    let target = irq(53);

    let owner = registry
        .request(
            target,
            count_request(&owner_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    ops.fail_next_set_enabled(raw_irq(target), None, true);
    ops.clear_calls();

    let observer = registry
        .request(
            target,
            count_request(&observer_calls)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0)))
                .auto_enable(AutoEnable::No),
        )
        .expect("shared append must not mask and restore an unchanged enabled line");
    assert!(
        ops.write_calls().is_empty(),
        "shared append wrote hardware: {:?}",
        ops.calls()
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    let outcome = registry.dispatch(target, CpuId(0), IrqOrigin::Kernel);
    assert_eq!(outcome.called, 1);
    assert_eq!(owner_calls.load(Ordering::SeqCst), 1);
    assert_eq!(observer_calls.load(Ordering::SeqCst), 0);

    registry.enable(observer).unwrap();
    assert!(
        ops.write_calls().is_empty(),
        "enabling a shared action toggled an already enabled line: {:?}",
        ops.calls()
    );
    let outcome = registry.dispatch(target, CpuId(0), IrqOrigin::Kernel);
    assert_eq!(outcome.called, 2);
    assert_eq!(owner_calls.load(Ordering::SeqCst), 2);
    assert_eq!(observer_calls.load(Ordering::SeqCst), 1);
    registry.free(observer).unwrap();
    registry.free(owner).unwrap();
}

#[test]
fn close_global_target_observes_inflight_registration_reservation() {
    static REQUEST_CALLS: AtomicUsize = AtomicUsize::new(0);

    let ops = MockOps::with_cpus(2);
    let mut housekeeping_cpus = CpuMask::empty();
    housekeeping_cpus.insert(CpuId(0));
    housekeeping_cpus.insert(CpuId(1));
    let registry =
        Arc::new(Registry::with_housekeeping(ops.clone(), housekeeping_cpus, CpuId(0)).unwrap());
    let target = irq(54);
    let gate = ops.gate_set_enabled(raw_irq(target), None, false);

    let request_registry = registry.clone();
    let request = thread::spawn(move || {
        request_registry.request(
            target,
            count_request(&REQUEST_CALLS).placement(IrqPlacement::Fixed(CpuId(1))),
        )
    });
    gate.entered.wait();
    let closed = registry.close_global_target(CpuId(1));
    gate.release.wait();
    let registration = request.join().unwrap();

    assert_eq!(closed, Err(IrqError::Busy));
    let registered = registration.expect("registration should commit after close is rejected");
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    registry.free(registered).unwrap();
}

#[test]
fn placement_selection_uses_housekeeping_preferences_and_reachability() {
    let ops = MockOps::with_cpus(3);
    let mut housekeeping_cpus = CpuMask::empty();
    housekeeping_cpus.insert(CpuId(0));
    housekeeping_cpus.insert(CpuId(1));
    let registry = Registry::with_housekeeping(ops.clone(), housekeeping_cpus, CpuId(1)).unwrap();
    let counter = AtomicUsize::new(0);

    let default = registry.request(irq(60), count_request(&counter)).unwrap();
    assert_eq!(
        registry.effective_affinity(default),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(irq(60))),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );

    let preferred = registry
        .request(
            irq(61),
            count_request(&counter).placement(IrqPlacement::Prefer(CpuId(0))),
        )
        .unwrap();
    assert_eq!(
        registry.effective_affinity(preferred),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(irq(61))),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    ops.set_online(1, false);
    let fallback = registry.request(irq(62), count_request(&counter)).unwrap();
    assert_eq!(
        registry.effective_affinity(fallback),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(irq(62))),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    ops.set_online(1, true);
    let mut allowed = CpuMask::empty();
    allowed.insert(CpuId(0));
    allowed.insert(CpuId(1));
    ops.set_reachable(63, allowed);
    let preferred_fallback = registry
        .request(
            irq(63),
            count_request(&counter).placement(IrqPlacement::Prefer(CpuId(2))),
        )
        .unwrap();
    assert_eq!(registry.reachable_cpus(irq(63)), Ok(allowed));
    assert_eq!(
        registry.effective_affinity(preferred_fallback),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(irq(63))),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );

    assert_eq!(
        registry.request(
            irq(64),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(2))),
        ),
        Err(IrqError::InvalidCpu)
    );

    ops.set_reachable(65, CpuMask::from_cpu(CpuId(0)));
    assert_eq!(
        registry.request(
            irq(65),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(1))),
        ),
        Err(IrqError::InvalidCpu)
    );

    ops.set_reachable(66, CpuMask::empty());
    assert_eq!(
        registry.request(
            irq(66),
            count_request(&counter).placement(IrqPlacement::Prefer(CpuId(0))),
        ),
        Err(IrqError::InvalidCpu)
    );

    ops.fail_reachable_cpus(true);
    assert_eq!(
        registry.request(irq(67), count_request(&counter)),
        Err(IrqError::Controller)
    );
    ops.fail_reachable_cpus(false);
}

#[test]
fn default_request_adopts_platform_fixed_target_without_rewriting() {
    let ops = MockOps::with_cpus(2);
    let target = irq(68);
    ops.set_target_affinity(raw_irq(target), IrqAffinity::Fixed(CpuId(1)));
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    ops.clear_calls();

    let handle = registry.request(target, count_request(&counter)).unwrap();

    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.write_calls(),
        vec![
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: false,
            },
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: true,
            },
        ]
    );
}

#[test]
fn prefer_defers_activation_until_target_cpu_comes_online() {
    let ops = MockOps::with_cpus(2);
    ops.set_online(0, false);
    ops.set_online(1, false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let target = irq(70);

    let handle = registry
        .request(
            target,
            count_request(&counter)
                .placement(IrqPlacement::Prefer(CpuId(1)))
                .auto_enable(AutoEnable::No),
        )
        .unwrap();

    assert!(!ops.hardware_line_enabled(raw_irq(target), None));
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.write_calls(),
        vec![
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: false,
            },
            OpCall::SetAffinity {
                irq: raw_irq(target),
                affinity: IrqAffinity::Fixed(CpuId(1)),
            },
        ]
    );
    assert_eq!(registry.close_global_target(CpuId(1)), Err(IrqError::Busy));

    ops.clear_calls();
    registry.enable(handle).unwrap();
    assert!(ops.write_calls().is_empty());
    assert!(!ops.hardware_line_enabled(raw_irq(target), None));

    ops.fail_next_set_enabled(raw_irq(target), None, true);
    ops.set_online(1, true);
    assert_eq!(registry.cpu_online(CpuId(1)), Err(IrqError::Controller));
    assert!(!ops.hardware_line_enabled(raw_irq(target), None));

    ops.fail_next_set_enabled(raw_irq(target), None, true);
    assert_eq!(registry.enable(handle), Err(IrqError::Controller));
    assert!(!ops.hardware_line_enabled(raw_irq(target), None));
    assert_eq!(registry.close_global_target(CpuId(1)), Err(IrqError::Busy));

    ops.clear_calls();
    registry.cpu_online(CpuId(1)).unwrap();
    assert_eq!(
        ops.write_calls(),
        vec![OpCall::SetEnabled {
            irq: raw_irq(target),
            cpu: None,
            enabled: true,
        }]
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    assert_eq!(
        registry
            .dispatch(target, CpuId(1), IrqOrigin::Kernel)
            .called,
        1
    );
    assert!(registry.status(handle).unwrap().line_enabled);

    // A migration failure that restores a deferred target while its CPU came
    // online during the mask gate must not lose that CPU's deferred enable.
    let migration_target = irq(97);
    let migration_ops = MockOps::with_cpus(2);
    migration_ops.set_current_cpu(0);
    migration_ops.set_online(0, false);
    migration_ops.set_online(1, false);
    let migration_registry = Arc::new(Registry::new(migration_ops.clone()));
    let migration_counter = AtomicUsize::new(0);
    let migration_handle = migration_registry
        .request(
            migration_target,
            count_request(&migration_counter)
                .placement(IrqPlacement::Prefer(CpuId(1)))
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    migration_registry.enable(migration_handle).unwrap();
    migration_ops.set_online(0, true);
    migration_registry.cpu_online(CpuId(0)).unwrap();
    migration_ops.fail_next_set_enabled(raw_irq(migration_target), None, true);
    let gate = migration_ops.gate_set_enabled(raw_irq(migration_target), None, false);
    let migration_registry_thread = migration_registry.clone();
    let migration = thread::spawn(move || {
        migration_registry_thread.set_affinity(migration_handle, IrqPlacement::Fixed(CpuId(0)))
    });
    gate.entered.wait();
    migration_ops.set_online(1, true);
    let (wake_tx, wake_rx) = mpsc::channel();
    migration_ops.set_relax_probe(wake_tx.clone());
    let online_registry = migration_registry.clone();
    let online = thread::spawn(move || {
        let result = online_registry.cpu_online(CpuId(1));
        let _ = wake_tx.send(TestWake::Done(result));
        result
    });
    let (waited, early_result) = match wake_rx.recv().unwrap() {
        TestWake::Relax => (true, None),
        TestWake::Done(result) => (false, Some(result)),
    };
    gate.release.wait();
    let migration_result = migration.join().unwrap();
    let online_result = if let Some(result) = early_result {
        result
    } else {
        online.join().unwrap()
    };
    assert!(
        waited,
        "CPU 1 did not wait for the in-flight migration: {online_result:?}"
    );
    assert_eq!(migration_result, Err(IrqError::Controller));
    online_result.unwrap();
    assert_eq!(
        migration_registry.effective_affinity(migration_handle),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        migration_ops.target_affinity(raw_irq(migration_target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(migration_ops.hardware_line_enabled(raw_irq(migration_target), None));
    assert_eq!(
        migration_registry
            .dispatch(migration_target, CpuId(1), IrqOrigin::Kernel)
            .called,
        1
    );
}

#[test]
fn shared_append_enables_only_when_desired_changes() {
    let ops = MockOps::with_cpus(2);
    let target = irq(71);
    ops.set_line_enabled(raw_irq(target), None, false);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    let first = registry
        .request(
            target,
            count_request(&counter)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0)))
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    assert_eq!(
        ops.write_calls(),
        vec![
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: false,
            },
            OpCall::SetAffinity {
                irq: raw_irq(target),
                affinity: IrqAffinity::Fixed(CpuId(0)),
            },
        ]
    );
    assert_eq!(
        registry.effective_affinity(first),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );

    ops.clear_calls();
    let second = registry
        .request(
            target,
            count_request(&counter)
                .share_mode(ShareMode::Shared)
                .auto_enable(AutoEnable::No),
        )
        .unwrap();
    assert!(ops.write_calls().is_empty());
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );

    ops.clear_calls();
    let third = registry
        .request(
            target,
            count_request(&counter).share_mode(ShareMode::Shared),
        )
        .unwrap();
    assert_eq!(
        ops.write_calls(),
        vec![OpCall::SetEnabled {
            irq: raw_irq(target),
            cpu: None,
            enabled: true,
        }]
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        registry
            .dispatch(target, CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );
    registry.free(third).unwrap();
    registry.free(second).unwrap();
    registry.free(first).unwrap();
}

#[test]
fn migration_honors_other_fixed_constraint_and_preserves_policy_on_failure() {
    let ops = MockOps::with_cpus(3);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let target = irq(72);

    let owner = registry
        .request(
            target,
            count_request(&counter)
                .share_mode(ShareMode::Shared)
                .placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    let observer = registry
        .request(
            target,
            count_request(&counter).share_mode(ShareMode::Shared),
        )
        .unwrap();
    ops.clear_calls();

    registry
        .set_affinity(observer, IrqPlacement::Prefer(CpuId(1)))
        .unwrap();
    assert!(ops.write_calls().is_empty());
    assert_eq!(
        registry.effective_affinity(observer),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );

    assert_eq!(
        registry.set_affinity(observer, IrqPlacement::Fixed(CpuId(1))),
        Err(IrqError::Busy)
    );
    assert!(ops.write_calls().is_empty());
    assert_eq!(
        registry.effective_affinity(observer),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );

    registry
        .set_affinity(observer, IrqPlacement::Fixed(CpuId(0)))
        .unwrap();
    assert!(ops.write_calls().is_empty());
    registry
        .set_affinity(observer, IrqPlacement::Prefer(CpuId(1)))
        .unwrap();
    assert!(ops.write_calls().is_empty());

    ops.clear_calls();
    registry
        .set_affinity(owner, IrqPlacement::Prefer(CpuId(1)))
        .unwrap();
    assert_eq!(
        ops.write_calls(),
        vec![
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: false,
            },
            OpCall::SetAffinity {
                irq: raw_irq(target),
                affinity: IrqAffinity::Fixed(CpuId(1)),
            },
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: true,
            },
        ]
    );
    assert_eq!(
        registry.effective_affinity(owner),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        registry.effective_affinity(observer),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));

    ops.fail_next_set_affinity(raw_irq(target), IrqAffinity::Fixed(CpuId(2)));
    assert_eq!(
        registry.set_affinity(owner, IrqPlacement::Fixed(CpuId(2))),
        Err(IrqError::Controller)
    );
    assert_eq!(
        registry.effective_affinity(owner),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));

    ops.clear_calls();
    registry
        .set_affinity(observer, IrqPlacement::Fixed(CpuId(2)))
        .unwrap();
    assert_eq!(
        registry.effective_affinity(owner),
        Ok(IrqAffinity::Fixed(CpuId(2)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(2)))
    );
    registry.free(observer).unwrap();
    registry.free(owner).unwrap();
}

#[test]
fn migration_and_target_close_coordinate_with_cpu_offline_admission() {
    let ops = MockOps::with_cpus(3);
    let registry = Arc::new(Registry::new(ops.clone()));
    let counter = AtomicUsize::new(0);
    let target = irq(73);
    let handle = registry
        .request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    let gate = ops.gate_set_enabled(raw_irq(target), None, false);

    let migration_registry = registry.clone();
    let migration = thread::spawn(move || {
        migration_registry.set_affinity(handle, IrqPlacement::Fixed(CpuId(1)))
    });
    gate.entered.wait();
    let old_closed = registry.close_global_target(CpuId(0));
    let new_closed = registry.close_global_target(CpuId(1));
    let shared_during_migration = registry.request(
        target,
        count_request(&counter).share_mode(ShareMode::Shared),
    );
    gate.release.wait();
    migration.join().unwrap().unwrap();

    assert_eq!(old_closed, Err(IrqError::Busy));
    assert_eq!(new_closed, Err(IrqError::Busy));
    assert_eq!(shared_during_migration, Err(IrqError::Busy));
    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));

    registry.close_global_target(CpuId(0)).unwrap();
    ops.set_online(0, false);
    registry.cpu_offline(CpuId(0)).unwrap();
    assert_eq!(
        registry.set_affinity(handle, IrqPlacement::Fixed(CpuId(0))),
        Err(IrqError::CpuOffline)
    );
    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(registry.close_global_target(CpuId(1)), Err(IrqError::Busy));

    registry.reopen_global_target(CpuId(0));
    ops.set_online(0, true);
    registry.cpu_online(CpuId(0)).unwrap();
    registry
        .set_affinity(handle, IrqPlacement::Fixed(CpuId(0)))
        .unwrap();
    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    registry.free(handle).unwrap();
}

#[test]
fn failed_mask_reports_state_unknown_and_keeps_target_reserved() {
    let ops = MockOps::with_cpus(1);
    let counter = AtomicUsize::new(0);
    let target = irq(74);
    ops.fail_set_enabled(raw_irq(target), None, false);
    let registry = Registry::new(ops.clone());

    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::StateUnknown,
    };
    assert_eq!(
        registry.request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0)))
        ),
        Err(expected)
    );
    assert_eq!(
        registry
            .dispatch(target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert!(!ops.calls().contains(&OpCall::SetEnabled {
        irq: raw_irq(target),
        cpu: None,
        enabled: true,
    }));
    assert_eq!(registry.close_global_target(CpuId(0)), Err(IrqError::Busy));

    let calls = ops.calls();
    assert_eq!(
        registry.request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0)))
        ),
        Err(expected)
    );
    assert_eq!(ops.calls(), calls);

    // A faulted line whose platform target stays Any has an unknown target
    // and must keep every CPU out of global route admission.
    let unknown_ops = MockOps::with_cpus(2);
    let unknown_target = irq(81);
    unknown_ops.fail_set_enabled(raw_irq(unknown_target), None, false);
    let unknown_registry = Registry::new(unknown_ops.clone());
    assert_eq!(
        unknown_registry.request(unknown_target, count_request(&counter)),
        Err(expected)
    );
    assert_eq!(
        unknown_registry.close_global_target(CpuId(0)),
        Err(IrqError::Busy)
    );
    assert_eq!(
        unknown_registry.close_global_target(CpuId(1)),
        Err(IrqError::Busy)
    );
    assert_eq!(
        unknown_registry
            .dispatch(unknown_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
}

#[test]
fn unavailable_line_snapshot_rejects_retarget_before_writes() {
    let ops = MockOps::with_cpus(2);
    let counter = AtomicUsize::new(0);
    ops.set_line_state_unsupported(true);
    let registry = Registry::new(ops.clone());

    assert_eq!(
        registry.request(
            irq(75),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(1))),
        ),
        Err(IrqError::Unsupported)
    );
    assert!(ops.write_calls().is_empty());

    let default = registry.request(irq(76), count_request(&counter)).unwrap();
    assert_eq!(registry.effective_affinity(default), Ok(IrqAffinity::Any));
    assert!(ops.hardware_line_enabled(raw_irq(irq(76)), None));

    let failing_ops = MockOps::with_cpus(2);
    failing_ops.fail_line_state(true);
    let failing_registry = Registry::new(failing_ops.clone());
    assert_eq!(
        failing_registry.request(
            irq(75),
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(1))),
        ),
        Err(IrqError::Controller)
    );
    assert!(failing_ops.write_calls().is_empty());

    let blind_ops = MockOps::with_cpus(2);
    blind_ops.set_line_state_unsupported(true);
    blind_ops.set_unsupported_status(true);
    let blind_registry = Registry::new(blind_ops.clone());
    assert_eq!(
        blind_registry.request(irq(87), count_request(&counter)),
        Err(IrqError::Unsupported)
    );
    assert!(blind_ops.write_calls().is_empty());
}

#[test]
fn failed_migration_restores_target_line_and_policy() {
    let ops = MockOps::with_cpus(2);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let target = irq(77);
    let handle = registry
        .request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    ops.clear_calls();

    ops.fail_next_set_affinity(raw_irq(target), IrqAffinity::Fixed(CpuId(1)));
    assert_eq!(
        registry.set_affinity(handle, IrqPlacement::Fixed(CpuId(1))),
        Err(IrqError::Controller)
    );
    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    assert_eq!(
        ops.write_calls(),
        vec![
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: false,
            },
            OpCall::SetAffinity {
                irq: raw_irq(target),
                affinity: IrqAffinity::Fixed(CpuId(1)),
            },
            OpCall::SetAffinity {
                irq: raw_irq(target),
                affinity: IrqAffinity::Fixed(CpuId(0)),
            },
            OpCall::SetEnabled {
                irq: raw_irq(target),
                cpu: None,
                enabled: true,
            },
        ]
    );
    assert_eq!(
        registry
            .dispatch(target, CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );

    registry
        .set_affinity(handle, IrqPlacement::Fixed(CpuId(1)))
        .unwrap();
    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(1)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    registry.free(handle).unwrap();

    // An active MSI endpoint cannot be masked by the controller. Its
    // Unsupported rejection performs no write, so migration must leave the
    // existing handler, target, and enabled line intact instead of faulting.
    let msi_ops = MockOps::with_cpus(2);
    let msi_registry = Registry::new(msi_ops.clone());
    let msi_counter = AtomicUsize::new(0);
    let msi_target = irq(82);
    let msi_handle = msi_registry
        .request(
            msi_target,
            count_request(&msi_counter).placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    msi_ops.clear_calls();
    msi_ops.fail_set_enabled_with(raw_irq(msi_target), None, false, IrqError::Unsupported);

    assert_eq!(
        msi_registry.set_affinity(msi_handle, IrqPlacement::Fixed(CpuId(1))),
        Err(IrqError::Unsupported)
    );
    assert_eq!(
        msi_registry.effective_affinity(msi_handle),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        msi_ops.target_affinity(raw_irq(msi_target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );
    assert!(msi_ops.hardware_line_enabled(raw_irq(msi_target), None));
    assert_eq!(
        msi_ops.write_calls(),
        vec![OpCall::SetEnabled {
            irq: raw_irq(msi_target),
            cpu: None,
            enabled: false,
        }]
    );
    assert_eq!(
        msi_registry
            .dispatch(msi_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );
    assert_eq!(msi_counter.load(Ordering::SeqCst), 1);
    assert_eq!(
        msi_registry.close_global_target(CpuId(0)),
        Err(IrqError::Busy)
    );

    // Unsupported is only a no-write refusal when the controller's line
    // snapshot confirms the state is unchanged. A side-effecting rejection
    // must still isolate the line as StateUnknown.
    let side_ops = MockOps::with_cpus(2);
    let side_registry = Registry::new(side_ops.clone());
    let side_counter = AtomicUsize::new(0);
    let side_target = irq(83);
    let side_handle = side_registry
        .request(
            side_target,
            count_request(&side_counter).placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    side_ops.clear_calls();
    side_ops.fail_set_enabled_after_write_with(
        raw_irq(side_target),
        None,
        false,
        IrqError::Unsupported,
    );
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Unsupported,
        rollback: IrqErrorKind::StateUnknown,
    };
    assert_eq!(
        side_registry.set_affinity(side_handle, IrqPlacement::Fixed(CpuId(1))),
        Err(expected)
    );
    assert_eq!(side_registry.effective_affinity(side_handle), Err(expected));
    assert!(!side_ops.hardware_line_enabled(raw_irq(side_target), None));
    assert_eq!(
        side_registry
            .dispatch(side_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        side_registry.close_global_target(CpuId(0)),
        Err(IrqError::Busy)
    );
    assert_eq!(
        side_registry.close_global_target(CpuId(1)),
        Err(IrqError::Busy)
    );
}

#[test]
fn failed_migration_rollback_isolates_line_and_rejects_enable() {
    let ops = MockOps::with_cpus(2);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);
    let target = irq(78);
    let handle = registry
        .request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();

    ops.fail_set_affinity();
    let expected = IrqError::Recovery {
        source: IrqErrorKind::Controller,
        rollback: IrqErrorKind::Controller,
    };
    assert_eq!(
        registry.set_affinity(handle, IrqPlacement::Fixed(CpuId(1))),
        Err(expected)
    );
    assert_eq!(registry.effective_affinity(handle), Err(expected));
    assert_eq!(
        registry
            .dispatch(target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(registry.enable(handle), Err(expected));
    assert_eq!(registry.close_global_target(CpuId(0)), Err(IrqError::Busy));
    assert_eq!(registry.close_global_target(CpuId(1)), Err(IrqError::Busy));

    // Migrating Any to Fixed and failing both unmask and old-target restore
    // must keep the old Any potential target covered by fault isolation.
    let any_ops = MockOps::with_cpus(2);
    let any_registry = Registry::new(any_ops.clone());
    let any_counter = AtomicUsize::new(0);
    let any_target = irq(84);
    let any_handle = any_registry
        .request(any_target, count_request(&any_counter))
        .unwrap();
    assert_eq!(
        any_registry.effective_affinity(any_handle),
        Ok(IrqAffinity::Any)
    );
    assert_eq!(any_registry.close_global_target(CpuId(0)), Ok(()));
    any_registry.reopen_global_target(CpuId(0));

    any_ops.fail_next_set_enabled(raw_irq(any_target), None, true);
    any_ops.fail_next_set_affinity(raw_irq(any_target), IrqAffinity::Any);
    assert_eq!(
        any_registry.set_affinity(any_handle, IrqPlacement::Fixed(CpuId(1))),
        Err(expected)
    );
    assert_eq!(any_registry.effective_affinity(any_handle), Err(expected));
    assert_eq!(
        any_registry
            .dispatch(any_target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(
        any_registry.close_global_target(CpuId(0)),
        Err(IrqError::Busy)
    );
    assert_eq!(
        any_registry.close_global_target(CpuId(1)),
        Err(IrqError::Busy)
    );
}

#[test]
fn failed_request_enable_removes_action_and_restores_target_for_retry() {
    let ops = MockOps::with_cpus(2);
    let target = irq(79);
    ops.fail_next_set_enabled(raw_irq(target), None, true);
    let registry = Registry::new(ops.clone());
    let counter = AtomicUsize::new(0);

    assert_eq!(
        registry.request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0)))
        ),
        Err(IrqError::Controller)
    );
    assert_eq!(
        registry
            .dispatch(target, CpuId(0), IrqOrigin::Kernel)
            .called,
        0
    );
    assert_eq!(ops.target_affinity(raw_irq(target)), Some(IrqAffinity::Any));
    assert!(ops.hardware_line_enabled(raw_irq(target), None));

    let handle = registry
        .request(
            target,
            count_request(&counter).placement(IrqPlacement::Fixed(CpuId(0))),
        )
        .unwrap();
    assert_eq!(
        registry.effective_affinity(handle),
        Ok(IrqAffinity::Fixed(CpuId(0)))
    );
    assert_eq!(
        ops.target_affinity(raw_irq(target)),
        Some(IrqAffinity::Fixed(CpuId(0)))
    );
    assert!(ops.hardware_line_enabled(raw_irq(target), None));
    assert_eq!(
        registry
            .dispatch(target, CpuId(0), IrqOrigin::Kernel)
            .called,
        1
    );
    registry.free(handle).unwrap();

    // A platform-owned line that is already Fixed(1) and enabled must restore
    // that real target and line state after a failed first default request.
    // A later unavailable line_state cannot turn stale metadata into a proven
    // single target: Default keeps the platform Any route when is_enabled is
    // readable and no target write is needed.
    let owned_ops = MockOps::with_cpus(2);
    let owned_target = irq(85);
    owned_ops.set_target_affinity(raw_irq(owned_target), IrqAffinity::Fixed(CpuId(1)));
    owned_ops.set_line_enabled(raw_irq(owned_target), None, true);
    owned_ops.fail_next_set_enabled(raw_irq(owned_target), None, true);
    let owned_registry = Registry::new(owned_ops.clone());
    let owned_counter = AtomicUsize::new(0);

    assert_eq!(
        owned_registry.request(owned_target, count_request(&owned_counter)),
        Err(IrqError::Controller)
    );
    assert_eq!(
        owned_ops.target_affinity(raw_irq(owned_target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(owned_ops.hardware_line_enabled(raw_irq(owned_target), None));

    owned_ops.set_line_state_unsupported(true);
    let owned_handle = owned_registry
        .request(
            owned_target,
            count_request(&owned_counter).auto_enable(AutoEnable::No),
        )
        .unwrap();
    assert_eq!(
        owned_registry.effective_affinity(owned_handle),
        Ok(IrqAffinity::Any)
    );
    assert_eq!(
        owned_ops.target_affinity(raw_irq(owned_target)),
        Some(IrqAffinity::Fixed(CpuId(1)))
    );
    assert!(owned_ops.hardware_line_enabled(raw_irq(owned_target), None));
    assert!(owned_registry.status(owned_handle).unwrap().line_enabled);
    owned_registry.free(owned_handle).unwrap();
}
