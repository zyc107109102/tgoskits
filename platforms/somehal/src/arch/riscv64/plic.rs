use alloc::{format, sync::Arc, vec, vec::Vec};
use core::num::NonZeroU32;

use ax_lazyinit::OnceLock;
use ax_riscv_plic::{Plic, PlicError, PlicIrqHandler};
use ax_sync::RawSpinLock;
use rdif_intc::Interface;
use rdrive::{
    DriverGeneric, Phandle, module_driver,
    probe::{OnProbeError, fdt::NodeType},
    register::{FdtInfo, ProbeFdt},
};
use riscv::register::{sie, sip};
use sbi_rt::HartMask;

use crate::{
    common::ioremap_owned,
    cpu::current_cpu_idx,
    cpu_endpoints::{CpuEndpoints, CpuEndpointsBuilder},
    irq::{HwIrq, IrqAffinity, IrqDomainId, IrqDomainKind, IrqError, IrqId},
    irq_routing::{
        PLIC_SOURCE_ID_MAX, PlicContextId, PlicContextPlan, PlicSourceCount, PlicTopologyError,
        RISCV_S_EXT_IRQ, RISCV_S_SOFT_IRQ, RISCV_S_TIMER_IRQ, RiscvTrapIrq, classify_riscv_trap,
        parse_interrupt_pairs, plan_plic_contexts, riscv_cpu_local_irq_from_raw,
        riscv_plic_hwirq_from_source, riscv_source_from_plic_hwirq,
    },
    plic_control::{PlicControl, PlicGates, PlicRegisters},
};

const DEFAULT_PLIC_SIZE: usize = ax_riscv_plic::REGISTERS_SIZE;

/// Frozen logical-CPU to PLIC endpoint mapping.
///
/// Published once after all PreKernel PLIC probes complete. Hard-IRQ entry
/// reads this table with one current-CPU lookup and never queries rdrive or
/// the domain registry.
static CPU_ENDPOINTS: OnceLock<CpuEndpoints<PlicEndpoint>> = OnceLock::new();

module_driver!(
    name: "RISC-V PLIC",
    level: ProbeLevel::PreKernel,
    priority: ProbePriority::INTC,
    probe_kinds: &[ProbeKind::Fdt {
        compatibles: &[
            "riscv,plic0",
            "sifive,plic-1.0.0",
            "starfive,jh7110-plic",
        ],
        on_probe: probe_plic
    }],
);

pub fn systick_irq() -> rdrive::IrqId {
    RISCV_S_TIMER_IRQ.into()
}

/// Returns whether `domain` identifies a registered RISC-V PLIC root.
///
/// This is a control-plane classification; hard-IRQ claim uses the endpoint
/// identity instead.
pub(super) fn is_plic_domain(domain: IrqDomainId) -> bool {
    crate::irq::domain_is_kind(domain, IrqDomainKind::RiscvPlic)
}

pub fn local_irq_set_enable(irq: rdrive::IrqId, enable: bool) -> Result<(), crate::irq::IrqError> {
    let raw: usize = irq.into();
    match raw {
        RISCV_S_TIMER_IRQ => unsafe {
            if enable {
                sie::set_stimer();
            } else {
                sie::clear_stimer();
            }
            Ok(())
        },
        RISCV_S_SOFT_IRQ => unsafe {
            if enable {
                sie::set_ssoft();
            } else {
                sie::clear_ssoft();
            }
            Ok(())
        },
        RISCV_S_EXT_IRQ => {
            if enable && !current_cpu_has_endpoint() {
                warn!("cannot enable S-mode external interrupts for a CPU without a PLIC endpoint");
                return Err(crate::irq::IrqError::Controller);
            }
            unsafe {
                if enable {
                    sie::set_sext();
                } else {
                    sie::clear_sext();
                }
            }
            Ok(())
        }
        other => {
            warn!("unsupported RISC-V local IRQ {other:#x}");
            Err(crate::irq::IrqError::InvalidIrq)
        }
    }
}

/// A stable, immutable register capability for one PLIC instance.
///
/// The instance, frozen CPU endpoints and completion tokens share this port.
/// It owns the MMIO mapping lease so the mapping cannot be released while a
/// claim still needs to complete. Control transactions and completion run
/// through one gate set, so a routing change and a completion of the same
/// source are never interleaved.
struct PlicRegisterPort {
    handler: PlicIrqHandler,
    sources: usize,
    gates: PlicGates,
    _mapping: mmio_api::Mmio,
}

impl PlicRegisterPort {
    fn init_context(&self, context: PlicContextId) -> Result<(), PlicError> {
        self.handler.init_by_context(context.ordinal())
    }

    /// Completes one real claim through the shared register port.
    fn complete_claim(&self, context: PlicContextId, source: NonZeroU32) -> bool {
        let gate = match self.gates.lock_source(self, source) {
            Ok(gate) => gate,
            Err(error) => {
                warn!(
                    "refuse to complete out-of-range PLIC source {} in context {}: {error:?}",
                    source.get(),
                    context.ordinal()
                );
                return false;
            }
        };
        match gate.complete(context.ordinal()) {
            Ok(()) => true,
            Err(error) => {
                warn!(
                    "failed to complete PLIC source {} in context {}: {error:?}",
                    source.get(),
                    context.ordinal()
                );
                false
            }
        }
    }
}

impl PlicRegisters for PlicRegisterPort {
    fn source_count(&self) -> usize {
        self.sources
    }

    fn set_priority(&self, source: NonZeroU32, value: u32) -> Result<(), IrqError> {
        self.handler.set_priority(source, value).map_err(plic_error)
    }

    fn priority(&self, source: NonZeroU32) -> Result<u32, IrqError> {
        self.handler.get_priority(source).map_err(plic_error)
    }

    fn enable(&self, source: NonZeroU32, context: usize) -> Result<(), IrqError> {
        self.handler.enable(source, context).map_err(plic_error)
    }

    fn disable(&self, source: NonZeroU32, context: usize) -> Result<(), IrqError> {
        self.handler.disable(source, context).map_err(plic_error)
    }

    fn is_enabled(&self, source: NonZeroU32, context: usize) -> Result<bool, IrqError> {
        self.handler.is_enabled(source, context).map_err(plic_error)
    }

    fn complete(&self, source: NonZeroU32, context: usize) -> Result<(), IrqError> {
        self.handler.complete(context, source).map_err(plic_error)
    }
}

/// One probed PLIC instance: controller identity, stable register port and the
/// single immutable CPU-to-context truth used to derive endpoints.
struct PlicInstance {
    domain: IrqDomainId,
    register_port: Arc<PlicRegisterPort>,
    contexts: Arc<CpuEndpoints<PlicContextId>>,
}

/// One frozen route entry for a logical CPU.
struct PlicEndpoint {
    domain: IrqDomainId,
    register_port: Arc<PlicRegisterPort>,
    context: PlicContextId,
}

impl PlicEndpoint {
    fn claim(&self) -> Option<PlicClaim> {
        let source = match self.register_port.handler.claim(self.context.ordinal()) {
            Ok(source) => source?,
            Err(error) => {
                warn!(
                    "failed to claim PLIC context {}: {error:?}",
                    self.context.ordinal()
                );
                return None;
            }
        };
        Some(PlicClaim {
            domain: self.domain,
            register_port: Arc::clone(&self.register_port),
            context: self.context,
            source,
            completed: false,
        })
    }

    fn init_context(&self) -> Result<(), PlicError> {
        self.register_port.init_context(self.context)
    }
}

/// One in-flight external IRQ transaction.
///
/// The token owns the original controller identity, context and source, and
/// completes through the port it was claimed from. It never re-queries the
/// current CPU or the domain registry.
pub(crate) struct PlicClaim {
    domain: IrqDomainId,
    register_port: Arc<PlicRegisterPort>,
    context: PlicContextId,
    source: NonZeroU32,
    completed: bool,
}

impl PlicClaim {
    /// Returns the complete host identity of the claimed transaction.
    pub(crate) fn id(&self) -> IrqId {
        IrqId::new(self.domain, HwIrq(self.source.get()))
    }

    /// Attempts the hardware completion without losing the claim owner.
    ///
    /// On failure the claim is returned so a platform slot can keep it for a
    /// retry instead of publishing an empty completion state. Dropping the
    /// returned claim performs one best-effort completion through `Drop`.
    pub(crate) fn try_complete(mut self) -> Result<(), Self> {
        if self.register_port.complete_claim(self.context, self.source) {
            self.completed = true;
            Ok(())
        } else {
            Err(self)
        }
    }
}

impl Drop for PlicClaim {
    fn drop(&mut self) {
        if !self.completed {
            self.register_port.complete_claim(self.context, self.source);
        }
    }
}

pub struct ActiveIrq {
    irq: IrqId,
    completion: Option<PlicClaim>,
}

impl ActiveIrq {
    const fn new(irq: IrqId, completion: Option<PlicClaim>) -> Self {
        Self { irq, completion }
    }

    pub fn id(&self) -> IrqId {
        self.irq
    }

    pub(super) fn has_plic_claim(&self) -> bool {
        self.completion.is_some()
    }

    pub(super) fn take_plic_claim(&mut self) -> Option<PlicClaim> {
        self.completion.take()
    }
}

pub fn begin_irq(raw: usize) -> Option<ActiveIrq> {
    match classify_riscv_trap(raw) {
        RiscvTrapIrq::Timer => Some(ActiveIrq::new(
            riscv_cpu_local_irq_from_raw(RISCV_S_TIMER_IRQ)
                .expect("RISC-V timer trap cause must be a CPU-local IRQ"),
            None,
        )),
        RiscvTrapIrq::Ipi => {
            unsafe {
                sip::clear_ssoft();
            }
            Some(ActiveIrq::new(
                riscv_cpu_local_irq_from_raw(RISCV_S_SOFT_IRQ)
                    .expect("RISC-V IPI trap cause must be a CPU-local IRQ"),
                None,
            ))
        }
        RiscvTrapIrq::External => begin_external_irq(),
        RiscvTrapIrq::UnknownInterrupt { cause } => {
            warn!("unsupported RISC-V interrupt cause {cause}");
            None
        }
        RiscvTrapIrq::BareSource(source) => {
            warn!("ignore bare RISC-V PLIC source {source} outside external interrupt claim path");
            None
        }
    }
}

fn begin_external_irq() -> Option<ActiveIrq> {
    let claim = claim_external_irq()?;
    let irq = claim.id();
    Some(ActiveIrq::new(irq, Some(claim)))
}

fn claim_external_irq() -> Option<PlicClaim> {
    let cpu_idx = current_cpu_idx()?;
    let endpoint = CPU_ENDPOINTS.get()?.get(cpu_idx)?;
    endpoint.claim()
}

fn current_cpu_has_endpoint() -> bool {
    current_cpu_idx()
        .and_then(|cpu_idx| {
            CPU_ENDPOINTS
                .get()
                .and_then(|endpoints| endpoints.get(cpu_idx))
        })
        .is_some()
}

/// Completes the pending boot IRQ topology and then starts this CPU's local
/// interrupt delivery.
///
/// The endpoint table, including the primary CPU context preparation, is
/// published before `SIE.SEXT` is enabled. A system with at least one PLIC but
/// no endpoint for its primary CPU fails the boot instead of running without
/// external interrupts.
pub(super) fn finish_boot_irq_probe(cpu_idx: usize) -> Result<(), IrqError> {
    publish_boot_endpoints(cpu_idx)?;
    enable_cpu_local_interrupts();
    if CPU_ENDPOINTS
        .get()
        .and_then(|endpoints| endpoints.get(cpu_idx))
        .is_some()
    {
        enable_supervisor_external_interrupt();
    }
    Ok(())
}

/// Prepares one secondary CPU from the frozen endpoint table.
pub(super) fn secondary_init_intc(cpu_idx: usize) -> Result<(), IrqError> {
    enable_cpu_local_interrupts();
    let endpoints = CPU_ENDPOINTS.get().ok_or(IrqError::Controller)?;
    let Some(endpoint) = endpoints.get(cpu_idx) else {
        // A CPU without a PLIC endpoint is allowed to run with SEXT masked.
        // Code which explicitly asks to enable SEXT for it fails closed.
        warn!("PLIC supervisor context for logical CPU {cpu_idx} is not found");
        return Ok(());
    };
    endpoint.init_context().map_err(|_| IrqError::Controller)?;
    enable_supervisor_external_interrupt();
    Ok(())
}

pub fn send_ipi_to_cpu(cpu_id: usize) -> Result<(), crate::irq::IrqError> {
    let hart_id = someboot::smp::cpu_idx_to_id(cpu_id).ok_or(crate::irq::IrqError::InvalidCpu)?;
    // An SBI IPI is only a doorbell. Complete the shared-memory publication
    // before entering firmware, whose later MMIO/IMSIC operation may otherwise
    // become visible to the target hart first under RVWMO.
    ax_cpu::barrier::data_fence();
    let res = sbi_rt::send_ipi(HartMask::from_mask_base(1, hart_id));
    if res.is_ok() {
        Ok(())
    } else {
        Err(crate::irq::IrqError::Controller)
    }
}

fn enable_cpu_local_interrupts() {
    unsafe {
        sie::set_ssoft();
        sie::set_stimer();
    }
}

fn enable_supervisor_external_interrupt() {
    unsafe {
        sie::set_sext();
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ProbePhase {
    Collecting,
    Finalizing,
    Ready,
    Failed,
}

struct ProbeRegistry {
    phase: ProbePhase,
    active_probes: usize,
    instances: Vec<PlicInstance>,
}

impl ProbeRegistry {
    const fn new() -> Self {
        Self {
            phase: ProbePhase::Collecting,
            active_probes: 0,
            instances: Vec::new(),
        }
    }
}

static PLIC_PROBES: RawSpinLock<ProbeRegistry> = RawSpinLock::new(ProbeRegistry::new());

/// Permission to perform one PLIC probe.
///
/// Finalization waits for all active permits before freezing. A late probe is
/// rejected before it can map or modify controller registers.
struct ProbePermit {
    active: bool,
}

impl ProbePermit {
    fn begin() -> Result<Self, IrqError> {
        let mut registry = PLIC_PROBES.lock_irqsave();
        if registry.phase != ProbePhase::Collecting {
            return Err(IrqError::Busy);
        }
        // Hypervisor completion remains source/context-only, so the passthrough
        // path keeps its strict single-PLIC restriction.
        #[cfg(feature = "hv")]
        if registry.active_probes != 0 || !registry.instances.is_empty() {
            return Err(IrqError::Busy);
        }
        registry.active_probes += 1;
        Ok(Self { active: true })
    }

    fn commit(mut self, instance: PlicInstance) {
        let mut registry = PLIC_PROBES.lock_irqsave();
        debug_assert_eq!(registry.phase, ProbePhase::Collecting);
        debug_assert!(registry.active_probes > 0);
        registry.active_probes -= 1;
        registry.instances.push(instance);
        self.active = false;
    }
}

impl Drop for ProbePermit {
    fn drop(&mut self) {
        if self.active {
            let mut registry = PLIC_PROBES.lock_irqsave();
            registry.active_probes = registry.active_probes.saturating_sub(1);
        }
    }
}

fn probe_plic(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, dev) = probe.into_parts();
    let permit = ProbePermit::begin().map_err(|error| {
        OnProbeError::other(format!(
            "[{}] PLIC probing is closed before any register access: {error:?}",
            info.node.name()
        ))
    })?;

    let reg = info
        .node
        .regs()
        .into_iter()
        .next()
        .ok_or_else(|| OnProbeError::other(format!("[{}] has no reg", info.node.name())))?;
    let declared_size = reg.size.unwrap_or(DEFAULT_PLIC_SIZE as u64);
    let mapping_size = usize::try_from(declared_size).map_err(|_| {
        OnProbeError::other(format!(
            "[{}] PLIC reg size {declared_size:#x} does not fit usize",
            info.node.name()
        ))
    })?;
    if mapping_size == 0 {
        return Err(OnProbeError::other(format!(
            "[{}] PLIC reg window is empty",
            info.node.name()
        )));
    }
    reg.address.checked_add(declared_size).ok_or_else(|| {
        OnProbeError::other(format!("[{}] PLIC reg range overflows", info.node.name()))
    })?;

    let ndev = match info.node.as_node().get_property("riscv,ndev") {
        Some(property) => property.get_u32().ok_or_else(|| {
            OnProbeError::other(format!(
                "[{}] riscv,ndev is not a single u32",
                info.node.name()
            ))
        })?,
        None => PLIC_SOURCE_ID_MAX as u32,
    };
    let source_count = PlicSourceCount::new(ndev)
        .map_err(|error| OnProbeError::other(format!("[{}] {error}", info.node.name())))?;
    let plan = parse_context_plan(&info)?;
    let max_context = plan.max_bound_context().map(PlicContextId::ordinal);

    let required = ax_riscv_plic::required_mapping_size(source_count.max_source_id(), max_context)
        .map_err(|error| {
            OnProbeError::other(format!(
                "[{}] invalid PLIC capacity: {error:?}",
                info.node.name()
            ))
        })?;
    if mapping_size < required {
        return Err(OnProbeError::other(format!(
            "[{}] PLIC MMIO window {mapping_size:#x} does not cover the required {required:#x} \
             bytes",
            info.node.name()
        )));
    }

    let mmio = ioremap_owned(reg.address, mapping_size)
        .map_err(|error| OnProbeError::other(format!("failed to map PLIC: {error:?}")))?;
    // SAFETY: `ioremap_owned` produced a live mapping of `mmio.size()` bytes,
    // validated above against every register this instance may touch.
    let handler = unsafe { Plic::new(mmio.as_nonnull_ptr(), mmio.size()) }.irq_handler();

    handler
        .disable_all_sources(source_count.max_source_id())
        .map_err(|error| {
            OnProbeError::other(format!(
                "[{}] failed to clear PLIC priorities: {error:?}",
                info.node.name()
            ))
        })?;
    for context in plan.contexts().iter().filter_map(|context| *context) {
        handler.reset_context(context.ordinal()).map_err(|error| {
            OnProbeError::other(format!(
                "[{}] failed to reset PLIC context {}: {error:?}",
                info.node.name(),
                context.ordinal()
            ))
        })?;
    }

    let domain =
        crate::irq::register_root(dev.descriptor.device_id(), IrqDomainKind::RiscvPlic, None)
            .map_err(|error| {
                OnProbeError::other(format!(
                    "[{}] failed to register PLIC domain: {error:?}",
                    info.node.name()
                ))
            })?;

    let mut builder = CpuEndpointsBuilder::new(plan.cpu_capacity());
    for (cpu_idx, context) in plan.contexts().iter().enumerate() {
        let Some(context) = *context else {
            continue;
        };
        builder.bind(cpu_idx, context).map_err(|error| {
            OnProbeError::other(format!(
                "[{}] failed to bind PLIC context to CPU {cpu_idx}: {error:?}",
                info.node.name()
            ))
        })?;
    }
    let contexts = Arc::new(builder.freeze());
    let sources = source_count.max_source_id();
    let port = Arc::new(PlicRegisterPort {
        handler,
        sources,
        gates: PlicGates::new(sources),
        _mapping: mmio,
    });

    let plic = RiscvPlic {
        port: Arc::clone(&port),
        contexts: Arc::clone(&contexts),
        affinity_by_source: vec![IrqAffinity::Any; source_count.max_source_id() + 1],
        enabled_by_source: vec![false; source_count.max_source_id() + 1],
        sources: source_count.max_source_id(),
    };
    info!(
        "RISC-V PLIC {} registered as {domain:?} with CPU contexts {:?}",
        info.node.name(),
        plan.contexts()
    );
    dev.register(rdif_intc::Intc::new(domain, plic));
    permit.commit(PlicInstance {
        domain,
        register_port: port,
        contexts,
    });
    Ok(())
}

fn parse_context_plan(info: &FdtInfo<'_>) -> Result<PlicContextPlan, OnProbeError> {
    let cpu_capacity = someboot::smp::cpu_count();
    let pairs = match info.node.as_node().get_property("interrupts-extended") {
        Some(property) => parse_interrupt_pairs(&property.data)
            .map_err(|error| OnProbeError::other(format!("[{}] {error}", info.node.name())))?,
        None => Vec::new(),
    };
    plan_plic_contexts(pairs, cpu_capacity, |phandle| {
        resolve_cpu_phandle(info, phandle)
    })
    .map_err(|error| OnProbeError::other(format!("[{}] {error}", info.node.name())))
}

/// Resolves one `interrupts-extended` phandle to a logical CPU.
///
/// `Ok(None)` means the phandle describes a valid CPU interrupt controller
/// whose CPU is not part of this boot's logical CPU set. Unknown phandles and
/// references that do not belong to a CPU are hard topology errors.
fn resolve_cpu_phandle(
    info: &FdtInfo<'_>,
    phandle: u32,
) -> Result<Option<usize>, PlicTopologyError> {
    let intc = info
        .get_by_phandle(Phandle::from(phandle))
        .ok_or(PlicTopologyError::UnknownPhandle { phandle })?;
    let cpu = match intc.parent() {
        Some(parent) if is_cpu_node(&parent) => parent,
        _ => {
            let parent = intc
                .as_node()
                .interrupt_parent()
                .ok_or(PlicTopologyError::NonCpuInterruptController { phandle })?;
            let Some(cpu) = info.get_by_phandle(parent) else {
                return Err(PlicTopologyError::NonCpuInterruptController { phandle });
            };
            if !is_cpu_node(&cpu) {
                return Err(PlicTopologyError::NonCpuInterruptController { phandle });
            }
            cpu
        }
    };
    let hart_id = cpu
        .regs()
        .first()
        .ok_or(PlicTopologyError::NonCpuInterruptController { phandle })?
        .address as usize;
    Ok(someboot::smp::cpu_id_to_idx(hart_id))
}

fn is_cpu_node(node: &NodeType<'_>) -> bool {
    node.as_node()
        .get_property("device_type")
        .and_then(|property| property.as_str())
        == Some("cpu")
        || node.name().starts_with("cpu@")
}

fn publish_boot_endpoints(primary_cpu: usize) -> Result<(), IrqError> {
    if CPU_ENDPOINTS.get().is_some() {
        return Ok(());
    }

    loop {
        let mut registry = PLIC_PROBES.lock_irqsave();
        match registry.phase {
            ProbePhase::Ready => return Ok(()),
            ProbePhase::Failed => return Err(IrqError::Controller),
            ProbePhase::Finalizing => {
                drop(registry);
                core::hint::spin_loop();
            }
            ProbePhase::Collecting if registry.active_probes != 0 => {
                drop(registry);
                core::hint::spin_loop();
            }
            ProbePhase::Collecting => {
                registry.phase = ProbePhase::Finalizing;
                break;
            }
        }
    }

    let instances = {
        let mut registry = PLIC_PROBES.lock_irqsave();
        core::mem::take(&mut registry.instances)
    };

    match build_and_publish(&instances, primary_cpu) {
        Ok(()) => {
            let mut registry = PLIC_PROBES.lock_irqsave();
            registry.instances = instances;
            registry.phase = ProbePhase::Ready;
            Ok(())
        }
        Err(error) => {
            let mut registry = PLIC_PROBES.lock_irqsave();
            registry.phase = ProbePhase::Failed;
            Err(error)
        }
    }
}

fn build_and_publish(instances: &[PlicInstance], primary_cpu: usize) -> Result<(), IrqError> {
    let mut cpu_capacity = someboot::smp::cpu_count();
    for instance in instances {
        cpu_capacity = cpu_capacity.max(instance.contexts.len());
    }

    let mut builder = CpuEndpointsBuilder::new(cpu_capacity);
    for instance in instances {
        for (cpu_idx, context) in instance.contexts.iter() {
            builder
                .bind(
                    cpu_idx,
                    PlicEndpoint {
                        domain: instance.domain,
                        register_port: Arc::clone(&instance.register_port),
                        context: *context,
                    },
                )
                .map_err(|error| {
                    warn!("PLIC endpoint topology conflict for logical CPU {cpu_idx}: {error:?}");
                    IrqError::Busy
                })?;
        }
    }
    let endpoints = builder.freeze();

    let primary = endpoints.get(primary_cpu);
    if !instances.is_empty() && primary.is_none() {
        warn!("RISC-V PLIC topology has no supervisor context for the primary CPU {primary_cpu}");
        return Err(IrqError::Controller);
    }
    if let Some(endpoint) = primary {
        // Context preparation can fail before publication; SEXT must not be
        // enabled with a partially initialized context.
        endpoint.init_context().map_err(|_| IrqError::Controller)?;
    }

    CPU_ENDPOINTS.call_once(|| endpoints);
    Ok(())
}

struct RiscvPlic {
    port: Arc<PlicRegisterPort>,
    contexts: Arc<CpuEndpoints<PlicContextId>>,
    affinity_by_source: Vec<IrqAffinity>,
    enabled_by_source: Vec<bool>,
    sources: usize,
}

impl RiscvPlic {
    fn hwirq_from_source(&self, source: usize) -> Result<rdif_intc::HwIrq, IrqError> {
        riscv_plic_hwirq_from_source(source, self.sources)
    }

    fn source_from_hwirq(&self, hwirq: rdif_intc::HwIrq) -> Result<usize, IrqError> {
        riscv_source_from_plic_hwirq(hwirq, self.sources)
    }

    fn validate_source(&self, source: NonZeroU32) -> Result<usize, IrqError> {
        let source = source.get() as usize;
        if source == 0 || source > self.sources {
            return Err(IrqError::InvalidIrq);
        }
        Ok(source)
    }

    /// Builds the shared control transaction view over this instance.
    fn control(&self) -> PlicControl<'_> {
        PlicControl::new(self.port.as_ref(), self.contexts.as_ref(), &self.port.gates)
    }

    fn enable_source(&mut self, source: NonZeroU32) -> Result<(), IrqError> {
        let source_index = self.validate_source(source)?;
        let affinity = self.affinity_by_source[source_index];
        self.control().enable_source(source, affinity)?;
        self.enabled_by_source[source_index] = true;
        Ok(())
    }

    fn disable_source(&mut self, source: NonZeroU32) -> Result<(), IrqError> {
        let source_index = self.validate_source(source)?;
        self.control().disable_source(source)?;
        self.enabled_by_source[source_index] = false;
        Ok(())
    }

    /// Moves one source to a new target set without transiently arming it on
    /// both the old and the new routing.
    fn set_source_affinity(
        &mut self,
        source: NonZeroU32,
        affinity: IrqAffinity,
    ) -> Result<(), IrqError> {
        let source_index = self.validate_source(source)?;
        let was_enabled = self.enabled_by_source[source_index];
        let previous = self.affinity_by_source[source_index];
        self.control()
            .set_source_affinity(source, affinity, was_enabled, previous)?;
        self.affinity_by_source[source_index] = affinity;
        Ok(())
    }
}

fn plic_error(error: PlicError) -> IrqError {
    match error {
        PlicError::InvalidSource | PlicError::InvalidContext => IrqError::InvalidIrq,
        PlicError::MmioTooSmall => IrqError::Controller,
    }
}

impl DriverGeneric for RiscvPlic {
    fn name(&self) -> &str {
        "RISC-V PLIC"
    }
}

impl Interface for RiscvPlic {
    fn validate_irq(&self, hwirq: rdif_intc::HwIrq) -> Result<(), rdif_intc::IrqError> {
        self.source_from_hwirq(hwirq).map(|_| ())
    }

    fn set_affinity(
        &mut self,
        hwirq: rdif_intc::HwIrq,
        affinity: rdif_intc::IrqAffinity,
    ) -> Result<(), rdif_intc::IrqError> {
        let source = NonZeroU32::new(self.source_from_hwirq(hwirq)? as u32)
            .ok_or(rdif_intc::IrqError::InvalidIrq)?;
        self.set_source_affinity(source, affinity)
    }

    fn translate_fdt(
        &self,
        irq_prop: &[u32],
    ) -> Result<rdif_intc::ControllerIrqTranslation, rdif_intc::IrqError> {
        let Some(source) = irq_prop.first().copied() else {
            warn!("empty PLIC interrupt specifier");
            return Err(rdif_intc::IrqError::InvalidIrq);
        };
        Ok(rdif_intc::ControllerIrqTranslation::new(
            self.hwirq_from_source(source as usize)?,
        ))
    }

    fn set_enabled(
        &mut self,
        hwirq: rdif_intc::HwIrq,
        enabled: bool,
    ) -> Result<(), rdif_intc::IrqError> {
        let source = NonZeroU32::new(self.source_from_hwirq(hwirq)? as u32)
            .ok_or(rdif_intc::IrqError::InvalidIrq)?;
        if enabled {
            self.enable_source(source)
        } else {
            self.disable_source(source)
        }
    }
}
