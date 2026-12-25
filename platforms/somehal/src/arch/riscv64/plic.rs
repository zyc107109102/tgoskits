use alloc::{format, sync::Arc, vec, vec::Vec};
use core::sync::atomic::{AtomicBool, Ordering};

use ax_lazyinit::OnceLock;
use ax_riscv_plic::{
    IrqSave, Plic, PlicClaim as DriverPlicClaim, PlicContextId, PlicError, PlicRegisters, SourceId,
};
use ax_sync::RawSpinLock;
use irq_framework::{CpuMask, IrqLineState};
use rdif_intc::Interface;
use rdrive::{
    DriverGeneric, Phandle, module_driver,
    probe::OnProbeError,
    register::{FdtInfo, ProbeFdt},
};

use super::irq::{ExternalIrqBackend, external_backend, install_backend};
use crate::{
    common::ioremap_owned,
    cpu::current_cpu_idx,
    irq::{
        CpuBootRole, CpuId, HwIrq, IrqAffinity, IrqDomainId, IrqDomainKind, IrqError, IrqId,
        endpoint::{CpuEndpoints, CpuEndpointsBuilder},
    },
    irq_routing::{
        PLIC_SOURCE_ID_MAX, PlicContextPlan, PlicSourceCount, PlicTopologyError,
        parse_interrupt_pairs, plan_plic_contexts, riscv_plic_hwirq_from_source,
        riscv_source_from_plic_hwirq,
    },
};

const DEFAULT_PLIC_SIZE: usize = ax_riscv_plic::REGISTERS_SIZE;

/// Saves and masks local supervisor interrupts around short PLIC transactions.
pub(crate) struct SupervisorIrqSave;

impl IrqSave for SupervisorIrqSave {
    type State = bool;

    fn save_disable() -> bool {
        // SAFETY: only this hart's supervisor interrupt-enable bit changes for
        // the duration of a scoped PLIC transaction and is restored on drop.
        let was_enabled = riscv::register::sstatus::read().sie();
        if was_enabled {
            unsafe {
                riscv::register::sstatus::clear_sie();
            }
        }
        was_enabled
    }

    fn restore(was_enabled: bool) {
        if was_enabled {
            // SAFETY: restores the supervisor interrupt-enable bit saved on
            // the same hart by the matching `save_disable`.
            unsafe {
                riscv::register::sstatus::set_sie();
            }
        }
    }
}

type RiscvPlicPort = Plic<PlicRegisters, SupervisorIrqSave>;
type RiscvPlicClaim<'a> = DriverPlicClaim<'a, PlicRegisters, SupervisorIrqSave>;

/// Frozen logical-CPU to PLIC endpoint mapping.
///
/// Published once after all PreKernel PLIC probes complete. Hard-IRQ entry
/// reads this table with one current-CPU lookup and never queries rdrive or
/// the domain registry.
static CPU_ENDPOINTS: OnceLock<CpuEndpoints<PlicEndpoint>> = OnceLock::new();

/// PLIC instances collected during the synchronous PreKernel probe stage.
///
/// The probe stage is single-threaded; this lock only separates individual
/// probe callbacks from the final collect. It is never used from IRQ context.
static PLIC_INSTANCES: RawSpinLock<Vec<PlicInstance>> = RawSpinLock::new(Vec::new());

/// Set once the boot topology has been finalized, so a late static root is
/// rejected before it maps or modifies controller registers.
static PLIC_PROBES_SEALED: AtomicBool = AtomicBool::new(false);

/// Set when boot topology construction fails. A retry must not turn the same
/// failure into an empty successful publication.
static PLIC_TOPOLOGY_FAILED: AtomicBool = AtomicBool::new(false);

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

/// A stable, immutable register capability for one PLIC instance.
///
/// The instance, frozen CPU endpoints and completion tokens share this
/// controlled port. It owns the MMIO mapping lease so the mapping cannot be
/// released while a claim still needs to complete. Control transactions and
/// completion share one gate set, so a routing change and a completion of the
/// same source are never interleaved.
struct PlicRegisterPort {
    plic: RiscvPlicPort,
    _mapping: mmio_api::Mmio,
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
    fn claim(&'static self) -> Option<PlicClaim> {
        let port: &'static RiscvPlicPort = &self.register_port.plic;
        match port.claim(self.context) {
            Ok(Some(claim)) => Some(PlicClaim {
                domain: self.domain,
                claim,
            }),
            Ok(None) => None,
            Err(error) => {
                warn!(
                    "failed to claim PLIC context {}: {error:?}",
                    self.context.ordinal()
                );
                None
            }
        }
    }

    fn init_context(&self) -> Result<(), PlicError> {
        self.register_port.plic.init_context(self.context)
    }
}

/// One in-flight external IRQ transaction.
///
/// The token owns the original controller identity, context and source, and
/// completes through the port it was claimed from. It never re-queries the
/// current CPU or the domain registry.
pub(crate) struct PlicClaim {
    domain: IrqDomainId,
    claim: RiscvPlicClaim<'static>,
}

impl PlicClaim {
    /// Returns the complete host identity of the claimed transaction.
    pub(crate) fn id(&self) -> IrqId {
        IrqId::new(self.domain, HwIrq(self.claim.source().get()))
    }

    /// Attempts the hardware completion without losing the claim owner.
    ///
    /// On failure the original claim is returned so a platform slot can keep
    /// it for a retry instead of publishing an empty completion state.
    /// Dropping the returned claim performs one best-effort completion through
    /// the originating port.
    pub(crate) fn try_complete(self) -> Result<(), Self> {
        let Self { domain, claim } = self;
        match claim.try_complete() {
            Ok(()) => Ok(()),
            Err(claim) => Err(Self { domain, claim }),
        }
    }
}

pub(super) fn claim_external_irq() -> Option<PlicClaim> {
    let cpu_idx = current_cpu_idx()?;
    let endpoints = CPU_ENDPOINTS.get()?;
    let endpoint: &'static PlicEndpoint = endpoints.get(cpu_idx)?;
    endpoint.claim()
}

pub(super) fn init_cpu(cpu_idx: usize, role: CpuBootRole) -> Result<bool, IrqError> {
    let endpoints = CPU_ENDPOINTS.get().ok_or(IrqError::Controller)?;
    let Some(endpoint) = endpoints.get(cpu_idx) else {
        return Ok(false);
    };
    // The primary context was prepared before the endpoint table was published.
    if role == CpuBootRole::Secondary {
        endpoint.init_context().map_err(|_| IrqError::Controller)?;
    }
    Ok(true)
}

/// Finalizes the PLIC boot topology after all PreKernel probes completed.
///
/// The probe stage is synchronous and single-threaded, so the collected
/// instances are consumed exactly once. A topology with PLIC instances but no
/// endpoint for the primary CPU is rejected before publication and before
/// SEXT is enabled.
pub(super) fn finalize_boot_irq_topology(primary_cpu: usize) -> Result<(), IrqError> {
    PLIC_PROBES_SEALED.store(true, Ordering::Release);
    if !matches!(external_backend(), Some(ExternalIrqBackend::Plic)) {
        return Ok(());
    }
    if PLIC_TOPOLOGY_FAILED.load(Ordering::Acquire) {
        return Err(IrqError::Controller);
    }
    if CPU_ENDPOINTS.get().is_some() {
        return Ok(());
    }

    let result = (|| {
        let instances = core::mem::take(&mut *PLIC_INSTANCES.lock_irqsave());
        let endpoints = build_endpoints(&instances, primary_cpu)?;
        if let Some(endpoint) = endpoints.get(primary_cpu) {
            // Context preparation can fail before publication; SEXT must not
            // be enabled with a partially initialized context.
            endpoint.init_context().map_err(|_| IrqError::Controller)?;
        }
        CPU_ENDPOINTS
            .get_or_try_init(|| Ok(endpoints))
            .map_err(|_: IrqError| IrqError::Controller)?;
        Ok(())
    })();
    if result.is_err() {
        PLIC_TOPOLOGY_FAILED.store(true, Ordering::Release);
    }
    result
}

fn build_endpoints(
    instances: &[PlicInstance],
    primary_cpu: usize,
) -> Result<CpuEndpoints<PlicEndpoint>, IrqError> {
    let mut builder = CpuEndpointsBuilder::new(someboot::smp::cpu_count());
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

    if !endpoints.has_bound() {
        warn!("RISC-V PLIC topology has no supervisor context for any logical CPU");
        return Err(IrqError::Controller);
    }
    if endpoints.get(primary_cpu).is_none() {
        warn!("RISC-V PLIC topology has no supervisor context for the primary CPU {primary_cpu}");
        return Err(IrqError::Controller);
    }
    Ok(endpoints)
}

fn probe_plic(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    if matches!(external_backend(), Some(ExternalIrqBackend::Plic)) {
        return register_plic(probe);
    }
    install_backend(|| {
        register_plic(probe)?;
        Ok(ExternalIrqBackend::Plic)
    })
}

fn register_plic(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, dev) = probe.into_parts();
    if PLIC_PROBES_SEALED.load(Ordering::Acquire) {
        return Err(OnProbeError::other(format!(
            "[{}] PLIC probing is closed before any register access",
            info.node.name()
        )));
    }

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
    if !crate::irq_routing::valid_plic_window(reg.address, mapping_size) {
        return Err(OnProbeError::other(format!(
            "[{}] invalid PLIC reg window",
            info.node.name()
        )));
    }

    let ndev = match info.node.as_node().get_property("riscv,ndev") {
        Some(property) => property.get_u32().ok_or_else(|| {
            OnProbeError::other(format!(
                "[{}] riscv,ndev is not a single u32",
                info.node.name()
            ))
        })?,
        None => PLIC_SOURCE_ID_MAX as u32,
    };
    let source_count = PlicSourceCount::new(ndev).map_err(|_| {
        OnProbeError::other(format!(
            "[{}] invalid riscv,ndev value {ndev}",
            info.node.name()
        ))
    })?;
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
    // with a word-aligned base and space for all bound contexts and sources.
    // The mapping lease is stored beside the controlled port, and the frozen
    // static endpoint table keeps that owner alive; every claim borrows the
    // stable port inside it until completion.
    let registers = unsafe { PlicRegisters::new(mmio.as_nonnull_ptr(), mmio.size()) };

    registers
        .disable_all_sources(source_count.max_source_id())
        .map_err(|error| {
            OnProbeError::other(format!(
                "[{}] failed to clear PLIC priorities: {error:?}",
                info.node.name()
            ))
        })?;
    for (_, context) in plan.contexts().iter() {
        registers.reset_context(*context).map_err(|error| {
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

    let bound_contexts: Vec<PlicContextId> = plan
        .contexts()
        .iter()
        .map(|(_, context)| *context)
        .collect();
    let contexts = Arc::new(plan.into_contexts());
    let sources = source_count.max_source_id();
    let plic: RiscvPlicPort =
        Plic::new(registers, source_count, &bound_contexts).map_err(|error| {
            OnProbeError::other(format!(
                "[{}] failed to build PLIC control port: {error:?}",
                info.node.name()
            ))
        })?;
    let port = Arc::new(PlicRegisterPort {
        plic,
        _mapping: mmio,
    });

    let plic = RiscvPlic {
        port: Arc::clone(&port),
        contexts: Arc::clone(&contexts),
        affinity_by_source: vec![IrqAffinity::Any; sources + 1],
        enabled_by_source: vec![false; sources + 1],
    };
    info!(
        "RISC-V PLIC {} registered as {domain:?} with CPU contexts {:?}",
        info.node.name(),
        contexts
    );
    dev.register(rdif_intc::Intc::new(domain, plic));
    PLIC_INSTANCES.lock_irqsave().push(PlicInstance {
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
    let hart_id = super::cpu_hart_from_intc(intc)
        .map_err(|_| PlicTopologyError::NonCpuInterruptController { phandle })?;
    Ok(someboot::smp::cpu_id_to_idx(hart_id))
}

struct RiscvPlic {
    port: Arc<PlicRegisterPort>,
    contexts: Arc<CpuEndpoints<PlicContextId>>,
    affinity_by_source: Vec<IrqAffinity>,
    enabled_by_source: Vec<bool>,
}

fn map_plic_error(error: PlicError) -> IrqError {
    match error {
        PlicError::InvalidSource => IrqError::InvalidIrq,
        PlicError::InvalidContext | PlicError::DuplicateContext | PlicError::MmioTooSmall => {
            IrqError::Controller
        }
    }
}

impl RiscvPlic {
    fn hwirq_from_source(&self, source: usize) -> Result<rdif_intc::HwIrq, IrqError> {
        riscv_plic_hwirq_from_source(source, self.port.plic.source_count())
    }

    fn source_from_hwirq(&self, hwirq: rdif_intc::HwIrq) -> Result<SourceId, IrqError> {
        let source = riscv_source_from_plic_hwirq(hwirq, self.port.plic.source_count())?;
        SourceId::new(source as u32).map_err(|_| IrqError::InvalidIrq)
    }

    fn target_context(&self, affinity: IrqAffinity) -> Result<Option<PlicContextId>, IrqError> {
        match affinity {
            IrqAffinity::Any => Ok(None),
            IrqAffinity::Fixed(cpu) => self
                .contexts
                .get(cpu.0)
                .copied()
                .map(Some)
                .ok_or(IrqError::InvalidCpu),
        }
    }

    /// Enables a source already validated by [`Self::source_from_hwirq`].
    fn enable_source(&mut self, source: SourceId) -> Result<(), IrqError> {
        let source_index = source.get() as usize;
        let affinity = self.affinity_by_source[source_index];
        let target = self.target_context(affinity)?;
        if target.is_none() && !self.contexts.has_bound() {
            warn!("PLIC source {} has no supervisor context", source.get());
            return Err(IrqError::Controller);
        }

        let port = &self.port.plic;
        match target {
            Some(context) => port.enable_source(source, core::slice::from_ref(&context)),
            None => port.enable_source(source, port.bound_contexts()),
        }
        .map_err(map_plic_error)?;
        self.enabled_by_source[source_index] = true;
        Ok(())
    }

    /// Disables a source already validated by [`Self::source_from_hwirq`].
    fn disable_source(&mut self, source: SourceId) -> Result<(), IrqError> {
        let source_index = source.get() as usize;
        self.port
            .plic
            .disable_source(source)
            .map_err(map_plic_error)?;
        self.enabled_by_source[source_index] = false;
        Ok(())
    }

    /// Moves one source to a new target set without transiently arming it on
    /// both the old and the new routing.
    fn set_source_affinity(
        &mut self,
        source: SourceId,
        affinity: IrqAffinity,
    ) -> Result<(), IrqError> {
        let source_index = source.get() as usize;
        let was_enabled = self.enabled_by_source[source_index];
        let target = self.target_context(affinity)?;
        if was_enabled && target.is_none() && !self.contexts.has_bound() {
            return Err(IrqError::Controller);
        }

        let port = &self.port.plic;
        match target {
            Some(context) => {
                port.set_source_affinity(source, core::slice::from_ref(&context), was_enabled)
            }
            None => port.set_source_affinity(source, port.bound_contexts(), was_enabled),
        }
        .map_err(map_plic_error)?;
        self.affinity_by_source[source_index] = affinity;
        Ok(())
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
        let source = self.source_from_hwirq(hwirq)?;
        self.set_source_affinity(source, affinity)
    }

    fn line_state(&self, hwirq: rdif_intc::HwIrq) -> Result<IrqLineState, rdif_intc::IrqError> {
        let source = self.source_from_hwirq(hwirq)?;
        let source_index = source.get() as usize;
        Ok(IrqLineState {
            affinity: self.affinity_by_source[source_index],
            enabled: self.enabled_by_source[source_index],
        })
    }

    fn reachable_cpus(&self, hwirq: rdif_intc::HwIrq) -> Result<CpuMask, rdif_intc::IrqError> {
        let _source = self.source_from_hwirq(hwirq)?;
        let mut cpus = CpuMask::empty();
        for (cpu_idx, _) in self.contexts.iter() {
            if cpu_idx >= u128::BITS as usize {
                return Err(IrqError::Unsupported);
            }
            cpus.insert(CpuId(cpu_idx));
        }
        Ok(cpus)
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
        let source = self.source_from_hwirq(hwirq)?;
        if enabled {
            self.enable_source(source)
        } else {
            self.disable_source(source)
        }
    }
}
