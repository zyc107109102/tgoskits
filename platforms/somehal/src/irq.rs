use alloc::vec::Vec;
use core::sync::atomic::{AtomicUsize, Ordering};

use ax_sync::{RawSpinLock, RawSpinLockIrqSaveGuard};
pub use rdif_intc;
use rdif_intc::Intc;
pub type ControllerIrqId = irq_framework::IrqId;
pub use irq_framework::{
    AcpiGsiController, AcpiGsiRoute, AcpiIrqPolarity, AcpiIrqTrigger, CpuId, HwIrq, IrqAffinity,
    IrqDomainId, IrqError, IrqId, IrqSource, IrqTrigger,
};
use rdrive::{Device, DeviceId};

use crate::{arch::Plat, common::PlatOp};

/// CPU-local interrupt domain for architecture trap causes such as timers/IPIs.
pub const CPU_LOCAL_IRQ_DOMAIN: IrqDomainId = IrqDomainId(u16::MAX);

/// x86 local APIC interrupt domain.
pub const X86_LAPIC_DOMAIN: IrqDomainId = IrqDomainId(1);

/// First domain id allocated to dynamically registered controllers.
///
/// Ids `0` (legacy compatibility), `1` (x86 LAPIC) and `u16::MAX` (CPU-local
/// trap causes) are fixed identities and are never allocated here.
const FIRST_DYNAMIC_IRQ_DOMAIN: u16 = 2;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IrqDomainKind {
    X86IoApic,
    X86Msi,
    AArch64Gic,
    RiscvPlic,
    LoongArchEioIntc,
    LoongArchPchPic,
    LoongArchLioIntc,
    MsiParent,
    PciMsix,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct IrqDomain {
    pub id: IrqDomainId,
    pub owner: DeviceId,
    pub parent: Option<IrqDomainId>,
    pub kind: IrqDomainKind,
}

/// Stable identity that distinguishes controller instances sharing one owner
/// and domain kind.
///
/// Variants must describe a real hardware or firmware identity; they are not a
/// second IRQ naming scheme.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IrqDomainInstanceKey {
    /// Firmware controller id within a multi-controller device.
    FirmwareId(u32),
    /// Controller register-window base address.
    FirmwareAddress(u64),
}

/// Failure of a query that requires exactly one matching domain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IrqDomainLookupError {
    /// More than one registered domain matches the query.
    Ambiguous,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct IrqDomainRecord {
    domain: IrqDomain,
    instance: Option<IrqDomainInstanceKey>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct IrqRoute {
    parent: IrqId,
    leaf: IrqId,
}

enum BootDomainState {
    Collecting(Vec<IrqDomainId>),
    Ready(Vec<IrqDomain>),
    Failed,
}

struct IrqDomainTable {
    domains: Vec<IrqDomainRecord>,
    next_id: u16,
    generation: u64,
    boot: BootDomainState,
}

impl IrqDomainTable {
    const fn new() -> Self {
        Self {
            domains: Vec::new(),
            next_id: FIRST_DYNAMIC_IRQ_DOMAIN,
            generation: 0,
            boot: BootDomainState::Collecting(Vec::new()),
        }
    }

    /// Reserves the next dynamic id. Ids are never reused, so a stale
    /// [`IrqId`] can never bind a later controller instance.
    fn allocate_id(&mut self) -> Result<IrqDomainId, IrqError> {
        let id = self.next_id;
        if id == u16::MAX {
            return Err(IrqError::NoMemory);
        }
        self.next_id = id + 1;
        Ok(IrqDomainId(id))
    }

    fn record_root_for_boot(&mut self, id: IrqDomainId) {
        if let BootDomainState::Collecting(ids) = &mut self.boot
            && !ids.contains(&id)
        {
            ids.push(id);
        }
    }
}

static IRQ_DOMAINS: RawSpinLock<IrqDomainTable> = RawSpinLock::new(IrqDomainTable::new());

/// Global IRQ routes are resolved from hard-IRQ context.
///
/// Keep the IRQ-save policy at the field boundary so a future read-side call
/// cannot accidentally reintroduce local interrupt re-entry while the route
/// registry is locked.
struct IrqRouteLock(RawSpinLock<Vec<IrqRoute>>);

impl IrqRouteLock {
    const fn new() -> Self {
        Self(RawSpinLock::new(Vec::new()))
    }

    fn lock(&self) -> RawSpinLockIrqSaveGuard<'_, Vec<IrqRoute>> {
        self.0.lock_irqsave()
    }
}

static IRQ_ROUTES: IrqRouteLock = IrqRouteLock::new();
const ROUTED_PARENT_DOMAIN_WORDS: usize = (u16::MAX as usize + 1) / usize::BITS as usize;
static ROUTED_PARENT_DOMAINS: [AtomicUsize; ROUTED_PARENT_DOMAIN_WORDS] =
    [const { AtomicUsize::new(0) }; ROUTED_PARENT_DOMAIN_WORDS];

fn routed_parent_domain_slot(domain: IrqDomainId) -> (&'static AtomicUsize, usize) {
    let domain = usize::from(domain.0);
    (
        &ROUTED_PARENT_DOMAINS[domain / usize::BITS as usize],
        1usize << (domain % usize::BITS as usize),
    )
}

fn domain_has_irq_routes(domain: IrqDomainId) -> bool {
    let (word, mask) = routed_parent_domain_slot(domain);
    word.load(Ordering::Acquire) & mask != 0
}

fn publish_routed_parent_domain(domain: IrqDomainId) {
    let (word, mask) = routed_parent_domain_slot(domain);
    word.fetch_or(mask, Ordering::Release);
}

fn withdraw_routed_parent_domain(domain: IrqDomainId) {
    let (word, mask) = routed_parent_domain_slot(domain);
    word.fetch_and(!mask, Ordering::Release);
}

fn irq_domains() -> RawSpinLockIrqSaveGuard<'static, IrqDomainTable> {
    // Domain registration and queries are control-plane operations. The
    // irq-save policy lives here so no caller can reintroduce local IRQ
    // re-entry while the table is being read or mutated.
    IRQ_DOMAINS.lock_irqsave()
}

fn irq_routes() -> RawSpinLockIrqSaveGuard<'static, Vec<IrqRoute>> {
    IRQ_ROUTES.lock()
}

/// Runs an IRQ-side operation while task-side domain lookup is excluded.
#[cfg(axtest)]
pub fn with_irq_domains_locked_for_test<T>(f: impl FnOnce() -> T) -> T {
    let _guard = irq_domains();
    f()
}

/// Registers one controller root domain.
///
/// The registry owns the runtime identity and returns the dynamically
/// allocated id. Retrying the same `(owner, kind, instance)` registration
/// returns the original id; a different instance key creates a distinct
/// domain for the same owner and kind.
pub fn register_root(
    owner: DeviceId,
    kind: IrqDomainKind,
    instance: Option<IrqDomainInstanceKey>,
) -> Result<IrqDomainId, IrqError> {
    register_domain(owner, None, kind, instance)
}

/// Registers one child domain below an existing parent domain.
pub fn register_child(
    owner: DeviceId,
    parent: IrqDomainId,
    kind: IrqDomainKind,
    instance: Option<IrqDomainInstanceKey>,
) -> Result<IrqDomainId, IrqError> {
    register_domain(owner, Some(parent), kind, instance)
}

fn register_domain(
    owner: DeviceId,
    parent: Option<IrqDomainId>,
    kind: IrqDomainKind,
    instance: Option<IrqDomainInstanceKey>,
) -> Result<IrqDomainId, IrqError> {
    let mut table = irq_domains();

    if let Some(parent) = parent
        && !table
            .domains
            .iter()
            .any(|record| record.domain.id == parent)
    {
        return Err(IrqError::InvalidIrq);
    }

    if let Some(record) = table.domains.iter().find(|record| {
        record.domain.owner == owner
            && record.domain.parent == parent
            && record.domain.kind == kind
            && record.instance == instance
    }) {
        return Ok(record.domain.id);
    }

    let id = table.allocate_id()?;
    let domain = IrqDomain {
        id,
        owner,
        parent,
        kind,
    };
    table.domains.push(IrqDomainRecord { domain, instance });
    table.generation = table.generation.wrapping_add(1);
    if parent.is_none() {
        table.record_root_for_boot(id);
    }
    Ok(id)
}

/// Looks up one domain by its runtime identity.
pub fn domain_by_id(id: IrqDomainId) -> Option<IrqDomain> {
    irq_domains()
        .domains
        .iter()
        .find(|record| record.domain.id == id)
        .map(|record| record.domain)
}

/// Returns every domain owned by `owner`, including child domains.
pub fn domains_by_owner(owner: DeviceId) -> Vec<IrqDomain> {
    snapshot_domains(|record| record.domain.owner == owner)
}

/// Returns every domain of `kind` in registration order.
///
/// The caller decides whether multiple matches are legal for its hardware.
pub fn domains_by_kind(kind: IrqDomainKind) -> Vec<IrqDomain> {
    snapshot_domains(|record| record.domain.kind == kind)
}

/// Returns the only domain of `kind`.
///
/// Returns `Ok(None)` when none is registered and
/// [`IrqDomainLookupError::Ambiguous`] when more than one is registered, so
/// callers cannot silently select an arbitrary instance.
pub fn unique_domain(kind: IrqDomainKind) -> Result<Option<IrqDomain>, IrqDomainLookupError> {
    let mut domains = domains_by_kind(kind).into_iter();
    let Some(domain) = domains.next() else {
        return Ok(None);
    };
    if domains.next().is_some() {
        return Err(IrqDomainLookupError::Ambiguous);
    }
    Ok(Some(domain))
}

fn snapshot_domains(predicate: impl Fn(&IrqDomainRecord) -> bool) -> Vec<IrqDomain> {
    loop {
        // Size the snapshot outside the lock and retry if a concurrent
        // registration changed the table while it was allocated.
        let (generation, capacity) = {
            let table = irq_domains();
            (table.generation, table.domains.len())
        };
        let mut snapshot = Vec::with_capacity(capacity);
        let table = irq_domains();
        if table.generation != generation {
            continue;
        }
        snapshot.extend(
            table
                .domains
                .iter()
                .filter(|record| predicate(record))
                .map(|record| record.domain),
        );
        return snapshot;
    }
}

/// Tests whether `id` names a domain of `kind`.
///
/// This is a control-plane helper. Hard-IRQ entry paths must use the identity
/// carried by the claimed endpoint instead of querying the registry.
pub fn domain_is_kind(id: IrqDomainId, kind: IrqDomainKind) -> bool {
    domain_by_id(id).is_some_and(|domain| domain.kind == kind)
}

/// Freezes the root domains registered during boot probing.
///
/// Registration remains available for runtime providers; only the boot
/// snapshot is frozen. Repeated calls after success are idempotent, while a
/// failed validation keeps the collector in the failed state.
pub fn finalize_boot_domains() -> Result<(), IrqError> {
    let mut table = irq_domains();
    match &table.boot {
        BootDomainState::Ready(_) => return Ok(()),
        BootDomainState::Failed => return Err(IrqError::Controller),
        BootDomainState::Collecting(_) => {}
    }

    let BootDomainState::Collecting(ids) =
        core::mem::replace(&mut table.boot, BootDomainState::Failed)
    else {
        unreachable!("boot domain collector state checked above");
    };

    let mut snapshot = Vec::with_capacity(ids.len());
    for id in ids {
        let Some(record) = table.domains.iter().find(|record| record.domain.id == id) else {
            return Err(IrqError::Controller);
        };
        if record.domain.parent.is_some() {
            return Err(IrqError::Controller);
        }
        snapshot.push(record.domain);
    }
    table.boot = BootDomainState::Ready(snapshot);
    Ok(())
}

/// Returns the frozen boot-time root domain snapshot.
pub fn boot_domains() -> Result<Vec<IrqDomain>, IrqError> {
    let table = irq_domains();
    match &table.boot {
        BootDomainState::Ready(domains) => Ok(domains.clone()),
        BootDomainState::Failed | BootDomainState::Collecting(_) => Err(IrqError::Controller),
    }
}

/// Returns the interrupt controller registered for `domain`.
///
/// The controller is validated against the domain identity before the handle
/// is returned, so a stale owner mapping cannot silently operate another
/// controller.
pub fn intc_by_domain(domain: IrqDomainId) -> Result<Device<Intc>, IrqError> {
    let record = domain_by_id(domain).ok_or(IrqError::Unsupported)?;
    let intc = rdrive::get::<Intc>(record.owner).map_err(|_| IrqError::Unsupported)?;
    {
        let intc = intc.try_lock().map_err(|_| IrqError::Busy)?;
        if intc.domain() != domain {
            // The owner has a controller capability, but it is not the one this
            // domain names. Do not fall back to another capability of the same
            // owner; report the controller as unusable instead of a bad line.
            return Err(IrqError::Controller);
        }
    }
    Ok(intc)
}

fn with_intc_by_domain<T>(
    domain: IrqDomainId,
    f: impl FnOnce(&mut Intc) -> Result<T, IrqError>,
) -> Result<T, IrqError> {
    let record = domain_by_id(domain).ok_or(IrqError::Unsupported)?;
    let intc = rdrive::get::<Intc>(record.owner).map_err(|_| IrqError::Unsupported)?;
    let mut intc = intc.try_lock().map_err(|_| IrqError::Busy)?;
    if intc.domain() != domain {
        return Err(IrqError::Controller);
    }
    f(&mut intc)
}

pub fn set_controller_irq_enabled(irq: IrqId, enabled: bool) -> Result<(), IrqError> {
    with_intc_by_domain(irq.domain, |intc| intc.set_enabled(irq, enabled))
}

/// Routes one controller-owned IRQ through its registered controller capability.
///
/// Controllers whose target encoding depends on platform CPU identity tables
/// report `Unsupported` here; the platform adapter performs that routing in its
/// architecture backend instead of downcasting inside a shared helper.
pub fn set_controller_irq_affinity(irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
    with_intc_by_domain(irq.domain, |intc| intc.set_affinity(irq, affinity))
}

/// Validates one controller-owned IRQ without accessing registers.
pub fn validate_controller_irq(irq: IrqId) -> Result<(), IrqError> {
    with_intc_by_domain(irq.domain, |intc| intc.validate_irq(irq))
}

#[must_use = "dropping ActiveIrq completes the interrupt in the interrupt controller"]
pub struct ActiveIrq {
    inner: <Plat as PlatOp>::ActiveIrq,
}

impl ActiveIrq {
    pub fn id(&self) -> IrqId {
        resolve_irq_route(Plat::active_irq_id(&self.inner))
    }

    /// Returns whether the claimed interrupt originates from a host controller
    /// whose lines the active hypervisor backend may forward to a guest.
    ///
    /// The answer comes from the claim transaction itself; it never queries the
    /// domain registry from the hard-IRQ path.
    pub fn is_guest_forwardable(&self) -> bool {
        Plat::active_irq_is_guest_forwardable(&self.inner)
    }

    /// Acknowledges the controller state that must be cleared before an IPI
    /// handler may make its logical delivery edge reusable.
    ///
    /// The remaining controller completion, if any, is still owned by this
    /// token and is performed when it is dropped.
    pub fn acknowledge_ipi(&mut self) {
        debug_assert_eq!(self.id(), ipi_irq());
        Plat::acknowledge_ipi(&mut self.inner);
    }

    /// Detaches the real RISC-V PLIC transaction from this trap acknowledgement.
    ///
    /// The returned value owns the hardware completion: it keeps the claimed
    /// domain, source and original PLIC context, may move to another CPU, and
    /// completes through the frozen register port when it is dropped. It is
    /// deliberately not `Copy`, `Clone` or splittable into a bare
    /// `(context, source)` pair, so a claim always has exactly one owner.
    #[cfg(target_arch = "riscv64")]
    pub fn defer_riscv_plic_completion(&mut self) -> Option<RiscvPlicClaim> {
        crate::arch::take_plic_claim(&mut self.inner).map(RiscvPlicClaim::new)
    }
}

/// A detached RISC-V PLIC claim whose completion may run on another CPU.
///
/// The type is opaque on purpose. Consumers can read the host IRQ identity,
/// move the value into a pre-registered slot, or drop it to complete the
/// original claim; they cannot rewrite the context/source identity.
#[cfg(target_arch = "riscv64")]
pub struct RiscvPlicClaim {
    inner: crate::arch::PlicClaimGuard,
}

#[cfg(target_arch = "riscv64")]
impl RiscvPlicClaim {
    pub(crate) const fn new(inner: crate::arch::PlicClaimGuard) -> Self {
        Self { inner }
    }

    /// Returns the complete host IRQ identity of the claimed transaction.
    pub fn id(&self) -> IrqId {
        self.inner.id()
    }

    /// Attempts the hardware completion while keeping the claim recoverable.
    ///
    /// On failure the original claim is returned so a fixed platform slot can
    /// retain it for a retry. Dropping the returned claim performs one
    /// best-effort completion through the claim's own drop path.
    pub fn complete(self) -> Result<(), Self> {
        match self.inner.try_complete() {
            Ok(()) => Ok(()),
            Err(inner) => Err(Self { inner }),
        }
    }
}

pub fn map_irq_route(parent: IrqId, leaf: IrqId) -> Result<(), IrqError> {
    if parent == leaf {
        return Err(IrqError::InvalidIrq);
    }

    let domains = irq_domains();
    if !domains
        .domains
        .iter()
        .any(|record| record.domain.id == parent.domain)
        || !domain_has_strict_ancestor(&domains.domains, leaf.domain, parent.domain)
    {
        return Err(IrqError::InvalidIrq);
    }
    drop(domains);

    let mut routes = irq_routes();
    if let Some(route) = routes.iter().find(|route| route.parent == parent) {
        return if route.leaf == leaf {
            Ok(())
        } else {
            Err(IrqError::Busy)
        };
    }
    if routes.iter().any(|route| route.leaf == leaf) {
        return Err(IrqError::Busy);
    }
    routes.push(IrqRoute { parent, leaf });
    publish_routed_parent_domain(parent.domain);
    Ok(())
}

fn domain_has_strict_ancestor(
    domains: &[IrqDomainRecord],
    child: IrqDomainId,
    ancestor: IrqDomainId,
) -> bool {
    let mut next = domains
        .iter()
        .find(|record| record.domain.id == child)
        .and_then(|record| record.domain.parent);
    for _ in 0..domains.len() {
        let Some(id) = next else {
            return false;
        };
        if id == ancestor {
            return true;
        }
        next = domains
            .iter()
            .find(|record| record.domain.id == id)
            .and_then(|record| record.domain.parent);
    }
    false
}

pub fn unmap_irq_route(parent: IrqId, leaf: IrqId) -> Result<(), IrqError> {
    let mut routes = irq_routes();
    let Some(index) = routes
        .iter()
        .position(|route| route.parent == parent && route.leaf == leaf)
    else {
        return Err(IrqError::InvalidIrq);
    };
    routes.swap_remove(index);
    if routes
        .iter()
        .all(|route| route.parent.domain != parent.domain)
    {
        withdraw_routed_parent_domain(parent.domain);
    }
    Ok(())
}

/// Resolves a controller IRQ claimed in hard-IRQ context to its leaf IRQ.
///
/// Route mutation is a control-plane operation performed while the source is
/// masked or before it is enabled. The interrupt path only reads the stable
/// mapping and never performs rdrive lookup, allocation, or free.
pub fn resolve_irq_route(parent: IrqId) -> IrqId {
    if !domain_has_irq_routes(parent.domain) {
        return parent;
    }
    irq_routes()
        .iter()
        .find(|route| route.parent == parent)
        .map_or(parent, |route| route.leaf)
}

pub fn parent_irq_for_leaf(leaf: IrqId) -> Option<IrqId> {
    irq_routes()
        .iter()
        .find(|route| route.leaf == leaf)
        .map(|route| route.parent)
}

/// Target specification for one inter-processor interrupt delivery.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IpiTarget {
    /// Send to the current CPU.
    Current,
    /// Send to a specific CPU.
    Cpu(CpuId),
}

fn setup_irq_by_fdt(irq_parent: DeviceId, irq_cell: &[u32]) -> Result<IrqId, IrqError> {
    let mut intc = rdrive::get::<Intc>(irq_parent)
        .map_err(|_| IrqError::Unsupported)?
        .lock()
        .map_err(|_| IrqError::Controller)?;
    debug!("Setting up IRQ {:?}", irq_cell);
    let translation = intc.translate_fdt(irq_cell)?;
    intc.configure(&translation)?;
    Ok(translation.id)
}

#[cfg(target_arch = "aarch64")]
pub fn irq_setup_by_fdt(irq_parent: DeviceId, irq_cell: &[u32]) -> Result<IrqId, IrqError> {
    setup_irq_by_fdt(irq_parent, irq_cell)
}

#[cfg(target_arch = "riscv64")]
pub fn irq_setup_by_fdt(irq_parent: DeviceId, irq_cell: &[u32]) -> Result<IrqId, IrqError> {
    setup_irq_by_fdt(irq_parent, irq_cell)
}

#[cfg(target_arch = "loongarch64")]
pub fn irq_setup_by_fdt(irq_parent: DeviceId, irq_cell: &[u32]) -> Result<IrqId, IrqError> {
    setup_irq_by_fdt(irq_parent, irq_cell)
}

#[cfg(not(any(
    target_arch = "aarch64",
    target_arch = "riscv64",
    target_arch = "loongarch64"
)))]
pub fn irq_setup_by_fdt(irq_parent: DeviceId, irq_cell: &[u32]) -> Result<IrqId, IrqError> {
    setup_irq_by_fdt(irq_parent, irq_cell)
}

pub fn irq_set_enable(irq: IrqId, enable: bool) -> Result<(), IrqError> {
    debug!("Setting IRQ {:?} enable to {}", irq, enable);
    Plat::irq_set_enable(parent_irq_for_leaf(irq).unwrap_or(irq), enable)
}

pub fn irq_set_affinity(irq: IrqId, affinity: IrqAffinity) -> Result<(), IrqError> {
    Plat::irq_set_affinity(parent_irq_for_leaf(irq).unwrap_or(irq), affinity)
}

pub fn send_ipi(irq: IrqId, target: IpiTarget) -> Result<(), IrqError> {
    Plat::send_ipi(irq, target)
}

pub fn ipi_irq() -> IrqId {
    Plat::ipi_irq()
}

pub fn systick_irq() -> IrqId {
    Plat::systick_irq()
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CpuBootRole {
    Primary,
    Secondary,
}

pub fn init_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
    if !rdrive::is_initialized() {
        warn!("rdrive is not initialized; skip boot IRQ probe");
        finalize_boot_domains()?;
        return Plat::init_boot_irq_cpu(cpu_id, CpuBootRole::Primary);
    }

    finish_boot_irq_probe_stage(
        BootIrqProbeStage::Required("CLK/INTC/TIMER"),
        rdrive::probe_pre_kernel_until(rdrive::register::ProbePriority::TIMER, true),
    )?;
    finish_boot_irq_probe_stage(
        BootIrqProbeStage::Optional("MSI"),
        rdrive::probe_pre_kernel_until(rdrive::register::ProbePriority::MSI, false),
    )?;
    // Freeze the boot topology before the CPU-local IRQ backend is started.
    // A failed validation must not be reported as an empty successful boot.
    finalize_boot_domains()?;
    Plat::init_boot_irq_cpu(cpu_id, CpuBootRole::Primary)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum BootIrqProbeStage {
    Required(&'static str),
    Optional(&'static str),
}

fn finish_boot_irq_probe_stage(
    stage: BootIrqProbeStage,
    result: Result<(), rdrive::ProbeError>,
) -> Result<(), IrqError> {
    let Err(err) = result else {
        return Ok(());
    };

    match stage {
        BootIrqProbeStage::Required(name) => {
            warn!("failed to run required boot IRQ {name} probes: {err:?}");
            Err(IrqError::Controller)
        }
        BootIrqProbeStage::Optional(name) => {
            warn!("optional boot IRQ {name} probes failed; continuing without them: {err:?}");
            Ok(())
        }
    }
}

pub fn init_secondary_boot_irqs(cpu_id: usize) -> Result<(), IrqError> {
    Plat::init_secondary_boot_irqs(cpu_id)
}

#[cfg(target_arch = "aarch64")]
pub fn aarch64_gic_irq_id(hwirq: HwIrq) -> IrqId {
    crate::arch::gic_irq_id(hwirq)
}

#[cfg(target_arch = "aarch64")]
pub fn aarch64_gic_irq_id_checked(hwirq: HwIrq) -> Result<IrqId, IrqError> {
    crate::arch::gic_irq_id_checked(hwirq)
}

pub fn begin_irq(raw: usize) -> Option<ActiveIrq> {
    Plat::begin_irq(raw).map(|inner| ActiveIrq { inner })
}

pub fn resolve_irq_source(source: IrqSource) -> Result<IrqId, IrqError> {
    Plat::resolve_irq_source(source)
}

pub fn send_ipi_to_cpu(cpu_id: usize) -> Result<(), IrqError> {
    Plat::send_ipi_to_cpu(cpu_id)
}

#[cfg(test)]
mod tests {
    use alloc::vec;
    use std::sync::Mutex;

    use super::*;

    static TEST_LOCK: Mutex<()> = Mutex::new(());

    fn reset_domains() {
        *irq_domains() = IrqDomainTable::new();
        irq_routes().clear();
    }

    fn inject_boot_candidate(id: IrqDomainId) {
        let mut table = irq_domains();
        let BootDomainState::Collecting(ids) = &mut table.boot else {
            panic!("boot domain collector is not collecting");
        };
        ids.push(id);
    }

    #[test]
    fn register_root_allocates_dynamic_ids_and_is_idempotent() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let owner = DeviceId::new();
        let domain = register_root(owner, IrqDomainKind::RiscvPlic, None).unwrap();

        assert_eq!(domain, IrqDomainId(2));
        assert_ne!(domain, X86_LAPIC_DOMAIN);
        assert_ne!(domain, CPU_LOCAL_IRQ_DOMAIN);
        assert_eq!(
            register_root(owner, IrqDomainKind::RiscvPlic, None),
            Ok(domain)
        );

        let other = register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None).unwrap();
        assert_eq!(other, IrqDomainId(3));
        assert_ne!(domain, other);
        assert_eq!(
            domains_by_owner(owner),
            vec![IrqDomain {
                id: domain,
                owner,
                parent: None,
                kind: IrqDomainKind::RiscvPlic,
            }]
        );
    }

    #[test]
    fn registration_key_distinguishes_instances_of_the_same_owner_and_kind() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let owner = DeviceId::new();
        let unnamed = register_root(owner, IrqDomainKind::LoongArchPchPic, None).unwrap();
        let instance_a = register_root(
            owner,
            IrqDomainKind::LoongArchPchPic,
            Some(IrqDomainInstanceKey::FirmwareId(1)),
        )
        .unwrap();
        let instance_b = register_root(
            owner,
            IrqDomainKind::LoongArchPchPic,
            Some(IrqDomainInstanceKey::FirmwareId(2)),
        )
        .unwrap();

        assert_ne!(unnamed, instance_a);
        assert_ne!(instance_a, instance_b);
        assert_eq!(
            register_root(
                owner,
                IrqDomainKind::LoongArchPchPic,
                Some(IrqDomainInstanceKey::FirmwareId(1)),
            ),
            Ok(instance_a)
        );
        assert_eq!(domains_by_kind(IrqDomainKind::LoongArchPchPic).len(), 3);
    }

    #[test]
    fn one_device_can_publish_distinct_root_irq_capabilities() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let owner = DeviceId::new();
        let ioapic = register_root(owner, IrqDomainKind::X86IoApic, None).unwrap();
        let msi = register_root(owner, IrqDomainKind::X86Msi, None).unwrap();

        assert_ne!(ioapic, msi);
        assert_eq!(
            register_root(owner, IrqDomainKind::X86IoApic, None),
            Ok(ioapic)
        );
        assert_eq!(register_root(owner, IrqDomainKind::X86Msi, None), Ok(msi));
    }

    #[test]
    fn unique_domain_reports_ambiguous_instances() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        assert_eq!(unique_domain(IrqDomainKind::AArch64Gic), Ok(None));

        let only = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        assert_eq!(
            unique_domain(IrqDomainKind::AArch64Gic),
            Ok(Some(IrqDomain {
                id: only,
                owner: domain_by_id(only).unwrap().owner,
                parent: None,
                kind: IrqDomainKind::AArch64Gic,
            }))
        );

        register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        assert_eq!(
            unique_domain(IrqDomainKind::AArch64Gic),
            Err(IrqDomainLookupError::Ambiguous)
        );
        assert_eq!(domains_by_kind(IrqDomainKind::AArch64Gic).len(), 2);
    }

    #[test]
    fn child_domains_require_a_registered_parent() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let owner = DeviceId::new();
        assert_eq!(
            register_child(owner, IrqDomainId(42), IrqDomainKind::PciMsix, None),
            Err(IrqError::InvalidIrq)
        );

        let parent = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let child = register_child(owner, parent, IrqDomainKind::PciMsix, None).unwrap();

        assert_eq!(
            register_child(owner, parent, IrqDomainKind::PciMsix, None),
            Ok(child)
        );
        assert_eq!(domain_by_id(parent).unwrap().parent, None);
        assert_eq!(domain_by_id(child).unwrap().parent, Some(parent));
        assert_eq!(domains_by_owner(owner), vec![domain_by_id(child).unwrap()]);
    }

    #[test]
    fn child_domain_key_includes_parent_and_instance() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let owner = DeviceId::new();
        let parent_a = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let parent_b = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let instance = Some(IrqDomainInstanceKey::FirmwareAddress(0x1000));

        let child_a = register_child(owner, parent_a, IrqDomainKind::PciMsix, instance).unwrap();
        let child_b = register_child(owner, parent_b, IrqDomainKind::PciMsix, instance).unwrap();
        let child_c = register_child(owner, parent_a, IrqDomainKind::PciMsix, None).unwrap();

        assert_ne!(child_a, child_b);
        assert_ne!(child_a, child_c);
        assert_eq!(
            register_child(owner, parent_a, IrqDomainKind::PciMsix, instance),
            Ok(child_a)
        );
    }

    #[test]
    fn dynamic_ids_are_never_reused_or_taken_from_fixed_ranges() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let first = register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None).unwrap();
        assert!(first.0 >= FIRST_DYNAMIC_IRQ_DOMAIN);
        assert!(first.0 < u16::MAX);

        {
            let mut table = irq_domains();
            table.next_id = u16::MAX - 1;
        }
        let last = register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None).unwrap();
        assert_eq!(last, IrqDomainId(u16::MAX - 1));
        assert_eq!(
            register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None),
            Err(IrqError::NoMemory)
        );
    }

    #[test]
    fn boot_domain_collector_freezes_roots_before_irq_enable() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let root_a = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let root_b = register_root(DeviceId::new(), IrqDomainKind::X86IoApic, None).unwrap();
        register_child(DeviceId::new(), root_a, IrqDomainKind::PciMsix, None).unwrap();

        assert_eq!(boot_domains(), Err(IrqError::Controller));
        finalize_boot_domains().unwrap();
        assert_eq!(
            boot_domains().unwrap(),
            vec![domain_by_id(root_a).unwrap(), domain_by_id(root_b).unwrap()]
        );
        finalize_boot_domains().unwrap();

        let late = register_root(DeviceId::new(), IrqDomainKind::X86Msi, None).unwrap();
        assert_eq!(
            boot_domains().unwrap(),
            vec![domain_by_id(root_a).unwrap(), domain_by_id(root_b).unwrap()]
        );
        assert_ne!(late, root_a);
    }

    #[test]
    fn failed_boot_domain_collection_is_not_reported_as_ready() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None).unwrap();
        inject_boot_candidate(IrqDomainId(60_000));

        assert_eq!(finalize_boot_domains(), Err(IrqError::Controller));
        assert_eq!(boot_domains(), Err(IrqError::Controller));
        assert_eq!(finalize_boot_domains(), Err(IrqError::Controller));
    }

    #[test]
    fn irq_routes_resolve_parent_lpi_to_leaf_irq_and_can_be_removed() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let parent_domain =
            register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), parent_domain, IrqDomainKind::PciMsix, None).unwrap();
        let parent_irq = IrqId::new(parent_domain, HwIrq(8192));
        let leaf_irq = IrqId::new(leaf_domain, HwIrq(0));

        assert_eq!(resolve_irq_route(parent_irq), parent_irq);
        map_irq_route(parent_irq, leaf_irq).unwrap();
        assert_eq!(resolve_irq_route(parent_irq), leaf_irq);
        assert_eq!(parent_irq_for_leaf(leaf_irq), Some(parent_irq));
        assert_eq!(map_irq_route(parent_irq, leaf_irq), Ok(()));
        assert_eq!(
            map_irq_route(parent_irq, IrqId::new(leaf_domain, HwIrq(1))),
            Err(IrqError::Busy)
        );

        assert_eq!(unmap_irq_route(parent_irq, leaf_irq), Ok(()));
        assert_eq!(resolve_irq_route(parent_irq), parent_irq);
        assert_eq!(parent_irq_for_leaf(leaf_irq), None);
        assert_eq!(
            unmap_irq_route(parent_irq, leaf_irq),
            Err(IrqError::InvalidIrq)
        );
    }

    #[test]
    fn irq_route_access_requires_irq_save_guard() {
        let _guard = IRQ_ROUTES.lock();
        assert_eq!(
            crate::host_sync::last_acquire_context(),
            Some(ax_sync::interface::CONTEXT_PREEMPT_IRQSAVE),
        );
    }

    #[test]
    fn irq_route_rejects_leaf_outside_parent_domain_chain() {
        let _guard = TEST_LOCK.lock();
        reset_domains();

        let gic_domain = register_root(DeviceId::new(), IrqDomainKind::AArch64Gic, None).unwrap();
        let plic_domain = register_root(DeviceId::new(), IrqDomainKind::RiscvPlic, None).unwrap();
        let leaf_domain =
            register_child(DeviceId::new(), plic_domain, IrqDomainKind::PciMsix, None).unwrap();

        assert_eq!(
            map_irq_route(
                IrqId::new(gic_domain, HwIrq(8192)),
                IrqId::new(leaf_domain, HwIrq(0))
            ),
            Err(IrqError::InvalidIrq)
        );
    }

    #[test]
    fn boot_irq_optional_msi_probe_failure_is_nonfatal() {
        let result = finish_boot_irq_probe_stage(
            BootIrqProbeStage::Optional("MSI"),
            Err(rdrive::ProbeError::OnProbe(
                rdrive::probe::OnProbeError::Unsupported("missing MSI controller"),
            )),
        );

        assert_eq!(result, Ok(()));
    }
}
