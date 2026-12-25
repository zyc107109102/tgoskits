//! One-to-one physical-to-logical IRQ routing.
//!
//! Boot routes and the runtime-capable controller domains present at boot
//! freeze are published once. Fixed routes are binary-searched without locks.
//! Runtime routes exist only for controllers with a real one-to-one runtime
//! mapping provider (GIC LPIs and x86 MSI); all other domains return directly.
//! Logical-to-physical reverse lookup belongs to the control plane and is not
//! used from hard-IRQ context.

use alloc::{boxed::Box, collections::BTreeMap, sync::Arc, vec::Vec};
use core::{
    ptr,
    sync::atomic::{AtomicBool, AtomicPtr, Ordering},
};

use ax_sync::RawSpinLock;

use super::{IrqDomainId, IrqDomainKind, IrqError, IrqId, domain};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct FixedRoute {
    physical: IrqId,
    logical: IrqId,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct ReverseRoute {
    leaf: IrqId,
    physical: IrqId,
}

struct RuntimeRoute {
    physical: IrqId,
    logical: IrqId,
    closed: AtomicBool,
}

struct RuntimeIndex {
    forward: Vec<Arc<RuntimeRoute>>,
}

impl RuntimeIndex {
    fn new() -> Self {
        Self {
            forward: Vec::new(),
        }
    }
}

struct DynamicRouteDomain {
    domain: IrqDomainId,
    runtime: RawSpinLock<RuntimeIndex>,
}

impl DynamicRouteDomain {
    fn new(domain: IrqDomainId) -> Self {
        Self {
            domain,
            runtime: RawSpinLock::new(RuntimeIndex::new()),
        }
    }
}

struct PublishedRoutes {
    fixed: Box<[FixedRoute]>,
    dynamic_domains: Box<[DynamicRouteDomain]>,
}

/// Keeps the runtime entry alive until the claimed interrupt finishes.
pub(super) struct RouteReadGuard {
    _entry: Arc<RuntimeRoute>,
}

enum RouteLookup {
    None,
    Fixed(IrqId),
    Mapped {
        logical: IrqId,
        guard: Option<RouteReadGuard>,
    },
    Updating,
}

static PUBLISHED_ROUTES: AtomicPtr<PublishedRoutes> = AtomicPtr::new(ptr::null_mut());
static REVERSE_ROUTES: RawSpinLock<Vec<ReverseRoute>> = RawSpinLock::new(Vec::new());
static BOOT_ROUTES: RawSpinLock<Vec<(IrqId, IrqId)>> = RawSpinLock::new(Vec::new());
static ROUTE_WRITE_LOCK: RawSpinLock<()> = RawSpinLock::new(());

fn domain_supports_runtime_routes(kind: IrqDomainKind) -> bool {
    matches!(kind, IrqDomainKind::AArch64Gic | IrqDomainKind::X86Msi)
}

fn irq_key(irq: IrqId) -> (u16, u32) {
    (irq.domain.0, irq.hwirq.0)
}

fn routes_frozen() -> bool {
    !PUBLISHED_ROUTES.load(Ordering::Acquire).is_null()
}

fn published_routes() -> Option<&'static PublishedRoutes> {
    let pointer = PUBLISHED_ROUTES.load(Ordering::Acquire);
    if pointer.is_null() {
        None
    } else {
        // SAFETY: the boot-frozen table is published once and remains valid
        // until the host-test reset after clearing the pointer.
        Some(unsafe { &*pointer })
    }
}

fn fixed_in(published: &PublishedRoutes, physical: IrqId) -> Option<IrqId> {
    published
        .fixed
        .binary_search_by_key(&irq_key(physical), |route| irq_key(route.physical))
        .ok()
        .map(|index| published.fixed[index].logical)
}

fn dynamic_in(
    published: &'static PublishedRoutes,
    domain: IrqDomainId,
) -> Option<&'static DynamicRouteDomain> {
    published
        .dynamic_domains
        .binary_search_by_key(&domain.0, |entry| entry.domain.0)
        .ok()
        .map(|index| &published.dynamic_domains[index])
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn find_fixed_route(physical: IrqId) -> Option<IrqId> {
    fixed_in(published_routes()?, physical)
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn route_domain(domain: IrqDomainId) -> Option<&'static DynamicRouteDomain> {
    dynamic_in(published_routes()?, domain)
}

fn find_reverse_locked(routes: &[ReverseRoute], leaf: IrqId) -> Option<IrqId> {
    routes
        .binary_search_by_key(&irq_key(leaf), |route| irq_key(route.leaf))
        .ok()
        .map(|index| routes[index].physical)
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn reverse_for(leaf: IrqId) -> Option<IrqId> {
    find_reverse_locked(&REVERSE_ROUTES.lock_irqsave(), leaf)
}

fn lookup_forward(physical: IrqId, register_reader: bool) -> RouteLookup {
    let Some(published) = published_routes() else {
        return RouteLookup::None;
    };
    if let Some(irq) = fixed_in(published, physical) {
        return RouteLookup::Fixed(irq);
    }
    let Some(state) = dynamic_in(published, physical.domain) else {
        return RouteLookup::None;
    };
    let runtime = state.runtime.lock_irqsave();
    let Ok(index) = runtime
        .forward
        .binary_search_by_key(&physical.hwirq.0, |entry| entry.physical.hwirq.0)
    else {
        return RouteLookup::None;
    };
    let entry = &runtime.forward[index];
    if entry.closed.load(Ordering::Acquire) {
        return RouteLookup::Updating;
    }
    let logical = entry.logical;
    let guard = register_reader.then(|| RouteReadGuard {
        _entry: Arc::clone(entry),
    });
    RouteLookup::Mapped { logical, guard }
}

fn validate_pair(
    physical: IrqId,
    logical: IrqId,
    validate_endpoints: impl FnOnce() -> Result<(), IrqError>,
) -> Result<(), IrqError> {
    if physical == logical || !domain::is_strict_ancestor(physical.domain, logical.domain) {
        return Err(IrqError::InvalidIrq);
    }
    validate_endpoints()?;
    Ok(())
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn geometric_capacity(len: usize) -> usize {
    len.saturating_mul(2).max(1)
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn insert_with_spare<T>(
    values: &mut Vec<T>,
    spare: &mut Vec<T>,
    position: usize,
    value: T,
) -> Vec<T> {
    if values.len() < values.capacity() {
        values.insert(position, value);
        return Vec::new();
    }
    let mut current = core::mem::take(values);
    spare.append(&mut current);
    core::mem::swap(values, spare);
    values.insert(position, value);
    current
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn bind_boot_route(physical: IrqId, logical: IrqId) -> Result<(), IrqError> {
    let mut routes = BOOT_ROUTES.lock_irqsave();
    if routes.iter().any(|&(existing_physical, existing_logical)| {
        existing_physical == physical && existing_logical == logical
    }) {
        return Ok(());
    }
    if routes.iter().any(|&(existing_physical, existing_logical)| {
        existing_physical == physical
            || existing_logical == logical
            || existing_physical == logical
            || existing_logical == physical
    }) {
        return Err(IrqError::Busy);
    }
    routes.push((physical, logical));
    Ok(())
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn classify_bind(physical: IrqId, logical: IrqId) -> Result<bool, IrqError> {
    if let Some(existing_physical) = reverse_for(logical) {
        if existing_physical != physical {
            return Err(IrqError::Busy);
        }
        return match lookup_forward(physical, false) {
            RouteLookup::Fixed(leaf_irq)
            | RouteLookup::Mapped {
                logical: leaf_irq, ..
            } if leaf_irq == logical => Ok(true),
            _ => Err(IrqError::Busy),
        };
    }
    if !matches!(lookup_forward(physical, false), RouteLookup::None) {
        return Err(IrqError::Busy);
    }
    if reverse_for(physical).is_some() {
        return Err(IrqError::Busy);
    }
    if !matches!(lookup_forward(logical, false), RouteLookup::None) {
        return Err(IrqError::Busy);
    }
    Ok(false)
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn bind_runtime_route(physical: IrqId, logical: IrqId) -> Result<(), IrqError> {
    let entry = Arc::new(RuntimeRoute {
        physical,
        logical,
        closed: AtomicBool::new(false),
    });
    let reverse_entry = ReverseRoute {
        leaf: logical,
        physical,
    };
    let mut forward_spare: Vec<Arc<RuntimeRoute>> = Vec::new();
    let mut reverse_spare: Vec<ReverseRoute> = Vec::new();
    loop {
        let write = ROUTE_WRITE_LOCK.lock();
        if classify_bind(physical, logical)? {
            return Ok(());
        }
        let state = route_domain(physical.domain).ok_or(IrqError::InvalidIrq)?;
        let (forward_len, forward_capacity) = {
            let runtime = state.runtime.lock_irqsave();
            (runtime.forward.len(), runtime.forward.capacity())
        };
        let (reverse_len, reverse_capacity) = {
            let reverse_routes = REVERSE_ROUTES.lock_irqsave();
            (reverse_routes.len(), reverse_routes.capacity())
        };
        let need_forward = forward_len == forward_capacity;
        let need_reverse = reverse_len == reverse_capacity;
        let forward_ready = !need_forward || forward_spare.capacity() > forward_len;
        let reverse_ready = !need_reverse || reverse_spare.capacity() > reverse_len;
        if !forward_ready || !reverse_ready {
            let forward_target =
                need_forward.then(|| geometric_capacity(forward_len).max(forward_spare.capacity()));
            let reverse_target =
                need_reverse.then(|| geometric_capacity(reverse_len).max(reverse_spare.capacity()));
            drop(write);
            if let Some(capacity) = forward_target {
                forward_spare = Vec::with_capacity(capacity);
            }
            if let Some(capacity) = reverse_target {
                reverse_spare = Vec::with_capacity(capacity);
            }
            continue;
        }
        let (old_forward, old_reverse) = {
            let mut runtime = state.runtime.lock_irqsave();
            let mut reverse_routes = REVERSE_ROUTES.lock_irqsave();
            let forward_position = match runtime
                .forward
                .binary_search_by_key(&physical.hwirq.0, |entry| entry.physical.hwirq.0)
            {
                Err(position) => position,
                Ok(_) => return Err(IrqError::Busy),
            };
            let reverse_position = match reverse_routes
                .binary_search_by_key(&irq_key(logical), |route| irq_key(route.leaf))
            {
                Err(position) => position,
                Ok(_) => return Err(IrqError::Busy),
            };
            let old_forward = insert_with_spare(
                &mut runtime.forward,
                &mut forward_spare,
                forward_position,
                entry,
            );
            let old_reverse = insert_with_spare(
                &mut *reverse_routes,
                &mut reverse_spare,
                reverse_position,
                reverse_entry,
            );
            (old_forward, old_reverse)
        };
        drop(write);
        drop(old_forward);
        drop(old_reverse);
        return Ok(());
    }
}

/// Associates a controller-visible physical IRQ with its final logical leaf.
///
/// This entry is crate-private so only a controller that has validated its own
/// endpoint and leaf allocation can mutate routing. `validate_endpoints` must
/// check the concrete controller allocation records and IRQ numbers; callers
/// must moreover invoke bind only while the hardware line is masked or not yet
/// programmed. The same pair is idempotent; conflicts return
/// [`IrqError::Busy`], and invalid domains, hierarchy, or self mappings return
/// [`IrqError::InvalidIrq`].
#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
pub(crate) fn bind_irq_route(
    physical: IrqId,
    logical: IrqId,
    validate_endpoints: impl FnOnce() -> Result<(), IrqError>,
) -> Result<(), IrqError> {
    validate_pair(physical, logical, validate_endpoints)?;
    if !routes_frozen() {
        return bind_boot_route(physical, logical);
    }
    bind_runtime_route(physical, logical)
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn unbind_boot_route(physical: IrqId, logical: IrqId) -> Result<(), IrqError> {
    let mut routes = BOOT_ROUTES.lock_irqsave();
    let Some(position) = routes
        .iter()
        .position(|&(existing_physical, existing_logical)| {
            existing_physical == physical && existing_logical == logical
        })
    else {
        return Err(IrqError::InvalidIrq);
    };
    routes.remove(position);
    Ok(())
}

#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
fn unbind_runtime_route(physical: IrqId, logical: IrqId) -> Result<(), IrqError> {
    let write = ROUTE_WRITE_LOCK.lock();
    if let Some(fixed_leaf) = find_fixed_route(physical) {
        return if fixed_leaf == logical {
            Err(IrqError::Busy)
        } else {
            Err(IrqError::InvalidIrq)
        };
    }
    let state = route_domain(physical.domain).ok_or(IrqError::InvalidIrq)?;
    let entry = {
        let runtime = state.runtime.lock_irqsave();
        let index = runtime
            .forward
            .binary_search_by_key(&physical.hwirq.0, |entry| entry.physical.hwirq.0)
            .map_err(|_| IrqError::InvalidIrq)?;
        let entry = &runtime.forward[index];
        if entry.logical != logical {
            return Err(IrqError::InvalidIrq);
        }
        if entry.closed.load(Ordering::Acquire) {
            return Err(IrqError::Busy);
        }
        if reverse_for(logical) != Some(physical) {
            return Err(IrqError::InvalidIrq);
        }
        entry.closed.store(true, Ordering::Release);
        Arc::clone(entry)
    };
    drop(write);

    // The table and this writer hold two Arc references. Wait until every
    // dispatch guard has dropped its Arc; no route lock is held while waiting.
    while Arc::strong_count(&entry) > 2 {
        core::hint::spin_loop();
    }
    debug_assert_eq!(Arc::strong_count(&entry), 2);
    // Pair the last reader's release decrement with this writer before the
    // entry is removed and the writer drops the final Arc reference.
    core::sync::atomic::fence(Ordering::Acquire);

    let write = ROUTE_WRITE_LOCK.lock();
    let old_entry = {
        let mut runtime = state.runtime.lock_irqsave();
        let mut reverse_routes = REVERSE_ROUTES.lock_irqsave();
        let forward_position = runtime
            .forward
            .binary_search_by_key(&physical.hwirq.0, |entry| entry.physical.hwirq.0)
            .map_err(|_| IrqError::InvalidIrq)?;
        if !Arc::ptr_eq(&runtime.forward[forward_position], &entry) {
            return Err(IrqError::InvalidIrq);
        }
        let reverse_position = reverse_routes
            .binary_search_by_key(&irq_key(logical), |route| irq_key(route.leaf))
            .map_err(|_| IrqError::InvalidIrq)?;
        if reverse_routes[reverse_position].physical != physical {
            return Err(IrqError::InvalidIrq);
        }
        let old_entry = runtime.forward.remove(forward_position);
        let _ = reverse_routes.remove(reverse_position);
        old_entry
    };
    drop(write);
    drop(old_entry);
    drop(entry);
    Ok(())
}

/// Removes a runtime route after its hardware line has been masked and all
/// in-flight dispatches using the route have finished.
#[cfg(any(test, target_arch = "aarch64", target_arch = "x86_64"))]
pub(crate) fn unbind_irq_route(
    physical: IrqId,
    logical: IrqId,
    validate_endpoints: impl FnOnce() -> Result<(), IrqError>,
) -> Result<(), IrqError> {
    validate_pair(physical, logical, validate_endpoints)?;
    if !routes_frozen() {
        return unbind_boot_route(physical, logical);
    }
    unbind_runtime_route(physical, logical)
}

/// Validates boot routes and publishes the immutable forward and reverse
/// indexes together, with the route publication serving as the freeze marker.
pub(super) fn freeze_boot_routes() -> Result<(), IrqError> {
    if routes_frozen() {
        return Ok(());
    }
    let _write = ROUTE_WRITE_LOCK.lock();
    if routes_frozen() {
        return Ok(());
    }
    let boot_routes = {
        let mut boot = BOOT_ROUTES.lock_irqsave();
        core::mem::take(&mut *boot)
    };

    let mut forward_routes: BTreeMap<IrqId, IrqId> = BTreeMap::new();
    let mut reverse_routes: BTreeMap<IrqId, IrqId> = BTreeMap::new();
    for (physical, logical) in boot_routes {
        validate_pair(physical, logical, || Ok(()))?;
        if let Some(existing) = forward_routes.insert(physical, logical)
            && existing != logical
        {
            return Err(IrqError::Busy);
        }
        if let Some(existing) = reverse_routes.insert(logical, physical)
            && existing != physical
        {
            return Err(IrqError::Busy);
        }
    }
    for physical in forward_routes.keys() {
        if reverse_routes.contains_key(physical) {
            return Err(IrqError::Busy);
        }
    }

    let mut fixed = forward_routes
        .into_iter()
        .map(|(physical, logical)| FixedRoute { physical, logical })
        .collect::<Vec<_>>();
    fixed.sort_unstable_by_key(|route| irq_key(route.physical));

    let mut dynamic_domains = domain::all_domains()
        .into_iter()
        .filter(|record| domain_supports_runtime_routes(record.kind))
        .map(|record| DynamicRouteDomain::new(record.id))
        .collect::<Vec<_>>();
    dynamic_domains.sort_unstable_by_key(|entry| entry.domain.0);

    let mut reverse_routes = reverse_routes
        .into_iter()
        .map(|(leaf, physical)| ReverseRoute { leaf, physical })
        .collect::<Vec<_>>();
    reverse_routes.sort_unstable_by_key(|route| irq_key(route.leaf));
    *REVERSE_ROUTES.lock_irqsave() = reverse_routes;

    let published = Box::into_raw(Box::new(PublishedRoutes {
        fixed: fixed.into_boxed_slice(),
        dynamic_domains: dynamic_domains.into_boxed_slice(),
    }));
    PUBLISHED_ROUTES.store(published, Ordering::Release);
    Ok(())
}

/// Resolves a controller-visible IRQ and holds a dispatch guard until the
/// returned [`RouteReadGuard`] is dropped. Returns `None` while a runtime route
/// is being removed, so the caller can complete the claim without dispatching.
pub(super) fn resolve_irq_route_guarded(
    physical: IrqId,
) -> Option<(IrqId, Option<RouteReadGuard>)> {
    match lookup_forward(physical, true) {
        RouteLookup::None => Some((physical, None)),
        RouteLookup::Fixed(irq) => Some((irq, None)),
        RouteLookup::Updating => None,
        RouteLookup::Mapped { logical, guard } => Some((logical, guard)),
    }
}

/// Resolves a controller IRQ claimed in hard-IRQ context to its leaf IRQ.
///
/// Route mutation is a control-plane operation performed at a proven masked
/// boundary. The interrupt path only reads the stable mapping and never
/// performs rdrive lookup, allocation, or a global route scan.
pub fn resolve_irq_route(physical: IrqId) -> IrqId {
    match lookup_forward(physical, false) {
        RouteLookup::None | RouteLookup::Updating => physical,
        RouteLookup::Fixed(irq) => irq,
        RouteLookup::Mapped { logical, .. } => logical,
    }
}

/// Returns the parent IRQ that routes to `leaf`, if one is registered.
pub fn parent_irq_for_leaf(leaf: IrqId) -> Option<IrqId> {
    find_reverse_locked(&REVERSE_ROUTES.lock_irqsave(), leaf)
}

#[cfg(test)]
pub(super) fn runtime_route_closed(physical: IrqId) -> bool {
    let Some(state) = route_domain(physical.domain) else {
        return false;
    };
    let runtime = state.runtime.lock_irqsave();
    runtime
        .forward
        .binary_search_by_key(&physical.hwirq.0, |entry| entry.physical.hwirq.0)
        .ok()
        .is_some_and(|index| runtime.forward[index].closed.load(Ordering::Acquire))
}

#[cfg(test)]
pub(super) fn reset_for_test() {
    let published = PUBLISHED_ROUTES.swap(ptr::null_mut(), Ordering::AcqRel);
    if !published.is_null() {
        // SAFETY: tests hold the IRQ test lock and no reader is active.
        unsafe {
            drop(Box::from_raw(published));
        }
    }
    REVERSE_ROUTES.lock_irqsave().clear();
    BOOT_ROUTES.lock_irqsave().clear();
}
