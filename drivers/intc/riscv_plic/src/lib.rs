//! RISC-V Platform-Level Interrupt Controller
//!
//! <https://github.com/riscv/riscv-plic-spec/blob/master/riscv-plic.adoc>

#![no_std]

extern crate alloc;
#[cfg(test)]
extern crate std;

mod claim;
mod context;
mod registers;
mod source;

use alloc::{boxed::Box, vec::Vec};
use core::marker::PhantomData;

pub use claim::PlicClaim;
pub use context::PlicContextId;
use registers::mmio_barrier;
pub use registers::{
    CONTEXT_COUNT, PLICRegs, PlicError, PlicRegisterAccess, PlicRegisters, REGISTERS_SIZE,
    SOURCE_COUNT, required_mapping_size,
};
use source::ENABLE_WORD_BITS;
pub use source::{DEFAULT_PRIORITY, SourceCount, SourceId};
use spin::Mutex;

/// Narrow architectural capability for masking local interrupts around a
/// short PLIC transaction.
///
/// The driver does not depend on an operating system's CPU or lock service.
/// The platform adapter supplies the implementation; `State` restores the
/// exact local interrupt state from before `save_disable`.
pub trait IrqSave {
    /// Saved local interrupt state.
    type State: Copy;

    /// Saves the current local interrupt state and disables local interrupts.
    fn save_disable() -> Self::State;

    /// Restores the state saved by [`IrqSave::save_disable`].
    fn restore(state: Self::State);
}

struct SavedIrq<S: IrqSave>(S::State);

impl<S: IrqSave> Drop for SavedIrq<S> {
    fn drop(&mut self) {
        S::restore(self.0);
    }
}

struct GateGuard<'a, S: IrqSave> {
    // Field order is the release order: unlock first, then restore IRQ state.
    _guard: spin::MutexGuard<'a, ()>,
    _irq: SavedIrq<S>,
}

fn lock_gate<S: IrqSave>(gate: &spin::Mutex<()>) -> GateGuard<'_, S> {
    let irq = SavedIrq::<S>(S::save_disable());
    let guard = gate.lock();
    GateGuard {
        _guard: guard,
        _irq: irq,
    }
}

/// IRQ-safe gates shared by control transactions and completion.
///
/// One gate per source serializes that source's priority, routing and
/// completion transactions. One gate per enable word serializes the
/// read-modify-write of each bit map word, so a completion's temporary bit
/// cannot drop an adjacent source's enable bit. Gates are shared by context,
/// which is conservative: different contexts use different words, so sharing
/// only shortens the lock set.
struct PlicGates {
    source: Box<[Mutex<()>]>,
    enable_word: Box<[Mutex<()>]>,
}

impl PlicGates {
    fn new(sources: SourceCount) -> Self {
        let max_source = sources.max_source_id();
        Self {
            source: gates(max_source),
            // Source `s` lives in enable word `s / 32`, so a controller with
            // `max_source` as its largest source needs `max_source / 32 + 1`
            // words.
            enable_word: gates(max_source / ENABLE_WORD_BITS + 1),
        }
    }

    fn source_gate(&self, source: SourceId) -> &Mutex<()> {
        &self.source[source.get() as usize - 1]
    }

    fn enable_word_gate(&self, source: SourceId) -> &Mutex<()> {
        &self.enable_word[source.get() as usize / ENABLE_WORD_BITS]
    }

    /// Reports whether two sources share one hardware enable word.
    #[cfg(test)]
    fn shares_enable_word(&self, left: SourceId, right: SourceId) -> bool {
        core::ptr::eq(self.enable_word_gate(left), self.enable_word_gate(right))
    }

    fn lock_source<'a, R: PlicRegisterAccess, S: IrqSave>(
        &'a self,
        registers: &'a R,
        source: SourceId,
    ) -> SourceGate<'a, R, S> {
        SourceGate {
            registers,
            source,
            gates: self,
            _guard: lock_gate::<S>(self.source_gate(source)),
        }
    }
}

fn gates(count: usize) -> Box<[Mutex<()>]> {
    (0..count)
        .map(|_| Mutex::new(()))
        .collect::<Vec<_>>()
        .into_boxed_slice()
}

/// Exclusive access to one source, in the fixed source-then-word order.
struct SourceGate<'a, R: PlicRegisterAccess, S: IrqSave> {
    registers: &'a R,
    source: SourceId,
    gates: &'a PlicGates,
    _guard: GateGuard<'a, S>,
}

impl<R: PlicRegisterAccess, S: IrqSave> SourceGate<'_, R, S> {
    fn set_priority(&self, value: u32) {
        self.registers.set_source_priority(self.source, value);
    }

    fn priority(&self) -> u32 {
        self.registers.source_priority(self.source)
    }

    /// Writes one context enable bit while holding the gate of its word.
    fn set_enabled(&self, context: PlicContextId, enabled: bool) {
        let _word = lock_gate::<S>(self.gates.enable_word_gate(self.source));
        if enabled {
            self.registers.enable_source_context(self.source, context);
        } else {
            self.registers.disable_source_context(self.source, context);
        }
        // Order the MMIO read-modify-write before this CPU releases the word
        // gate so another CPU cannot acquire the same word with stale ordering.
        mmio_barrier();
    }

    fn is_enabled(&self, context: PlicContextId) -> bool {
        self.registers.is_source_enabled(self.source, context)
    }

    /// Completes one claim in the context that performed it.
    ///
    /// A PLIC ignores a completion write for a source that is disabled in that
    /// context, so a source masked while its gateway was claimed is
    /// temporarily re-enabled. Priority zero is programmed for the whole
    /// window: the temporarily enabled line must not be claimable by another
    /// context before the completion lands. The saved priority and the
    /// original enable bit are then restored, and because both values are read
    /// and written under this source's gate, a concurrent enable or affinity
    /// transaction cannot interleave with them.
    fn complete(&self, context: PlicContextId) {
        if self.is_enabled(context) {
            self.registers.complete_source_context(self.source, context);
            mmio_barrier();
            return;
        }

        let priority = self.priority();
        self.set_priority(0);
        mmio_barrier();
        self.set_enabled(context, true);
        mmio_barrier();
        self.registers.complete_source_context(self.source, context);
        mmio_barrier();
        self.set_enabled(context, false);
        mmio_barrier();
        self.set_priority(priority);
        mmio_barrier();
    }
}

/// One controlled PLIC port over a hardware register window.
///
/// Runtime control transactions and interrupt claims/completion share this
/// port and its gate set. The port validates the source count, the frozen
/// bound hardware contexts and every target list before touching MMIO, so a
/// rejected request performs no partial hardware writes. The raw register
/// capability remains available separately without heap allocation for early
/// initialization.
pub struct Plic<R: PlicRegisterAccess, S: IrqSave> {
    registers: R,
    sources: SourceCount,
    contexts: Box<[PlicContextId]>,
    gates: PlicGates,
    _irq: PhantomData<fn() -> S>,
}

impl<R: PlicRegisterAccess, S: IrqSave> Plic<R, S> {
    /// Creates one controlled port from raw registers and the instance's
    /// frozen bound hardware contexts.
    pub fn new(
        registers: R,
        sources: SourceCount,
        contexts: &[PlicContextId],
    ) -> Result<Self, PlicError> {
        for (index, context) in contexts.iter().enumerate() {
            if contexts[..index].contains(context) {
                return Err(PlicError::DuplicateContext);
            }
        }
        registers.validate_mapping(
            sources.max_source_id(),
            contexts.iter().map(|context| context.ordinal()).max(),
        )?;
        Ok(Self {
            registers,
            sources,
            contexts: contexts.into(),
            gates: PlicGates::new(sources),
            _irq: PhantomData,
        })
    }

    /// Returns the largest source ID accepted by this port.
    pub const fn source_count(&self) -> usize {
        self.sources.max_source_id()
    }

    /// Returns the frozen bound hardware contexts for this instance.
    pub fn bound_contexts(&self) -> &[PlicContextId] {
        &self.contexts
    }

    /// Initializes one bound context's priority threshold.
    pub fn init_context(&self, context: PlicContextId) -> Result<(), PlicError> {
        if !self.contexts.contains(&context) {
            return Err(PlicError::InvalidContext);
        }
        self.registers.init_context(context);
        Ok(())
    }

    /// Enables `source` on `targets`.
    ///
    /// Fails without committing any hardware change when the source is out of
    /// range or a target is empty, duplicate, or not bound to this instance.
    pub fn enable_source(
        &self,
        source: SourceId,
        targets: &[PlicContextId],
    ) -> Result<(), PlicError> {
        self.validate_source(source)?;
        self.validate_targets(targets)?;

        let gate = self.gates.lock_source::<R, S>(&self.registers, source);
        // Priority is raised before the enable bits so no target context can
        // deliver the source with the reserved "never interrupt" value.
        gate.set_priority(DEFAULT_PRIORITY);
        mmio_barrier();
        for context in targets {
            gate.set_enabled(*context, true);
        }
        Ok(())
    }

    /// Disables `source` in every bound context.
    pub fn disable_source(&self, source: SourceId) -> Result<(), PlicError> {
        self.validate_source(source)?;

        let gate = self.gates.lock_source::<R, S>(&self.registers, source);
        for context in self.contexts.iter().copied() {
            if gate.is_enabled(context) {
                gate.set_enabled(context, false);
            }
        }
        Ok(())
    }

    /// Moves an enabled source to `targets` without arming both routings.
    ///
    /// A source that is logically disabled is only re-targeted in software:
    /// the next enable must not happen before the caller asks for it. Target
    /// validation still runs before returning so an invalid setter request is
    /// rejected even while the source is disabled.
    pub fn set_source_affinity(
        &self,
        source: SourceId,
        targets: &[PlicContextId],
        was_enabled: bool,
    ) -> Result<(), PlicError> {
        self.validate_source(source)?;
        self.validate_targets(targets)?;
        if !was_enabled {
            return Ok(());
        }

        let gate = self.gates.lock_source::<R, S>(&self.registers, source);
        for context in self.contexts.iter().copied() {
            gate.set_enabled(context, false);
        }
        mmio_barrier();
        for context in targets {
            gate.set_enabled(*context, true);
        }
        Ok(())
    }

    /// Claims the pending source for `context`.
    ///
    /// A raw source outside the configured `riscv,ndev` count is completed in
    /// the original context before being rejected so the gateway cannot remain
    /// claimed.
    pub fn claim(&self, context: PlicContextId) -> Result<Option<PlicClaim<'_, R, S>>, PlicError> {
        if !self.contexts.contains(&context) {
            return Err(PlicError::InvalidContext);
        }
        let Some(raw) = self.registers.claim_raw_source(context) else {
            return Ok(None);
        };
        match SourceId::new(raw.get()) {
            Ok(source) if source.get() as usize <= self.sources.max_source_id() => {
                Ok(Some(PlicClaim::new(self, context, source)))
            }
            _ => {
                self.registers.complete_raw_source(context, raw.get());
                Err(PlicError::InvalidSource)
            }
        }
    }

    /// Completes a claim through the port that issued it.
    pub(crate) fn complete_claim(
        &self,
        context: PlicContextId,
        source: SourceId,
    ) -> Result<(), PlicError> {
        self.validate_source(source)?;
        if !self.contexts.contains(&context) {
            return Err(PlicError::InvalidContext);
        }

        let gate = self.gates.lock_source::<R, S>(&self.registers, source);
        gate.complete(context);
        Ok(())
    }

    fn validate_source(&self, source: SourceId) -> Result<(), PlicError> {
        if source.get() as usize > self.sources.max_source_id() {
            return Err(PlicError::InvalidSource);
        }
        Ok(())
    }

    fn validate_targets(&self, targets: &[PlicContextId]) -> Result<(), PlicError> {
        if targets.is_empty() {
            return Err(PlicError::InvalidContext);
        }
        for (index, target) in targets.iter().enumerate() {
            if !self.contexts.contains(target) {
                return Err(PlicError::InvalidContext);
            }
            if targets[..index].contains(target) {
                return Err(PlicError::DuplicateContext);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use alloc::vec::Vec;
    use core::{
        cell::Cell,
        sync::atomic::{AtomicBool, Ordering},
    };
    use std::{
        sync::{Arc, Barrier},
        thread,
    };

    use spin::Mutex;

    use super::*;

    std::thread_local! {
        static IRQ_ENABLED: Cell<bool> = const { Cell::new(true) };
    }

    fn irq_enabled() -> bool {
        IRQ_ENABLED.with(Cell::get)
    }

    struct TestIrqSave;

    impl IrqSave for TestIrqSave {
        type State = bool;

        fn save_disable() -> bool {
            IRQ_ENABLED.with(|enabled| {
                let previous = enabled.get();
                enabled.set(false);
                previous
            })
        }

        fn restore(state: bool) {
            IRQ_ENABLED.with(|enabled| enabled.set(state));
        }
    }

    type TestPlic = Plic<MockRegisters, TestIrqSave>;

    #[derive(Clone, Copy, Debug, Eq, PartialEq)]
    enum Event {
        Priority(u32),
        Enable { context: usize, priority: u32 },
        Disable { context: usize },
        Complete { context: usize, accepted: bool },
        CompleteRaw { context: usize, source: u32 },
    }

    /// Register model that records the order and the claim conditions of every
    /// access, and refuses a completion the way hardware does: a source that
    /// is disabled in the target context is not completed.
    ///
    /// Enable bits live in real 32-bit words so a lost read-modify-write can
    /// clear an adjacent source's bit when the word gate is missing.
    struct MockState {
        priorities: Vec<u32>,
        enable_words: Vec<Vec<u32>>,
        claims: Vec<Option<core::num::NonZeroU32>>,
        events: Vec<Event>,
    }

    struct PausePoint {
        source: u32,
        armed: AtomicBool,
        observed_irq_disabled: AtomicBool,
        entered: Barrier,
        release: Barrier,
    }

    impl PausePoint {
        fn new(source: u32) -> Self {
            Self {
                source,
                armed: AtomicBool::new(true),
                observed_irq_disabled: AtomicBool::new(false),
                entered: Barrier::new(2),
                release: Barrier::new(2),
            }
        }
    }

    struct MockRegisters {
        state: Mutex<MockState>,
        pause: Option<Arc<PausePoint>>,
    }

    impl MockRegisters {
        fn new(sources: usize, contexts: usize) -> Self {
            let words = sources / ENABLE_WORD_BITS + 1;
            Self {
                state: Mutex::new(MockState {
                    priorities: alloc::vec![0; sources + 1],
                    enable_words: alloc::vec![alloc::vec![0; words]; contexts],
                    claims: alloc::vec![None; contexts],
                    events: Vec::new(),
                }),
                pause: None,
            }
        }

        fn with_pause(mut self, pause: Arc<PausePoint>) -> Self {
            self.pause = Some(pause);
            self
        }

        fn events(&self) -> Vec<Event> {
            self.state.lock().events.clone()
        }

        fn clear_events(&self) {
            self.state.lock().events.clear();
        }

        fn priority(&self, source: u32) -> u32 {
            self.state.lock().priorities[source as usize]
        }

        fn is_armed(&self, source: u32, context: usize) -> bool {
            let state = self.state.lock();
            let source = source as usize;
            state.enable_words[context][source / ENABLE_WORD_BITS]
                & (1u32 << (source % ENABLE_WORD_BITS))
                != 0
        }

        fn set_claim(&self, context: usize, source: u32) {
            self.state.lock().claims[context] = core::num::NonZeroU32::new(source);
        }

        fn wait_for_enable_pause(&self, source: SourceId) {
            let Some(pause) = &self.pause else {
                return;
            };
            if pause.source == source.get() && pause.armed.swap(false, Ordering::AcqRel) {
                pause
                    .observed_irq_disabled
                    .store(!irq_enabled(), Ordering::Release);
                pause.entered.wait();
                pause.release.wait();
            }
        }
    }

    impl PlicRegisterAccess for MockRegisters {
        fn source_priority(&self, source: SourceId) -> u32 {
            self.state.lock().priorities[source.get() as usize]
        }

        fn set_source_priority(&self, source: SourceId, value: u32) {
            let mut state = self.state.lock();
            state.priorities[source.get() as usize] = value;
            state.events.push(Event::Priority(value));
        }

        fn is_source_enabled(&self, source: SourceId, context: PlicContextId) -> bool {
            let state = self.state.lock();
            let source = source.get() as usize;
            state.enable_words[context.ordinal()][source / ENABLE_WORD_BITS]
                & (1u32 << (source % ENABLE_WORD_BITS))
                != 0
        }

        fn enable_source_context(&self, source: SourceId, context: PlicContextId) {
            let source_index = source.get() as usize;
            let word = source_index / ENABLE_WORD_BITS;
            let bit = 1u32 << (source_index % ENABLE_WORD_BITS);
            // Model a non-atomic MMIO read-modify-write: read the word, allow
            // the controlled port's tests to pause, then write back the stale
            // word. The word gate must keep another source from interleaving.
            let current = {
                let state = self.state.lock();
                state.enable_words[context.ordinal()][word]
            };
            self.wait_for_enable_pause(source);
            let mut state = self.state.lock();
            state.enable_words[context.ordinal()][word] = current | bit;
            let priority = state.priorities[source_index];
            state.events.push(Event::Enable {
                context: context.ordinal(),
                priority,
            });
        }

        fn disable_source_context(&self, source: SourceId, context: PlicContextId) {
            let source_index = source.get() as usize;
            let word = source_index / ENABLE_WORD_BITS;
            let bit = 1u32 << (source_index % ENABLE_WORD_BITS);
            let mut state = self.state.lock();
            state.enable_words[context.ordinal()][word] &= !bit;
            state.events.push(Event::Disable {
                context: context.ordinal(),
            });
        }

        fn complete_source_context(&self, source: SourceId, context: PlicContextId) {
            let source_index = source.get() as usize;
            let word = source_index / ENABLE_WORD_BITS;
            let bit = 1u32 << (source_index % ENABLE_WORD_BITS);
            let mut state = self.state.lock();
            let accepted = state.enable_words[context.ordinal()][word] & bit != 0;
            state.events.push(Event::Complete {
                context: context.ordinal(),
                accepted,
            });
        }

        fn claim_raw_source(&self, context: PlicContextId) -> Option<core::num::NonZeroU32> {
            self.state.lock().claims[context.ordinal()].take()
        }

        fn complete_raw_source(&self, context: PlicContextId, source: u32) {
            self.state.lock().events.push(Event::CompleteRaw {
                context: context.ordinal(),
                source,
            });
        }

        fn init_context(&self, _context: PlicContextId) {}
    }

    fn context(ordinal: usize) -> PlicContextId {
        PlicContextId::new(ordinal).unwrap()
    }

    fn contexts(slots: &[usize]) -> Vec<PlicContextId> {
        slots.iter().map(|ordinal| context(*ordinal)).collect()
    }

    fn source(id: u32) -> SourceId {
        SourceId::new(id).unwrap()
    }

    fn sources(count: u32) -> SourceCount {
        SourceCount::new(count).unwrap()
    }

    fn plic(registers: MockRegisters, count: u32, contexts: &[PlicContextId]) -> TestPlic {
        Plic::new(registers, sources(count), contexts).unwrap()
    }

    #[test]
    fn unbound_context_table_rejects_enable_before_programming_priority() {
        let control = plic(MockRegisters::new(4, 0), 4, &[]);

        assert_eq!(
            control.enable_source(source(1), control.bound_contexts()),
            Err(PlicError::InvalidContext)
        );
        assert!(control.registers.events().is_empty());
        assert_eq!(control.registers.priority(1), 0);
        assert!(irq_enabled());

        let control: TestPlic = Plic::new(MockRegisters::new(4, 2), sources(4), &[]).unwrap();
        assert_eq!(
            control.enable_source(source(1), control.bound_contexts()),
            Err(PlicError::InvalidContext)
        );
        assert!(control.registers.events().is_empty());
    }

    #[test]
    fn invalid_sources_targets_and_contexts_are_rejected_before_any_write() {
        let control = plic(MockRegisters::new(4, 1), 4, &contexts(&[0]));

        assert_eq!(
            control.enable_source(source(5), &contexts(&[0])),
            Err(PlicError::InvalidSource)
        );
        assert_eq!(
            control.enable_source(source(1), &contexts(&[1])),
            Err(PlicError::InvalidContext)
        );
        assert_eq!(
            control.set_source_affinity(source(1), &contexts(&[1]), true),
            Err(PlicError::InvalidContext)
        );
        assert_eq!(
            control.set_source_affinity(source(1), &contexts(&[1]), false),
            Err(PlicError::InvalidContext)
        );
        assert_eq!(
            control.enable_source(source(1), &[]),
            Err(PlicError::InvalidContext)
        );
        assert!(control.registers.events().is_empty());
        assert_eq!(control.registers.priority(1), 0);
    }

    #[test]
    fn fixed_affinity_arms_only_the_selected_context() {
        let registers = MockRegisters::new(40, 2);
        // Source 31 shares the enable word of source 1; it must survive the
        // transaction even though both are written through one word gate.
        registers.enable_source_context(source(31), context(0));
        registers.clear_events();

        let control = plic(registers, 40, &contexts(&[0, 1]));

        control.enable_source(source(1), &contexts(&[1])).unwrap();

        let registers = &control.registers;
        assert_eq!(
            registers.events(),
            alloc::vec![
                Event::Priority(DEFAULT_PRIORITY),
                Event::Enable {
                    context: 1,
                    priority: DEFAULT_PRIORITY,
                },
            ]
        );
        assert!(!registers.is_armed(1, 0));
        assert!(registers.is_armed(1, 1));
        assert!(registers.is_armed(31, 0));
        assert!(irq_enabled());
    }

    #[test]
    fn disabled_affinity_change_does_not_arm_hardware() {
        let control = plic(MockRegisters::new(4, 2), 4, &contexts(&[0, 1]));

        control
            .set_source_affinity(source(1), &contexts(&[1]), false)
            .unwrap();

        assert!(control.registers.events().is_empty());
        assert!(!control.registers.is_armed(1, 0));
        assert!(!control.registers.is_armed(1, 1));
    }

    #[test]
    fn affinity_change_clears_the_old_context_before_arming_the_new_one() {
        let control = plic(MockRegisters::new(4, 2), 4, &contexts(&[0, 1]));

        control.enable_source(source(1), &contexts(&[0])).unwrap();
        control.registers.clear_events();

        control
            .set_source_affinity(source(1), &contexts(&[1]), true)
            .unwrap();

        // Every bound context is cleared before the new target is armed, so
        // the source is never armed on the old and the new routing at once.
        assert_eq!(
            control.registers.events(),
            alloc::vec![
                Event::Disable { context: 0 },
                Event::Disable { context: 1 },
                Event::Enable {
                    context: 1,
                    priority: DEFAULT_PRIORITY,
                },
            ]
        );
        assert!(!control.registers.is_armed(1, 0));
        assert!(control.registers.is_armed(1, 1));
    }

    #[test]
    fn masked_target_completion_re_enables_under_priority_zero_and_restores_state() {
        let registers = MockRegisters::new(40, 2);
        let control = plic(registers, 40, &contexts(&[0, 1]));

        control.enable_source(source(1), &contexts(&[0])).unwrap();
        // A neighbour source in the same enable word must keep its bit.
        control
            .registers
            .enable_source_context(source(31), context(0));
        control.disable_source(source(1)).unwrap();
        control.registers.clear_events();
        control.registers.set_claim(0, 1);
        let claim = control.claim(context(0)).unwrap().unwrap();

        claim.try_complete().unwrap();

        assert_eq!(
            control.registers.events(),
            alloc::vec![
                Event::Priority(0),
                Event::Enable {
                    context: 0,
                    priority: 0,
                },
                Event::Complete {
                    context: 0,
                    accepted: true,
                },
                Event::Disable { context: 0 },
                Event::Priority(DEFAULT_PRIORITY),
            ]
        );
        assert!(!control.registers.is_armed(1, 0));
        assert!(control.registers.is_armed(31, 0));
        assert_eq!(control.registers.priority(1), DEFAULT_PRIORITY);
    }

    #[test]
    fn enabled_target_completion_writes_once_without_touching_routing() {
        let registers = MockRegisters::new(4, 2);
        let control = plic(registers, 4, &contexts(&[0, 1]));

        control.enable_source(source(1), &contexts(&[1])).unwrap();
        control.registers.clear_events();
        control.registers.set_claim(1, 1);
        let claim = control.claim(context(1)).unwrap().unwrap();

        claim.try_complete().unwrap();

        assert_eq!(
            control.registers.events(),
            alloc::vec![Event::Complete {
                context: 1,
                accepted: true,
            }]
        );
        assert!(control.registers.is_armed(1, 1));
        assert_eq!(control.registers.priority(1), DEFAULT_PRIORITY);
    }

    #[test]
    fn completion_after_migration_uses_the_original_context_once() {
        let control = plic(MockRegisters::new(40, 2), 40, &contexts(&[0, 1]));

        control.enable_source(source(1), &contexts(&[0])).unwrap();
        control
            .set_source_affinity(source(1), &contexts(&[1]), true)
            .unwrap();
        control.registers.clear_events();
        control.registers.set_claim(0, 1);
        let claim = control.claim(context(0)).unwrap().unwrap();

        claim.try_complete().unwrap();

        assert_eq!(
            control.registers.events(),
            alloc::vec![
                Event::Priority(0),
                Event::Enable {
                    context: 0,
                    priority: 0,
                },
                Event::Complete {
                    context: 0,
                    accepted: true,
                },
                Event::Disable { context: 0 },
                Event::Priority(DEFAULT_PRIORITY),
            ]
        );
        assert!(!control.registers.is_armed(1, 0));
        assert!(control.registers.is_armed(1, 1));
        assert_eq!(control.registers.priority(1), DEFAULT_PRIORITY);
    }

    #[test]
    fn concurrent_enable_in_same_word_holds_gate_and_preserves_neighbor_bit() {
        let pause = Arc::new(PausePoint::new(1));
        let registers = MockRegisters::new(40, 2).with_pause(Arc::clone(&pause));
        let control = Arc::new(plic(registers, 40, &contexts(&[0, 1])));

        let first = Arc::clone(&control);
        let first_thread = thread::spawn(move || {
            assert!(irq_enabled());
            first.enable_source(source(1), &contexts(&[0])).unwrap();
            assert!(irq_enabled());
        });

        // The first enable is paused between its MMIO read and write while
        // holding both its source gate and the shared enable word gate.
        pause.entered.wait();
        assert!(pause.observed_irq_disabled.load(Ordering::Acquire));
        assert!(control.gates.source_gate(source(1)).try_lock().is_none());
        assert!(control.gates.source_gate(source(31)).try_lock().is_some());
        assert!(
            control
                .gates
                .enable_word_gate(source(31))
                .try_lock()
                .is_none()
        );
        assert!(
            control
                .gates
                .enable_word_gate(source(32))
                .try_lock()
                .is_some()
        );

        let second = Arc::clone(&control);
        let second_thread = thread::spawn(move || {
            second.enable_source(source(31), &contexts(&[0])).unwrap();
        });
        pause.release.wait();
        first_thread.join().unwrap();
        second_thread.join().unwrap();

        assert!(control.registers.is_armed(1, 0));
        assert!(control.registers.is_armed(31, 0));
        assert!(irq_enabled());
    }

    #[test]
    fn two_instances_with_the_same_source_keep_claim_completion_on_their_port() {
        let first = plic(MockRegisters::new(8, 1), 8, &contexts(&[0]));
        let second = plic(MockRegisters::new(8, 1), 8, &contexts(&[0]));

        first.enable_source(source(5), &contexts(&[0])).unwrap();
        second.enable_source(source(5), &contexts(&[0])).unwrap();
        first.disable_source(source(5)).unwrap();
        first.registers.clear_events();

        first.registers.set_claim(0, 5);
        let claim = first.claim(context(0)).unwrap().unwrap();
        assert_eq!(claim.source(), source(5));
        assert_eq!(claim.context(), context(0));
        claim.try_complete().unwrap();

        assert_eq!(
            first.registers.events(),
            alloc::vec![
                Event::Priority(0),
                Event::Enable {
                    context: 0,
                    priority: 0,
                },
                Event::Complete {
                    context: 0,
                    accepted: true,
                },
                Event::Disable { context: 0 },
                Event::Priority(DEFAULT_PRIORITY),
            ]
        );
        assert!(!first.registers.is_armed(5, 0));
        assert_eq!(first.registers.priority(5), DEFAULT_PRIORITY);
        assert!(second.registers.is_armed(5, 0));
        assert_eq!(
            second.registers.events(),
            alloc::vec![
                Event::Priority(DEFAULT_PRIORITY),
                Event::Enable {
                    context: 0,
                    priority: DEFAULT_PRIORITY,
                },
            ]
        );
        // The claim token only borrows the first port; the sequence above
        // proves completing it touched only that port's hardware state.
        assert!(irq_enabled());
    }

    #[test]
    fn duplicate_or_unbound_target_contexts_are_rejected_before_any_write() {
        let control = plic(MockRegisters::new(8, 2), 8, &contexts(&[0, 1]));

        assert_eq!(
            control.enable_source(source(1), &contexts(&[0, 0])),
            Err(PlicError::DuplicateContext)
        );
        assert_eq!(
            control.enable_source(source(1), &contexts(&[0, 2])),
            Err(PlicError::InvalidContext)
        );
        assert!(control.registers.events().is_empty());
        assert_eq!(control.registers.priority(1), 0);

        let result: Result<TestPlic, _> =
            Plic::new(MockRegisters::new(8, 2), sources(8), &contexts(&[0, 0]));
        assert!(matches!(result, Err(PlicError::DuplicateContext)));
    }

    #[test]
    fn unexpected_claim_is_completed_in_its_original_context() {
        let control = plic(MockRegisters::new(8, 1), 8, &contexts(&[0]));
        control.registers.set_claim(0, 9);

        assert!(matches!(
            control.claim(context(0)),
            Err(PlicError::InvalidSource)
        ));
        assert_eq!(
            control.registers.events(),
            alloc::vec![Event::CompleteRaw {
                context: 0,
                source: 9,
            }]
        );
    }

    #[test]
    fn gate_guard_restores_enabled_and_disabled_nested_irq_states() {
        let source_gate = Mutex::new(());
        let word_gate = Mutex::new(());

        assert!(irq_enabled());
        {
            let _outer = lock_gate::<TestIrqSave>(&source_gate);
            assert!(!irq_enabled());
            {
                let _inner = lock_gate::<TestIrqSave>(&word_gate);
                assert!(!irq_enabled());
            }
            assert!(!irq_enabled());
        }
        assert!(irq_enabled());

        IRQ_ENABLED.with(|enabled| enabled.set(false));
        {
            let _outer = lock_gate::<TestIrqSave>(&source_gate);
            assert!(!irq_enabled());
            {
                let _inner = lock_gate::<TestIrqSave>(&word_gate);
                assert!(!irq_enabled());
            }
            assert!(!irq_enabled());
        }
        assert!(!irq_enabled());
        IRQ_ENABLED.with(|enabled| enabled.set(true));
    }

    #[test]
    fn enable_word_gates_follow_the_plic_source_word_layout() {
        let gates = PlicGates::new(sources(40));

        // Word 0 holds sources 1..=31, word 1 holds 32..=63. The gate index
        // must match the hardware word the driver read-modify-writes, or two
        // concurrent enables of sources 32 and 33 can lose each other's bit.
        assert!(gates.shares_enable_word(source(1), source(31)));
        assert!(!gates.shares_enable_word(source(1), source(32)));
        assert!(gates.shares_enable_word(source(32), source(33)));
        assert!(gates.shares_enable_word(source(33), source(40)));
    }
}
