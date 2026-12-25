use core::{num::NonZeroU32, ptr::NonNull};

use tock_registers::{
    register_structs,
    registers::{ReadOnly, ReadWrite},
};

use crate::{PlicContextId, SourceId};

/// Number of priority entries in the register layout.
///
/// Source IDs are `1..=SOURCE_COUNT - 1`; source 0 is reserved by the PLIC
/// specification.
pub const SOURCE_COUNT: usize = 1024;
/// Number of context register blocks.
pub const CONTEXT_COUNT: usize = 15872;
/// Size of the full register file described by [`PLICRegs`].
pub const REGISTERS_SIZE: usize = 0x400_0000;

const U32_BITS: usize = u32::BITS as usize;
const PRIORITY_BASE: usize = 0x000000;
const PENDING_BASE: usize = 0x001000;
const ENABLE_BASE: usize = 0x002000;
const ENABLE_CONTEXT_STRIDE: usize = (SOURCE_COUNT / U32_BITS) * 4;
const CONTEXT_BASE: usize = 0x200000;
const CONTEXT_STRIDE: usize = 0x1000;
const CONTEXT_THRESHOLD_OFFSET: usize = 0;
const CONTEXT_CLAIM_COMPLETE_OFFSET: usize = 4;

register_structs! {
    ContextLocal {
        /// Priority Threshold
        /// - The base address of Priority Thresholds register block is located at 4K alignment starts from offset 0x200000.
        (0x0000 => priority_threshold: ReadWrite<u32>),
        /// Interrupt Claim/complete Process
        /// - The Interrupt Claim Process register is context based and is located at (4K alignment + 4) starts from offset 0x200000.
        (0x0004 => interrupt_claim_complete: ReadWrite<u32>),
        (0x0008 => _reserved_0),
        (0x1000 => @END),
    }
}

register_structs! {
    /// PLIC registers
    pub PLICRegs {
        /// Interrupt Source Priority #0 to #1023
        (0x000000 => interrupt_priority: [ReadWrite<u32>; SOURCE_COUNT]),
        /// Interrupt Pending Bit of Interrupt Source #0 to #N
        /// 0x001000: Interrupt Source #0 to #31 Pending Bits
        /// ...
        /// 0x00107C: Interrupt Source #992 to #1023 Pending Bits
        (0x001000 => interrupt_pending: [ReadOnly<u32>; SOURCE_COUNT / U32_BITS]),
        (0x001080 => _reserved_0),
        /// Interrupt Enable Bit of Interrupt Source #0 to #1023 for 15872 contexts
        (0x002000 => interrupt_enable: [[ReadWrite<u32>; SOURCE_COUNT / U32_BITS]; CONTEXT_COUNT]),
        (0x1F2000 => _reserved_1),
        /// 4096 * 15872 = 65011712(0x3e000 00) bytes
        /// Priority Threshold for 15872 contexts
        /// - The base address of Priority Thresholds register block is located at 4K alignment starts from offset 0x200000.
        /// Interrupt Claim Process for 15872 contexts
        /// - The Interrupt Claim Process register is context based and is located at (4K alignment + 4) starts from offset 0x200000.
        /// - The Interrupt Completion registers are context based and located at the same address with Interrupt Claim Process register, which is at (4K alignment + 4) starts from offset 0x200000.
        (0x200000 => contexts: [ContextLocal; CONTEXT_COUNT]),
        (0x4000000 => @END),
    }
}

const _: () = assert!(core::mem::size_of::<PLICRegs>() == REGISTERS_SIZE);

/// Failure to access a PLIC register through a validated mapping.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlicError {
    /// Source 0 or a source ID outside the register layout.
    InvalidSource,
    /// Context ordinal outside the register layout.
    InvalidContext,
    /// One controller topology or target list names the same context twice.
    DuplicateContext,
    /// The mapped window does not cover the requested register.
    MmioTooSmall,
}

/// Returns the minimum mapping length for the registers that the controlled
/// port and PLIC initialization paths actually access for `source_count`
/// implemented sources and the highest bound context ordinal.
///
/// The value covers only the source priority words through `source_count`,
/// the enable-register space through `max_context`, and the threshold/claim
/// register space through `max_context`. It is not a size for [`PLICRegs`],
/// [`REGISTERS_SIZE`], the pending-bit registers, or contexts above
/// `max_context`. Firmware may declare a smaller `reg` window than
/// [`REGISTERS_SIZE`] when the implementation does not populate the full
/// fixed layout. Callers must validate the actual mapping against this value
/// before accessing those registers, and must perform separate bounds checks
/// for any raw access outside that set.
pub fn required_mapping_size(
    source_count: usize,
    max_context: Option<usize>,
) -> Result<usize, PlicError> {
    if source_count == 0 || source_count >= SOURCE_COUNT {
        return Err(PlicError::InvalidSource);
    }

    // Priority entries 0..=source_count are addressable.
    let mut required = PRIORITY_BASE + (source_count + 1) * core::mem::size_of::<u32>();
    if let Some(context) = max_context {
        if context >= CONTEXT_COUNT {
            return Err(PlicError::InvalidContext);
        }
        let enable_end = ENABLE_BASE + (context + 1) * ENABLE_CONTEXT_STRIDE;
        let context_end = CONTEXT_BASE
            + context * CONTEXT_STRIDE
            + CONTEXT_CLAIM_COMPLETE_OFFSET
            + core::mem::size_of::<u32>();
        required = required.max(enable_end).max(context_end);
    }
    Ok(required)
}

/// Raw, allocation-free access to one PLIC register window.
///
/// This low-level capability performs no mutual exclusion. Runtime control and
/// completion paths must use the controlled [`crate::Plic`] port instead, which
/// serializes every read-modify-write and completion transaction.
pub struct PlicRegisters {
    base: NonNull<u8>,
    size: usize,
}

// SAFETY: `PlicRegisters` only stores a raw MMIO pointer and its checked
// mapping length. `new` requires the pointer to be 4-byte aligned and the
// mapping to be live and valid for `size` bytes; safe methods validate every
// access offset against `size` before a volatile access, so each access is
// aligned and within the mapping. Moving or sharing the handle does not
// change those invariants, while runtime concurrent access is serialized by
// the controlled `Plic` port rather than by this low-level capability.
unsafe impl Send for PlicRegisters {}
unsafe impl Sync for PlicRegisters {}

impl PlicRegisters {
    /// Creates a new raw PLIC register capability over a live MMIO mapping.
    ///
    /// # Safety
    ///
    /// - `base` must be 4-byte aligned (satisfying `u32` alignment) and point
    ///   to the start of a valid PLIC MMIO window. Every 32-bit register that
    ///   subsequent safe calls read or write within the mapping must be valid
    ///   PLIC MMIO at a 4-byte aligned offset.
    /// - `size` must be the byte length of that mapped window, must not wrap
    ///   the address space from `base`, and must cover every valid 32-bit PLIC
    ///   MMIO register reached by those calls. A window may be smaller than
    ///   [`REGISTERS_SIZE`] only when it covers every register the capability
    ///   will access.
    /// - The mapping must remain mapped and valid for `size` bytes for at
    ///   least as long as this value or any [`crate::Plic`] controlled port
    ///   and claim derived from it can access the window; unmapping or
    ///   repurposing it earlier invalidates those safe methods.
    /// - The caller must give this capability exclusive ownership of the PLIC
    ///   instance's register window and access responsibility: all runtime
    ///   accesses must be serialized through the single controlled
    ///   [`crate::Plic`] port built from this value (or otherwise externally
    ///   serialized), and no other code may access the same window while this
    ///   capability or a port derived from it is in use.
    #[inline]
    pub const unsafe fn new(base: NonNull<u8>, size: usize) -> Self {
        Self { base, size }
    }

    /// Returns the mapped register-window length.
    pub const fn mapped_size(&self) -> usize {
        self.size
    }

    /// Validates that the mapped window covers the registers used by the
    /// controlled port for the declared source count and bound context.
    pub fn check_mapping(
        &self,
        source_count: usize,
        max_context: Option<usize>,
    ) -> Result<(), PlicError> {
        let required = required_mapping_size(source_count, max_context)?;
        if self.size < required {
            return Err(PlicError::MmioTooSmall);
        }
        Ok(())
    }

    /// Initialize the PLIC by context, setting the priority threshold to 0.
    pub fn init_by_context(&self, ctx: PlicContextId) -> Result<(), PlicError> {
        let offset = Self::context_offset(ctx) + CONTEXT_THRESHOLD_OFFSET;
        self.write_u32(offset, 0)
    }

    /// Reset the PLIC context to a kernel-owned baseline.
    ///
    /// Firmware or a previous boot stage may leave interrupt source enable bits
    /// set. Clear them before enabling supervisor external interrupts so stale
    /// device IRQs cannot fire before their OS handlers are registered.
    pub fn reset_context(&self, ctx: PlicContextId) -> Result<(), PlicError> {
        self.disable_context_sources(ctx)?;
        self.init_by_context(ctx)
    }

    /// Disable all interrupt sources by clearing their priorities.
    pub fn disable_all_sources(&self, sources: usize) -> Result<(), PlicError> {
        if sources >= SOURCE_COUNT {
            return Err(PlicError::InvalidSource);
        }
        for source in 1..=sources {
            let source = SourceId::new(source as u32)?;
            self.set_priority(source, 0)?;
        }
        Ok(())
    }

    /// Disable every interrupt source in the given context.
    pub fn disable_context_sources(&self, ctx: PlicContextId) -> Result<(), PlicError> {
        let row = ENABLE_BASE + ctx.ordinal() * ENABLE_CONTEXT_STRIDE;
        for word in 0..(SOURCE_COUNT / U32_BITS) {
            self.write_u32(row + word * core::mem::size_of::<u32>(), 0)?;
        }
        Ok(())
    }

    /// Sets priority for interrupt `source` to `value`.
    ///
    /// Write `0` to priority `value` effectively disables this interrupt `source`, for the priority
    /// value 0 is reserved for "never interrupt" by the PLIC specification.
    ///
    /// The lowest active priority is priority `1`. The maximum priority depends on PLIC implementation
    /// and can be detected with [`PlicRegisters::probe_priority_bits`].
    ///
    /// See §4.
    #[inline]
    pub fn set_priority(&self, source: SourceId, value: u32) -> Result<(), PlicError> {
        let offset = Self::priority_offset(source);
        self.write_u32(offset, value)
    }

    /// Gets priority for interrupt `source`.
    ///
    /// See §4.
    #[inline]
    pub fn get_priority(&self, source: SourceId) -> Result<u32, PlicError> {
        let offset = Self::priority_offset(source);
        self.read_u32(offset)
    }

    /// Probe maximum level of priority for interrupt `source`.
    #[inline]
    pub fn probe_priority_bits(&self, source: SourceId) -> Result<u32, PlicError> {
        let offset = Self::priority_offset(source);
        self.write_u32(offset, !0)?;
        self.read_u32(offset)
    }

    /// Check if interrupt `source` is pending.
    ///
    /// See §5.
    #[inline]
    pub fn is_pending(&self, source: SourceId) -> Result<bool, PlicError> {
        let offset = Self::pending_offset(source);
        let field = 1u32 << (source.get() % U32_BITS as u32);
        Ok(self.read_u32(offset)? & field != 0)
    }

    /// Enable interrupt `source` in `context`.
    ///
    /// See §6.
    #[inline]
    pub fn enable(&self, source: SourceId, ctx: PlicContextId) -> Result<(), PlicError> {
        let offset = Self::enable_offset(ctx, source);
        let field = 1u32 << (source.get() % U32_BITS as u32);
        self.read_modify_write_u32(offset, field, field)
    }

    /// Disable interrupt `source` in `context`.
    ///
    /// See §6.
    #[inline]
    pub fn disable(&self, source: SourceId, ctx: PlicContextId) -> Result<(), PlicError> {
        let offset = Self::enable_offset(ctx, source);
        let field = 1u32 << (source.get() % U32_BITS as u32);
        self.read_modify_write_u32(offset, field, 0)
    }

    /// Check if interrupt `source` is enabled in `context`.
    ///
    /// See §6.
    #[inline]
    pub fn is_enabled(&self, source: SourceId, ctx: PlicContextId) -> Result<bool, PlicError> {
        let offset = Self::enable_offset(ctx, source);
        let field = 1u32 << (source.get() % U32_BITS as u32);
        Ok(self.read_u32(offset)? & field != 0)
    }

    /// Get interrupt threshold in `context`.
    ///
    /// See §7.
    #[inline]
    pub fn get_threshold(&self, ctx: PlicContextId) -> Result<u32, PlicError> {
        let offset = Self::context_offset(ctx) + CONTEXT_THRESHOLD_OFFSET;
        self.read_u32(offset)
    }

    /// Set interrupt threshold for `context` to `value`.
    ///
    /// See §7.
    #[inline]
    pub fn set_threshold(&self, ctx: PlicContextId, value: u32) -> Result<(), PlicError> {
        let offset = Self::context_offset(ctx) + CONTEXT_THRESHOLD_OFFSET;
        self.write_u32(offset, value)
    }

    /// Probe maximum supported threshold value the `context` supports.
    #[inline]
    pub fn probe_threshold_bits(&self, ctx: PlicContextId) -> Result<u32, PlicError> {
        let offset = Self::context_offset(ctx) + CONTEXT_THRESHOLD_OFFSET;
        self.write_u32(offset, !0)?;
        self.read_u32(offset)
    }

    /// Claim an interrupt in `context`, returning its source.
    ///
    /// It is always legal for a hart to perform a claim even if `EIP` is not set.
    /// A hart could set threshold to maximum to disable interrupt notification, but it does not mean
    /// interrupt source has stopped to send interrupt signals. In this case, hart would instead
    /// poll for active interrupt by periodically calling the `claim` function.
    ///
    /// See §8.
    #[inline]
    pub fn claim(&self, ctx: PlicContextId) -> Result<Option<NonZeroU32>, PlicError> {
        let offset = Self::context_offset(ctx) + CONTEXT_CLAIM_COMPLETE_OFFSET;
        Ok(NonZeroU32::new(self.read_u32(offset)?))
    }

    /// Mark that interrupt identified by `source` is completed in `context`.
    ///
    /// See §9.
    #[inline]
    pub fn complete(&self, ctx: PlicContextId, source: SourceId) -> Result<(), PlicError> {
        self.complete_raw(ctx, source.get())
    }

    /// Writes a raw completion value in `context`.
    ///
    /// The controlled port uses this only to release an out-of-ndev claim it
    /// refuses to publish, so the gateway cannot remain claimed.
    #[inline]
    pub fn complete_raw(&self, ctx: PlicContextId, source: u32) -> Result<(), PlicError> {
        let offset = Self::context_offset(ctx) + CONTEXT_CLAIM_COMPLETE_OFFSET;
        self.write_u32(offset, source)
    }

    fn priority_offset(source: SourceId) -> usize {
        PRIORITY_BASE + source.get() as usize * core::mem::size_of::<u32>()
    }

    fn pending_offset(source: SourceId) -> usize {
        PENDING_BASE + (source.get() as usize / U32_BITS) * core::mem::size_of::<u32>()
    }

    fn enable_offset(context: PlicContextId, source: SourceId) -> usize {
        ENABLE_BASE
            + context.ordinal() * ENABLE_CONTEXT_STRIDE
            + (source.get() as usize / U32_BITS) * core::mem::size_of::<u32>()
    }

    fn context_offset(context: PlicContextId) -> usize {
        CONTEXT_BASE + context.ordinal() * CONTEXT_STRIDE
    }

    fn read_u32(&self, offset: usize) -> Result<u32, PlicError> {
        let end = offset
            .checked_add(core::mem::size_of::<u32>())
            .ok_or(PlicError::MmioTooSmall)?;
        if end > self.size {
            return Err(PlicError::MmioTooSmall);
        }
        // SAFETY: `new` guarantees `base` is 4-byte aligned and the mapping
        // is live for `size` bytes; every offset produced by this module is a
        // multiple of 4, so `base + offset` is aligned for `u32`. The checked
        // range ends within `size`, so this volatile read targets a valid
        // 32-bit PLIC MMIO register.
        Ok(unsafe { (self.base.as_ptr().add(offset) as *const u32).read_volatile() })
    }

    fn write_u32(&self, offset: usize, value: u32) -> Result<(), PlicError> {
        let end = offset
            .checked_add(core::mem::size_of::<u32>())
            .ok_or(PlicError::MmioTooSmall)?;
        if end > self.size {
            return Err(PlicError::MmioTooSmall);
        }
        // SAFETY: `new` guarantees `base` is 4-byte aligned and the mapping
        // is live and writable for `size` bytes; every offset produced by
        // this module is a multiple of 4, so `base + offset` is aligned for
        // `u32`. The checked range ends within `size`, so this volatile write
        // targets a valid 32-bit PLIC MMIO register.
        unsafe { (self.base.as_ptr().add(offset) as *mut u32).write_volatile(value) };
        Ok(())
    }

    fn read_modify_write_u32(&self, offset: usize, mask: u32, value: u32) -> Result<(), PlicError> {
        let current = self.read_u32(offset)?;
        self.write_u32(offset, (current & !mask) | (value & mask))
    }
}

/// Register operations used by the controlled PLIC port.
///
/// The controlled port validates the source count, bound contexts, mapping and
/// target lists before calling these infallible methods. Implementations
/// therefore only perform already-validated MMIO operations; tests substitute
/// a deterministic register model without touching real device memory.
pub trait PlicRegisterAccess: Send + Sync {
    /// Reads one source priority.
    fn source_priority(&self, source: SourceId) -> u32;

    /// Writes one source priority.
    fn set_source_priority(&self, source: SourceId, value: u32);

    /// Reports whether one enable bit is set.
    fn is_source_enabled(&self, source: SourceId, context: PlicContextId) -> bool;

    /// Sets one context enable bit.
    fn enable_source_context(&self, source: SourceId, context: PlicContextId);

    /// Clears one context enable bit.
    fn disable_source_context(&self, source: SourceId, context: PlicContextId);

    /// Completes `source` in its original `context`.
    fn complete_source_context(&self, source: SourceId, context: PlicContextId);

    /// Reads the raw claim value for `context`; zero is returned as `None`.
    fn claim_raw_source(&self, context: PlicContextId) -> Option<NonZeroU32>;

    /// Writes the raw claim/complete register value for `context`.
    fn complete_raw_source(&self, context: PlicContextId, source: u32);

    /// Initializes one context's priority threshold.
    fn init_context(&self, context: PlicContextId);

    /// Validates that the register window covers the declared capacity.
    fn validate_mapping(
        &self,
        source_count: usize,
        max_context: Option<usize>,
    ) -> Result<(), PlicError> {
        let _ = (source_count, max_context);
        Ok(())
    }
}

impl PlicRegisterAccess for PlicRegisters {
    fn source_priority(&self, source: SourceId) -> u32 {
        self.get_priority(source)
            .expect("validated PLIC priority read")
    }

    fn set_source_priority(&self, source: SourceId, value: u32) {
        self.set_priority(source, value)
            .expect("validated PLIC priority write");
    }

    fn is_source_enabled(&self, source: SourceId, context: PlicContextId) -> bool {
        self.is_enabled(source, context)
            .expect("validated PLIC enable read")
    }

    fn enable_source_context(&self, source: SourceId, context: PlicContextId) {
        self.enable(source, context)
            .expect("validated PLIC enable write");
    }

    fn disable_source_context(&self, source: SourceId, context: PlicContextId) {
        self.disable(source, context)
            .expect("validated PLIC disable write");
    }

    fn complete_source_context(&self, source: SourceId, context: PlicContextId) {
        self.complete(context, source)
            .expect("validated PLIC completion write");
    }

    fn claim_raw_source(&self, context: PlicContextId) -> Option<NonZeroU32> {
        self.claim(context).expect("validated PLIC claim read")
    }

    fn complete_raw_source(&self, context: PlicContextId, source: u32) {
        self.complete_raw(context, source)
            .expect("validated PLIC reachability completion write");
    }

    fn init_context(&self, context: PlicContextId) {
        self.init_by_context(context)
            .expect("validated PLIC context initialization");
    }

    fn validate_mapping(
        &self,
        source_count: usize,
        max_context: Option<usize>,
    ) -> Result<(), PlicError> {
        self.check_mapping(source_count, max_context)
    }
}

/// Orders dependent MMIO writes during the masked-target completion protocol.
pub(crate) fn mmio_barrier() {
    #[cfg(target_arch = "riscv64")]
    // SAFETY: `fence iorw, iorw` only orders memory and I/O accesses on RVWMO.
    unsafe {
        core::arch::asm!("fence iorw, iorw", options(nostack));
    }
    #[cfg(not(target_arch = "riscv64"))]
    core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
}
