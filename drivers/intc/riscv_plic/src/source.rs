use core::num::NonZeroU32;

use crate::{PlicError, SOURCE_COUNT};

/// Priority programmed for a source that must be able to interrupt.
pub const DEFAULT_PRIORITY: u32 = 1;

/// Number of source enable bits in one PLIC context enable word.
pub(crate) const ENABLE_WORD_BITS: usize = 32;

/// One addressable PLIC source ID.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub struct SourceId(NonZeroU32);

impl SourceId {
    /// Validates a source ID against the PLIC register layout.
    pub fn new(raw: u32) -> Result<Self, PlicError> {
        let source = NonZeroU32::new(raw).ok_or(PlicError::InvalidSource)?;
        if source.get() as usize >= SOURCE_COUNT {
            return Err(PlicError::InvalidSource);
        }
        Ok(Self(source))
    }

    /// Returns the raw source ID.
    pub const fn get(self) -> u32 {
        self.0.get()
    }

    /// Returns the raw non-zero source ID.
    pub const fn as_nonzero(self) -> NonZeroU32 {
        self.0
    }
}

/// Validated `riscv,ndev` value: the largest implemented source ID.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SourceCount(usize);

impl SourceCount {
    /// Validates the device-tree declared source count.
    pub fn new(declared: u32) -> Result<Self, PlicError> {
        let declared = declared as usize;
        if declared == 0 || declared >= SOURCE_COUNT {
            return Err(PlicError::InvalidSource);
        }
        Ok(Self(declared))
    }

    /// Returns the largest addressable source ID.
    pub const fn max_source_id(self) -> usize {
        self.0
    }
}
