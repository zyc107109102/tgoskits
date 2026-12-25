use crate::{CONTEXT_COUNT, PlicError};

/// One PLIC hardware context ordinal.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub struct PlicContextId(u16);

impl PlicContextId {
    /// Validates a zero-based hardware context ordinal against the PLIC layout.
    pub fn new(ordinal: usize) -> Result<Self, PlicError> {
        if ordinal >= CONTEXT_COUNT {
            return Err(PlicError::InvalidContext);
        }
        Ok(Self(ordinal as u16))
    }

    /// Returns the zero-based hardware context ordinal.
    pub const fn ordinal(self) -> usize {
        self.0 as usize
    }
}
