use crate::{IrqSave, Plic, PlicContextId, PlicRegisterAccess, SourceId};

/// One raw PLIC claim bound to the exact port and context that produced it.
///
/// The token borrows the originating [`Plic`] port. It cannot be moved to a
/// different instance, so a same-number source on another controller or a
/// different hardware context can never complete this claim. Dropping the
/// token performs one best-effort completion in its original context.
pub struct PlicClaim<'a, R: PlicRegisterAccess, S: IrqSave> {
    port: Option<&'a Plic<R, S>>,
    context: PlicContextId,
    source: SourceId,
}

impl<'a, R: PlicRegisterAccess, S: IrqSave> PlicClaim<'a, R, S> {
    pub(crate) const fn new(
        port: &'a Plic<R, S>,
        context: PlicContextId,
        source: SourceId,
    ) -> Self {
        Self {
            port: Some(port),
            context,
            source,
        }
    }

    /// Returns the hardware context that must perform the completion.
    pub const fn context(&self) -> PlicContextId {
        self.context
    }

    /// Returns the claimed hardware source.
    pub const fn source(&self) -> SourceId {
        self.source
    }

    /// Completes this claim through its originating port.
    ///
    /// On failure the original claim is returned unchanged so the caller can
    /// retry it; no other port or context can complete it.
    pub fn try_complete(mut self) -> Result<(), Self> {
        let Some(port) = self.port else {
            return Ok(());
        };
        match port.complete_claim(self.context, self.source) {
            Ok(()) => {
                self.port = None;
                Ok(())
            }
            Err(_) => Err(self),
        }
    }
}

impl<'a, R: PlicRegisterAccess, S: IrqSave> Drop for PlicClaim<'a, R, S> {
    fn drop(&mut self) {
        if let Some(port) = self.port.take() {
            let _ = port.complete_claim(self.context, self.source);
        }
    }
}

impl<'a, R: PlicRegisterAccess, S: IrqSave> core::fmt::Debug for PlicClaim<'a, R, S> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PlicClaim")
            .field("context", &self.context)
            .field("source", &self.source)
            .finish()
    }
}
