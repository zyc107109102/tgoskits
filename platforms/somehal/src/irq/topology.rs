//! Boot IRQ topology validation and publication.

use irq_framework::IrqError;

use super::{domain, route};
use crate::{arch::Plat, common::PlatOp};

/// Finalizes the boot IRQ topology in publication order:
/// validate domain hierarchy, let the architecture build/check/publish its
/// CPU endpoints, then freeze boot routes before the local CPU is enabled.
pub(super) fn finalize_irq_topology(primary_cpu: usize) -> Result<(), IrqError> {
    domain::finalize_boot_domains();
    domain::validate_hierarchy()?;
    <Plat as PlatOp>::finalize_boot_irq_topology(primary_cpu)?;
    route::freeze_boot_routes()
}
