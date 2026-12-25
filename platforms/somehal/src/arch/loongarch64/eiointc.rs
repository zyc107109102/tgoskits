use ax_lazyinit::OnceLock;
use loongarch_intc_driver::{
    EioIntcConfig, EioIntcController, EioIntcCpuInterface, EioIntcParts, EioVector, NativeIocsr,
};
use rdrive::{
    PlatformDevice, module_driver,
    probe::OnProbeError,
    register::{ProbeAcpi, ProbeFdt},
};

const EIOINTC_CPU_IRQ: usize = 3;
const EIOINTC_VECTOR_COUNT: usize = 256;

type Controller = EioIntcController<NativeIocsr>;
type CpuInterface = EioIntcCpuInterface<NativeIocsr>;

struct EioRuntime {
    domain: crate::irq::IrqDomainId,
    cpu_interface: CpuInterface,
}

static RUNTIME: OnceLock<EioRuntime> = OnceLock::new();

module_driver!(
    name: "Loongson EIOINTC",
    level: ProbeLevel::PreKernel,
    priority: ProbePriority::INTC,
    probe_kinds: &[
        ProbeKind::Fdt {
            compatibles: &[
                "loongson,ls2k2000-eiointc",
                "loongson,ls3a5000-eiointc",
                "loongson,eiointc",
            ],
            on_probe: probe_eiointc_fdt
        },
        ProbeKind::Acpi {
            ids: &[],
            on_probe: probe_eiointc_acpi
        },
    ],
);

pub fn set_vector_enabled(vector: EioVector, enabled: bool) -> Result<bool, rdif_intc::IrqError> {
    let runtime = runtime().ok_or(rdif_intc::IrqError::Controller)?;
    let irq = crate::irq::IrqId::new(runtime.domain, crate::irq::HwIrq(vector.raw() as u32));
    crate::irq::with_intc_by_domain(irq.domain, |intc| {
        intc.validate_irq(irq)?;
        let controller = intc
            .typed_mut::<Controller>()
            .ok_or(rdif_intc::IrqError::Unsupported)?;
        let previous = controller
            .is_enabled(vector)
            .map_err(|_| rdif_intc::IrqError::InvalidIrq)?;
        if previous != enabled {
            controller
                .set_enabled(vector, enabled)
                .map_err(|_| rdif_intc::IrqError::InvalidIrq)?;
        }
        Ok(previous)
    })
}

pub fn line_enabled(irq: crate::irq::IrqId) -> Result<bool, rdif_intc::IrqError> {
    crate::irq::with_intc_by_domain(irq.domain, |intc| {
        intc.validate_irq(irq)?;
        let controller = intc
            .typed_ref::<Controller>()
            .ok_or(rdif_intc::IrqError::Unsupported)?;
        let vector =
            EioVector::new(irq.hwirq.0 as usize).map_err(|_| rdif_intc::IrqError::InvalidIrq)?;
        controller
            .is_enabled(vector)
            .map_err(|_| rdif_intc::IrqError::InvalidIrq)
    })
}

pub fn vector_enabled(vector: EioVector) -> Result<bool, rdif_intc::IrqError> {
    let runtime = runtime().ok_or(rdif_intc::IrqError::Unsupported)?;
    line_enabled(crate::irq::IrqId::new(
        runtime.domain,
        crate::irq::HwIrq(vector.raw() as u32),
    ))
}

pub fn claim_irq() -> Option<EioVector> {
    runtime().and_then(|runtime| runtime.cpu_interface.claim())
}

pub fn irq_id(vector: EioVector) -> Option<crate::irq::IrqId> {
    runtime().map(|runtime| {
        crate::irq::IrqId::new(runtime.domain, crate::irq::HwIrq(vector.raw() as u32))
    })
}

fn runtime() -> Option<&'static EioRuntime> {
    RUNTIME.get()
}

pub(super) fn domain() -> Option<crate::irq::IrqDomainId> {
    runtime().map(|runtime| runtime.domain)
}

fn probe_eiointc_fdt(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    register_eiointc(probe.into_platform_device())
}

fn probe_eiointc_acpi(probe: ProbeAcpi<'_>) -> Result<(), OnProbeError> {
    if probe.info().root.routing().pch_pics().is_empty() {
        return Err(OnProbeError::NotMatch);
    }
    register_eiointc(probe.into_platform_device())
}

fn register_eiointc(dev: PlatformDevice) -> Result<(), OnProbeError> {
    // The public domain registry owns controller-instance identity. The
    // private runtime below only keeps the single hard-IRQ CPU interface.
    if !crate::irq::domains_by_kind(crate::irq::IrqDomainKind::LoongArchEioIntc).is_empty() {
        return Err(OnProbeError::other(
            "Loongson EIOINTC is already registered",
        ));
    }

    let config = EioIntcConfig::new(EIOINTC_VECTOR_COUNT)
        .map_err(|error| OnProbeError::other(format!("invalid EIOINTC config: {error}")))?;
    let EioIntcParts {
        controller,
        cpu_interface,
    } = EioIntcParts::new(NativeIocsr, config)
        .map_err(|error| OnProbeError::other(format!("failed to initialize EIOINTC: {error}")))?;
    let domain = crate::irq::register_root(
        dev.descriptor.device_id(),
        crate::irq::IrqDomainKind::LoongArchEioIntc,
        None,
    )
    .map_err(|error| {
        OnProbeError::other(format!("failed to register EIOINTC domain: {error:?}"))
    })?;

    dev.register(rdif_intc::Intc::new(domain, controller));
    let _ = RUNTIME.call_once(|| EioRuntime {
        domain,
        cpu_interface,
    });
    // Publish controller, domain, and CPU interface before enabling the CPU
    // cascade line that makes hard IRQ dispatch reachable.
    super::boot_irq_set_enable(someboot::irq::IrqId::new(EIOINTC_CPU_IRQ), true);
    Ok(())
}
