//! Firmware `simple-framebuffer` scanout driver.
//!
//! Firmware (U-Boot, EFI, someboot) leaves a linear framebuffer scanning out
//! and describes it under `/chosen` as a `simple-framebuffer` child node with
//! `format`, `width`, `height`, and `stride` properties plus the scanout
//! memory in `reg`. The physical memory is exclusively firmware-owned: the
//! driver requires the region to be covered by a `/reserved-memory` child so
//! the platform allocator never hands it out, and it never maps the firmware
//! display memory into user address spaces.
//!
//! Every committed scanout — a GEM dumb buffer, a caller `Backing`, or the
//! GPU runtime's default allocation — is blitted line by line into the
//! firmware window through the safe [`Backing::read_at`] read path, so no CPU
//! reference to device-visible memory escapes and userspace never sees the
//! firmware RAM itself. The firmware window is reached through the kernel's
//! verified direct map and every written row is explicitly cleaned from the
//! CPU cache, because architectures without Svpbmt (such as the FML13V03
//! RISC-V cores) ignore the `DEVICE` page flag and keep such mappings cached.

extern crate alloc;

use alloc::{string::String, sync::Arc, vec::Vec};

use rdif_display::{
    DisplayController, DisplayError, DisplayEvent, DisplayState, Framebuffer, Mode, OutputId,
    OutputInfo, OutputKind, ScanoutBuffer,
};
use rdif_gpu::{
    Backing, BufferDescriptor, BufferHandle, BusIdentity, Completion, CompletionStatus,
    DmaDomainId, DriverGeneric, DriverVersion, GpuCapabilities, GpuDevice, GpuError, GpuIdentity,
    PixelFormat, VirglOps,
};

/// Byte format token of the fixed 32-bit-per-pixel layout this driver accepts.
const SUPPORTED_FORMAT: &str = "x8r8g8b8";
/// The single pixel format of the firmware scanout.
const PIXEL_FORMAT: PixelFormat = PixelFormat::Xrgb8888;
const BYTES_PER_PIXEL: usize = PIXEL_FORMAT.bytes_per_pixel();
/// One registered output; a firmware framebuffer has exactly one scanout.
const OUTPUT: OutputId = OutputId::new(0);

/// Geometry of the firmware scanout, validated at probe time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct SimpleFbConfig {
    pub(super) physical_start: usize,
    pub(super) width: u32,
    pub(super) height: u32,
    pub(super) stride: u32,
    pub(super) size: usize,
}

impl SimpleFbConfig {
    /// Parses and validates `/chosen` framebuffer properties.
    ///
    /// `width`, `height`, `stride`, and `format` come from the node
    /// properties; `reg` carries the firmware display memory as translated by
    /// the node's parent address cells. A missing, sizeless, overflowing, or
    /// impossible geometry fails the probe instead of scanning out garbage.
    pub(super) fn parse(
        width: Option<u32>,
        height: Option<u32>,
        stride: Option<u32>,
        format: Option<&str>,
        reg: Option<(u64, Option<u64>)>,
    ) -> Result<Self, ProbeGeometryError> {
        if format != Some(SUPPORTED_FORMAT) {
            return Err(ProbeGeometryError::UnsupportedFormat);
        }
        let Some((physical_start, reg_size)) = reg else {
            return Err(ProbeGeometryError::MissingReg);
        };
        let Some(reg_size) = reg_size.filter(|size| *size > 0) else {
            return Err(ProbeGeometryError::InvalidReg);
        };
        let physical_start =
            usize::try_from(physical_start).map_err(|_| ProbeGeometryError::RegOverflow)?;
        let reg_size = usize::try_from(reg_size).map_err(|_| ProbeGeometryError::RegOverflow)?;
        physical_start
            .checked_add(reg_size)
            .ok_or(ProbeGeometryError::RegOverflow)?;
        let Some(width) = width.filter(|value| *value > 0) else {
            return Err(ProbeGeometryError::MissingWidth);
        };
        let Some(height) = height.filter(|value| *value > 0) else {
            return Err(ProbeGeometryError::MissingHeight);
        };
        let Some(stride) = stride else {
            return Err(ProbeGeometryError::MissingStride);
        };
        let row = (width as usize)
            .checked_mul(BYTES_PER_PIXEL)
            .ok_or(ProbeGeometryError::SizeOverflow)?;
        if (stride as usize) < row {
            return Err(ProbeGeometryError::StrideTooSmall);
        }
        let Some(size) = (height as usize).checked_mul(stride as usize) else {
            return Err(ProbeGeometryError::SizeOverflow);
        };
        if size == 0 {
            return Err(ProbeGeometryError::SizeOverflow);
        }
        if reg_size < size {
            return Err(ProbeGeometryError::RegTooSmall);
        }
        Ok(Self {
            physical_start,
            width,
            height,
            stride,
            size,
        })
    }
}

/// Probe-time geometry failures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ProbeGeometryError {
    MissingReg,
    InvalidReg,
    RegOverflow,
    MissingWidth,
    MissingHeight,
    MissingStride,
    UnsupportedFormat,
    StrideTooSmall,
    SizeOverflow,
    RegTooSmall,
}

/// Private scanout target: the firmware window reached through its verified
/// cached direct-map address.
///
/// The window is never a scanout resource for callers, never handed to user
/// address spaces, and never exposed through the RDIF registry.
struct FirmwareWindow {
    len: usize,
    /// Cached direct-map kernel address returned by the verified reserved-RAM
    /// mapping; every access and cache maintenance uses this address only.
    va: usize,
}

impl FirmwareWindow {
    fn new(len: usize, va: usize) -> Self {
        Self { len, va }
    }

    /// Blits `source` bytes into the firmware window at `dest_offset` and
    /// cleans the written bytes from the CPU cache.
    fn blit(&self, source: &[u8], dest_offset: usize) -> Result<(), GpuError> {
        let end = dest_offset
            .checked_add(source.len())
            .ok_or(GpuError::InvalidArgument)?;
        if end > self.len {
            return Err(GpuError::InvalidArgument);
        }
        if source.is_empty() {
            return Ok(());
        }
        let base = self.va as *mut u8;
        // SAFETY: `dest_offset..end` is within the reserved firmware window
        // mapped for the device's lifetime; the display device lock serializes
        // writers. Volatile stores keep the byte writes observable without
        // aliasing references.
        for (index, byte) in source.iter().copied().enumerate() {
            unsafe { base.add(dest_offset + index).write_volatile(byte) };
        }
        // The direct map is cached; clean the written bytes so the firmware
        // scanout observes them on non-coherent platforms.
        axklib::klib::dma_cache_clean(
            axklib::VirtAddr::from_usize(self.va + dest_offset),
            source.len(),
        );
        Ok(())
    }
}

/// The registered firmware scanout device.
///
/// Implements the GPU + display face with no GPU resources: scanouts can only
/// be caller `Backing`s read through the safe read path, there is no
/// rendering, and completions complete synchronously.
pub(super) struct SimpleFbDisplay {
    identity: GpuIdentity,
    config: SimpleFbConfig,
    window: FirmwareWindow,
    /// Single reusable row buffer for line-by-line blits.
    line: Vec<u8>,
    /// Currently committed scanout state; `framebuffer: None` disables scanout.
    active: Option<DisplayState>,
}

impl SimpleFbDisplay {
    /// Builds the device from validated probe geometry and a verified
    /// direct-map address of the firmware window.
    ///
    /// # Safety
    ///
    /// `window_va..window_va + config.size` must be the cached direct-map
    /// address of the exclusive firmware-reserved RAM range starting at
    /// `config.physical_start`, verified by the kernel reserved-RAM mapping to
    /// be readable, writable and cacheable and kept mapped for the device's
    /// lifetime.
    pub(super) unsafe fn new(config: SimpleFbConfig, window_va: usize) -> Self {
        let line_len = config.width as usize * BYTES_PER_PIXEL;
        Self {
            identity: GpuIdentity {
                driver_name: String::from("simplefb"),
                device_name: String::from("simple-framebuffer"),
                driver_version: DriverVersion {
                    major: 0,
                    minor: 1,
                    patch: 0,
                },
                description: String::from("Firmware linear framebuffer scanout"),
                bus: BusIdentity::Platform {
                    name: String::from("simple-framebuffer"),
                    compatible: Some(String::from("simple-framebuffer")),
                },
                modalias: Some(String::from("of:simple-framebuffer")),
            },
            config,
            window: FirmwareWindow::new(config.size, window_va),
            line: alloc::vec![0u8; line_len],
            active: None,
        }
    }

    /// Validates a candidate state against the fixed firmware geometry.
    fn validate(&self, state: &DisplayState) -> Result<(), DisplayError> {
        if state.output != OUTPUT {
            return Err(DisplayError::InvalidOutput);
        }
        match (&state.mode, &state.framebuffer) {
            (None, None) => Ok(()),
            (Some(mode), Some(framebuffer)) => {
                if mode.width != self.config.width || mode.height != self.config.height {
                    return Err(DisplayError::InvalidState);
                }
                self.validate_framebuffer(framebuffer)
            }
            // The mode and framebuffer must be enabled or disabled together.
            _ => Err(DisplayError::InvalidState),
        }
    }

    /// Validates one framebuffer against the fixed geometry.
    ///
    /// The source stride and offset may differ from the firmware window as
    /// long as the source backing holds every visible byte the descriptor
    /// requires; the blit copies rows individually.
    fn validate_framebuffer(&self, framebuffer: &Framebuffer) -> Result<(), DisplayError> {
        if framebuffer.width != self.config.width
            || framebuffer.height != self.config.height
            || framebuffer.format != PIXEL_FORMAT
        {
            return Err(DisplayError::InvalidState);
        }
        let required = framebuffer
            .required_len()
            .ok_or(DisplayError::InvalidState)?;
        let ScanoutBuffer::Backing(backing) = &framebuffer.buffer else {
            return Err(DisplayError::Unsupported);
        };
        if backing.domain_id() != DmaDomainId::Direct || backing.len() < required {
            return Err(DisplayError::InvalidState);
        }
        Ok(())
    }

    /// Copies one committed framebuffer into the firmware window, line by line.
    ///
    /// Any [`ScanoutBuffer::Backing`] — the GPU runtime's default shadow, a
    /// GEM dumb buffer, or a caller allocation — is read through the safe
    /// [`Backing::read_at`] path. Source stride and offset are honored
    /// independently from the fixed firmware stride.
    fn blit_framebuffer(&mut self, framebuffer: &Framebuffer) -> Result<(), DisplayError> {
        let ScanoutBuffer::Backing(source) = &framebuffer.buffer else {
            return Err(DisplayError::Unsupported);
        };
        let width = self.config.width as usize;
        let height = self.config.height as usize;
        let dest_stride = self.config.stride as usize;
        let row_bytes = width * BYTES_PER_PIXEL;
        let source_stride = framebuffer.stride as usize;
        let source_offset = framebuffer.offset;
        let window = &self.window;
        let line = &mut self.line;
        if line.len() < row_bytes {
            line.resize(row_bytes, 0);
        }
        let line = &mut line[..row_bytes];
        for row_index in 0..height {
            let row_offset = row_index
                .checked_mul(source_stride)
                .and_then(|offset| source_offset.checked_add(offset))
                .ok_or(DisplayError::InvalidState)?;
            let read = source
                .read_at(line, row_offset)
                .map_err(DisplayError::from)?;
            if read < row_bytes {
                return Err(DisplayError::Io);
            }
            let dest_offset = row_index
                .checked_mul(dest_stride)
                .ok_or(DisplayError::InvalidState)?;
            window.blit(line, dest_offset).map_err(DisplayError::from)?;
        }
        Ok(())
    }

    /// Commits `state`: the blit happens immediately, and the firmware scanout
    /// picks the bytes up on its next refresh.
    fn apply(&mut self, state: &DisplayState) -> Result<Completion, DisplayError> {
        if let Some(framebuffer) = &state.framebuffer {
            self.blit_framebuffer(framebuffer)?;
        }
        self.active = Some(state.clone());
        Ok(Completion::Complete)
    }
}

impl DriverGeneric for SimpleFbDisplay {
    fn name(&self) -> &str {
        "simple-framebuffer"
    }
}

impl GpuDevice for SimpleFbDisplay {
    fn identity(&self) -> GpuIdentity {
        self.identity.clone()
    }

    fn capabilities(&self) -> GpuCapabilities {
        GpuCapabilities {
            dma_domain: DmaDomainId::Direct,
            supports_image_2d: false,
            supports_3d: false,
            supports_blob: false,
            supports_context_init: false,
        }
    }

    fn create_buffer(
        &mut self,
        _desc: BufferDescriptor,
        _backing: Arc<dyn Backing>,
    ) -> Result<BufferHandle, GpuError> {
        // Device-local resources have no hardware meaning here; callers commit
        // `ScanoutBuffer::Backing` states instead, and the GPU runtime's
        // default scanout falls back to the backing on `Unsupported`.
        Err(GpuError::Unsupported)
    }

    fn buffer_backing(&self, _buffer: BufferHandle) -> Result<Option<Arc<dyn Backing>>, GpuError> {
        Err(GpuError::InvalidHandle)
    }

    fn release_buffer(&mut self, _buffer: BufferHandle) -> Result<Completion, GpuError> {
        Err(GpuError::InvalidHandle)
    }

    fn completion_status(&mut self, _completion: Completion) -> Result<CompletionStatus, GpuError> {
        Ok(CompletionStatus::Complete)
    }

    fn virgl(&mut self) -> Option<&mut dyn VirglOps> {
        None
    }
}

impl DisplayController for SimpleFbDisplay {
    fn output_count(&self) -> u32 {
        1
    }

    fn output(&self, id: OutputId) -> Result<OutputInfo, DisplayError> {
        if id != OUTPUT {
            return Err(DisplayError::InvalidOutput);
        }
        let mode = Mode {
            width: self.config.width,
            height: self.config.height,
            refresh_millihz: 0,
        };
        Ok(OutputInfo {
            id: OUTPUT,
            name: String::from("Firmware framebuffer"),
            kind: OutputKind::Internal,
            connected: true,
            physical_size_mm: None,
            modes: alloc::vec![mode],
            preferred_mode: Some(mode),
            formats: alloc::vec![PIXEL_FORMAT],
        })
    }

    fn current_state(&self, id: OutputId) -> Result<Option<DisplayState>, DisplayError> {
        if id != OUTPUT {
            return Err(DisplayError::InvalidOutput);
        }
        Ok(self.active.clone())
    }

    fn check(&self, state: &DisplayState) -> Result<(), DisplayError> {
        self.validate(state)
    }

    fn commit(&mut self, state: &DisplayState) -> Result<Completion, DisplayError> {
        self.validate(state)?;
        self.apply(state)
    }

    fn commit_status(&mut self, _completion: Completion) -> Result<CompletionStatus, DisplayError> {
        Ok(CompletionStatus::Complete)
    }

    fn poll_event(&mut self) -> Option<DisplayEvent> {
        None
    }
}

// `GpuDisplay` is blanket-implemented for `GpuDevice + DisplayController`.

#[cfg(test)]
mod tests {
    extern crate std;

    use alloc::vec;
    use core::ops::Range;
    use std::sync::Mutex;

    use super::*;

    fn parse_config(
        width: Option<u32>,
        height: Option<u32>,
        stride: Option<u32>,
        reg: Option<(u64, Option<u64>)>,
    ) -> Result<SimpleFbConfig, ProbeGeometryError> {
        SimpleFbConfig::parse(width, height, stride, Some(SUPPORTED_FORMAT), reg)
    }

    #[test]
    fn parse_accepts_the_documented_geometry() {
        let config = parse_config(
            Some(1920),
            Some(1080),
            Some(7680),
            Some((0xff00_0000, Some(0x7e9000))),
        )
        .unwrap();
        assert_eq!(config.width, 1920);
        assert_eq!(config.height, 1080);
        assert_eq!(config.stride, 7680);
        assert_eq!(config.physical_start, 0xff00_0000);
        assert_eq!(config.size, 1080 * 7680);
    }

    #[test]
    fn parse_rejects_reg_without_size_or_with_overflow() {
        assert_eq!(
            parse_config(Some(64), Some(4), Some(256), Some((0x1000, None))),
            Err(ProbeGeometryError::InvalidReg)
        );
        assert_eq!(
            parse_config(Some(64), Some(4), Some(256), Some((0x1000, Some(0)))),
            Err(ProbeGeometryError::InvalidReg)
        );
        assert_eq!(
            parse_config(Some(64), Some(4), Some(256), Some((u64::MAX, Some(0x1000)))),
            Err(ProbeGeometryError::RegOverflow)
        );
    }

    #[test]
    fn parse_rejects_stride_below_row_bytes() {
        assert_eq!(
            parse_config(Some(1920), Some(4), Some(100), Some((0, Some(4096)))),
            Err(ProbeGeometryError::StrideTooSmall)
        );
    }

    #[test]
    fn parse_rejects_reg_smaller_than_the_frame() {
        assert_eq!(
            parse_config(
                Some(1920),
                Some(1080),
                Some(7680),
                Some((0xff00_0000, Some(1024)))
            ),
            Err(ProbeGeometryError::RegTooSmall)
        );
    }

    #[test]
    fn parse_requires_every_geometry_field() {
        assert_eq!(
            parse_config(None, Some(4), Some(16), Some((0, Some(0x1000)))),
            Err(ProbeGeometryError::MissingWidth)
        );
        assert_eq!(
            parse_config(Some(4), None, Some(16), Some((0, Some(0x1000)))),
            Err(ProbeGeometryError::MissingHeight)
        );
        assert_eq!(
            parse_config(Some(4), Some(4), None, Some((0, Some(0x1000)))),
            Err(ProbeGeometryError::MissingStride)
        );
        assert_eq!(
            parse_config(Some(4), Some(4), Some(16), None),
            Err(ProbeGeometryError::MissingReg)
        );
    }

    #[test]
    fn parse_reports_unsupported_format_distinctly() {
        assert_eq!(
            SimpleFbConfig::parse(
                Some(4),
                Some(4),
                Some(16),
                Some("r5g6b5"),
                Some((0x1000, Some(0x1000)))
            ),
            Err(ProbeGeometryError::UnsupportedFormat)
        );
        assert_eq!(
            SimpleFbConfig::parse(
                Some(4),
                Some(4),
                Some(16),
                None,
                Some((0x1000, Some(0x1000)))
            ),
            Err(ProbeGeometryError::UnsupportedFormat)
        );
    }

    #[test]
    fn zero_dimensions_are_rejected() {
        assert_eq!(
            parse_config(Some(0), Some(4), Some(16), Some((0, Some(0x1000)))),
            Err(ProbeGeometryError::MissingWidth)
        );
        assert_eq!(
            parse_config(Some(4), Some(0), Some(16), Some((0, Some(0x1000)))),
            Err(ProbeGeometryError::MissingHeight)
        );
    }

    /// A readable, caller-owned backing standing in for the shadow or a GEM
    /// dumb buffer in blit tests.
    struct ArrayBacking {
        bytes: Mutex<Vec<u8>>,
    }

    fn array_backing(bytes: Vec<u8>) -> Arc<dyn Backing> {
        Arc::new(ArrayBacking {
            bytes: Mutex::new(bytes),
        })
    }

    // SAFETY: the test allocation is ordinary host memory owned by the Arc;
    // the mutex serializes the exclusive callback against concurrent reads.
    unsafe impl Backing for ArrayBacking {
        fn len(&self) -> usize {
            self.bytes.lock().unwrap().len()
        }

        fn domain_id(&self) -> DmaDomainId {
            DmaDomainId::Direct
        }

        fn segments(&self) -> &[rdif_gpu::DmaSegment] {
            unreachable!("blit tests never inspect segments")
        }

        fn sync_for_device(&self, _range: Range<usize>) -> Result<(), GpuError> {
            Ok(())
        }

        fn sync_for_cpu(&self, _range: Range<usize>) -> Result<(), GpuError> {
            Ok(())
        }

        fn read_at(&self, output: &mut [u8], offset: usize) -> Result<usize, GpuError> {
            let bytes = self.bytes.lock().unwrap();
            if offset >= bytes.len() {
                return Err(GpuError::InvalidArgument);
            }
            let count = output.len().min(bytes.len() - offset);
            output[..count].copy_from_slice(&bytes[offset..offset + count]);
            Ok(count)
        }
    }

    #[test]
    fn default_read_at_is_unsupported() {
        struct NoRead;
        // SAFETY: the zero-sized backing has no storage and is never blitted.
        unsafe impl Backing for NoRead {
            fn len(&self) -> usize {
                0
            }
            fn domain_id(&self) -> DmaDomainId {
                DmaDomainId::Direct
            }
            fn segments(&self) -> &[rdif_gpu::DmaSegment] {
                &[]
            }
            fn sync_for_device(&self, _range: Range<usize>) -> Result<(), GpuError> {
                Ok(())
            }
            fn sync_for_cpu(&self, _range: Range<usize>) -> Result<(), GpuError> {
                Ok(())
            }
        }
        let mut out = [0u8; 4];
        assert_eq!(
            (&NoRead as &dyn Backing).read_at(&mut out, 0),
            Err(GpuError::Unsupported)
        );
    }

    fn fixed_mode(config: &SimpleFbConfig) -> Mode {
        Mode {
            width: config.width,
            height: config.height,
            refresh_millihz: 0,
        }
    }

    #[test]
    fn blit_copies_rows_into_the_window() {
        let width = 4u32;
        let height = 3u32;
        let stride = 20u32;
        let frame = stride * height;
        let mut window_bytes = vec![0xff_u8; frame as usize];
        let window_ptr = window_bytes.as_mut_ptr() as usize;
        let window = FirmwareWindow::new(frame as usize, window_ptr);
        crate::test_support::clear_cache_cleans();

        let mut source = vec![0u8; frame as usize];
        for (index, byte) in source.iter_mut().enumerate().take(width as usize * 4) {
            *byte = (index as u8) ^ 0xa5;
        }
        let backing = array_backing(source);
        let mut line = vec![0u8; width as usize * 4];
        assert_eq!(backing.read_at(&mut line, 0).unwrap(), line.len());
        window.blit(&line, 0).unwrap();
        for (index, byte) in line.iter().enumerate() {
            assert_eq!(window_bytes[index], *byte, "row 0 byte {index}");
        }

        assert_eq!(
            backing.read_at(&mut line, stride as usize).unwrap(),
            line.len()
        );
        window.blit(&line, stride as usize).unwrap();
        for (index, byte) in line.iter().enumerate() {
            assert_eq!(
                window_bytes[stride as usize + index],
                *byte,
                "row 1 byte {index}"
            );
        }
        assert!(
            window_bytes[2 * stride as usize..]
                .iter()
                .all(|&b| b == 0xff)
        );
        let cleans = crate::test_support::cache_cleans();
        assert!(
            cleans.contains(&(window_ptr, width as usize * 4)),
            "row 0 clean missing from {cleans:?}"
        );
        assert!(
            cleans.contains(&(window_ptr + stride as usize, width as usize * 4)),
            "row 1 clean missing from {cleans:?}"
        );
    }

    #[test]
    fn blit_rejects_out_of_bounds_destinations() {
        let mut bytes = [0u8; 16];
        let window = FirmwareWindow::new(16, bytes.as_mut_ptr() as usize);
        assert_eq!(window.blit(&[0u8; 17], 0), Err(GpuError::InvalidArgument));
        assert_eq!(window.blit(&[0u8; 4], 13), Err(GpuError::InvalidArgument));
        assert!(window.blit(&[0u8; 4], 12).is_ok());
    }

    #[test]
    fn device_validates_fixed_mode_and_framebuffer_pairing() {
        let config = SimpleFbConfig {
            physical_start: 0x1000,
            width: 4,
            height: 4,
            stride: 16,
            size: 64,
        };
        let mut window = [0u8; 64];
        // SAFETY: `window` outlives the device and validation reads no bytes.
        let device = unsafe { SimpleFbDisplay::new(config, window.as_mut_ptr() as usize) };
        let mode = fixed_mode(&config);
        let state = |mode: Option<Mode>, width: u32, height: u32, stride: u32, offset: usize| {
            DisplayState {
                output: OUTPUT,
                mode,
                framebuffer: Some(Framebuffer {
                    buffer: ScanoutBuffer::Backing(array_backing(vec![0u8; 64])),
                    width,
                    height,
                    stride,
                    offset,
                    format: PIXEL_FORMAT,
                }),
                damage: alloc::vec![],
            }
        };

        assert_eq!(device.validate(&state(Some(mode), 4, 4, 16, 0)), Ok(()));
        // Mode and framebuffer must be enabled or disabled together.
        assert_eq!(
            device.validate(&state(None, 4, 4, 16, 0)),
            Err(DisplayError::InvalidState)
        );
        let mut mode_only = state(Some(mode), 4, 4, 16, 0);
        mode_only.framebuffer = None;
        assert_eq!(device.validate(&mode_only), Err(DisplayError::InvalidState));
        // Only the fixed mode is accepted.
        let wrong_mode = Mode {
            width: 5,
            height: 4,
            refresh_millihz: 0,
        };
        assert_eq!(
            device.validate(&state(Some(wrong_mode), 4, 4, 16, 0)),
            Err(DisplayError::InvalidState)
        );
        // Wrong geometry / format / output.
        assert_eq!(
            device.validate(&state(Some(mode), 5, 4, 16, 0)),
            Err(DisplayError::InvalidState)
        );
        let mut bad_format = state(Some(mode), 4, 4, 16, 0);
        bad_format.framebuffer.as_mut().unwrap().format = PixelFormat::Argb8888;
        assert_eq!(
            device.validate(&bad_format),
            Err(DisplayError::InvalidState)
        );
        let mut other_output = state(Some(mode), 4, 4, 16, 0);
        other_output.output = OutputId::new(7);
        assert_eq!(
            device.validate(&other_output),
            Err(DisplayError::InvalidOutput)
        );
        // GPU-local resources have no read path.
        let mut gpu_state = state(Some(mode), 4, 4, 16, 0);
        let handle = BufferHandle::new(core::num::NonZeroU64::new(1).unwrap());
        gpu_state.framebuffer.as_mut().unwrap().buffer = ScanoutBuffer::Gpu(handle);
        assert_eq!(device.validate(&gpu_state), Err(DisplayError::Unsupported));
        // Disable state is valid.
        let disabled = DisplayState {
            output: OUTPUT,
            mode: None,
            framebuffer: None,
            damage: alloc::vec![],
        };
        assert_eq!(device.validate(&disabled), Ok(()));
    }

    #[test]
    fn device_validates_source_backing_by_required_len() {
        let config = SimpleFbConfig {
            physical_start: 0x1000,
            width: 4,
            height: 4,
            stride: 16,
            size: 64,
        };
        let mut window = [0u8; 64];
        // SAFETY: `window` outlives the device and validation reads no bytes.
        let device = unsafe { SimpleFbDisplay::new(config, window.as_mut_ptr() as usize) };
        let mode = fixed_mode(&config);
        let state = |stride: u32, offset: usize, len: usize| DisplayState {
            output: OUTPUT,
            mode: Some(mode),
            framebuffer: Some(Framebuffer {
                buffer: ScanoutBuffer::Backing(array_backing(vec![0u8; len])),
                width: 4,
                height: 4,
                stride,
                offset,
                format: PIXEL_FORMAT,
            }),
            damage: alloc::vec![],
        };
        // required_len = offset + (height - 1) * stride + row_bytes.
        assert_eq!(device.validate(&state(16, 0, 64)), Ok(()));
        assert_eq!(
            device.validate(&state(16, 0, 63)),
            Err(DisplayError::InvalidState)
        );
        assert_eq!(device.validate(&state(24, 8, 96)), Ok(()));
        assert_eq!(
            device.validate(&state(24, 8, 95)),
            Err(DisplayError::InvalidState)
        );
        // Stride below the visible row width is invalid.
        assert_eq!(
            device.validate(&state(12, 0, 64)),
            Err(DisplayError::InvalidState)
        );
    }

    #[test]
    fn commit_blits_source_with_foreign_stride_and_offset() {
        let width = 4u32;
        let height = 2u32;
        let dest_stride = 16u32;
        let source_stride = 24u32;
        let source_offset = 8usize;
        let required =
            source_offset + (height as usize - 1) * source_stride as usize + width as usize * 4;
        let config = SimpleFbConfig {
            physical_start: 0x1000,
            width,
            height,
            stride: dest_stride,
            size: dest_stride as usize * height as usize,
        };
        let mut window = vec![0xffu8; config.size];
        // SAFETY: `window` outlives the device and is sized to `config.size`.
        let mut device = unsafe { SimpleFbDisplay::new(config, window.as_mut_ptr() as usize) };
        let mut source = vec![0u8; required];
        for (index, byte) in source.iter_mut().enumerate() {
            *byte = (index as u8).wrapping_mul(3).wrapping_add(1);
        }
        let backing = array_backing(source);
        let state = DisplayState {
            output: OUTPUT,
            mode: Some(fixed_mode(&config)),
            framebuffer: Some(Framebuffer {
                buffer: ScanoutBuffer::Backing(backing.clone()),
                width,
                height,
                stride: source_stride,
                offset: source_offset,
                format: PIXEL_FORMAT,
            }),
            damage: alloc::vec![],
        };
        assert_eq!(device.commit(&state).unwrap(), Completion::Complete);
        let mut expected_row = vec![0u8; width as usize * 4];
        for row in 0..height as usize {
            backing
                .read_at(
                    &mut expected_row,
                    source_offset + row * source_stride as usize,
                )
                .unwrap();
            let dest = row * dest_stride as usize;
            assert_eq!(
                &window[dest..dest + expected_row.len()],
                &expected_row[..],
                "row {row}"
            );
        }
    }
}
