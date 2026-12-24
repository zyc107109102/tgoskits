#![cfg(feature = "display")]

//! Host integration test for the `/chosen` `simple-framebuffer` probe.
//!
//! One synthetic device tree carries three firmware framebuffer nodes:
//!
//! * `fb-ok` — x8r8g8b8 geometry fully covered by `/reserved-memory`.
//! * `fb-unreserved` — valid geometry whose RAM has no reservation.
//! * `fb-format` — reserved RAM but an unsupported pixel format.
//!
//! The probe must register only `fb-ok`, blit its committed scanout into the
//! firmware window, and reject the other two nodes.

pub mod common;

use core::{ops::Range, ptr::NonNull};

use fdt_edit::{Fdt, Node, NodeId, Property};
use rdif_gpu::{Backing, DmaDomainId, DmaSegment, GpuError};
use rdrive::{Platform, register::DriverRegister};

const FB_PADDR: usize = 0xff00_0000;
const FB_WIDTH: u32 = 64;
const FB_HEIGHT: u32 = 8;
const FB_STRIDE: u32 = FB_WIDTH * 4;
const FB_SIZE: usize = FB_STRIDE as usize * FB_HEIGHT as usize;

const UNRESERVED_PADDR: usize = 0xff10_0000;
const FORMAT_PADDR: usize = 0xff20_0000;

unsafe extern "Rust" {
    #[link_name = "__DRIVER_SIMPLE_FRAMEBUFFER"]
    static SIMPLEFB_DRIVER: DriverRegister;
}

#[test]
fn simplefb_probe_registers_reserved_frames_and_rejects_the_rest() {
    // Three firmware windows: the accepted frame, one without a reservation,
    // and one with an unsupported format.
    let frame = Box::leak(Box::new([0u8; FB_SIZE]));
    let unreserved_frame = Box::leak(Box::new([0u8; FB_SIZE]));
    let format_frame = Box::leak(Box::new([0u8; FB_SIZE]));
    common::register_mmio_mapping(FB_PADDR, FB_SIZE, frame.as_mut_ptr() as usize);
    common::register_mmio_mapping(
        UNRESERVED_PADDR,
        FB_SIZE,
        unreserved_frame.as_mut_ptr() as usize,
    );
    common::register_mmio_mapping(FORMAT_PADDR, FB_SIZE, format_frame.as_mut_ptr() as usize);

    let fdt_data = Box::leak(Box::new(probe_fdt().encode()));
    rdrive::init(Platform::Fdt {
        addr: NonNull::new(fdt_data.as_ref().as_ptr() as *mut u8).unwrap(),
    })
    .unwrap();
    rdrive::register_add(unsafe { SIMPLEFB_DRIVER.clone() });
    // stop_if_fail=true turns every node rejection into an Err, so the two
    // invalid nodes are observable here.
    rdrive::probe_all(true).unwrap_err();

    // Only the reserved, well-formed node registers.
    let mut devices = ax_driver::display::take_gpu_devices().unwrap();
    assert_eq!(devices.len(), 1, "exactly one simple-framebuffer probe");
    assert!(matches!(
        devices[0].device,
        ax_driver::display::RegisteredGpuDevice::WithDisplay(_)
    ));

    // The commit path blits a caller backing into the firmware window: commit
    // a recognizable pattern and observe it in the leaked window memory.
    let frame_ptr = frame.as_mut_ptr() as usize;
    common::clear_cache_cleans();
    let committed = commit_pattern(&mut devices[0]);
    for row in 0..FB_HEIGHT as usize {
        let mut line = vec![0u8; FB_WIDTH as usize * 4];
        assert_eq!(
            committed
                .read_at(&mut line, row * FB_STRIDE as usize)
                .unwrap(),
            line.len()
        );
        assert_eq!(
            &frame[row * FB_STRIDE as usize..row * FB_STRIDE as usize + line.len()],
            &line[..],
            "firmware window row {row} must match the committed backing"
        );
    }
    // Every written row was cleaned through the direct-map address.
    let cleans = common::cache_cleans();
    let row_bytes = FB_WIDTH as usize * 4;
    for row in 0..FB_HEIGHT as usize {
        let expected = (frame_ptr + row * FB_STRIDE as usize, row_bytes);
        assert!(
            cleans.contains(&expected),
            "row {row} cache clean {expected:?} missing from {cleans:?}"
        );
    }
    // The unreserved and format-rejected windows stay untouched.
    assert!(unreserved_frame.iter().all(|&byte| byte == 0));
    assert!(format_frame.iter().all(|&byte| byte == 0));
}

/// Commits a full-frame state through the registered device and returns the
/// backing that was blitted, for post-commit reads.
fn commit_pattern(device: &mut ax_driver::display::TakenGpuDevice) -> std::sync::Arc<dyn Backing> {
    use rdif_display::{Framebuffer, Mode, OutputId, Rect, ScanoutBuffer};

    let ax_driver::display::RegisteredGpuDevice::WithDisplay(ref mut display) = device.device
    else {
        panic!("test device must expose display");
    };
    let backing: std::sync::Arc<dyn Backing> = std::sync::Arc::new(PatternBacking::new());
    let state = rdif_display::DisplayState {
        output: OutputId::new(0),
        mode: Some(Mode {
            width: FB_WIDTH,
            height: FB_HEIGHT,
            refresh_millihz: 0,
        }),
        framebuffer: Some(Framebuffer {
            buffer: ScanoutBuffer::Backing(std::sync::Arc::clone(&backing)),
            width: FB_WIDTH,
            height: FB_HEIGHT,
            stride: FB_STRIDE,
            offset: 0,
            format: rdif_gpu::PixelFormat::Xrgb8888,
        }),
        damage: Vec::from([Rect {
            x: 0,
            y: 0,
            width: FB_WIDTH,
            height: FB_HEIGHT,
        }]),
    };
    display.check(&state).expect("state must validate");
    let completion = display.commit(&state).expect("commit must blit");
    assert_eq!(completion, rdif_gpu::Completion::Complete);
    backing
}

/// A readable backing with a deterministic per-offset pattern.
struct PatternBacking {
    bytes: std::sync::Mutex<Vec<u8>>,
}

impl PatternBacking {
    fn new() -> Self {
        Self {
            bytes: std::sync::Mutex::new(
                (0..FB_SIZE)
                    .map(|offset| (offset * 7 + 0x5a) as u8)
                    .collect(),
            ),
        }
    }
}

// SAFETY: the backing owns ordinary host memory; the mutex serializes access
// and no device ever reads this allocation in the test.
unsafe impl Backing for PatternBacking {
    fn len(&self) -> usize {
        self.bytes.lock().unwrap().len()
    }

    fn domain_id(&self) -> DmaDomainId {
        DmaDomainId::Direct
    }

    fn segments(&self) -> &[DmaSegment] {
        unreachable!("the probe path never inspects segments")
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

/// Builds the probe tree: one accepted node and two rejected nodes.
fn probe_fdt() -> Fdt {
    let mut fdt = Fdt::new();
    let root = fdt.root_id();
    let root_node = fdt.node_mut(root).unwrap();
    root_node.set_property(prop_u32s("#address-cells", &[2]));
    root_node.set_property(prop_u32s("#size-cells", &[2]));

    let chosen = fdt.add_node(root, Node::new("chosen"));
    add_address_cells(&mut fdt, chosen);
    add_framebuffer(&mut fdt, chosen, "fb-ok", FB_PADDR, "x8r8g8b8");

    let unreserved = fdt.add_node(root, Node::new("chosen-unreserved"));
    add_address_cells(&mut fdt, unreserved);
    add_framebuffer(
        &mut fdt,
        unreserved,
        "fb-unreserved",
        UNRESERVED_PADDR,
        "x8r8g8b8",
    );

    let bad_format = fdt.add_node(root, Node::new("chosen-format"));
    add_address_cells(&mut fdt, bad_format);
    add_framebuffer(&mut fdt, bad_format, "fb-format", FORMAT_PADDR, "r5g6b5");

    let reserved_node = fdt.add_node(root, Node::new("reserved-memory"));
    add_address_cells(&mut fdt, reserved_node);
    let ok_child = fdt.add_node(reserved_node, Node::new("fb-ok-reservation"));
    fdt.node_mut(ok_child)
        .unwrap()
        .set_property(prop_reg("reg", &[(FB_PADDR as u64, FB_SIZE as u64)]));
    let format_child = fdt.add_node(reserved_node, Node::new("fb-format-reservation"));
    fdt.node_mut(format_child)
        .unwrap()
        .set_property(prop_reg("reg", &[(FORMAT_PADDR as u64, FB_SIZE as u64)]));
    fdt
}

/// Gives `node` two address cells and two size cells for child `reg` entries.
fn add_address_cells(fdt: &mut Fdt, node: NodeId) {
    let node = fdt.node_mut(node).unwrap();
    node.set_property(prop_u32s("#address-cells", &[2]));
    node.set_property(prop_u32s("#size-cells", &[2]));
}

/// Adds one `simple-framebuffer` node under `parent`.
fn add_framebuffer(fdt: &mut Fdt, parent: NodeId, name: &str, paddr: usize, format: &str) {
    let node = fdt.add_node(parent, Node::new(name));
    let node = fdt.node_mut(node).unwrap();
    node.set_property(prop_strs("compatible", &["simple-framebuffer"]));
    node.set_property(prop_strs("format", &[format]));
    node.set_property(prop_u32s("width", &[FB_WIDTH]));
    node.set_property(prop_u32s("height", &[FB_HEIGHT]));
    node.set_property(prop_u32s("stride", &[FB_STRIDE]));
    node.set_property(prop_reg("reg", &[(paddr as u64, FB_SIZE as u64)]));
}

fn prop_u32s(name: &str, values: &[u32]) -> Property {
    let mut data = Vec::new();
    for value in values {
        data.extend_from_slice(&value.to_be_bytes());
    }
    Property::new(name, data)
}

fn prop_strs(name: &str, values: &[&str]) -> Property {
    let mut data = Vec::new();
    for value in values {
        data.extend_from_slice(value.as_bytes());
        data.push(0);
    }
    Property::new(name, data)
}

/// Encodes address/size pairs using two cells each, matching the root cells.
fn prop_reg(name: &str, entries: &[(u64, u64)]) -> Property {
    let mut data = Vec::new();
    for &(address, size) in entries {
        data.extend_from_slice(&address.to_be_bytes());
        data.extend_from_slice(&size.to_be_bytes());
    }
    Property::new(name, data)
}
