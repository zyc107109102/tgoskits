//! Text console rendered onto the boot framebuffer provided by `ax-display`.
//!
//! Geometry and pixel format come from [`ax_display::framebuffer_info`], so
//! this module carries no board-specific address or mode constants. Console
//! bytes are latched by an IRQ-safe spin lock and edited by a dedicated
//! task-context worker into a byte-per-cell character grid; log and serial
//! paths never block on GPU state. Dirty character rows are rasterized
//! through one reusable row buffer and copied to the boot framebuffer through
//! the safe [`ax_gpu::MappableBacking::write_at`] path, which takes the GPU
//! control lock per row and tolerates concurrent userspace mmap writers.
//! Damage flushes reuse [`ax_display::framebuffer_flush`], which re-verifies
//! the active scanout before every commit, so a KMS owner (for example a
//! desktop compositor) that replaced the boot framebuffer is never overwritten
//! by console damage; the console resumes when the boot scanout is restored.

use alloc::{string::String, sync::Arc};
use core::sync::atomic::{AtomicBool, Ordering};

use ax_gpu::MappableBacking;
use ax_task::sync::RawSpinLock;

mod font;
mod renderer;

use renderer::{ConsoleState, DirtyRows, Geometry};

/// How long the presentation worker coalesces new output before rendering and
/// committing one damage pass.
const FLUSH_DEBOUNCE: core::time::Duration = core::time::Duration::from_millis(33);

/// Upper bound on bytes latched between presentation passes; a burst beyond
/// this size drops the tail instead of blocking its producer.
const PENDING_CAPACITY: usize = 4096;

/// Bytes waiting for the next presentation pass.
///
/// Producers append under the IRQ-safe spin lock; the presentation worker is
/// the single consumer. All renderer state is owned by the worker thread, so
/// the lock never spans a GPU lock acquisition.
static PENDING: RawSpinLock<heapless::Vec<u8, PENDING_CAPACITY>> =
    RawSpinLock::new(heapless::Vec::new());

/// IRQ-safe notification cell waking the fixed presentation worker.
static PRESENT_SIGNAL: ax_task::sync::irq::IrqWaitCell = ax_task::sync::irq::IrqWaitCell::new();

/// Published after the presentation worker is spawned. `write_bytes` only
/// reads this atomic: probing `ax_display::has_display` from log paths would
/// acquire the sleepable GPU control lock in arbitrary contexts.
static READY: AtomicBool = AtomicBool::new(false);

/// Mirrors console bytes into the boot framebuffer.
///
/// This never sleeps or takes the GPU control lock, so log and serial worker
/// paths may call it from any context. Bytes are appended under an IRQ-safe
/// spin lock and the actual render plus scanout commit is deferred to the
/// presentation worker. Output is dropped until the worker is ready or when
/// no boot framebuffer exists.
pub(crate) fn write_bytes(bytes: &[u8]) {
    if bytes.is_empty() || !READY.load(Ordering::Acquire) {
        return;
    }

    {
        let mut pending = PENDING.lock_irqsave();
        for &byte in bytes {
            // A full queue drops the tail: the console mirror must never
            // block its producer or reorder already-latched bytes.
            if pending.push(byte).is_err() {
                break;
            }
        }
    }
    PRESENT_SIGNAL.notify();
}

/// Starts the presentation worker after the scheduler is online.
///
/// Runs in task context after display probing, so it may query the display
/// state; the ready flag publishes the worker to the IRQ-safe producers only
/// after the spawn succeeded.
pub(crate) fn start() {
    if !ax_display::has_display() {
        return;
    }
    if let Err(error) = crate::thread::builder(String::from("fb-console"))
        .stack_size(crate::thread::default_task_stack_size())
        .spawn(move || present_loop())
    {
        warn!("failed to start framebuffer console worker: {error:?}");
        return;
    }
    READY.store(true, Ordering::Release);
}

/// Fixed-owner presentation loop; the only renderer-state owner.
fn present_loop() -> ! {
    use ax_task::sync::irq::IrqWorkerWaiter;

    let current = ax_task::thread::current::current_thread_handle()
        .unwrap_or_else(|error| panic!("framebuffer console has no scheduler thread: {error}"));
    let waiter = IrqWorkerWaiter::new(current.wake_handle());
    let mut renderer: Option<Renderer> = None;
    loop {
        if let Err(error) = waiter.wait(&PRESENT_SIGNAL) {
            panic!("framebuffer console worker failed to wait: {error:?}");
        }
        // Coalesce one burst of console bytes into a single render and
        // damage commit instead of repainting the screen per character.
        crate::task::thread::current::sleep(FLUSH_DEBOUNCE);

        let bytes = {
            let mut pending = PENDING.lock_irqsave();
            if pending.is_empty() {
                continue;
            }
            core::mem::take(&mut *pending)
        };
        match render_pass(&mut renderer, &bytes) {
            Ok(()) => {
                // The flush re-verifies that the boot scanout is still the
                // active output before committing the damage.
                let _ = ax_display::framebuffer_flush();
            }
            Err(_) => {
                // No mappable boot framebuffer (device gone or never probed):
                // drop the bytes; serial output stays authoritative.
                renderer = None;
            }
        }
    }
}

/// Renders one byte batch into the character grid and copies rasterized dirty
/// character rows to the boot framebuffer through the safe mapping path.
fn render_pass(renderer: &mut Option<Renderer>, bytes: &[u8]) -> ax_display::DisplayResult {
    let info = ax_display::framebuffer_info()?;
    let geometry = Geometry::new(&info).ok_or(ax_display::DisplayError::Unsupported)?;

    let stale = !renderer
        .as_ref()
        .is_some_and(|state| state.geometry.matches(&geometry));
    if stale {
        let mapping = ax_display::framebuffer_mapping()?;
        *renderer = Some(Renderer {
            geometry,
            console: ConsoleState::new(&geometry),
            initialized: false,
            row_buffer: renderer::new_row_buffer(&geometry),
            mapping,
        });
    }
    let state = renderer.as_mut().expect("renderer initialized above");
    debug_assert_eq!(state.row_buffer.len(), geometry.row_band_bytes());

    let mut dirty = DirtyRows::empty();
    if !state.initialized {
        state.initialized = true;
        dirty.mark(0, geometry.text_height);
    }
    for &byte in bytes {
        renderer::process_byte(&mut state.console, &geometry, byte, &mut dirty);
    }

    if dirty.is_empty() {
        return Ok(());
    }
    let band_bytes = geometry.row_band_bytes();
    let first_row = dirty.start / renderer::CHARACTER_HEIGHT;
    let last_row = (dirty.end / renderer::CHARACTER_HEIGHT).min(state.console.rows);
    for character_row in first_row..last_row {
        renderer::rasterize_row(
            &state.console,
            &geometry,
            character_row,
            &mut state.row_buffer,
        );
        // Safe bulk copy under the GPU control lock: volatile stores tolerate
        // concurrent userspace `/dev/fb0` mmap writes instead of demanding an
        // exclusive alias that a live mmap would violate.
        state
            .mapping
            .write_at(&state.row_buffer, character_row * band_bytes)?;
    }
    Ok(())
}

/// Worker-owned renderer state.
struct Renderer {
    geometry: Geometry,
    console: ConsoleState,
    /// Set once the console presented its initial blank text area.
    initialized: bool,
    /// Reusable pixel buffer for rasterizing one character row band.
    row_buffer: alloc::vec::Vec<u8>,
    /// Retained boot framebuffer mapping; dirty rows are copied through
    /// [`MappableBacking::write_at`].
    mapping: Arc<MappableBacking>,
}

#[cfg(test)]
mod tests;
