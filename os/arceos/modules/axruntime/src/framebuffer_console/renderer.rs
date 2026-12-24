//! Character rendering for the framebuffer text console.
//!
//! All geometry and the pixel format come from [`ax_display::framebuffer_info`].
//! The console state machine edits a byte-per-cell character grid; the
//! presentation worker rasterizes dirty character rows through one reusable
//! row buffer and copies each row to the boot framebuffer through the safe
//! `MappableBacking::write_at` path, which tolerates concurrent userspace
//! `/dev/fb0` mmap writers instead of violating an exclusive-alias contract.
//! The damage flush re-verifies the active scanout before every commit, so a
//! console render that raced a KMS mode switch is never re-presented over the
//! new content.

use alloc::{vec, vec::Vec};

use super::font::FONT;

pub(super) const CHARACTER_WIDTH: usize = 8;
pub(super) const CHARACTER_HEIGHT: usize = 16;
pub(super) const TEXT_COLOR: u32 = 0x00c0c0c0;
pub(super) const BACKGROUND_COLOR: u32 = 0;

const BLANK_CELL: u8 = b' ';

/// Console geometry derived from the display framebuffer description.
///
/// The stride may exceed `width * 4`; every row address must use it.
#[derive(Clone, Copy)]
pub(super) struct Geometry {
    pub(super) width: usize,
    pub(super) stride: usize,
    /// Largest glyph-aligned multiple of the glyph height that fits a frame.
    pub(super) text_height: usize,
}

impl Geometry {
    /// Derives console constants from display info; rejects formats and
    /// geometry the shared u32 pixel writer cannot render.
    pub(super) fn new(info: &ax_display::DisplayInfo) -> Option<Self> {
        if info.format.bytes_per_pixel() != core::mem::size_of::<u32>() {
            return None;
        }
        if info.width < CHARACTER_WIDTH as u32 || info.height < CHARACTER_HEIGHT as u32 {
            return None;
        }
        let width = info.width as usize;
        if info.stride < width * core::mem::size_of::<u32>() {
            return None;
        }
        let required = info.stride.checked_mul(info.height as usize)?;
        if info.fb_size < required {
            return None;
        }
        Some(Self {
            width,
            stride: info.stride,
            text_height: info.height as usize / CHARACTER_HEIGHT * CHARACTER_HEIGHT,
        })
    }

    /// Whether both geometries describe the same renderable layout.
    pub(super) fn matches(&self, other: &Self) -> bool {
        self.width == other.width
            && self.stride == other.stride
            && self.text_height == other.text_height
    }

    const fn columns(&self) -> usize {
        self.width / CHARACTER_WIDTH
    }

    /// Pixel width covered by the full character grid; for widths that are not
    /// a multiple of the glyph width this is the last complete cell boundary.
    const fn pixel_width(&self) -> usize {
        self.columns() * CHARACTER_WIDTH
    }

    const fn rows(&self) -> usize {
        self.text_height / CHARACTER_HEIGHT
    }

    /// Byte length of one rasterized character row band.
    pub(super) const fn row_band_bytes(&self) -> usize {
        CHARACTER_HEIGHT * self.stride
    }
}

#[derive(Clone)]
pub(super) struct ConsoleState {
    /// Byte-per-cell character grid, row-major.
    pub(super) cells: Vec<u8>,
    pub(super) columns: usize,
    pub(super) rows: usize,
    pub(super) cursor_x: usize,
    pub(super) cursor_y: usize,
    pub(super) escape: EscapeState,
}

impl ConsoleState {
    pub(super) fn new(geometry: &Geometry) -> Self {
        let columns = geometry.columns();
        let rows = geometry.rows();
        Self {
            cells: vec![BLANK_CELL; columns * rows],
            columns,
            rows,
            cursor_x: 0,
            cursor_y: 0,
            escape: EscapeState::Normal,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum EscapeState {
    Normal,
    Escape,
    Csi { zero_or_default: bool },
}

#[derive(Clone, Copy)]
pub(super) struct DirtyRows {
    pub(super) start: usize,
    pub(super) end: usize,
}

impl DirtyRows {
    pub(super) const fn empty() -> Self {
        Self {
            start: usize::MAX,
            end: 0,
        }
    }

    pub(super) fn mark(&mut self, start: usize, end: usize) {
        self.start = self.start.min(start);
        self.end = self.end.max(end);
    }

    pub(super) fn is_empty(&self) -> bool {
        self.start >= self.end
    }
}

/// Processes one console byte, editing the character grid.
///
/// Damage rows are recorded in pixel rows of the framebuffer. The byte feed
/// never touches pixel memory; the presentation worker rasterizes the damaged
/// character rows through its row buffer.
pub(super) fn process_byte(
    console: &mut ConsoleState,
    geometry: &Geometry,
    byte: u8,
    dirty: &mut DirtyRows,
) {
    match console.escape {
        EscapeState::Escape => {
            console.escape = if byte == b'[' {
                EscapeState::Csi {
                    zero_or_default: true,
                }
            } else {
                EscapeState::Normal
            };
            return;
        }
        EscapeState::Csi { zero_or_default } => {
            if (0x40..=0x7e).contains(&byte) {
                console.escape = EscapeState::Normal;
                if zero_or_default {
                    match byte {
                        b'J' => erase_display(console, geometry, dirty),
                        b'K' => erase_line(console, geometry, dirty),
                        _ => {}
                    }
                }
            } else if byte != b'0' {
                // Ignore nonzero, private and compound parameters until the
                // final byte.
                console.escape = EscapeState::Csi {
                    zero_or_default: false,
                };
            }
            return;
        }
        EscapeState::Normal if byte == 0x1b => {
            console.escape = EscapeState::Escape;
            return;
        }
        EscapeState::Normal => {}
    }

    match byte {
        b'\r' => console.cursor_x = 0,
        b'\n' => new_line(console, geometry, dirty),
        b'\t' => {
            for _ in 0..4 {
                draw_character(console, geometry, b' ', dirty);
            }
        }
        0x08 => console.cursor_x = console.cursor_x.saturating_sub(CHARACTER_WIDTH),
        0x20..=0x7e => draw_character(console, geometry, byte, dirty),
        _ => draw_character(console, geometry, b'?', dirty),
    }
}

fn cell_index(console: &ConsoleState, x: usize, y: usize) -> Option<usize> {
    let column = x / CHARACTER_WIDTH;
    let row = y / CHARACTER_HEIGHT;
    (column < console.columns && row < console.rows).then(|| row * console.columns + column)
}

fn draw_character(
    console: &mut ConsoleState,
    geometry: &Geometry,
    byte: u8,
    dirty: &mut DirtyRows,
) {
    ensure_line(console, geometry, dirty);
    if let Some(index) = cell_index(console, console.cursor_x, console.cursor_y) {
        console.cells[index] = byte;
    }
    dirty.mark(console.cursor_y, console.cursor_y + CHARACTER_HEIGHT);

    console.cursor_x += CHARACTER_WIDTH;
    if console.cursor_x >= geometry.pixel_width() {
        new_line(console, geometry, dirty);
    }
}

fn erase_line(console: &mut ConsoleState, geometry: &Geometry, dirty: &mut DirtyRows) {
    let row_end = (console.cursor_y + CHARACTER_HEIGHT).min(geometry.text_height);
    if let Some(row) = console
        .cursor_y
        .checked_div(CHARACTER_HEIGHT)
        .filter(|row| *row < console.rows)
    {
        let start_column = (console.cursor_x / CHARACTER_WIDTH).min(console.columns);
        let row_start = row * console.columns;
        console.cells[row_start + start_column..row_start + console.columns].fill(BLANK_CELL);
    }
    dirty.mark(console.cursor_y, row_end);
}

fn erase_display(console: &mut ConsoleState, geometry: &Geometry, dirty: &mut DirtyRows) {
    erase_line(console, geometry, dirty);
    if let Some(row) = console.cursor_y.checked_div(CHARACTER_HEIGHT) {
        let first_row = (row + 1).min(console.rows);
        console.cells[first_row * console.columns..].fill(BLANK_CELL);
    }
    dirty.mark(console.cursor_y, geometry.text_height);
}

fn ensure_line(console: &mut ConsoleState, geometry: &Geometry, dirty: &mut DirtyRows) {
    if console.cursor_y + CHARACTER_HEIGHT > geometry.text_height {
        scroll(console, geometry, dirty);
    }
}

fn new_line(console: &mut ConsoleState, geometry: &Geometry, dirty: &mut DirtyRows) {
    console.cursor_x = 0;
    console.cursor_y += CHARACTER_HEIGHT;
    ensure_line(console, geometry, dirty);
}

fn scroll(console: &mut ConsoleState, geometry: &Geometry, dirty: &mut DirtyRows) {
    let columns = console.columns;
    if columns > 0 && console.rows > 0 {
        // Shift every character row up by one, overlapping safely.
        console.cells.copy_within(columns.., 0);
        let last_row_start = (console.rows - 1) * columns;
        console.cells[last_row_start..].fill(BLANK_CELL);
    }
    console.cursor_y = geometry.text_height - CHARACTER_HEIGHT;
    dirty.mark(0, geometry.text_height);
}

/// Rasterizes one character row band into `row_buffer`.
///
/// `row_buffer` must be [`Geometry::row_band_bytes`] long; every pixel of the
/// full `width` is written so the caller can copy the band as-is.
pub(super) fn rasterize_row(
    console: &ConsoleState,
    geometry: &Geometry,
    character_row: usize,
    row_buffer: &mut [u8],
) {
    let band_bytes = geometry.row_band_bytes();
    let width_bytes = geometry.width * core::mem::size_of::<u32>();
    let background = BACKGROUND_COLOR.to_ne_bytes();
    let text = TEXT_COLOR.to_ne_bytes();
    let band = &mut row_buffer[..band_bytes];

    for pixel_row in 0..CHARACTER_HEIGHT {
        let line =
            &mut band[pixel_row * geometry.stride..pixel_row * geometry.stride + width_bytes];
        for pixel in line.as_chunks_mut::<4>().0 {
            *pixel = background;
        }
        let row_start = character_row * console.columns;
        for column in 0..console.columns {
            let cell = console.cells[row_start + column];
            let glyph = FONT[(cell.clamp(0x20, 0x7e) - 0x20) as usize];
            let bits = glyph[pixel_row];
            if bits == 0 {
                continue;
            }
            for bit in 0..CHARACTER_WIDTH {
                if bits & (1 << (7 - bit)) != 0 {
                    let offset = (column * CHARACTER_WIDTH + bit) * core::mem::size_of::<u32>();
                    line[offset..offset + 4].copy_from_slice(&text);
                }
            }
        }
    }
}

/// Allocates the reusable row buffer for rasterizing one character row band.
pub(super) fn new_row_buffer(geometry: &Geometry) -> Vec<u8> {
    vec![0; geometry.row_band_bytes()]
}
