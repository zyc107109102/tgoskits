use alloc::{vec, vec::Vec};

use renderer::{BACKGROUND_COLOR, CHARACTER_HEIGHT, CHARACTER_WIDTH};

use super::*;

/// Pixel rows of the 1080p test scanout, including the 8-row bottom margin
/// below the 16-pixel-aligned text area.
const FRAME_HEIGHT: usize = 1080;

/// Builds a 1920x1080 x8r8g8b8 simple-framebuffer geometry.
fn geometry_1920x1080() -> Geometry {
    Geometry {
        width: 1920,
        stride: 1920 * 4,
        text_height: 1080 / CHARACTER_HEIGHT * CHARACTER_HEIGHT,
    }
}

fn new_framebuffer(geometry: &Geometry) -> Vec<u8> {
    // The full scanout, including the bottom margin below the text area.
    vec![0; FRAME_HEIGHT * geometry.stride]
}

fn feed(console: &mut ConsoleState, geometry: &Geometry, bytes: &[u8], dirty: &mut DirtyRows) {
    for &byte in bytes {
        renderer::process_byte(console, geometry, byte, dirty);
    }
}

/// Rasterizes dirty character rows into the frame, mirroring the worker's
/// row-buffer rasterization and `MappableBacking::write_at` row copies.
fn render_dirty(console: &ConsoleState, geometry: &Geometry, frame: &mut [u8], dirty: &DirtyRows) {
    if dirty.is_empty() {
        return;
    }
    let band = geometry.row_band_bytes();
    let first_row = dirty.start / CHARACTER_HEIGHT;
    let last_row = (dirty.end / CHARACTER_HEIGHT).min(console.rows);
    let mut row_buffer = renderer::new_row_buffer(geometry);
    for character_row in first_row..last_row {
        renderer::rasterize_row(console, geometry, character_row, &mut row_buffer);
        let offset = character_row * band;
        frame[offset..offset + band].copy_from_slice(&row_buffer);
    }
}

fn pixel(frame: &[u8], geometry: &Geometry, x: usize, y: usize) -> u32 {
    let offset = y * geometry.stride + x * core::mem::size_of::<u32>();
    let bytes: [u8; 4] = frame[offset..offset + 4].try_into().unwrap();
    u32::from_ne_bytes(bytes)
}

fn set_pixel(frame: &mut [u8], geometry: &Geometry, x: usize, y: usize, value: u32) {
    let offset = y * geometry.stride + x * core::mem::size_of::<u32>();
    frame[offset..offset + 4].copy_from_slice(&value.to_ne_bytes());
}

fn fill_frame(frame: &mut [u8], value: u32) {
    let bytes = value.to_ne_bytes();
    for pixel in frame.chunks_exact_mut(core::mem::size_of::<u32>()) {
        pixel.copy_from_slice(&bytes);
    }
}

fn has_glyph(frame: &[u8], geometry: &Geometry, x: usize, y: usize) -> bool {
    (y..y + CHARACTER_HEIGHT)
        .any(|row| (x..x + CHARACTER_WIDTH).any(|column| pixel(frame, geometry, column, row) != 0))
}

fn cell(console: &ConsoleState, column: usize, row: usize) -> u8 {
    console.cells[row * console.columns + column]
}

#[test]
fn console_geometry_matches_1920x1080_simple_framebuffer() {
    let geometry = geometry_1920x1080();
    assert_eq!(geometry.width / CHARACTER_WIDTH, 240);
    assert_eq!(geometry.text_height / CHARACTER_HEIGHT, 67);
    assert_eq!(geometry.text_height, 1072);
    assert_eq!(FRAME_HEIGHT - geometry.text_height, 8);
}

#[test]
fn backspace_moves_cursor_and_erase_clears_text() {
    let geometry = geometry_1920x1080();
    let mut frame = new_framebuffer(&geometry);
    let mut console = ConsoleState::new(&geometry);
    console.cursor_y = 16;
    let mut dirty = DirtyRows::empty();
    feed(&mut console, &geometry, b"asasd", &mut dirty);
    render_dirty(&console, &geometry, &mut frame, &dirty);
    let before = frame.clone();
    assert_eq!((console.cursor_x, console.cursor_y), (40, 16));

    dirty = DirtyRows::empty();
    feed(&mut console, &geometry, &[0x08], &mut dirty);
    assert_eq!((console.cursor_x, console.cursor_y), (32, 16));
    assert!(dirty.is_empty());
    render_dirty(&console, &geometry, &mut frame, &dirty);
    assert!(frame == before);

    dirty = DirtyRows::empty();
    feed(&mut console, &geometry, b"\x1b[J", &mut dirty);
    for _ in 0..4 {
        feed(&mut console, &geometry, &[0x08], &mut dirty);
        feed(&mut console, &geometry, b"\x1b[J", &mut dirty);
    }
    assert_eq!((console.cursor_x, console.cursor_y), (0, 16));
    assert_eq!((dirty.start, dirty.end), (16, geometry.text_height));
    assert!(console.cells.iter().all(|&value| value == b' '));
    render_dirty(&console, &geometry, &mut frame, &dirty);
    assert!(frame.iter().all(|&value| value == 0));

    dirty = DirtyRows::empty();
    feed(&mut console, &geometry, &[0x08], &mut dirty);
    assert_eq!(console.cursor_x, 0);
    assert!(dirty.is_empty());
}

#[test]
fn erase_variants_clear_from_cursor_to_their_boundaries() {
    const SENTINEL: u32 = 0x1234_5678;
    let geometry = geometry_1920x1080();
    let cursor_x = 40;
    let cursor_y = 16;
    let row_end = cursor_y + CHARACTER_HEIGHT;
    let mut frame = new_framebuffer(&geometry);
    let cases: &[(&[u8], usize)] = &[
        (b"\x1b[J", geometry.text_height),
        (b"\x1b[0J", geometry.text_height),
        (b"\x1b[K", row_end),
        (b"\x1b[0K", row_end),
    ];
    for &(sequence, end) in cases {
        fill_frame(&mut frame, SENTINEL);
        let mut console = ConsoleState::new(&geometry);
        console.cursor_y = 16;
        let mut dirty = DirtyRows::empty();
        feed(&mut console, &geometry, b"ABCDEFGH", &mut dirty);

        dirty = DirtyRows::empty();
        console.cursor_x = cursor_x;
        for &byte in sequence {
            feed(
                &mut console,
                &geometry,
                core::slice::from_ref(&byte),
                &mut dirty,
            );
        }

        assert_eq!((console.cursor_x, console.cursor_y), (cursor_x, cursor_y));
        assert_eq!((dirty.start, dirty.end), (cursor_y, end));
        // Characters left of the cursor survive; cells from the cursor to the
        // right edge of the row are cleared.
        for column in 0..console.columns {
            let expected = if column < 5 {
                b'A' + column as u8
            } else {
                b' '
            };
            assert_eq!(cell(&console, column, 1), expected);
        }
        // Rows after the cursor row are cleared for `[J` and left intact for `[K`.
        let cleared_below = end == geometry.text_height;
        if cleared_below {
            for row in 2..console.rows {
                assert!(
                    console.cells[row * console.columns..(row + 1) * console.columns]
                        .iter()
                        .all(|&value| value == b' ')
                );
            }
        }

        render_dirty(&console, &geometry, &mut frame, &dirty);
        // Characters left of the cursor still render glyphs.
        for column in 0..5 {
            assert!(has_glyph(
                &frame,
                &geometry,
                column * CHARACTER_WIDTH,
                cursor_y
            ));
        }
        // Columns from the cursor onward on the erased row are background.
        for x in cursor_x..geometry.width {
            for y in cursor_y..row_end {
                assert_eq!(pixel(&frame, &geometry, x, y), BACKGROUND_COLOR);
            }
        }
        // The row below is rendered blank only for `[J`; `[K` leaves it alone.
        if cleared_below {
            for y in row_end..geometry.text_height {
                assert_eq!(pixel(&frame, &geometry, 0, y), BACKGROUND_COLOR);
            }
        } else {
            for y in row_end..geometry.text_height {
                assert_eq!(pixel(&frame, &geometry, 0, y), SENTINEL);
            }
        }
        // Rows outside the text area keep their sentinels in every variant.
        for y in 0..cursor_y {
            assert_eq!(pixel(&frame, &geometry, 0, y), SENTINEL);
        }
        assert_eq!(pixel(&frame, &geometry, 0, geometry.text_height), SENTINEL);
        assert_eq!(pixel(&frame, &geometry, 1, FRAME_HEIGHT - 1), SENTINEL);
    }
}

#[test]
fn unsupported_csi_sequences_do_not_erase() {
    let geometry = geometry_1920x1080();
    let mut frame = new_framebuffer(&geometry);
    let mut console = ConsoleState::new(&geometry);
    console.cursor_x = 0;
    console.cursor_y = 16;
    let mut dirty = DirtyRows::empty();
    feed(&mut console, &geometry, b"X", &mut dirty);
    render_dirty(&console, &geometry, &mut frame, &dirty);
    console.cursor_x = 8;
    console.cursor_y = 16;

    let sequences: &[&[u8]] = &[
        b"\x1b[1J",
        b"\x1b[2J",
        b"\x1b[?J",
        b"\x1b[?0J",
        b"\x1b[0;0J",
        b"\x1b[1;0K",
        b"\x1b[0 J",
        b"\x1b[>0J",
        b"\x1b[?25l",
    ];
    for sequence in sequences {
        console.cursor_x = 8;
        console.cursor_y = 16;
        let mut dirty = DirtyRows::empty();
        for &byte in *sequence {
            feed(
                &mut console,
                &geometry,
                core::slice::from_ref(&byte),
                &mut dirty,
            );
        }
        assert_eq!((console.cursor_x, console.cursor_y), (8, 16));
        assert!(dirty.is_empty());
        assert_eq!(cell(&console, 0, 1), b'X');
        assert!(has_glyph(&frame, &geometry, 0, 16));
    }

    let mut dirty = DirtyRows::empty();
    feed(&mut console, &geometry, b"\x1b[0K", &mut dirty);
    assert_eq!((dirty.start, dirty.end), (16, 32));
    assert_eq!(cell(&console, 0, 1), b'X');
    render_dirty(&console, &geometry, &mut frame, &dirty);
    assert_eq!(pixel(&frame, &geometry, 16, 16), 0);
    assert!(has_glyph(&frame, &geometry, 0, 16));
}

#[test]
fn scroll_moves_text_area_and_keeps_bottom_margin() {
    let geometry = geometry_1920x1080();
    let mut frame = new_framebuffer(&geometry);
    let mut console = ConsoleState::new(&geometry);
    let mut dirty = DirtyRows::empty();

    console.cursor_x = 0;
    console.cursor_y = 1040;
    feed(&mut console, &geometry, b"P", &mut dirty);
    console.cursor_x = 0;
    console.cursor_y = 1056;
    feed(&mut console, &geometry, b"A", &mut dirty);
    console.cursor_x = 80;
    console.cursor_y = 1056;
    feed(&mut console, &geometry, b"Z", &mut dirty);
    render_dirty(&console, &geometry, &mut frame, &dirty);
    set_pixel(&mut frame, &geometry, 0, geometry.text_height, 0x1234_5678);
    set_pixel(&mut frame, &geometry, 1, FRAME_HEIGHT - 1, 0x8765_4321);

    dirty = DirtyRows::empty();
    feed(&mut console, &geometry, b"\n", &mut dirty);
    assert_eq!((console.cursor_x, console.cursor_y), (0, 1056));
    assert_eq!((dirty.start, dirty.end), (0, geometry.text_height));
    render_dirty(&console, &geometry, &mut frame, &dirty);
    assert!(has_glyph(&frame, &geometry, 0, 1024));
    assert!(has_glyph(&frame, &geometry, 0, 1040));
    assert!(has_glyph(&frame, &geometry, 80, 1040));
    assert!((1056..geometry.text_height).all(|row| {
        (0..geometry.width).all(|column| pixel(&frame, &geometry, column, row) == 0)
    }));
    assert_eq!(
        pixel(&frame, &geometry, 0, geometry.text_height),
        0x1234_5678
    );
    assert_eq!(pixel(&frame, &geometry, 1, FRAME_HEIGHT - 1), 0x8765_4321);

    console.cursor_x = 0;
    console.cursor_y = 1056;
    feed(&mut console, &geometry, b"B", &mut dirty);
    dirty = DirtyRows::empty();
    feed(&mut console, &geometry, b"\n", &mut dirty);
    assert_eq!((console.cursor_x, console.cursor_y), (0, 1056));
    assert_eq!((dirty.start, dirty.end), (0, geometry.text_height));
    render_dirty(&console, &geometry, &mut frame, &dirty);
    assert!(has_glyph(&frame, &geometry, 0, 1008));
    assert!(has_glyph(&frame, &geometry, 0, 1024));
    assert!(has_glyph(&frame, &geometry, 80, 1024));
    assert!(has_glyph(&frame, &geometry, 0, 1040));
    assert!((1056..geometry.text_height).all(|row| {
        (0..geometry.width).all(|column| pixel(&frame, &geometry, column, row) == 0)
    }));
    assert_eq!(
        pixel(&frame, &geometry, 0, geometry.text_height),
        0x1234_5678
    );
    assert_eq!(pixel(&frame, &geometry, 1, FRAME_HEIGHT - 1), 0x8765_4321);
}
