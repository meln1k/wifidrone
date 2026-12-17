//! The picture a transmitter sends, as its frame's stream of cells.

use super::*;

pub(super) const PR: usize = MAX_ROWS as usize;
pub(super) const PY: usize = MAX_W as usize / 8;
pub(super) const PC: usize = MAX_W as usize / 16;

/// A picture of any mode's size (its mode.rows x mode.w are used).
#[derive(Clone)]
pub struct Picture {
    /// Brightness 0..255 of each 8 x 8 block.
    pub y: Vec<[f32; PY]>,
    /// Colour differences -128..127 of each 16 x 8 block (R = Y + 1.402 Cr, G = Y - 0.344 Cb - 0.714 Cr,
    /// B = Y + 1.772 Cb, as decode_frame has them).
    pub cb: Vec<[f32; PC]>,
    pub cr: Vec<[f32; PC]>,
}

impl Default for Picture {
    fn default() -> Self {
        Picture {
            y: vec![[0.0; PY]; PR],
            cb: vec![[0.0; PC]; PR],
            cr: vec![[0.0; PC]; PR],
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Ycc {
    pub(super) y: f32,
    pub(super) cb: f32,
    pub(super) cr: f32,
}
pub(super) fn ycc(r: f32, g: f32, b: f32) -> Ycc {
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    Ycc {
        y,
        cb: (b - y) / 1.772,
        cr: (r - y) / 1.402,
    }
}

/// 75 % colour bars over the top two thirds, a grey ramp under them, and a white box that moves across the ramp a
/// block a frame (so a frozen picture shows). In 720p60 the bars are 60 rows of 8 and the box rows 70 to 77.
pub fn test_card(frame: i32, m: &Mode) -> Picture {
    const BARS: [[f32; 3]; 8] = [
        [191.0, 191.0, 191.0],
        [191.0, 191.0, 0.0],
        [0.0, 191.0, 191.0],
        [0.0, 191.0, 0.0],
        [191.0, 0.0, 191.0],
        [191.0, 0.0, 0.0],
        [0.0, 0.0, 191.0],
        [0.0, 0.0, 0.0],
    ];
    let mut p = Picture::default();
    let (w, bar_rows, box_row) = (m.w, m.rows * 2 / 3, m.rows * 7 / 9);
    let bx = (frame * 16) % (w - 64); // the box's left edge, px (on a colour block's edge)
    for r in 0..m.rows {
        let mut x = 0;
        while x < w {
            let c = if r < bar_rows {
                let rgb = BARS[7.min((x + 4) / (w / 8)) as usize];
                ycc(rgb[0], rgb[1], rgb[2])
            } else {
                let in_box = r >= box_row && r < box_row + 8 && x >= bx && x < bx + 64;
                Ycc {
                    y: if in_box {
                        235.0
                    } else {
                        16.0 + 220.0 * x as f32 / (w - 8) as f32
                    },
                    cb: 0.0,
                    cr: 0.0,
                }
            };
            p.y[r as usize][(x / 8) as usize] = c.y;
            if x % 16 == 0 {
                // the colour of a 16 px block: its two halves' mean (a bar's edge falls inside some)
                let c2 = if r < bar_rows {
                    let rgb = BARS[7.min((x + 12) / (w / 8)) as usize];
                    ycc(rgb[0], rgb[1], rgb[2])
                } else {
                    c
                };
                p.cb[r as usize][(x / 16) as usize] = (c.cb + c2.cb) / 2.0;
                p.cr[r as usize][(x / 16) as usize] = (c.cr + c2.cr) / 2.0;
            }
            x += 8;
        }
    }
    p
}

pub(super) fn put(bits: &mut [u8], at: usize, width: usize, v: u32) {
    for i in 0..width {
        bits[at + i] = ((v >> (width - 1 - i)) & 1) as u8;
    }
}
/// A luma block's stream bits (92, the most a mode's block has): code 40 (an 8-bit mean, ripples 0 bits wide),
/// nothing in the groups, the mean's sign and size. Its value in the picture: 128 +- size x 2/3.
pub(super) fn luma_bits(y: f32, bits: &mut [u8; 92]) {
    bits.fill(0);
    put(bits, 0, 6, 40);
    bits[21] = (y < 128.0) as u8;
    put(
        bits,
        25,
        8,
        ((y - 128.0).abs() as f64 * 1.5).round().clamp(0.0, 255.0) as u32,
    );
}
/// A chroma block's 40: code 22, the mean's sign and size, each step 256 x 127 / 1920 / 8.
pub(super) fn chroma_bits(c: f32, bits: &mut [u8; 40]) {
    bits.fill(0);
    put(bits, 0, 5, 22);
    bits[10] = (c < 0.0) as u8;
    put(
        bits,
        14,
        6,
        (c.abs() as f64 / (256.0 * 127.0 / 1920.0 / 8.0))
            .round()
            .clamp(0.0, 63.0) as u32,
    );
}
/// A block of n cells from its stream bits: cell c = sign bits 2c, 2c + 1 and inner/outer bits 2n + 2c, 2n + 2c + 1.
pub(super) fn put_block(bits: &[u8], n: usize, to: &mut [u8]) {
    for c in 0..n {
        to[c] = bits[2 * c]
            | bits[2 * c + 1] << 1
            | bits[2 * n + 2 * c] << 2
            | bits[2 * n + 2 * c + 1] << 3;
    }
}

/// The picture as its frame's stream of cells (m.stream(), 4 bits each), as the decoder's block parse reads them.
pub fn encode(p: &Picture, m: &Mode, cells: &mut Vec<u8>) {
    cells.clear();
    cells.resize(m.stream(), 0);
    let (luma, chroma, uc) = (
        m.unit.luma() as usize,
        m.unit.chroma() as usize,
        m.unit.cells() as usize,
    );
    let mut lb = [0u8; 92];
    let mut cb = [0u8; 40];
    for r in 0..m.rows as usize {
        for u in 0..m.units as usize {
            let unit = &mut cells[(r * m.units as usize + u) * uc..][..uc];
            for j in 0..2 {
                luma_bits(p.y[r][2 * u + j], &mut lb);
                put_block(&lb, luma, &mut unit[luma * j..]);
            }
            for h in 0..2 {
                chroma_bits(if h == 1 { p.cr[r][u] } else { p.cb[r][u] }, &mut cb);
                put_block(&cb, chroma, &mut unit[2 * luma + chroma * h..]);
            }
        }
    }
}
