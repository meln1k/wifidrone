//! HDZero's OSD (the flight controller's characters from the VTX's data link) drawn over the picture, laid out as
//! the goggles lay it out (fpvDROID radio/osd_draw.cpp, after hdzero-goggle src/core/osd.c).
//!
//! The goggles draw a 50 × 18 grid at (20, 40) of a 1280 × 720 screen in 24 × 36 px glyphs (any other grid, 53 × 20,
//! centred). That screen is as tall as the picture but wider (16:9 against 4:3), so it is squeezed to the picture's
//! width and its rows stay where the goggles have them. The font is the goggles' Betaflight font (assets/BTFL_000.bmp:
//! 16 × 32 glyphs of 24 × 36, the second 256 its second page; grey 7f7f7f is transparent).

const GLYPH_W: usize = 24;
const GLYPH_H: usize = 36;
const GLYPHS_ACROSS: usize = 16;
const GLYPHS: usize = 512;

pub struct Font {
    /// GLYPHS × GLYPH_H × GLYPH_W pixels: 0 transparent, else 0xff000000 | B << 16 | G << 8 | R (RGBX byte order)
    px: Vec<u32>,
}

/// The OSD screen to draw: `cell(r, c)` is the character at row r, column c (+ 256 for the font's second page, 0 empty).
pub struct Grid<'a> {
    pub cols: usize,
    pub rows: usize,
    pub cell: &'a dyn Fn(usize, usize) -> u16,
}

impl Font {
    /// The goggles' font, built in.
    pub fn builtin() -> Font {
        Font::from_bmp(include_bytes!("../../../assets/BTFL_000.bmp"))
            .expect("the built-in OSD font")
    }

    /// A 24-bit BMP of at least 16 × 32 glyphs.
    pub fn from_bmp(bmp: &[u8]) -> Result<Font, String> {
        let u16_at = |o: usize| u16::from_le_bytes([bmp[o], bmp[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes(bmp[o..o + 4].try_into().unwrap());
        if bmp.len() < 54 || &bmp[..2] != b"BM" {
            return Err("not a BMP".into());
        }
        let data = u32_at(10) as usize;
        let w = u32_at(18) as i32;
        let h = u32_at(22) as i32;
        if u16_at(28) != 24 || u32_at(30) != 0 {
            return Err("the OSD font must be an uncompressed 24-bit BMP".into());
        }
        let (w, bottom_up, h) = (w as usize, h > 0, h.unsigned_abs() as usize);
        if w < GLYPHS_ACROSS * GLYPH_W || h < GLYPHS / GLYPHS_ACROSS * GLYPH_H {
            return Err(format!(
                "the OSD font is {w} x {h}: too small for 16 x 32 glyphs of 24 x 36"
            ));
        }
        let stride = (w * 3).div_ceil(4) * 4;
        if bmp.len() < data + stride * h {
            return Err("the OSD font's BMP is cut short".into());
        }
        let pixel = |x: usize, y: usize| {
            let row = if bottom_up { h - 1 - y } else { y };
            let o = data + row * stride + x * 3;
            (bmp[o], bmp[o + 1], bmp[o + 2]) // B, G, R
        };
        let mut px = vec![0u32; GLYPHS * GLYPH_H * GLYPH_W];
        for g in 0..GLYPHS {
            for y in 0..GLYPH_H {
                for x in 0..GLYPH_W {
                    let (b, gr, r) = pixel(
                        g % GLYPHS_ACROSS * GLYPH_W + x,
                        g / GLYPHS_ACROSS * GLYPH_H + y,
                    );
                    px[(g * GLYPH_H + y) * GLYPH_W + x] = if (r, gr, b) == (0x7f, 0x7f, 0x7f) {
                        0
                    } else {
                        0xff00_0000 | (b as u32) << 16 | (gr as u32) << 8 | r as u32
                    };
                }
            }
        }
        Ok(Font { px })
    }

    /// The screen in `grid` into a w × h picture of RGBX bytes. Only the glyphs' opaque pixels change.
    pub fn draw(&self, grid: &Grid, rgbx: &mut [u8], w: usize, h: usize) {
        if grid.cols == 0 || grid.rows == 0 || w == 0 || h == 0 {
            return;
        }
        let (sx, sy) = (w as f32 / 1280.0, h as f32 / 720.0);
        let ox = if grid.cols == 50 {
            20
        } else {
            640 - grid.cols as i32 * GLYPH_W as i32 / 2
        };
        let oy = if grid.rows == 18 {
            40
        } else {
            360 - grid.rows as i32 * GLYPH_H as i32 / 2
        };
        let col_x = |c: usize| ((ox + (c * GLYPH_W) as i32) as f32 * sx) as i32;
        let row_y = |r: usize| ((oy + (r * GLYPH_H) as i32) as f32 * sy) as i32;
        for r in 0..grid.rows {
            let (ya, yb) = (row_y(r).max(0), row_y(r + 1).min(h as i32));
            for c in 0..grid.cols {
                let v = (grid.cell)(r, c) as usize & (GLYPHS - 1);
                if v == 0 {
                    continue;
                }
                let glyph = &self.px[v * GLYPH_H * GLYPH_W..(v + 1) * GLYPH_H * GLYPH_W];
                let (x0, xa, xb) = (col_x(c), col_x(c).max(0), col_x(c + 1).min(w as i32));
                for y in ya..yb {
                    // a cell's pixel shows the glyph's pixel under its middle
                    let gy = (((y - row_y(r)) as f32 + 0.5) / sy) as usize;
                    let line = &glyph[gy.min(GLYPH_H - 1) * GLYPH_W..][..GLYPH_W];
                    for x in xa..xb {
                        let gx = (((x - x0) as f32 + 0.5) / sx) as usize;
                        let p = line[gx.min(GLYPH_W - 1)];
                        if p != 0 {
                            let o = (y as usize * w + x as usize) * 4;
                            rgbx[o..o + 4].copy_from_slice(&p.to_le_bytes());
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_character_is_drawn_where_the_goggles_put_it_and_nothing_else_changes() {
        let font = Font::builtin();
        let (w, h) = (960, 720);
        let mut pic = vec![7u8; w * h * 4];
        // 'A' at row 0, column 0 of the 50 x 18 grid: x from 20 * 0.75 = 15, y from 40
        let cell = |r: usize, c: usize| if r == 0 && c == 0 { b'A' as u16 } else { 0 };
        font.draw(
            &Grid {
                cols: 50,
                rows: 18,
                cell: &cell,
            },
            &mut pic,
            w,
            h,
        );
        let changed: Vec<(usize, usize)> = (0..w * h)
            .filter(|i| pic[i * 4..i * 4 + 4] != [7, 7, 7, 7])
            .map(|i| (i % w, i / w))
            .collect();
        assert!(!changed.is_empty(), "the glyph has opaque pixels");
        assert!(
            changed
                .iter()
                .all(|&(x, y)| (15..33).contains(&x) && (40..76).contains(&y)),
            "{:?}",
            changed[0]
        );
    }
}
