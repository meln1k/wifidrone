//! Block decoder: picture stream (one byte per cell) -> DCT coefficients -> RGBX. Port of kepyur's spike/thumb.py as
//! fpvDROID's native/dsp/hdz/blocks.cpp has it, with the values the goggles give a block's bits (found against a
//! goggles' DVR: a group's step goes by how many of the block's bits come before it; a size of 0 keeps its sign's
//! side; bits past the block's end read 0), the colour evaluated at each pixel's place, and blocks received badly
//! hidden (`Hide`).
//!
//! Every float is worked out in the order fpvDROID's x86-64 build works it out (its vector code's lanes), so the
//! pictures are that build's.

use crate::doubt::{CELL_BITS, LEVEL_DOUBT, LEVEL_DOUBT_CARRIER, SIGN_DOUBT, SIGN_DOUBT_CARRIER};
use crate::f4::F4;
use crate::frontend::Profile;
use crate::mode::{Mode, Unit, MAX_ROWS, MAX_W};
use crate::tables::{Lw, CDC_STEP, CFIELD, DC_STEP, LUMA_TAB, ZIGZAG};
use std::sync::OnceLock;
use std::time::Instant;

mod bits;
mod colour;
mod hide;
mod idct;
mod parse;

use bits::*;
use colour::*;
use hide::*;
use idct::*;
use parse::*;

pub use hide::{
    Hide, HideState, HIDE_AGREE, HIDE_COLOUR, HIDE_COLOUR_FRAMES, HIDE_FRAMES, HIDE_LIMIT,
    HIDE_NOTHING, MAX_UNITS, MAX_UNIT_CELLS,
};

// ---- rows ----

struct UnitParse {
    luma: [f32; 2],
    colour: [f32; 2],
    cv: [[i32; 16]; 2],
}

type Lines<const W: usize> = [[f32; W]; 8];

/// A unit's blocks as they came, to its picture row's lines at column `col`; with D, each block's damage.
#[inline(always)]
fn unit_of<const LC: usize, const CC: usize, const W: usize, D: Dmg>(
    unit: &[u8],
    y: &mut Lines<W>,
    cb: &mut Lines<W>,
    cr: &mut Lines<W>,
    col: usize,
    p: &mut UnitParse,
    t: &Dct,
) {
    let mut coef = [0i32; 32];
    for j in 0..2 {
        let lu = &unit[LC * j..];
        let ch = &unit[2 * LC + CC * j..];
        let mut dl = D::of::<LC>(lu);
        let mut dc = D::of::<CC>(ch);
        luma(&block_bits::<LC>(lu, ident), &mut coef, &mut dl);
        idct::<8, 32, 7, 6, W>(&coef, LUMA_SCALE, y, col + 8 * j, t);
        chroma(&block_bits::<CC>(ch, ident), &mut p.cv[j], &mut dc);
        idct::<16, 16, 5, 4, W>(
            &p.cv[j],
            CHROMA_SCALE,
            if j == 1 { &mut *cr } else { &mut *cb },
            col,
            t,
        );
        p.luma[j] = dl.levels(LUMA_SCALE / 8.0, &LUMA_HEADER);
        p.colour[j] = dc.levels(CHROMA_SCALE / 8.0, &CHROMA_HEADER);
    }
}

/// What is kept of unit n (Hide), its blocks as they came already in y, cb, cr.
#[allow(clippy::too_many_arguments)]
fn keep<const LC: usize, const CC: usize, const W: usize>(
    unit: &[u8],
    hide: &mut Hide,
    n: usize,
    p: &UnitParse,
    d: Doubts,
    y: &mut Lines<W>,
    cb: &mut Lines<W>,
    cr: &mut Lines<W>,
    col: usize,
    t: &Dct,
) {
    let u = 2 * (LC + CC);
    let (limit, colour_limit) = (hide.limit, hide.colour);
    let age = &mut hide.age[4 * n..4 * n + 4];
    let was = &mut hide.shown[u * n..u * n + u];
    // a colour block's own damage, with its carriers' doubts where they give it more
    let mut own = p.colour;
    if d.carrier != 0 {
        for (j, o) in own.iter_mut().enumerate() {
            let ch = &unit[2 * LC + CC * j..];
            if doubts_of(ch, CC).carrier == 0 {
                continue;
            }
            let mut cv = [0i32; 16];
            let mut dw = Damage::of_carrier::<CC>(ch);
            chroma(&block_bits::<CC>(ch, ident), &mut cv, &mut dw);
            *o = dw.levels(CHROMA_SCALE / 8.0, &CHROMA_HEADER);
        }
    }
    let colour = p.colour[0] + p.colour[1];
    let whole = [p.luma[0] + colour > limit, p.luma[1] + colour > limit];
    let any = whole[0] || whole[1];
    if !(any || own[0] > colour_limit || own[1] > colour_limit) {
        // nothing: shown as it came, and remembered
        was.copy_from_slice(&unit[..u]);
        age.fill(0);
        return;
    }
    for j in 0..2 {
        let (lo, co) = (LC * j, 2 * LC + CC * j);
        let keep_l = whole[j] && age[j] < HIDE_FRAMES;
        let mut keep_c = (any || own[j] > colour_limit) && age[2 + j] < HIDE_COLOUR_FRAMES;
        let mut shown_c = [0i32; 16];
        if keep_c {
            // ... unless it is as the one shown, or as the one that came before it: then it is right
            let came = &mut hide.came[u * n + co..u * n + co + CC];
            keep_c = !same_bits(&unit[co..], &was[co..], CC);
            if keep_c {
                chroma(
                    &block_bits::<CC>(&was[co..], ident),
                    &mut shown_c,
                    &mut NoDamage,
                );
                keep_c = apart(&p.cv[j], &shown_c) > HIDE_AGREE;
            }
            if keep_c && age[2 + j] > 0 {
                keep_c = !same_bits(&unit[co..], came, CC);
                if keep_c {
                    let mut other = [0i32; 16];
                    chroma(&block_bits::<CC>(came, ident), &mut other, &mut NoDamage);
                    keep_c = apart(&p.cv[j], &other) > HIDE_AGREE;
                }
            }
            if keep_c {
                came.copy_from_slice(&unit[co..co + CC]);
            }
        }
        age[j] = if keep_l { age[j] + 1 } else { 0 };
        age[2 + j] = if keep_c { age[2 + j] + 1 } else { 0 };
        if !keep_l {
            was[lo..lo + LC].copy_from_slice(&unit[lo..lo + LC]);
        } else if !same_bits(&unit[lo..], &was[lo..], LC) {
            let mut coef = [0i32; 32];
            luma(
                &block_bits::<LC>(&was[lo..], ident),
                &mut coef,
                &mut NoDamage,
            );
            idct::<8, 32, 7, 6, W>(&coef, LUMA_SCALE, y, col + 8 * j, t);
        }
        if keep_c {
            idct::<16, 16, 5, 4, W>(
                &shown_c,
                CHROMA_SCALE,
                if j == 1 { &mut *cr } else { &mut *cb },
                col,
                t,
            );
        } else {
            was[co..co + CC].copy_from_slice(&unit[co..co + CC]);
        }
    }
}

/// decode_rows for one kind of unit (LC, CC cells a block; W the widest picture of its modes), with a Hide or without.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn rows_of<const LC: usize, const CC: usize, const W: usize, const HIDE: bool>(
    mode: &Mode,
    cells: &[u8],
    rgbx: &mut [u8],
    row0: usize,
    row1: usize,
    mut prof: Option<&mut Profile>,
    mut hide: Option<&mut Hide>,
) {
    let u_cells = 2 * (LC + CC);
    let n_cells = cells.len().min(mode.stream());
    let (units, w) = (mode.units as usize, mode.w as usize);
    let t = dct();
    let mut pad = [0u8; MAX_UNIT_CELLS];
    // one picture row of 8 lines; the colour at the luma's width
    let mut y: Box<Lines<W>> = Box::new([[0.0; W]; 8]);
    let mut cb: Box<Lines<W>> = Box::new([[0.0; W]; 8]);
    let mut cr: Box<Lines<W>> = Box::new([[0.0; W]; 8]);
    for r in row0..row1 {
        let t0 = prof.is_some().then(Instant::now);
        for u in 0..units {
            let at = (r * units + u) * u_cells;
            let unit: &[u8] = if at + u_cells > n_cells {
                // the stream ends inside or before this unit (with a Hide: cells that never came, doubted most)
                let fillv = if HIDE {
                    SIGN_DOUBT | LEVEL_DOUBT | SIGN_DOUBT_CARRIER | LEVEL_DOUBT_CARRIER
                } else {
                    0
                };
                pad[..u_cells].fill(fillv);
                if at < n_cells {
                    pad[..n_cells - at].copy_from_slice(&cells[at..n_cells]);
                }
                &pad[..u_cells]
            } else {
                &cells[at..at + u_cells]
            };
            let col = u * 16;
            let mut p = UnitParse {
                luma: [0.0; 2],
                colour: [0.0; 2],
                cv: [[0; 16]; 2],
            };
            if !HIDE {
                unit_of::<LC, CC, W, NoDamage>(unit, &mut y, &mut cb, &mut cr, col, &mut p, t);
            } else {
                // (the damage is counted where a cell of the unit is doubted: on a clean signal, nowhere)
                let d = doubts_of(unit, u_cells);
                if d.any != 0 {
                    unit_of::<LC, CC, W, Damage>(unit, &mut y, &mut cb, &mut cr, col, &mut p, t);
                } else {
                    unit_of::<LC, CC, W, NoDamage>(unit, &mut y, &mut cb, &mut cr, col, &mut p, t);
                }
                let h = hide.as_deref_mut().unwrap();
                keep::<LC, CC, W>(
                    unit,
                    h,
                    (r - row0) * units + u,
                    &p,
                    d,
                    &mut y,
                    &mut cb,
                    &mut cr,
                    col,
                    t,
                );
            }
        }
        let t1 = prof.is_some().then(Instant::now);
        let line = w * 4;
        for i in 0..8 {
            let o = ((r - row0) * 8 + i) * line;
            colour_line(&y[i], &cb[i], &cr[i], &mut rgbx[o..o + line], w);
        }
        if let (Some(p), Some(t0), Some(t1)) = (prof.as_deref_mut(), t0, t1) {
            p.blocks += (t1 - t0).as_secs_f64();
            p.colour += t1.elapsed().as_secs_f64();
        }
    }
}

/// One frame's picture stream (`cells`, sending order) in units of mode.unit.cells() cells -> mode.w x mode.h x 4 bytes
/// R, G, B, 255. Cells past the stream's end decode as zero bits. prof: seconds in the blocks and in the colour added
/// to it. hide: blocks received badly shown as they were last shown.
pub fn decode_frame(
    mode: &Mode,
    cells: &[u8],
    rgbx: &mut [u8],
    prof: Option<&mut Profile>,
    hide: Option<&mut Hide>,
) {
    decode_rows(mode, cells, rgbx, 0, mode.rows, prof, hide);
}

/// The same for picture rows row0 <= r < row1 only (8 lines each). `cells` begins at row 0 (as the frame's stream
/// does); `rgbx` and `hide` begin at row0: row r's lines go to rgbx[(r - row0) x 8 lines]. Rows do not depend on each
/// other, so threads may decode different rows of one frame at once (each with its part of the picture and of the
/// Hide: `Hide::split_at_row`, `Hide::into_rows`).
pub fn decode_rows(
    mode: &Mode,
    cells: &[u8],
    rgbx: &mut [u8],
    row0: i32,
    row1: i32,
    prof: Option<&mut Profile>,
    hide: Option<&mut Hide>,
) {
    let (r0, r1) = (row0 as usize, row1 as usize);
    macro_rules! go {
        ($lc:literal, $cc:literal, $w:literal) => {
            if hide.is_some() {
                rows_of::<$lc, $cc, $w, true>(mode, cells, rgbx, r0, r1, prof, hide)
            } else {
                rows_of::<$lc, $cc, $w, false>(mode, cells, rgbx, r0, r1, prof, None)
            }
        };
    }
    match mode.unit {
        Unit::Cells62 => go!(22, 9, 960),
        Unit::Cells54 => go!(19, 8, 1440),
        Unit::Cells56 => go!(20, 8, 960),
        Unit::Cells66 => go!(23, 10, 720),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::MODES;

    #[test]
    fn widest_and_units() {
        for m in MODES.iter() {
            let w = match m.unit {
                Unit::Cells62 | Unit::Cells56 => 960,
                Unit::Cells54 => 1440,
                Unit::Cells66 => 720,
            };
            assert!(m.w <= w);
            assert!(m.unit.cells() as usize <= MAX_UNIT_CELLS);
            assert_eq!(m.w % 8, 0);
        }
    }

    #[test]
    fn random_streams_do_not_panic() {
        let mut s = 0x1234_5678u64;
        for m in MODES.iter() {
            let mut cells = vec![0u8; m.stream()];
            for c in &mut cells {
                s = s
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                *c = (s >> 56) as u8;
            }
            let mut rgbx = vec![0u8; (m.w * m.h * 4) as usize];
            decode_frame(m, &cells, &mut rgbx, None, None);
            decode_frame(m, &cells[..1000], &mut rgbx, None, None);
            let mut st = HideState::new();
            let mut h = st.from(m, 0, HIDE_LIMIT, HIDE_COLOUR);
            decode_frame(m, &cells, &mut rgbx, None, Some(&mut h));
            decode_frame(m, &[], &mut rgbx, None, Some(&mut h));
        }
    }
}
