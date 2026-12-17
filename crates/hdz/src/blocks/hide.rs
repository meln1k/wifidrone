//! Blocks received badly shown as they were last shown (`Hide`): the cells' doubts, and the damage a block's doubted
//! bits would do.

use super::*;

/// Frames in a row a luma block (and the unit's colour with it), and a colour block by itself, may be kept.
pub const HIDE_FRAMES: u8 = 2;
pub const HIDE_COLOUR_FRAMES: u8 = 4;
/// Levels of damage expected over which a half, and a colour block by itself, are kept.
pub const HIDE_LIMIT: f32 = 64.0;
pub const HIDE_COLOUR: f32 = 20.0;
/// Two colour blocks this many levels apart (RMS) or less are taken as the same.
pub const HIDE_AGREE: f32 = 20.0;
/// An age that keeps nothing: no picture before it.
pub const HIDE_NOTHING: u8 = 255;
/// Units a row, and cells a unit, of any mode.
pub const MAX_UNITS: usize = MAX_W / 16;
pub const MAX_UNIT_CELLS: usize = 66;

/// Hiding what was received badly (fpvDROID's). Every block is coded alone, so a wrong bit spoils one block of one
/// frame: with a Hide, `decode_rows` shows a block whose doubted bits (doubt.rs) would do it damage as it was last
/// shown, from the cells it was shown from then: all of an 8 x 8 half (its luma and the unit's colour) when the damage
/// of its luma and the unit's colour comes to more than `limit`, at most `HIDE_FRAMES` frames in a row; a colour block
/// alone when its own damage (its carriers' doubts counted) is over `colour`, `HIDE_COLOUR_FRAMES` in a row, unless it
/// is as the one shown or as the one that came the frame before (then it is right). Cells past the stream's end count
/// as doubted.
///
/// A Hide's arrays begin at the first row `decode_rows` is given (row0): per unit 4 ages (its two luma blocks, Cb,
/// Cr) and its cells as last shown (`shown`) and as a kept colour block last came (`came`).
pub struct Hide<'a> {
    pub(super) age: &'a mut [u8],
    pub(super) shown: &'a mut [u8],
    pub(super) came: &'a mut [u8],
    pub(super) limit: f32,
    pub(super) colour: f32,
    pub(super) units: usize,
    pub(super) cells: usize,
}

impl<'a> Hide<'a> {
    /// Per unit, from the first row on, the frames in a row its two luma blocks, Cb and Cr have been kept
    /// (`HIDE_NOTHING`: no picture before).
    pub fn ages(&self) -> &[u8] {
        self.age
    }
    /// The first `rows` rows' and the rest, for decoding them apart (on two threads).
    pub fn split_at_row(self, rows: usize) -> (Hide<'a>, Hide<'a>) {
        let u = rows * self.units;
        let (a0, a1) = self.age.split_at_mut(4 * u);
        let (s0, s1) = self.shown.split_at_mut(self.cells * u);
        let (c0, c1) = self.came.split_at_mut(self.cells * u);
        let mk = |age, shown, came| Hide {
            age,
            shown,
            came,
            limit: self.limit,
            colour: self.colour,
            units: self.units,
            cells: self.cells,
        };
        (mk(a0, s0, c0), mk(a1, s1, c1))
    }
    /// One Hide per row, for rows decoded apart.
    pub fn into_rows(self) -> Vec<Hide<'a>> {
        let (units, cells, limit, colour) = (self.units, self.cells, self.limit, self.colour);
        let rows = self.age.len() / (4 * units);
        self.age
            .chunks_mut(4 * units)
            .zip(self.shown.chunks_mut(cells * units))
            .zip(self.came.chunks_mut(cells * units))
            .take(rows)
            .map(|((age, shown), came)| Hide {
                age,
                shown,
                came,
                limit,
                colour,
                units,
                cells,
            })
            .collect()
    }
}

/// A Hide's memory: that of the last picture decoded with it, of whichever mode.
pub struct HideState {
    pub(super) age: Vec<u8>,
    pub(super) shown: Vec<u8>,
    pub(super) came: Vec<u8>,
    pub(super) mode: Option<u8>,
}

impl Default for HideState {
    fn default() -> Self {
        let n = MAX_ROWS * MAX_UNITS;
        HideState {
            age: vec![HIDE_NOTHING; 4 * n],
            shown: vec![0; n * MAX_UNIT_CELLS],
            came: vec![0; n * MAX_UNIT_CELLS],
            mode: None,
        }
    }
}

impl HideState {
    pub fn new() -> Self {
        Self::default()
    }
    /// The Hide for `decode_rows` given `mode`'s rows from row0 on. A picture of another mode than the last has nothing
    /// before it.
    pub fn from(&mut self, mode: &Mode, row0: usize, limit: f32, colour: f32) -> Hide<'_> {
        if self.mode != Some(mode.id) {
            self.clear();
            self.mode = Some(mode.id);
        }
        let units = mode.units;
        let cells = mode.unit.cells();
        let u0 = row0 * units;
        let u1 = mode.rows * units;
        Hide {
            age: &mut self.age[4 * u0..4 * u1],
            shown: &mut self.shown[cells * u0..cells * u1],
            came: &mut self.came[cells * u0..cells * u1],
            limit,
            colour,
            units,
            cells,
        }
    }
    /// Nothing before the next picture (what is kept is of a picture long gone after one decoded without the Hide).
    pub fn clear(&mut self) {
        self.age.fill(HIDE_NOTHING);
    }
}

/// Eight cells' doubts as cells whose four stream bits are doubted or not (both bits of a pair where the less sure is
/// in doubt); `doubts8c` with the carrier's doubts too.
#[inline(always)]
pub(super) fn doubts8(w: u64) -> u64 {
    const ONE: u64 = 0x0101_0101_0101_0101;
    ((w >> 4 & ONE) * 3) | ((w >> 5 & ONE) * 12)
}
#[inline(always)]
pub(super) fn doubts8c(w: u64) -> u64 {
    doubts8(w | w >> 2)
}

#[derive(Clone, Copy)]
pub(super) struct Doubts {
    pub(super) any: u8,
    pub(super) carrier: u8,
}
/// n cells' doubts (at least 8): of any kind, and the carrier's where the symbol's are not.
#[inline(always)]
pub(super) fn doubts_of(cells: &[u8], n: usize) -> Doubts {
    let (mut all, mut car) = (0u64, 0u64);
    let mut take = |c: usize| {
        let w = load8(cells, c);
        all |= w;
        car |= w >> 2 & !w;
    };
    let mut c = 0;
    while c + 8 <= n {
        take(c);
        c += 8;
    }
    if !n.is_multiple_of(8) {
        take(n - 8);
    }
    let bytes = |mut w: u64| {
        w |= w >> 32;
        w |= w >> 16;
        (w | w >> 8) as u8
    };
    Doubts {
        any: bytes(all) & !CELL_BITS,
        carrier: bytes(car) & (SIGN_DOUBT | LEVEL_DOUBT),
    }
}

/// The chance a doubted bit is wrong, as the damage counts it.
pub(super) const P_DOUBTED: f32 = 0.2;

/// What a block's doubted bits would do to it if wrong, in the coefficients' units: a sign bit twice the value, a bit
/// of a size its place's worth of steps, a bit the block does not read nothing.
pub(super) struct Damage {
    pub(super) doubt: Bits,
    pub(super) sum: i32,
}
impl Damage {
    pub(super) fn of_carrier<const N: usize>(cells: &[u8]) -> Self {
        Damage {
            doubt: block_bits::<N>(cells, doubts8c),
            sum: 0,
        }
    }
}
impl Dmg for Damage {
    #[inline(always)]
    fn of<const N: usize>(cells: &[u8]) -> Self {
        Damage {
            doubt: block_bits::<N>(cells, doubts8),
            sum: 0,
        }
    }
    #[inline(always)]
    fn word(&self, p: i32) -> u64 {
        self.doubt.from(p)
    }
    #[inline(always)]
    fn value(&mut self, d: u64, sb: i32, at: i32, w: i32, step: i32, v: i32) {
        let sign = ((d >> (63 - sb)) & 1) as i32;
        let size = ((d << at) >> 1 >> (63 - w)) as i32;
        self.sum = self
            .sum
            .wrapping_add(sign.wrapping_mul(2).wrapping_mul(v.wrapping_abs()))
            .wrapping_add(size.wrapping_mul(step));
    }
    /// The damage expected, as the RMS change of the block's pixels in levels. header: what a wrong bit of the block's
    /// first H bits (the code and the widths, which move every field after them) does on average.
    fn levels<const H: usize>(&self, rms: f32, header: &[f32; H]) -> f32 {
        let mut h = 0f32;
        let mut b = (self.doubt.x >> (128 - H)) as u32;
        while b != 0 {
            let t = 31 - b.leading_zeros() as usize; // the header's bit H - 1 - t
            h += header[H - 1 - t];
            b ^= 1 << t;
        }
        P_DOUBTED * (self.sum as f32 * rms + h)
    }
}

/// RMS levels a wrong header bit does, bit by bit (measured on rec-134602).
pub(super) const LUMA_HEADER: [f32; 21] = [
    70.5, 61.9, 53.5, 42.3, 43.9, 34.7, 94.9, 41.1, 25.9, 20.9, 14.2, 16.7, 15.0, 67.2, 13.6, 9.3,
    15.4, 3.6, 2.4, 0.2, 0.2,
];
pub(super) const CHROMA_HEADER: [f32; 10] =
    [51.7, 41.6, 22.9, 13.7, 11.2, 26.1, 4.5, 3.1, 0.1, 0.1];
/// A coefficient -> levels, as the inverse DCT scales it.
pub(super) const LUMA_SCALE: f32 = 128.0 / 24576.0;
pub(super) const CHROMA_SCALE: f32 = 127.0 / 1920.0;

/// How far apart two colour blocks are: the RMS difference of their pixels, in levels.
pub(super) fn apart(a: &[i32; 16], b: &[i32; 16]) -> f32 {
    let mut s = 0f32;
    for k in 0..16 {
        let d = (a[k] - b[k]) as f32;
        s += d * d;
    }
    s.sqrt() * (CHROMA_SCALE / 8.0)
}
/// Whether n cells carry the same stream bits (their doubts aside).
pub(super) fn same_bits(a: &[u8], b: &[u8], n: usize) -> bool {
    let mut d = 0u8;
    for c in 0..n {
        d |= a[c] ^ b[c];
    }
    d & CELL_BITS == 0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{K540P90CROP, K720P60};

    /// The Hide's memory: kept from one picture to the next of the same mode, from the row a strip begins at; none for a
    /// picture of another mode than the last, or after clear().
    #[test]
    fn the_hides_memory() {
        let mut s = HideState::new();
        let (m, other) = (&K720P60, &K540P90CROP);
        let row = m.units * 4;
        {
            let h = s.from(m, 0, 30.0, 10.0);
            assert!(h.limit == 30.0 && h.colour == 10.0);
            assert!(h.age[..m.rows * row].iter().all(|&a| a == HIDE_NOTHING));
            h.age[5] = 1;
            h.age[3 * row + 2] = 2;
        }
        {
            let h3 = s.from(m, 3, HIDE_LIMIT, HIDE_COLOUR);
            assert_eq!(h3.age[2], 2);
            assert!(h3.limit == HIDE_LIMIT && h3.colour == HIDE_COLOUR);
        }
        assert_eq!(s.from(m, 0, HIDE_LIMIT, HIDE_COLOUR).age[5], 1);
        assert_eq!(
            s.from(other, 0, HIDE_LIMIT, HIDE_COLOUR).age[5],
            HIDE_NOTHING
        );
        s.from(other, 0, HIDE_LIMIT, HIDE_COLOUR).age[7] = 1;
        assert_eq!(s.from(m, 0, HIDE_LIMIT, HIDE_COLOUR).age[7], HIDE_NOTHING);
        assert_eq!(s.from(m, 0, HIDE_LIMIT, HIDE_COLOUR).age[5], HIDE_NOTHING);
        s.from(m, 0, HIDE_LIMIT, HIDE_COLOUR).age[7] = 1;
        s.clear();
        assert_eq!(s.from(m, 0, HIDE_LIMIT, HIDE_COLOUR).age[7], HIDE_NOTHING);
    }
}
