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
use crate::mode::{Mode, Unit, MAX_ROWS, MAX_W, UNIT54, UNIT56, UNIT62, UNIT66};
use crate::tables::{Lw, CDC_STEP, CFIELD, DC_STEP, LUMA_TAB, ZIGZAG};
use std::sync::OnceLock;
use std::time::Instant;

// ---- bits ----

/// A block's stream bits packed into one word, the first bit at the top. Past the block's end every bit reads 0.
#[derive(Clone, Copy)]
struct Bits {
    x: u128,
}
impl Bits {
    /// The 64 bits from p, the first at the top.
    #[inline(always)]
    fn from(&self, p: i32) -> u64 {
        if p < 128 {
            ((self.x << p) >> 64) as u64
        } else {
            0
        }
    }
    #[inline(always)]
    fn at(&self, i: i32) -> bool {
        self.from(i) >> 63 != 0
    }
    /// w bits from a, the first most significant.
    #[inline(always)]
    fn num(&self, a: i32, w: i32) -> i32 {
        ((self.from(a) >> 1) >> (63 - w)) as i32
    }
}

/// Stream bits given one per byte.
fn pack(bits: &[u8], n: usize) -> Bits {
    let mut x = 0u128;
    for &b in &bits[..n] {
        x = x << 1 | (b & 1) as u128;
    }
    Bits { x: x << (128 - n) }
}

/// Eight cells, loaded as one word -> their 16 sign bits (per cell I then Q, the first cell at the top) and, 16 bits
/// higher, their 16 inner/outer bits the same way.
#[inline(always)]
fn gather8(w: u64) -> u64 {
    let w = w.swap_bytes(); // the first cell at the top
    let w = (w & 0x0505_0505_0505_0505) << 1 | (w >> 1 & 0x0505_0505_0505_0505); // I before Q, inner before outer
    let halve = |t: u64| {
        let t = (t | t >> 6) & 0x000f_000f_000f_000f;
        let t = (t | t >> 12) & 0x0000_00ff_0000_00ff;
        (t | t >> 24) & 0xffff
    };
    halve(w & 0x0303_0303_0303_0303) | halve(w >> 2 & 0x0303_0303_0303_0303) << 16
}

#[inline(always)]
fn load8(cells: &[u8], c: usize) -> u64 {
    u64::from_le_bytes(cells[c..c + 8].try_into().unwrap())
}

/// The stream bits of a block of N cells: the sign bits cell by cell, then the inner/outer bits the same way. Eight
/// cells at a time; the last eight overlap the ones before. `of`: what of each eight cells is gathered.
#[inline(always)]
fn block_bits<const N: usize>(cells: &[u8], of: impl Fn(u64) -> u64) -> Bits {
    let gather = |c: usize| gather8(of(load8(cells, c)));
    let (mut s, mut m) = (0u64, 0u64);
    let mut c = 0;
    while c + 8 <= N {
        let g = gather(c);
        s = s << 16 | (g & 0xffff);
        m = m << 16 | g >> 16;
        c += 8;
    }
    if !N.is_multiple_of(8) {
        let r = 2 * (N % 8);
        let mask = (1u64 << r) - 1;
        let g = gather(N - 8);
        s = s << r | (g & mask);
        m = m << r | (g >> 16 & mask);
    }
    Bits {
        x: ((s as u128) << (2 * N) | m as u128) << (128 - 4 * N),
    }
}
#[inline(always)]
fn ident(w: u64) -> u64 {
    w
}

// ---- values ----

/// What a size of 0 stands for, by its sign.
#[derive(Clone, Copy)]
struct Zero {
    plus: i32,
    minus: i32,
}
const ZERO_NONE: Zero = Zero { plus: 0, minus: 0 };

#[inline(always)]
fn value(neg: bool, mag: i32, step: i32, zero: Zero) -> i32 {
    let v = if mag != 0 {
        mag.wrapping_mul(step)
    } else if neg {
        zero.minus
    } else {
        zero.plus
    };
    if neg {
        v.wrapping_neg()
    } else {
        v
    }
}

/// What the parse tells its values to: `NoDamage` counts nothing; `Damage` counts what a block's doubted bits would do.
trait Dmg: Sized {
    fn word(&self, p: i32) -> u64;
    fn value(&mut self, d: u64, sb: i32, at: i32, w: i32, step: i32, v: i32);
    fn levels<const H: usize>(&self, rms: f32, header: &[f32; H]) -> f32;
    fn of<const N: usize>(cells: &[u8]) -> Self;
}

struct NoDamage;
impl Dmg for NoDamage {
    #[inline(always)]
    fn word(&self, _: i32) -> u64 {
        0
    }
    #[inline(always)]
    fn value(&mut self, _: u64, _: i32, _: i32, _: i32, _: i32, _: i32) {}
    #[inline(always)]
    fn levels<const H: usize>(&self, _: f32, _: &[f32; H]) -> f32 {
        0.0
    }
    #[inline(always)]
    fn of<const N: usize>(_: &[u8]) -> Self {
        NoDamage
    }
}

/// A block's mean and its three level-1 values: four sign bits from bit s, then their sizes, the mean's lw.l bits wide
/// (step mean_step, a 0 is 0) and the others' lw.w. Returns the bit after them.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn head<D: Dmg>(
    x: &Bits,
    s: i32,
    lw: Lw,
    mean_step: i32,
    step: i32,
    zero: Zero,
    out: &mut [i32],
    dmg: &mut D,
) -> i32 {
    let (l, w) = (lw.l as i32, lw.w as i32);
    let d = dmg.word(0);
    out[0] = value(x.at(s), x.num(s + 4, l), mean_step, ZERO_NONE);
    dmg.value(d, s, s + 4, l, mean_step, out[0]);
    for k in 0..3 {
        let at = s + 4 + l + k * w;
        out[1 + k as usize] = value(x.at(s + 1 + k), x.num(at, w), step, zero);
        dmg.value(d, s + 1 + k, at, w, step, out[1 + k as usize]);
    }
    s + 4 + l + 3 * w
}

/// A group of one block's values (cnt 4 or 8): cnt sign bits, then cnt sizes, those of the first half a bits wide and
/// of the second half b. A group with no width is not sent: its values are 0. Returns the next p.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn group<D: Dmg>(
    x: &Bits,
    p: i32,
    out: &mut [i32],
    cnt: i32,
    a: i32,
    b: i32,
    step: i32,
    zero: Zero,
    dmg: &mut D,
) -> i32 {
    let out = &mut out[..cnt as usize];
    if a + b == 0 {
        out.fill(0);
        return p;
    }
    let (g, d) = (x.from(p), dmg.word(p));
    let mut at = cnt;
    for k in 0..cnt {
        let w = if k < cnt / 2 { a } else { b };
        let v = value(
            (g >> (63 - k)) & 1 != 0,
            ((g << at) >> 1 >> (63 - w)) as i32,
            step,
            zero,
        );
        out[k as usize] = v;
        dmg.value(d, k, at, w, step, v);
        at += w;
    }
    p + cnt + cnt / 2 * (a + b)
}

// How a block's values are coded (fpvDROID's, against a goggles' DVR): each coefficient a whole number of low bits
// (LOW_1 for the level-1 values, LOW for 4 to 15, LOW_HIGH for 16 to 31) sent with some low bits dropped, more in a
// block that is filling up; a size of 0 with low bits dropped is the middle of what it covers, by its sign.
const LOW_1: i32 = 256;
const LOW: i32 = 512;
const LOW_HIGH: i32 = 768;
const ZERO_1: Zero = Zero {
    plus: LOW_1 * 3 / 2,
    minus: LOW_1 * 2,
};
const ZERO: Zero = Zero {
    plus: LOW * 3 / 2,
    minus: LOW * 2,
};
#[inline(always)]
fn step_8(p: i32) -> i32 {
    if p > 64 {
        LOW << 3
    } else {
        LOW << 2
    }
}
#[inline(always)]
fn step_16(p: i32) -> i32 {
    if p > 64 {
        LOW_HIGH << 2
    } else if p > 48 {
        LOW_HIGH << 1
    } else {
        LOW_HIGH
    }
}

/// A luma block's 32 coefficients, zigzag order. Its first 21 bits are the code of its mean's and level-1 values'
/// widths, then the widths of 4 to 7, 8 to 11 (two: CFIELD), 12 to 15, 16 to 23 and 24 to 31.
#[inline(always)]
fn luma<D: Dmg>(x: &Bits, out: &mut [i32; 32], dmg: &mut D) {
    let (w4, w12, w16, w24) = (x.num(6, 3), x.num(13, 3), x.num(16, 3), x.num(19, 2));
    let w8 = CFIELD[x.num(9, 4) as usize];
    let mut p = head(
        x,
        21,
        LUMA_TAB[x.num(0, 6) as usize],
        DC_STEP * 8,
        LOW_1 << 2,
        ZERO_1,
        &mut out[0..],
        dmg,
    );
    p = group(x, p, &mut out[4..], 4, w4, w4, LOW << 2, ZERO, dmg);
    p = group(
        x,
        p,
        &mut out[8..],
        4,
        w8.a as i32,
        w8.b as i32,
        step_8(p),
        ZERO,
        dmg,
    );
    p = group(x, p, &mut out[12..], 4, w12, w12, step_8(p), ZERO, dmg);
    p = group(
        x,
        p,
        &mut out[16..],
        8,
        w16,
        w16,
        step_16(p),
        ZERO_NONE,
        dmg,
    );
    group(x, p, &mut out[24..], 8, w24, w24, LOW_HIGH, ZERO_NONE, dmg);
}

/// A colour block's 16: its mean, the level-1 values, 4 to 7 and 8 to 15, low bits of 40 throughout.
const CLOW: i32 = 40;
const CZERO_1: Zero = Zero {
    plus: CLOW * 3 / 2,
    minus: CLOW * 2,
};
const CZERO_4: Zero = Zero {
    plus: CLOW / 2,
    minus: CLOW,
};
#[inline(always)]
fn chroma<D: Dmg>(x: &Bits, out: &mut [i32; 16], dmg: &mut D) {
    let (code, w4, w8) = (x.num(0, 5), x.num(5, 3), x.num(8, 2));
    let colour = code != 0; // code 0: no mean or level-1 values, nor sign bits for them
    let lw = if colour {
        LUMA_TAB[code as usize]
    } else {
        Lw { l: 0, w: 0 }
    };
    let p = head(
        x,
        10,
        lw,
        CDC_STEP * 8,
        CLOW << 2,
        if colour { CZERO_1 } else { ZERO_NONE },
        &mut out[0..],
        dmg,
    );
    let p = group(
        x,
        if colour { p } else { 10 },
        &mut out[4..],
        4,
        w4,
        w4,
        CLOW << 1,
        CZERO_4,
        dmg,
    );
    group(x, p, &mut out[8..], 8, w8, w8, CLOW, ZERO_NONE, dmg);
}

/// One unit of 62 cells -> the stream bits of its two luma blocks (22 cells) and its chroma halves: per block the sign
/// bits cell by cell (I then Q), then the inner/outer bits the same way.
pub fn unit_bits(cells: &[u8], luma: &mut [[u8; 88]; 2], chroma: &mut [[u8; 36]; 2]) {
    for j in 0..2 {
        for c in 0..22 {
            let v = cells[22 * j + c];
            luma[j][2 * c] = v & 1;
            luma[j][2 * c + 1] = v >> 1 & 1;
            luma[j][44 + 2 * c] = v >> 2 & 1;
            luma[j][45 + 2 * c] = v >> 3 & 1;
        }
    }
    for h in 0..2 {
        for c in 0..9 {
            let v = cells[44 + 9 * h + c];
            chroma[h][2 * c] = v & 1;
            chroma[h][2 * c + 1] = v >> 1 & 1;
            chroma[h][18 + 2 * c] = v >> 2 & 1;
            chroma[h][19 + 2 * c] = v >> 3 & 1;
        }
    }
}

/// A block's stream bits (0 or 1, 4 x kind.luma of them) -> 64 DCT coefficients in zigzag order, the first 32 sent.
pub fn luma_coefficients(bits: &[u8], out: &mut [i32; 64], kind: Unit) {
    *out = [0; 64];
    let mut c = [0i32; 32];
    luma(&pack(bits, 4 * kind.luma as usize), &mut c, &mut NoDamage);
    out[..32].copy_from_slice(&c);
}
/// The same for a colour block (4 x kind.chroma bits), the first 16 sent.
pub fn chroma_coefficients(bits: &[u8], out: &mut [i32; 64], kind: Unit) {
    *out = [0; 64];
    let mut c = [0i32; 16];
    chroma(&pack(bits, 4 * kind.chroma as usize), &mut c, &mut NoDamage);
    out[..16].copy_from_slice(&c);
}

// ---- the inverse DCT ----

/// thumb's orthonormal 8-point DCT basis d[k][n]; d2: the same patterns at the luma's width for the colour (its 8
/// samples a row span 16 pixels), each pixel's value at its place, so the colour runs smoothly across a unit.
struct Dct {
    d: [[f32; 8]; 8],
    d2: [[f32; 16]; 8],
}
fn dct() -> &'static Dct {
    static D: OnceLock<Dct> = OnceLock::new();
    D.get_or_init(|| {
        let basis = |k: usize, n: f64| {
            ((2.0f64 / 8.0).sqrt() * (std::f64::consts::PI * (n + 0.5) * k as f64 / 8.0).cos()
                / if k != 0 { 1.0 } else { 2f64.sqrt() }) as f32
        };
        let mut t = Dct {
            d: [[0.0; 8]; 8],
            d2: [[0.0; 16]; 8],
        };
        for k in 0..8 {
            for n in 0..8 {
                t.d[k][n] = basis(k, n as f64);
            }
            for m in 0..16 {
                t.d2[k][m] = basis(k, (m as f64 - 0.5) / 2.0);
            }
        }
        t
    })
}

/// The zigzag place of vertical frequency v, horizontal u.
const ZIGZAG_AT: [[u8; 8]; 8] = {
    let mut at = [[0u8; 8]; 8];
    let mut k = 0;
    while k < 64 {
        at[ZIGZAG[k].v as usize][ZIGZAG[k].u as usize] = k as u8;
        k += 1;
    }
    at
};

/// thumb._idct of a block's first SENT zigzag coefficients x scale, to 8 lines of WD values at column `col` of `o`
/// (WD = 8, or 16 for the colour at the luma's width). The coefficients sit in the corner horizontal + vertical
/// frequency <= DIAG, vertical <= VMAX. Along the lines first (per vertical frequency the sum of its coefficients'
/// patterns), then down: line i and line 7 - i are the even vertical frequencies' sum plus and minus the odd ones'.
/// Every coefficient sent is done, zero or not (skipping zeros costs more in mispredicted branches).
#[inline(always)]
fn idct<
    const WD: usize,
    const SENT: usize,
    const DIAG: usize,
    const VMAX: usize,
    const W: usize,
>(
    coef: &[i32],
    scale: f32,
    o: &mut [[f32; W]; 8],
    col: usize,
    t: &Dct,
) {
    let h: &[f32] = if WD == 8 {
        t.d.as_flattened()
    } else {
        t.d2.as_flattened()
    };
    let mut c = [0f32; 32];
    for k in 0..SENT {
        c[k] = coef[k] as f32 * scale;
    }
    let nv = WD / 4;
    // along the lines: vertical frequency v's sum on columns 4n to 4n + 3
    let mut sum = [[[0f32; 4]; 7]; 4]; // [n][v][lane]
    for v in 0..=VMAX {
        for (n, sn) in sum.iter_mut().enumerate().take(nv) {
            let k0 = ZIGZAG_AT[v][0] as usize;
            let mut acc = [0f32; 4];
            for l in 0..4 {
                acc[l] = h[4 * n + l] * c[k0];
            }
            for u in 1..=DIAG - v.min(DIAG) {
                let k = ZIGZAG_AT[v][u] as usize;
                if k < SENT {
                    for l in 0..4 {
                        acc[l] += h[u * WD + 4 * n + l] * c[k];
                    }
                }
            }
            sn[v] = acc;
        }
    }
    // down: lines i and 7 - i of columns 4n to 4n + 3
    for i in 0..4 {
        for (n, s) in sum.iter().enumerate().take(nv) {
            let mut even = [0f32; 4];
            let mut odd = [0f32; 4];
            for l in 0..4 {
                even[l] = s[0][l] * t.d[0][i];
                odd[l] = s[1][l] * t.d[1][i];
            }
            let mut v = 2;
            while v <= VMAX {
                for l in 0..4 {
                    even[l] += s[v][l] * t.d[v][i];
                }
                v += 2;
            }
            let mut v = 3;
            while v <= VMAX {
                for l in 0..4 {
                    odd[l] += s[v][l] * t.d[v][i];
                }
                v += 2;
            }
            let top: &mut [f32; 4] = (&mut o[i][col + 4 * n..col + 4 * n + 4])
                .try_into()
                .unwrap();
            for l in 0..4 {
                top[l] = even[l] + odd[l];
            }
            let bottom: &mut [f32; 4] = (&mut o[7 - i][col + 4 * n..col + 4 * n + 4])
                .try_into()
                .unwrap();
            for l in 0..4 {
                bottom[l] = even[l] - odd[l];
            }
        }
    }
}

// ---- colour ----

const KR: f32 = 1.402;
const KGB: f32 = 0.344;
const KGR: f32 = 0.714;
const KB: f32 = 1.772;

/// One line of a picture row to pixels: brightness - 128 and the two colour differences -> R, G, B, 255, each level
/// the value clipped to 0..255 and truncated, as thumb has it.
#[inline(never)]
fn colour_line(y: &[f32], cb: &[f32], cr: &[f32], out: &mut [u8], w: usize) {
    let (y, cb, cr, out) = (&y[..w], &cb[..w], &cr[..w], &mut out[..4 * w]);
    // four pixels a pass, as fpvDROID's (LLVM left the plain loop scalar)
    let (zero, top) = (F4::splat(0.0), F4::splat(255.0));
    let level = |v: F4| v.max(zero).min(top).trunc_i32();
    for (x, px) in out.as_chunks_mut::<16>().0.iter_mut().enumerate() {
        let l = F4::load(&y[4 * x..]) + F4::splat(128.0);
        let (b, r) = (F4::load(&cb[4 * x..]), F4::load(&cr[4 * x..]));
        let (rr, gg, bb) = (
            level(l + r * KR),
            level(l - b * KGB - r * KGR),
            level(l + b * KB),
        );
        for k in 0..4 {
            let p = rr[k] as u32 | (gg[k] as u32) << 8 | (bb[k] as u32) << 16 | 0xff00_0000;
            px[4 * k..4 * k + 4].copy_from_slice(&p.to_le_bytes());
        }
    }
}

// ---- hiding blocks received badly ----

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
pub const MAX_UNITS: usize = MAX_W as usize / 16;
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
    pub age: &'a mut [u8],
    pub shown: &'a mut [u8],
    pub came: &'a mut [u8],
    pub limit: f32,
    pub colour: f32,
    units: usize,
    cells: usize,
}

impl<'a> Hide<'a> {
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
    age: Vec<u8>,
    shown: Vec<u8>,
    came: Vec<u8>,
    mode: Option<u8>,
}

impl Default for HideState {
    fn default() -> Self {
        let n = MAX_ROWS as usize * MAX_UNITS;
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
    pub fn from(&mut self, mode: &Mode, row0: i32, limit: f32, colour: f32) -> Hide<'_> {
        if self.mode != Some(mode.id) {
            self.clear();
            self.mode = Some(mode.id);
        }
        let units = mode.units as usize;
        let cells = mode.unit.cells() as usize;
        let u0 = row0 as usize * units;
        let u1 = mode.rows as usize * units;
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
fn doubts8(w: u64) -> u64 {
    const ONE: u64 = 0x0101_0101_0101_0101;
    ((w >> 4 & ONE) * 3) | ((w >> 5 & ONE) * 12)
}
#[inline(always)]
fn doubts8c(w: u64) -> u64 {
    doubts8(w | w >> 2)
}

#[derive(Clone, Copy)]
struct Doubts {
    any: u8,
    carrier: u8,
}
/// n cells' doubts: of any kind, and the carrier's where the symbol's are not.
#[inline(always)]
fn doubts_of<const N: usize>(cells: &[u8]) -> Doubts {
    let (mut all, mut car) = (0u64, 0u64);
    let mut take = |c: usize| {
        let w = load8(cells, c);
        all |= w;
        car |= w >> 2 & !w;
    };
    let mut c = 0;
    while c + 8 <= N {
        take(c);
        c += 8;
    }
    if !N.is_multiple_of(8) {
        take(N - 8);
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
const P_DOUBTED: f32 = 0.2;

/// What a block's doubted bits would do to it if wrong, in the coefficients' units: a sign bit twice the value, a bit
/// of a size its place's worth of steps, a bit the block does not read nothing.
struct Damage {
    doubt: Bits,
    sum: i32,
}
impl Damage {
    fn of_carrier<const N: usize>(cells: &[u8]) -> Self {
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
const LUMA_HEADER: [f32; 21] = [
    70.5, 61.9, 53.5, 42.3, 43.9, 34.7, 94.9, 41.1, 25.9, 20.9, 14.2, 16.7, 15.0, 67.2, 13.6, 9.3,
    15.4, 3.6, 2.4, 0.2, 0.2,
];
const CHROMA_HEADER: [f32; 10] = [51.7, 41.6, 22.9, 13.7, 11.2, 26.1, 4.5, 3.1, 0.1, 0.1];
/// A coefficient -> levels, as the inverse DCT scales it.
const LUMA_SCALE: f32 = 128.0 / 24576.0;
const CHROMA_SCALE: f32 = 127.0 / 1920.0;

/// How far apart two colour blocks are: the RMS difference of their pixels, in levels.
fn apart(a: &[i32; 16], b: &[i32; 16]) -> f32 {
    let mut s = 0f32;
    for k in 0..16 {
        let d = (a[k] - b[k]) as f32;
        s += d * d;
    }
    s.sqrt() * (CHROMA_SCALE / 8.0)
}
/// Whether n cells carry the same stream bits (their doubts aside).
fn same_bits(a: &[u8], b: &[u8], n: usize) -> bool {
    let mut d = 0u8;
    for c in 0..n {
        d |= a[c] ^ b[c];
    }
    d & CELL_BITS == 0
}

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
            if doubts_of::<CC>(ch).carrier == 0 {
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
                let d = doubts_of_unit::<LC, CC>(unit, u_cells);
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

/// doubts_of over a whole unit (2 (LC + CC) cells).
#[inline(always)]
fn doubts_of_unit<const LC: usize, const CC: usize>(unit: &[u8], n: usize) -> Doubts {
    let (mut all, mut car) = (0u64, 0u64);
    let mut take = |c: usize| {
        let w = load8(unit, c);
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
        UNIT62 => go!(22, 9, 960),
        UNIT54 => go!(19, 8, 1440),
        UNIT56 => go!(20, 8, 960),
        UNIT66 => go!(23, 10, 720),
        _ => unreachable!("every mode's kind of unit is here"),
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
                UNIT62 | UNIT56 => 960,
                UNIT54 => 1440,
                _ => 720,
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
