//! A block's bits -> its DCT coefficients, with the values the goggles give them (and, behind `Dmg`, what doubted bits
//! would do to them).

use super::*;

/// What a size of 0 stands for, by its sign.
#[derive(Clone, Copy)]
pub(super) struct Zero {
    pub(super) plus: i32,
    pub(super) minus: i32,
}
pub(super) const ZERO_NONE: Zero = Zero { plus: 0, minus: 0 };

#[inline(always)]
pub(super) fn value(neg: bool, mag: i32, step: i32, zero: Zero) -> i32 {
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
pub(super) trait Dmg: Sized {
    fn word(&self, p: i32) -> u64;
    fn value(&mut self, d: u64, sb: i32, at: i32, w: i32, step: i32, v: i32);
    fn levels<const H: usize>(&self, rms: f32, header: &[f32; H]) -> f32;
    fn of<const N: usize>(cells: &[u8]) -> Self;
}

pub(super) struct NoDamage;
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
pub(super) fn head<D: Dmg>(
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
pub(super) fn group<D: Dmg>(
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
pub(super) const LOW_1: i32 = 256;
pub(super) const LOW: i32 = 512;
pub(super) const LOW_HIGH: i32 = 768;
pub(super) const ZERO_1: Zero = Zero {
    plus: LOW_1 * 3 / 2,
    minus: LOW_1 * 2,
};
pub(super) const ZERO: Zero = Zero {
    plus: LOW * 3 / 2,
    minus: LOW * 2,
};
#[inline(always)]
pub(super) fn step_8(p: i32) -> i32 {
    if p > 64 {
        LOW << 3
    } else {
        LOW << 2
    }
}
#[inline(always)]
pub(super) fn step_16(p: i32) -> i32 {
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
pub(super) fn luma<D: Dmg>(x: &Bits, out: &mut [i32; 32], dmg: &mut D) {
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
pub(super) const CLOW: i32 = 40;
pub(super) const CZERO_1: Zero = Zero {
    plus: CLOW * 3 / 2,
    minus: CLOW * 2,
};
pub(super) const CZERO_4: Zero = Zero {
    plus: CLOW / 2,
    minus: CLOW,
};
#[inline(always)]
pub(super) fn chroma<D: Dmg>(x: &Bits, out: &mut [i32; 16], dmg: &mut D) {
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
