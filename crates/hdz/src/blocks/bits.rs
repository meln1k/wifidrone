//! The stream bits of a block's cells, packed into words.

/// A block's stream bits packed into one word, the first bit at the top. Past the block's end every bit reads 0.
#[derive(Clone, Copy)]
pub(super) struct Bits {
    pub(super) x: u128,
}
impl Bits {
    /// The 64 bits from p, the first at the top.
    #[inline(always)]
    pub(super) fn from(&self, p: i32) -> u64 {
        if p < 128 {
            ((self.x << p) >> 64) as u64
        } else {
            0
        }
    }
    #[inline(always)]
    pub(super) fn at(&self, i: i32) -> bool {
        self.from(i) >> 63 != 0
    }
    /// w bits from a, the first most significant.
    #[inline(always)]
    pub(super) fn num(&self, a: i32, w: i32) -> i32 {
        ((self.from(a) >> 1) >> (63 - w)) as i32
    }
}

/// Eight cells, loaded as one word -> their 16 sign bits (per cell I then Q, the first cell at the top) and, 16 bits
/// higher, their 16 inner/outer bits the same way.
#[inline(always)]
pub(super) fn gather8(w: u64) -> u64 {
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
pub(super) fn load8(cells: &[u8], c: usize) -> u64 {
    u64::from_le_bytes(cells[c..c + 8].try_into().unwrap())
}

/// The stream bits of a block of N cells: the sign bits cell by cell, then the inner/outer bits the same way. Eight
/// cells at a time; the last eight overlap the ones before. `of`: what of each eight cells is gathered.
#[inline(always)]
pub(super) fn block_bits<const N: usize>(cells: &[u8], of: impl Fn(u64) -> u64) -> Bits {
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
pub(super) fn ident(w: u64) -> u64 {
    w
}
