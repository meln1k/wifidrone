//! Which of an HDZero symbol's carriers carry what (kepyur's spike/ofdm.py), for the decoder's front end and the test
//! transmitter alike. Carrier k sits in FFT bin j = k + 513 of a symbol after fftshift.
//!
//! - The band: carriers -EDGE..=EDGE. In its centre, HOLE carries nothing (the noise is read there).
//! - 24 continual pilots (`PILOTS`), and scattered pilots on the comb, every COMB_STEP-th carrier from -EDGE + 4 on: a
//!   quarter of the comb in each symbol.
//! - The data link's cells on LINK; the picture's cells on the data carriers of each pilot phase (`DATA_CELL`), from
//!   the highest carrier down, each a 16QAM point's four decision bits XORed with the pattern (`XOR_PATTERN`).

use std::ops::RangeInclusive;
use std::sync::OnceLock;

use crate::tables::{DATA_CELL, N, PILOTS, XOR_PATTERN};

/// The outermost carrier each side.
pub const EDGE: i32 = 444;
/// The band's carriers.
pub const N_BAND: usize = 2 * EDGE as usize + 1;
/// Carriers from one comb carrier to the next.
pub const COMB_STEP: i32 = 8;
/// The comb's carriers: -EDGE + COMB_STEP n.
pub const N_COMB: usize = N_BAND / COMB_STEP as usize + 1;
/// A symbol's scattered pilots: a quarter of the comb.
pub const QUARTER: usize = N_COMB / 4;
/// The channel's gains: COMB_STEP carriers from each comb carrier on (the band's last carriers past the last comb
/// carrier are not used).
pub const N_GAINS: usize = COMB_STEP as usize * N_COMB;
pub const N_PILOTS: usize = PILOTS.len();
/// The empty centre.
pub const HOLE: RangeInclusive<i32> = -8..=3;
/// The data link's cells.
pub const LINK: RangeInclusive<i32> = -11..=-9;
/// Carriers nearer the centre than this carry no picture.
pub const DATA_FROM: i32 = 12;

/// The bin of carrier k, and the carrier of bin j.
pub const fn bin(k: i32) -> i32 {
    k + 513
}
pub const fn carrier(j: i32) -> i32 {
    j - 513
}
/// The band's first bin, its centre's and the one after its last.
pub const B0: usize = bin(-EDGE) as usize;
pub const MID: usize = bin(0) as usize;
pub const END: usize = B0 + N_BAND;

/// The comb's carrier n.
pub const fn comb_carrier(n: usize) -> i32 {
    -EDGE + COMB_STEP * n as i32
}

/// A 16QAM point's four decision bits: re > 0, im > 0, |re| outer, |im| outer (the levels 0.447 and 0.894 of a mean
/// power of 1, split at 0.67).
#[inline(always)]
pub fn decision_bits(re: f32, im: f32) -> u8 {
    (re > 0.0) as u8
        | ((im > 0.0) as u8) << 1
        | (((re <= -0.67) | (re > 0.67)) as u8) << 2
        | (((im <= -0.67) | (im > 0.67)) as u8) << 3
}
/// The XOR pattern's nibble (two bits of level each for I and Q) as decision bits.
fn pattern_bits(xor: u8) -> u8 {
    let (fi, fq) = (xor >> 2, xor & 3);
    (fi >= 2) as u8
        | ((fq >= 2) as u8) << 1
        | ((fi == 0 || fi == 3) as u8) << 2
        | ((fq == 0 || fq == 3) as u8) << 3
}

/// The carriers' roles by bin.
pub struct Layout {
    pub band: [bool; N],
    pub pilot: [bool; N],
    /// in the band, outside the centre, not a continual pilot (the comb's are, when not a scattered pilot)
    pub data: [bool; N],
    pub hole: [bool; N],
    /// the continual pilots' bins, as `PILOTS`
    pub pil: [usize; N_PILOTS],
    pub comb: [usize; N_COMB],
    /// Per pilot phase: the XOR pattern as decision bits.
    pub gx: [[u8; N]; 4],
    /// Per pilot phase: the bins with a picture cell, from the highest down (n_cell of them).
    pub cell: [[u16; N]; 4],
    pub n_cell: [usize; 4],
}

impl Layout {
    fn new() -> Self {
        let mut l = Layout {
            band: [false; N],
            pilot: [false; N],
            data: [false; N],
            hole: [false; N],
            pil: PILOTS.map(|k| bin(k as i32) as usize),
            comb: std::array::from_fn(|n| bin(comb_carrier(n)) as usize),
            gx: [[0; N]; 4],
            cell: [[0; N]; 4],
            n_cell: [0; 4],
        };
        for j in 0..N {
            let k = carrier(j as i32);
            l.band[j] = k.abs() <= EDGE;
            l.pilot[j] = PILOTS.contains(&(k as i16));
            l.data[j] = l.band[j] && k.abs() >= DATA_FROM && !l.pilot[j];
            l.hole[j] = HOLE.contains(&k);
        }
        for ph in 0..4 {
            for j in (0..N).rev() {
                l.gx[ph][j] = pattern_bits(XOR_PATTERN[ph][j]);
                if DATA_CELL[ph][j] != 0 && l.band[j] {
                    l.cell[ph][l.n_cell[ph]] = j as u16;
                    l.n_cell[ph] += 1;
                }
            }
        }
        l
    }
}

pub fn layout() -> &'static Layout {
    static L: OnceLock<Box<Layout>> = OnceLock::new();
    L.get_or_init(|| Box::new(Layout::new()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_comb_spans_the_band_and_the_pilots_lie_in_it() {
        assert_eq!((N_BAND, N_COMB, QUARTER, N_GAINS), (889, 112, 28, 896));
        assert_eq!(comb_carrier(N_COMB - 1), EDGE);
        let l = layout();
        assert!(l
            .comb
            .iter()
            .all(|&j| l.band[j] && carrier(j as i32).rem_euclid(COMB_STEP) == 4));
        assert!(l.pil.iter().all(|&j| l.band[j] && !l.data[j]));
        assert_eq!((B0, MID, END), (69, 513, 958));
    }
}
