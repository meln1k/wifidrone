//! A bank's 64-bit LA words to 12-bit I/Q, in pure Rust (wifi-sdr's stream88xx.h and stream_cu.h).

/// Bytes in one bank the sink gets (64 KiB).
pub const BANK_BYTES: usize = 0x10000;
/// LA words (samples) in a bank.
pub const BANK_SAMPLES: usize = BANK_BYTES / 8;

/// The bank's LA words, little-endian 64-bit (a trailing partial word is ignored).
pub fn words(bank: &[u8]) -> impl Iterator<Item = u64> + '_ {
    bank.as_chunks::<8>()
        .0
        .iter()
        .map(|c| u64::from_le_bytes(*c))
}

#[inline]
fn sext12(v: u64) -> i16 {
    (((v & 0xfff) as u16) << 4) as i16 >> 4
}

/// Path A I: bits \[11:0\] of the LA word, signed 12-bit (stream88xx.h `la_i`; both chips).
#[inline]
pub fn la_i(w: u64) -> i16 {
    sext12(w)
}

/// Path A Q: bits \[23:12\] (stream88xx.h `la_q`; both chips).
#[inline]
pub fn la_q(w: u64) -> i16 {
    sext12(w >> 12)
}

/// Path B I (stream_cu.h `path_b_i`): the 8822C (`cu`) at \[55:44\]; the 8822B (dma_type 4, both paths) at
/// \[35:24\], in path A's layout.
#[inline]
pub fn path_b_i(w: u64, cu: bool) -> i16 {
    if cu {
        sext12(w >> 44)
    } else {
        la_i(w >> 24)
    }
}

/// Path B Q (stream_cu.h `path_b_q`): the 8822C at \[43:32\]; the 8822B at \[47:36\].
#[inline]
pub fn path_b_q(w: u64, cu: bool) -> i16 {
    if cu {
        sext12(w >> 32)
    } else {
        la_q(w >> 24)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Packs 12-bit fields at bit offsets into a word, as the chip would.
    fn word(fields: &[(u32, i16)]) -> u64 {
        fields
            .iter()
            .fold(0u64, |w, &(at, v)| w | (((v as u16 as u64) & 0xfff) << at))
    }

    #[test]
    fn path_a_both_signs() {
        // I [11:0], Q [23:12]: the same on both chips
        for (i, q) in [
            (0, 0),
            (1, -1),
            (2047, -2048),
            (-2048, 2047),
            (-1, 1),
            (1000, -1234),
        ] {
            let w = word(&[(0, i), (12, q)]) | 0xdead_0000_0000_0000; // bits above path A play no part
            assert_eq!((la_i(w), la_q(w)), (i, q), "{w:#018x}");
        }
        assert_eq!(la_i(0x800), -2048);
        assert_eq!(la_i(0x7ff), 2047);
        assert_eq!(la_i(0xfff), -1);
        assert_eq!(la_q(0x800_000), -2048);
    }

    #[test]
    fn path_b_8822b() {
        // 8812BU with kDmaBothPaths8822b: B's I [35:24], Q [47:36]
        for (ai, aq, bi, bq) in [
            (5, -6, -7, 8),
            (-2048, 2047, 2047, -2048),
            (-1, -1, -1, -1),
            (300, 0, -300, 1),
        ] {
            let w = word(&[(0, ai), (12, aq), (24, bi), (36, bq)]);
            assert_eq!((la_i(w), la_q(w)), (ai, aq));
            assert_eq!(
                (path_b_i(w, false), path_b_q(w, false)),
                (bi, bq),
                "{w:#018x}"
            );
        }
        assert_eq!(path_b_i(0x0000_0008_0000_0000, false), -2048); // bit 35
        assert_eq!(path_b_q(0x0000_8000_0000_0000, false), -2048);
    }

    #[test]
    fn path_b_8822c() {
        // 8812CU: B's Q [43:32], I [55:44]
        for (ai, aq, bi, bq) in [
            (5, -6, -7, 8),
            (-2048, 2047, 2047, -2048),
            (-1, 1, 1, -1),
            (0, 0, -1000, 999),
        ] {
            let w = word(&[(0, ai), (12, aq), (44, bi), (32, bq)]);
            assert_eq!((la_i(w), la_q(w)), (ai, aq));
            assert_eq!(
                (path_b_i(w, true), path_b_q(w, true)),
                (bi, bq),
                "{w:#018x}"
            );
        }
        assert_eq!(path_b_i(0x0080_0000_0000_0000, true), -2048);
        assert_eq!(path_b_q(0x0000_0800_0000_0000, true), -2048);
        // the top byte plays no part
        assert_eq!(path_b_i(0xff00_0000_0000_0000, true), 0);
    }

    #[test]
    fn the_two_layouts_differ() {
        // the same word read as each chip's: B is elsewhere
        let b = word(&[(24, 100), (36, -100)]);
        let c = word(&[(32, 7), (44, -7)]);
        assert_eq!((path_b_i(b, false), path_b_q(b, false)), (100, -100));
        assert_eq!((path_b_i(c, true), path_b_q(c, true)), (-7, 7));
        assert_eq!((path_b_i(b, true), path_b_q(b, true)), (15, -1600)); // (an 8822B word read as an 8822C one)
    }

    #[test]
    fn words_little_endian() {
        let mut bank = vec![0u8; 16];
        bank[..8].copy_from_slice(&0x0123_4567_89ab_cdefu64.to_le_bytes());
        bank[8] = 0xff;
        let w: Vec<u64> = words(&bank).collect();
        assert_eq!(w, vec![0x0123_4567_89ab_cdef, 0xff]);
    }
}
