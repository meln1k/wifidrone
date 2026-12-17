//! Blocks received badly, hidden (blocks::Hide), on the synthetic transmitter (ported from fpvDROID
//! native/tests/hdz_hide_tests.cpp).
mod common;

use common::BANK;
use hdz::blocks::{
    decode_frame, HideState, HIDE_AGREE, HIDE_COLOUR, HIDE_COLOUR_FRAMES, HIDE_FRAMES, HIDE_LIMIT,
    HIDE_NOTHING,
};
use hdz::doubt::{LEVEL_DOUBT, LEVEL_DOUBT_CARRIER, SIGN_DOUBT, SIGN_DOUBT_CARRIER};
use hdz::mode::{K540P90CROP, K720P60, MODES};
use hdz::tx::{encode, test_card, vtx_byte, Options, Picture, Transmitter};
use hdz::FS;
use hdz::{Decoder, DecoderOptions, Mode};

fn picture(p: &Picture, m: &Mode) -> Vec<u8> {
    let mut c = Vec::new();
    encode(p, m, &mut c);
    let mut rgbx = vec![0u8; (m.w * m.h * 4) as usize];
    decode_frame(m, &c, &mut rgbx, None, None);
    rgbx
}

/// Hiding in every mode: a block whose wrong bits would do it damage is shown as it was last shown (a half's luma for
/// HIDE_FRAMES frames in a row, the unit's colour with it HIDE_COLOUR_FRAMES); doubt in a unit's colour keeps both
/// its halves; a colour block in less doubt is kept by itself, and on its carriers' doubts too, which keep no half; a
/// colour block within HIDE_AGREE of the one that came before is shown; doubts on bits a block does not read, or too
/// few, change nothing, nor does a picture with nothing before it; without a Hide the doubts change nothing; cells
/// past the stream's end count as doubted.
#[test]
fn hiding_badly_received_blocks() {
    for &m in MODES.iter() {
        let nb = (m.w / 8) as usize;
        let (uc, lc, cc) = (
            m.unit.cells() as usize,
            m.unit.luma() as usize,
            m.unit.chroma() as usize,
        );
        let (rows, units) = (m.rows as usize, m.units as usize);
        let pa = test_card(0, m);
        let later = |step: i32| {
            let mut pb = pa.clone();
            let s = 30.0 * (step & 1) as f32;
            for r in 0..rows {
                for x in 0..nb {
                    pb.y[r][x] = if pa.y[r][x] < 128.0 {
                        pa.y[r][x] + 60.0
                    } else {
                        pa.y[r][x] - 60.0
                    };
                }
                for u in 0..units {
                    pb.cb[r][u] = if pa.cb[r][u] < 0.0 {
                        pa.cb[r][u] + 40.0 + s
                    } else {
                        pa.cb[r][u] - 40.0 - s
                    };
                    pb.cr[r][u] = if pa.cr[r][u] < 0.0 {
                        pa.cr[r][u] + 30.0 + s
                    } else {
                        pa.cr[r][u] - 30.0 - s
                    };
                }
            }
            pb
        };
        let px = (m.w * m.h * 4) as usize;
        let mut out = vec![0u8; px];
        let both = SIGN_DOUBT | LEVEL_DOUBT;
        let carrier = SIGN_DOUBT_CARRIER | LEVEL_DOUBT_CARRIER;
        let r = rows / 2;
        let (u1, u2, u3, u4, u5, u6, u7, u8, u9, u10, u11) =
            (3, 7, 11, 15, 19, 23, 27, 31, 35, 39, 43);
        let doubt = |cells: &mut Vec<u8>| {
            let at = |u: usize, k: usize| (r * units + u) * uc + k;
            for k in 0..lc {
                cells[at(u1, k)] |= both;
                cells[at(u3, lc + k)] |= LEVEL_DOUBT;
            }
            for k in 0..2 * cc {
                cells[at(u2, 2 * lc + k)] |= both;
            }
            for k in 17..lc {
                cells[at(u4, k)] |= SIGN_DOUBT;
            }
            cells[at(u5, 0)] |= SIGN_DOUBT;
            for k in 0..8 {
                cells[at(u6, lc + k)] |= SIGN_DOUBT;
            }
            for k in 0..2 {
                cells[at(u7, 2 * lc + cc + k)] |= SIGN_DOUBT;
            }
            cells[at(u8, 2 * lc)] |= SIGN_DOUBT;
            for k in 0..2 {
                cells[at(u9, 2 * lc + k)] |= SIGN_DOUBT_CARRIER;
            }
            for k in 0..lc {
                cells[at(u10, k)] |= carrier;
            }
            for k in 0..2 * cc {
                cells[at(u11, 2 * lc + k)] |= carrier;
            }
        };
        // what b shows after a: a's in what is kept (the luma, the colour)
        let expected = |pb: &Picture, luma: bool, colour: bool| {
            let mut pm = pb.clone();
            if luma {
                for x in [2 * u1, 2 * u2, 2 * u2 + 1, 2 * u6 + 1] {
                    pm.y[r][x] = pa.y[r][x];
                }
            }
            if colour {
                for u in [u1, u2, u6, u11] {
                    pm.cb[r][u] = pa.cb[r][u];
                    pm.cr[r][u] = pa.cr[r][u];
                }
                pm.cr[r][u7] = pa.cr[r][u7];
                pm.cb[r][u9] = pa.cb[r][u9];
            }
            pm
        };
        let big_a = picture(&pa, m);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        encode(&pa, m, &mut a);
        let mut pb = later(0);
        let big_b = picture(&pb, m);
        encode(&pb, m, &mut b);
        doubt(&mut b);
        decode_frame(m, &b, &mut out, None, None);
        assert!(
            out == big_b,
            "{}: no Hide, the doubts change nothing",
            m.name
        );
        let mut state = HideState::new();
        {
            let mut hide = state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR);
            decode_frame(m, &b, &mut out, None, Some(&mut hide));
            assert!(out == big_b, "{}: nothing before it", m.name);
            assert!(hide.age[..rows * units * 4].iter().all(|&h| h == 0));
        }
        // b after a, its colour another every frame
        state.clear();
        decode_frame(
            m,
            &a,
            &mut out,
            None,
            Some(&mut state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR)),
        );
        assert!(out == big_a);
        let (i1, i7) = ((r * units + u1) * 4, (r * units + u7) * 4);
        for round in 1..=HIDE_COLOUR_FRAMES as i32 + 1 {
            pb = later(round);
            encode(&pb, m, &mut b);
            doubt(&mut b);
            let mut hide = state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR);
            decode_frame(m, &b, &mut out, None, Some(&mut hide));
            let pm = expected(
                &pb,
                round <= HIDE_FRAMES as i32,
                round <= HIDE_COLOUR_FRAMES as i32,
            );
            assert!(out == picture(&pm, m), "{}: round {round}", m.name);
            let (age, age7) = (&hide.age[i1..i1 + 4], &hide.age[i7..i7 + 4]);
            let hf = HIDE_FRAMES as i32;
            let want0 = if round <= hf { round } else { round - hf - 1 };
            assert!(
                age[0] as i32 == want0 && age[1] == 0,
                "{}: round {round} {age:?}",
                m.name
            );
            let c = (round % (HIDE_COLOUR_FRAMES as i32 + 1)) as u8;
            assert!(age[2] == c && age[3] == c);
            assert!(age7[0] == 0 && age7[1] == 0 && age7[2] == 0 && age7[3] == c);
        }
        // b twice after a, its colour 6 levels on the second time: as the one that came before, and shown
        state.clear();
        decode_frame(
            m,
            &a,
            &mut out,
            None,
            Some(&mut state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR)),
        );
        pb = later(0);
        encode(&pb, m, &mut b);
        doubt(&mut b);
        decode_frame(
            m,
            &b,
            &mut out,
            None,
            Some(&mut state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR)),
        );
        assert!(out == picture(&expected(&pb, true, true), m));
        for rr in 0..rows {
            for u in 0..units {
                pb.cb[rr][u] += 6.0;
                pb.cr[rr][u] += 6.0;
            }
        }
        encode(&pb, m, &mut b);
        doubt(&mut b);
        {
            let mut hide = state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR);
            decode_frame(m, &b, &mut out, None, Some(&mut hide));
            assert!(
                out == picture(&expected(&pb, true, false), m),
                "{}: agreeing colour",
                m.name
            );
            assert!(
                hide.age[i1] == 2
                    && hide.age[i1 + 2] == 0
                    && hide.age[i1 + 3] == 0
                    && hide.age[i7 + 3] == 0
            );
        }
        // a's own cells with the doubts after a: their colour is as the one shown
        state.clear();
        decode_frame(
            m,
            &a,
            &mut out,
            None,
            Some(&mut state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR)),
        );
        let mut c = a.clone();
        doubt(&mut c);
        {
            let mut hide = state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR);
            decode_frame(m, &c, &mut out, None, Some(&mut hide));
            assert!(out == big_a);
            assert!(
                hide.age[i1] == 1
                    && hide.age[i1 + 2] == 0
                    && hide.age[i1 + 3] == 0
                    && hide.age[i7 + 3] == 0
            );
        }
        // the stream cut short by 10 units: those are kept
        state.clear();
        decode_frame(
            m,
            &a,
            &mut out,
            None,
            Some(&mut state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR)),
        );
        decode_frame(
            m,
            &b[..b.len() - 10 * uc],
            &mut out,
            None,
            Some(&mut state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR)),
        );
        let mut pm = expected(&pb, true, true);
        let lr = rows - 1;
        for u in units - 10..units {
            pm.y[lr][2 * u] = pa.y[lr][2 * u];
            pm.y[lr][2 * u + 1] = pa.y[lr][2 * u + 1];
            pm.cb[lr][u] = pa.cb[lr][u];
            pm.cr[lr][u] = pa.cr[lr][u];
        }
        encode(&pm, m, &mut c);
        for u in units - 10..units {
            for k in 0..2 {
                let v = if k == 1 { pa.cr[lr][u] } else { pa.cb[lr][u] };
                if v.abs() < HIDE_AGREE - 3.0 {
                    let at = (lr * units + u) * uc + 2 * lc + cc * k;
                    c[at..at + cc].fill(0);
                }
            }
        }
        let mut cut = vec![0u8; px];
        decode_frame(m, &c, &mut cut, None, None);
        assert!(out == cut, "{}: the stream cut short", m.name);
        eprintln!("hiding {}: kept as they should be", m.name);
    }
}

/// The Hide's memory: kept from one picture to the next of the same mode, from the row a strip begins at; none for a
/// picture of another mode than the last, or after clear().
#[test]
fn the_hides_memory() {
    let mut s = HideState::new();
    let (m, other) = (&K720P60, &K540P90CROP);
    let row = m.units as usize * 4;
    {
        let h = s.from(m, 0, 30.0, 10.0);
        assert!(h.limit == 30.0 && h.colour == 10.0);
        assert!(h.age[..m.rows as usize * row]
            .iter()
            .all(|&a| a == HIDE_NOTHING));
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

/// The decoder with hiding on: on a clean signal its pictures are those without; on a weak one (12 dB) it hides in at
/// least half of them.
#[test]
fn hiding_leaves_a_clean_picture() {
    for snr in [30.0, 12.0] {
        let o = Options {
            offset_hz: 1e6,
            snr_db: snr,
            status: Some(vtx_byte(&K720P60)),
            ..Default::default()
        };
        let mut tx = Transmitter::new(o);
        let mut plain = Decoder::new(DecoderOptions {
            offset_hz: 1e6,
            ..Default::default()
        });
        let mut hiding = Decoder::new(DecoderOptions {
            offset_hz: 1e6,
            hide: HIDE_LIMIT,
            ..Default::default()
        });
        let (mut f0, mut f1): (Vec<Vec<u8>>, Vec<Vec<u8>>) = (Vec::new(), Vec::new());
        let mut a = vec![0i16; 2 * BANK];
        let mut done = 0;
        while done < (0.3 * FS) as usize {
            tx.next(&mut a, None, BANK);
            plain.push(
                &a,
                BANK,
                &mut |p: &[u8], _: &'static Mode| f0.push(p.to_vec()),
                None,
            );
            hiding.push(
                &a,
                BANK,
                &mut |p: &[u8], _: &'static Mode| f1.push(p.to_vec()),
                None,
            );
            done += BANK;
        }
        let differ = f0.iter().zip(&f1).filter(|(x, y)| x != y).count();
        eprintln!(
            "the decoder at {snr:.0} dB: {} frames, {differ} of them other with hiding",
            f0.len()
        );
        assert!(f0.len() >= 15 && f1.len() == f0.len());
        if snr > 20.0 {
            assert_eq!(differ, 0);
        } else {
            assert!(differ >= f0.len() / 2);
        }
    }
}
