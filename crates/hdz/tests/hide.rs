//! Blocks received badly, hidden (blocks::Hide), on the synthetic transmitter (ported from fpvDROID
//! native/tests/hdz_hide_tests.cpp).
mod common;

use common::{through_blocks, BANK};
use hdz::blocks::{
    decode_frame, HideState, HIDE_AGREE, HIDE_COLOUR, HIDE_COLOUR_FRAMES, HIDE_FRAMES, HIDE_LIMIT,
};
use hdz::doubt::{LEVEL_DOUBT, LEVEL_DOUBT_CARRIER, SIGN_DOUBT, SIGN_DOUBT_CARRIER};
use hdz::mode::{K720P60, MODES};
use hdz::tx::{encode, test_card, vtx_byte, Options, Picture, Transmitter};
use hdz::FS;
use hdz::{Decoder, DecoderOptions, Mode};

/// Units of the middle row whose cells carry the doubts, each a case of its own (`Scene::doubt`).
const U1: usize = 3;
const U2: usize = 7;
const U3: usize = 11;
const U4: usize = 15;
const U5: usize = 19;
const U6: usize = 23;
const U7: usize = 27;
const U8: usize = 31;
const U9: usize = 35;
const U10: usize = 39;
const U11: usize = 43;

/// One mode's pictures to hide in: the test card (a), and later pictures unlike it in every block (b), whose cells
/// in row r get doubts (`doubt`): U1 all of its first luma block's, U3 its second's levels; U2 all of the colour's;
/// U4 signs a luma block does not read; U5 one sign; U6 eight signs of the second luma block; U7 two signs of Cr; U8
/// one of Cb; U9 two of Cb's carriers' doubts; U10 a luma block's, and U11 the colour's, carriers' doubts.
struct Scene {
    m: &'static Mode,
    pa: Picture,
    a: Vec<u8>,
    r: usize,
}

impl Scene {
    fn new(m: &'static Mode) -> Self {
        let pa = test_card(0, m);
        let mut a = Vec::new();
        encode(&pa, m, &mut a);
        Scene {
            m,
            pa,
            a,
            r: m.rows / 2,
        }
    }
    /// b: every luma block 60 levels from a's, the colour 40 (Cb) and 30 (Cr), and 30 more on odd steps.
    fn later(&self, step: i32) -> Picture {
        let (m, pa) = (self.m, &self.pa);
        let mut pb = pa.clone();
        let s = 30.0 * (step & 1) as f32;
        for r in 0..m.rows {
            for x in 0..m.w / 8 {
                pb.y[r][x] = if pa.y[r][x] < 128.0 {
                    pa.y[r][x] + 60.0
                } else {
                    pa.y[r][x] - 60.0
                };
            }
            for u in 0..m.units {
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
    }
    fn doubt(&self, cells: &mut [u8]) {
        let m = self.m;
        let (uc, lc, cc) = (m.unit.cells(), m.unit.luma(), m.unit.chroma());
        let both = SIGN_DOUBT | LEVEL_DOUBT;
        let carrier = SIGN_DOUBT_CARRIER | LEVEL_DOUBT_CARRIER;
        let at = |u: usize, k: usize| (self.r * m.units + u) * uc + k;
        for k in 0..lc {
            cells[at(U1, k)] |= both;
            cells[at(U3, lc + k)] |= LEVEL_DOUBT;
        }
        for k in 0..2 * cc {
            cells[at(U2, 2 * lc + k)] |= both;
        }
        for k in 17..lc {
            cells[at(U4, k)] |= SIGN_DOUBT;
        }
        cells[at(U5, 0)] |= SIGN_DOUBT;
        for k in 0..8 {
            cells[at(U6, lc + k)] |= SIGN_DOUBT;
        }
        for k in 0..2 {
            cells[at(U7, 2 * lc + cc + k)] |= SIGN_DOUBT;
        }
        cells[at(U8, 2 * lc)] |= SIGN_DOUBT;
        for k in 0..2 {
            cells[at(U9, 2 * lc + k)] |= SIGN_DOUBT_CARRIER;
        }
        for k in 0..lc {
            cells[at(U10, k)] |= carrier;
        }
        for k in 0..2 * cc {
            cells[at(U11, 2 * lc + k)] |= carrier;
        }
    }
    /// p's cells with the doubts.
    fn doubted(&self, p: &Picture) -> Vec<u8> {
        let mut c = Vec::new();
        encode(p, self.m, &mut c);
        self.doubt(&mut c);
        c
    }
    /// What b shows after a: a's in what is kept (the luma, the colour).
    fn expected(&self, pb: &Picture, luma: bool, colour: bool) -> Picture {
        let (pa, r) = (&self.pa, self.r);
        let mut pm = pb.clone();
        if luma {
            for x in [2 * U1, 2 * U2, 2 * U2 + 1, 2 * U6 + 1] {
                pm.y[r][x] = pa.y[r][x];
            }
        }
        if colour {
            for u in [U1, U2, U6, U11] {
                pm.cb[r][u] = pa.cb[r][u];
                pm.cr[r][u] = pa.cr[r][u];
            }
            pm.cr[r][U7] = pa.cr[r][U7];
            pm.cb[r][U9] = pa.cb[r][U9];
        }
        pm
    }
    /// The cells decoded, with the Hide of `state` or none.
    fn decode(&self, cells: &[u8], state: Option<&mut HideState>) -> Vec<u8> {
        let mut out = vec![0u8; self.m.w * self.m.h * 4];
        let mut hide = state.map(|s| s.from(self.m, 0, HIDE_LIMIT, HIDE_COLOUR));
        decode_frame(self.m, cells, &mut out, None, hide.as_mut());
        out
    }
    /// A Hide that has shown a and nothing before it.
    fn after_a(&self) -> HideState {
        let mut state = HideState::new();
        assert!(self.decode(&self.a, Some(&mut state)) == through_blocks(&self.pa, self.m));
        state
    }
    /// The ages of unit u of row r.
    fn ages(&self, state: &mut HideState, u: usize) -> [u8; 4] {
        let i = (self.r * self.m.units + u) * 4;
        let h = state.from(self.m, 0, HIDE_LIMIT, HIDE_COLOUR);
        h.ages()[i..i + 4].try_into().unwrap()
    }
}

/// Hiding (fpvDROID's hdz_hide_tests.cpp case, a part each): in every mode.
fn each_mode(case: &str, f: impl Fn(&Scene)) {
    for &m in MODES.iter() {
        f(&Scene::new(m));
        eprintln!("hiding {}: {case}", m.name);
    }
}

/// Without a Hide the doubts change nothing, nor do they on a picture with nothing before it.
#[test]
fn hiding_needs_a_picture_before() {
    each_mode("nothing hidden without one", |s| {
        let m = s.m;
        let pb = s.later(0);
        let b = s.doubted(&pb);
        let big_b = through_blocks(&pb, m);
        assert!(
            s.decode(&b, None) == big_b,
            "{}: no Hide, the doubts change nothing",
            m.name
        );
        let mut state = HideState::new();
        assert!(
            s.decode(&b, Some(&mut state)) == big_b,
            "{}: nothing before it",
            m.name
        );
        let h = state.from(m, 0, HIDE_LIMIT, HIDE_COLOUR);
        assert!(h.ages()[..m.rows * m.units * 4].iter().all(|&a| a == 0));
    });
}

/// b after a, its colour another every frame: a block whose wrong bits would do it damage is shown as it was last
/// shown, a half's luma for HIDE_FRAMES frames in a row, the unit's colour with it HIDE_COLOUR_FRAMES; doubt in a
/// unit's colour keeps both its halves; a colour block in less doubt is kept by itself, and on its carriers' doubts
/// too, which keep no half; doubts on bits a block does not read, or too few, change nothing.
#[test]
fn hiding_badly_received_blocks() {
    each_mode("kept as they should be", |s| {
        let m = s.m;
        let mut state = s.after_a();
        for round in 1..=HIDE_COLOUR_FRAMES as i32 + 1 {
            let pb = s.later(round);
            let out = s.decode(&s.doubted(&pb), Some(&mut state));
            let pm = s.expected(
                &pb,
                round <= HIDE_FRAMES as i32,
                round <= HIDE_COLOUR_FRAMES as i32,
            );
            assert!(out == through_blocks(&pm, m), "{}: round {round}", m.name);
            let (age, age7) = (s.ages(&mut state, U1), s.ages(&mut state, U7));
            let hf = HIDE_FRAMES as i32;
            let want0 = if round <= hf { round } else { round - hf - 1 };
            assert!(
                age[0] as i32 == want0 && age[1] == 0,
                "{}: round {round} {age:?}",
                m.name
            );
            let c = (round % (HIDE_COLOUR_FRAMES as i32 + 1)) as u8;
            assert!(age[2] == c && age[3] == c);
            assert!(age7 == [0, 0, 0, c]);
        }
    });
}

/// b twice after a, its colour 6 levels on the second time: a colour block within HIDE_AGREE of the one that came
/// before is right, and shown.
#[test]
fn hiding_shows_a_colour_as_the_one_that_came_before() {
    each_mode("agreeing colour shown", |s| {
        let m = s.m;
        let mut state = s.after_a();
        let mut pb = s.later(0);
        let out = s.decode(&s.doubted(&pb), Some(&mut state));
        assert!(out == through_blocks(&s.expected(&pb, true, true), m));
        for r in 0..m.rows {
            for u in 0..m.units {
                pb.cb[r][u] += 6.0;
                pb.cr[r][u] += 6.0;
            }
        }
        let out = s.decode(&s.doubted(&pb), Some(&mut state));
        assert!(
            out == through_blocks(&s.expected(&pb, true, false), m),
            "{}: agreeing colour",
            m.name
        );
        let (age, age7) = (s.ages(&mut state, U1), s.ages(&mut state, U7));
        assert!(age[0] == 2 && age[2] == 0 && age[3] == 0 && age7[3] == 0);
    });
}

/// a's own cells with the doubts after a: a colour block as the one shown is right, and shown.
#[test]
fn hiding_shows_a_colour_as_the_one_shown() {
    each_mode("colour as shown", |s| {
        let mut state = s.after_a();
        let mut c = s.a.clone();
        s.doubt(&mut c);
        assert!(s.decode(&c, Some(&mut state)) == through_blocks(&s.pa, s.m));
        let (age, age7) = (s.ages(&mut state, U1), s.ages(&mut state, U7));
        assert!(age[0] == 1 && age[2] == 0 && age[3] == 0 && age7[3] == 0);
    });
}

/// b after a with the stream cut short by 10 units: cells past the stream's end count as doubted, and those units are
/// kept (a colour block of a's close enough to zero, which the missing cells decode as, agrees and is shown).
#[test]
fn hiding_a_stream_cut_short() {
    each_mode("the stream cut short", |s| {
        let m = s.m;
        let (pa, uc, lc, cc) = (&s.pa, m.unit.cells(), m.unit.luma(), m.unit.chroma());
        let mut state = s.after_a();
        let pb = s.later(0);
        let b = s.doubted(&pb);
        let out = s.decode(&b[..b.len() - 10 * uc], Some(&mut state));
        let mut pm = s.expected(&pb, true, true);
        let (lr, units) = (m.rows - 1, m.units);
        for u in units - 10..units {
            pm.y[lr][2 * u] = pa.y[lr][2 * u];
            pm.y[lr][2 * u + 1] = pa.y[lr][2 * u + 1];
            pm.cb[lr][u] = pa.cb[lr][u];
            pm.cr[lr][u] = pa.cr[lr][u];
        }
        let mut c = Vec::new();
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
        assert!(
            out == s.decode(&c, None),
            "{}: the stream cut short",
            m.name
        );
    });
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
            hide: Some(HIDE_LIMIT),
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
