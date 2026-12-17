//! The decoder on the synthetic transmitter (ported from fpvDROID native/tests/hdz_tests.cpp): each case asserts what
//! the C++ case does. `cargo test -p hdz --release -- --nocapture` shows each run's numbers.
mod common;

use common::{decode, show, Ants, Noise, Sent, BANK};
use hdz::blocks::decode_frame;
use hdz::mode::{K1080P30, K540P60, K540P90, K540P90CROP, K720P60, K960X720P60, MODES};
use hdz::tx::{encode, test_card, vtx_byte, Options, Picture, Transmitter};
use hdz::{
    band_shown, msps, other, prefix_score, AntennaPrep, Band, BandProbe, Cf, FrontEnd, Mode,
    Resampler,
};
use hdz::{Antennas, FS};

fn opts(mode: &'static Mode, offset_hz: f64, snr_db: f64) -> Options {
    Options {
        mode,
        offset_hz,
        snr_db,
        ..Default::default()
    }
}

fn expected_rgb(p: &Picture, x: usize, y: usize) -> [f32; 3] {
    let (l, cb, cr) = (p.y[y / 8][x / 8], p.cb[y / 8][x / 16], p.cr[y / 8][x / 16]);
    [l + 1.402 * cr, l - 0.344 * cb - 0.714 * cr, l + 1.772 * cb]
}

/// The test card's cells through the block decoder, in each mode: every block's middle pixel as the card has it
/// (within a few levels), two blocks clipped past both ends, and the box where the card puts it.
#[test]
fn the_picture() {
    for &m in MODES.iter() {
        let mut card = test_card(5, m);
        card.y[0][0] = 240.0;
        card.y[0][1] = 240.0;
        card.cb[0][0] = 110.0;
        card.cr[0][0] = 110.0; // R, B over 255
        card.y[1][0] = 16.0;
        card.y[1][1] = 16.0;
        card.cb[1][0] = -110.0;
        card.cr[1][0] = -110.0; // R, B under 0
        let mut cells = Vec::new();
        encode(&card, m, &mut cells);
        assert_eq!(cells.len(), m.stream());
        let (w, h) = (m.w as usize, m.h as usize);
        let mut rgbx = vec![0u8; w * h * 4];
        decode_frame(m, &cells, &mut rgbx, None, None);
        let mut worst = 0f32;
        for y in (4..h).step_by(8) {
            for x in (4..w).step_by(8) {
                let want = expected_rgb(&card, x, y);
                let px = &rgbx[(y * w + x) * 4..];
                for c in 0..3 {
                    worst = worst.max((want[c].clamp(0.0, 255.0) - px[c] as f32).abs());
                }
            }
        }
        eprintln!("picture {}: worst {worst:.1} levels off", m.name);
        assert!(worst <= 6.0, "{}", m.name);
        let r = (m.rows * 7 / 9 * 8 + 4) as usize;
        let bx = &rgbx[(r * w + 5 * 16 + 8) * 4..];
        assert!(
            bx[0] > 220 && bx[1] > 220 && bx[2] > 220,
            "{}: the box",
            m.name
        );
    }
}

/// A clean signal in each mode the frames tell: locked within a frame or two, every frame after cell for cell as
/// sent, the carrier where it is, in the right mode; and with two antennas through a 25 ppm clock.
#[test]
fn a_clean_signal() {
    let r = decode(opts(&K720P60, 1e6, 35.0), 0.3, Ants::A, None);
    show("clean", &r);
    assert!(r.frames >= 15); // 18 sent in 0.3 s
    assert!(r.worst >= 0.999);
    assert!(r.st.locked);
    assert!((r.st.carrier_hz - 1e6).abs() < 2e3);
    assert!(r.st.evm_db < -25.0);
    assert!(r.st.ant_snr_db[0] > 28.0);
    assert!(*r.st.mode == K720P60 && r.other_mode == 0);
}

#[test]
fn a_clean_540p90_signal() {
    let r = decode(opts(&K540P90CROP, 1e6, 35.0), 0.3, Ants::A, None);
    show("540p90 crop, clean", &r);
    assert!(r.frames >= 22); // 27 sent
    assert!(r.worst >= 0.999 && r.other_mode == 0);
    assert!(r.st.locked && *r.st.mode == K540P90CROP);
    assert!(r.st.evm_db < -22.0);
    let o = Options {
        clock_ppm: 25.0,
        ..opts(&K540P90CROP, 1e6, 25.0)
    };
    let c = decode(o, 0.3, Ants::Combine, None);
    show("540p90 crop, two antennas, 25 ppm", &c);
    assert!(c.frames >= 22 && c.worst >= 0.999 && c.other_mode == 0 && *c.st.mode == K540P90CROP);
}

#[test]
fn a_clean_1080p30_signal() {
    let r = decode(opts(&K1080P30, 1e6, 35.0), 0.6, Ants::A, None);
    show("1080p30, clean", &r);
    assert!(r.frames >= 13); // 18 sent
    assert!(r.worst >= 0.999 && r.other_mode == 0);
    assert!(r.st.locked && *r.st.mode == K1080P30);
    assert!(r.st.evm_db < -24.0);
    let o = Options {
        clock_ppm: 25.0,
        ..opts(&K1080P30, 1e6, 25.0)
    };
    let c = decode(o, 0.6, Ants::Combine, None);
    show("1080p30, two antennas, 25 ppm", &c);
    assert!(c.frames >= 13 && c.worst >= 0.999 && c.other_mode == 0 && *c.st.mode == K1080P30);
}

/// The modes the decoder tells by the VTX's status packet alone (960x720p60, 540p90, 540p60 in the narrow band): every
/// frame with it; without a data link, none of them given as its picture.
#[test]
fn the_modes_the_status_tells() {
    for m in [&K960X720P60, &K540P90, &K540P60] {
        let mut o = opts(m, 1e6, 30.0);
        o.status = Some(vtx_byte(m));
        let secs = if *m == K540P90 { 0.4 } else { 0.5 };
        let r = decode(o, secs, Ants::A, None);
        let sent = (secs * m.fps()) as i32;
        show(&format!("{}, the VTX's status packets", m.name), &r);
        assert!(r.frames >= sent - 8, "{}", m.name);
        assert!(
            r.worst >= 0.999 && r.other_mode == 0 && *r.st.mode == *m,
            "{}",
            m.name
        );
        assert!(r.link.have_status && r.link.status[0] == vtx_byte(m));
        if m.band == Band::Narrow {
            continue;
        }
        let alone = decode(opts(m, 1e6, 30.0), secs, Ants::A, None);
        show(&format!("{}, no data link", m.name), &alone);
        assert!(alone.worst < 0.1 || alone.frames == 0, "{}", m.name);
        assert!(alone.frames <= 2, "{}", m.name);
    }
}

/// The VTX's clock and carrier a little off, more noise, the channel the other side of the centre; and weak.
#[test]
fn an_off_clock_and_noise() {
    let o = Options {
        clock_ppm: 25.0,
        ..opts(&K720P60, -2.3e6, 25.0)
    };
    let r = decode(o, 0.3, Ants::A, Some(-2.3e6 - 40e3));
    show("off clock, 25 dB", &r);
    assert!(r.frames >= 15);
    assert!(r.mean >= 0.999);
    assert!((r.st.carrier_hz + 2.3e6).abs() < 2e3);
    assert!((r.st.clock_ppm - 25.0).abs() < 3.0);
    let o = Options {
        clock_ppm: 25.0,
        ..opts(&K720P60, -2.3e6, 14.0)
    };
    let w = decode(o, 0.3, Ants::A, Some(-2.3e6));
    show("14 dB", &w);
    assert!(w.frames >= 12);
    assert!(w.mean >= 0.75);
}

/// A weak signal, 8 dB, in each mode: every frame after the lock, none with its cells moved by a symbol (as right as
/// the noise lets a frame be, none under 0.5), in the right mode.
#[test]
fn a_weak_signal() {
    for &m in MODES.iter() {
        let mut o = opts(m, 1e6, 8.0);
        o.status = Some(vtx_byte(m));
        let secs = if *m == K1080P30 { 1.0 } else { 0.5 };
        let r = decode(o, secs, Ants::A, None);
        let sent = (secs * m.fps()) as i32;
        show(&format!("{}, 8 dB", m.name), &r);
        assert!(r.frames >= sent - 6, "{}", m.name);
        assert!(r.worst >= 0.5 && r.mean >= 0.5, "{}", m.name);
        assert!(r.other_mode == 0 && *r.st.mode == *m, "{}", m.name);
    }
}

/// Nothing to lock to: a channel 3 MHz from where the decoder is told it is, and noise alone.
#[test]
fn nothing_there() {
    let off = decode(opts(&K720P60, 1e6, 30.0), 0.15, Ants::A, Some(-2e6));
    show("3 MHz off", &off);
    assert_eq!(off.frames, 0);
    let mut noise = Noise::new(3);
    let mut fe = FrontEnd::new(1e6, 8, Antennas::One, Band::Wide);
    let mut frames = 0;
    let mut x = vec![0i16; 2 * BANK];
    for _ in 0..400 {
        noise.fill(&mut x, 40.0);
        fe.push(
            &x,
            BANK,
            &mut |_: &[u8], _: &'static Mode, _: i32, _: i32| frames += 1,
            None,
        );
    }
    assert_eq!(frames, 0);
    assert!(!fe.status().locked);
}

fn fade(t: f64, first: f64) -> f64 {
    let mut db = 0f64;
    let mut s = first;
    while s < 1.0 {
        db = db.min(-40.0 * ((t - s).min(s + 0.04 - t) / 0.005).clamp(0.0, 1.0));
        s += 0.2;
    }
    10f64.powf(db / 20.0)
}

/// Two antennas through fades: each fades out (40 dB down for 40 ms) while the other holds. A alone loses the frames
/// of its fades and gives none of them as noise; combined, nothing after the first lock is lost.
#[test]
fn two_antennas_combined_through_fades() {
    let fading = |later: f64| Options {
        b_gain: 0.8,
        fade_a: Some(Box::new(move |t| fade(t, 0.10 + later))),
        fade_b: Some(Box::new(move |t| fade(t, 0.20 + later))),
        ..opts(&K720P60, 1e6, 30.0)
    };
    let secs = 0.5;
    let a = decode(fading(0.0), secs, Ants::A, None);
    let c = decode(fading(0.0), secs, Ants::Combine, None);
    show("fades, A alone", &a);
    show("fades, combined", &c);
    assert!(c.frames >= 27);
    assert!(c.worst >= 0.999);
    assert_eq!(c.st.antennas, Antennas::Two);
    assert!(a.frames <= c.frames - 4);
    assert!(a.worst >= 0.99);
    let l = decode(fading(2e-3), secs, Ants::A, None);
    show("fades 2 ms later, A alone", &l);
    assert!(l.frames <= c.frames - 4);
    assert!(l.worst >= 0.99);
}

/// Combined, an antenna 12 dB weaker adds a little and takes nothing; one with noise alone, or dead, costs nothing.
#[test]
fn combined_by_each_antennas_signal() {
    let a = decode(opts(&K720P60, 1e6, 14.0), 0.3, Ants::A, None);
    let weak = decode(
        Options {
            b_gain: 0.25,
            ..opts(&K720P60, 1e6, 14.0)
        },
        0.3,
        Ants::Combine,
        None,
    );
    let noise = decode(
        Options {
            b_gain: 0.25,
            fade_b: Some(Box::new(|_| 0.0)),
            ..opts(&K720P60, 1e6, 14.0)
        },
        0.3,
        Ants::Combine,
        None,
    );
    let dead = decode(
        Options {
            b_gain: 0.25,
            fade_b: Some(Box::new(|_| 0.0)),
            b_dead: true,
            ..opts(&K720P60, 1e6, 14.0)
        },
        0.3,
        Ants::Combine,
        None,
    );
    show("14 dB, A alone", &a);
    show("14 dB, B 12 dB weaker, combined", &weak);
    show("14 dB, B its noise alone, combined", &noise);
    show("14 dB, B zeros, combined", &dead);
    assert!(a.frames >= 12);
    assert!(weak.frames >= a.frames && weak.mean >= a.mean);
    assert!(noise.frames >= a.frames - 1 && noise.mean >= a.mean - 0.005);
    assert!(dead.frames >= a.frames - 1 && dead.mean >= a.mean - 0.005);
}

/// The better antenna (AntennaSelect): A blocked from 0.1 s on, B taken once; and B stronger but fading, A kept.
#[test]
fn the_better_antenna() {
    let o = || Options {
        b_gain: 0.8,
        fade_a: Some(Box::new(|t| if t < 0.1 { 1.0 } else { 0.003 })),
        ..opts(&K720P60, 1e6, 30.0)
    };
    let a = decode(o(), 0.5, Ants::A, None);
    let best = decode(o(), 0.5, Ants::Best, None);
    show("A dark, A alone", &a);
    show("A dark, best", &best);
    assert!(a.frames <= 7);
    assert!(best.frames >= a.frames + 18);
    assert_eq!(best.switches, 1);
    assert!(best.st.locked);
    let f = Options {
        b_gain: 1.2,
        fade_b: Some(Box::new(|t| {
            0.5 + 0.5 * (2.0 * std::f64::consts::PI * 15.0 * t).sin()
        })),
        ..opts(&K720P60, 1e6, 30.0)
    };
    let keep = decode(f, 0.3, Ants::Best, None);
    show("A clean, best", &keep);
    assert_eq!(keep.switches, 0);
    assert!(keep.frames >= 15);
    assert!(keep.worst >= 0.999);
}

/// Samples go missing (a lost bank, a full queue): the symbols after the break start elsewhere, by moves the
/// continual pilots do not show too (256, 512, 544, 800, 128 samples of the band's). After each, no wait for a whole
/// frame is longer than three frame periods, in both bands, and the lock holds.
#[test]
fn samples_go_missing() {
    for mode in [&K720P60, &K540P60] {
        let mut tx = Transmitter::new(opts(mode, 1e6, 35.0));
        let mut fe = FrontEnd::new(1e6, 8, Antennas::One, mode.band);
        let mut sent = Sent::default();
        let rate = msps(mode.band) as f64 * 1e6;
        let period = FS / mode.fps();
        let mut pushed = 0u64;
        let mut good: Vec<u64> = Vec::new();
        let mut a = vec![0i16; 2 * BANK];
        let mut lost = vec![0i16; 2 * 4096];
        let mut run = |tx: &mut Transmitter,
                       fe: &mut FrontEnd,
                       pushed: &mut u64,
                       good: &mut Vec<u64>,
                       seconds: f64| {
            let mut done = 0;
            while done < (seconds * FS) as usize {
                tx.next(&mut a, None, BANK);
                let mut got = Vec::new();
                fe.push(
                    &a,
                    BANK,
                    &mut |c: &[u8], m: &'static Mode, _: i32, _: i32| got.push((c.to_vec(), m)),
                    None,
                );
                for (c, m) in got {
                    if sent.nearest(tx, &c, m).equal >= 0.999 {
                        good.push(*pushed);
                    }
                }
                *pushed += BANK as u64;
                done += BANK;
            }
        };
        run(&mut tx, &mut fe, &mut pushed, &mut good, 0.15);
        assert!(!good.is_empty());
        for moved in [256, 512, 544, 800, 128] {
            let pairs = (moved as f64 * FS / rate).round() as usize;
            tx.next(&mut lost, None, pairs);
            let at = pushed;
            let before = good.len();
            run(&mut tx, &mut fe, &mut pushed, &mut good, 0.15);
            let (mut last, mut longest) = (at, 0);
            for &g in &good[before..] {
                longest = longest.max(g - last);
                last = g;
            }
            longest = longest.max(pushed - last);
            eprintln!(
                "{}, {pairs} samples missing: {} whole frames after, the longest wait {:.2} frame periods",
                mode.name,
                good.len() - before,
                longest as f64 / period
            );
            assert!(
                longest as f64 <= 3.0 * period,
                "{} moved {moved}",
                mode.name
            );
        }
        assert!(fe.status().locked);
    }
}

/// A VTX that changes mode: 720p60, then 540p90 crop, 1080p30, 720p60 again, each a fresh transmitter. The first mode
/// at once; each change takes 60 frames of the new mode; no frame is ever delivered in the wrong mode. (The frame
/// under way when the stream changes is left out.)
#[test]
fn a_vtx_that_changes_mode() {
    let mut fe = FrontEnd::new(1e6, 8, Antennas::One, Band::Wide);
    let segs: [(&'static Mode, f64); 4] = [
        (&K720P60, 0.3),
        (&K540P90CROP, 1.2),
        (&K1080P30, 2.5),
        (&K720P60, 1.4),
    ];
    let mut a = vec![0i16; 2 * BANK];
    for (i, &(mode, seconds)) in segs.iter().enumerate() {
        let o = Options {
            seed: 7 + i as u64,
            ..opts(mode, 1e6, 35.0)
        };
        let mut tx = Transmitter::new(o);
        let mut sent = Sent::default();
        let (mut frames, mut wrong, mut worst, mut first) = (0, 0, 1f64, true);
        let mut done = 0;
        while done < (seconds * FS) as usize {
            tx.next(&mut a, None, BANK);
            let mut got = Vec::new();
            fe.push(
                &a,
                BANK,
                &mut |c: &[u8], m: &'static Mode, _: i32, _: i32| got.push((c.to_vec(), m)),
                None,
            );
            for (c, m) in got {
                let best = sent.nearest(&tx, &c, m).equal;
                let straddles = first && i > 0;
                first = false;
                if straddles {
                    continue;
                }
                frames += 1;
                wrong += (*m != *mode) as i32;
                worst = worst.min(best);
            }
            done += BANK;
        }
        let sent_n = (seconds * mode.fps()) as i32;
        eprintln!("mode change, {}: {frames} frames of {sent_n} sent, {wrong} in the wrong mode, worst {worst:.4}", mode.name);
        if i == 0 {
            assert!(frames >= sent_n - 5);
        } else {
            assert!(
                frames >= sent_n - 70 && frames <= sent_n - 55,
                "{}: {frames} of {sent_n}",
                mode.name
            );
        }
        assert_eq!(wrong, 0);
        assert!(worst >= 0.999);
    }
    assert!(*fe.status().mode == K720P60);
}

/// A VTX that says its mode on the data link: one that names its frames' mode has every frame given; one that names
/// a mode the decoder does not take (1080p24) has none given from the first packet on, and those are counted.
#[test]
fn a_vtx_that_says_a_mode_not_decoded() {
    let said = decode(
        Options {
            status: Some(0xAA),
            ..opts(&K720P60, 1e6, 30.0)
        },
        0.5,
        Ants::A,
        None,
    );
    show("status 720p60", &said);
    assert!(
        said.link.have_status
            && said.link.status[0] == 0xAA
            && said.link.packets >= 50
            && said.link.bad == 0
    );
    assert!(said.frames >= 27 && said.worst >= 0.999 && said.st.held == 0);
    let kept = decode(
        Options {
            status: Some(0xBB),
            ..opts(&K720P60, 1e6, 30.0)
        },
        0.5,
        Ants::A,
        None,
    );
    show("status 1080p24", &kept);
    assert!(kept.link.have_status && kept.link.status[0] == 0xBB && kept.link.bad == 0);
    assert!(kept.st.locked && *kept.st.mode == K720P60);
    assert!(kept.frames <= 2);
    assert!(kept.st.held >= 25 && kept.st.frames == kept.frames as u64 + kept.st.held);
}

/// The OSD: a character the VTX sends at the screen's top left arrives in the decoder's OSD.
#[test]
fn the_osd_arrives() {
    let o = Options {
        status: Some(0x99),
        osd_char: 0x41 + 256,
        ..opts(&K720P60, 1e6, 30.0)
    };
    let r = decode(o, 0.3, Ants::A, None);
    show("osd", &r);
    assert!(r.link.have_status && r.link.bad == 0);
    assert!(r.link.cols > 0 && r.link.rows > 0);
    assert_eq!(r.link.cell[0][0], 0x41 + 256);
}

/// Strips (FrontEnd::set_strips): a frame given in strips of 10 rows adds up to the frame given whole, in every mode,
/// and so with the strips switched on and off at random.
#[test]
fn strips_add_up() {
    const ROWS: i32 = 10;
    for &m in MODES.iter() {
        let mut o = opts(m, 1e6, 30.0);
        o.status = Some(vtx_byte(m));
        let mut tx = Transmitter::new(o);
        let mut whole = FrontEnd::new(1e6, 8, Antennas::One, m.band);
        let mut strips = FrontEnd::new(1e6, 8, Antennas::One, m.band);
        let mut switched = FrontEnd::new(1e6, 8, Antennas::One, m.band);
        strips.set_strips(ROWS);
        #[derive(Default)]
        struct Join {
            cells: Vec<u8>,
            next_row: i32,
            parts: i32,
            gaps: i32,
            short_strips: i32,
            odd_cells: i32,
            frames: Vec<Vec<u8>>,
        }
        let joining = |j: &mut Join, cells: &[u8], mode: &Mode, row0: i32, row1: i32| {
            j.cells.extend_from_slice(cells);
            j.parts += 1;
            j.gaps += (row0 != j.next_row) as i32;
            j.short_strips += (row1 < mode.rows && row1 - row0 != ROWS) as i32;
            j.odd_cells += (row1 < mode.rows
                && cells.len() != (row1 - row0) as usize * mode.row_cells())
                as i32;
            j.next_row = if row1 == mode.rows { 0 } else { row1 };
            if row1 == mode.rows {
                let c = std::mem::take(&mut j.cells);
                j.frames.push(c);
            }
        };
        let mut frames0: Vec<Vec<u8>> = Vec::new();
        let (mut j1, mut j2) = (Join::default(), Join::default());
        let mut rng = 5u64;
        const CHUNK: usize = 4096;
        let mut a = vec![0i16; 2 * CHUNK];
        let seconds = if *m == K1080P30 { 0.6 } else { 0.3 };
        let mut done = 0;
        while done < (seconds * FS) as usize {
            tx.next(&mut a, None, CHUNK);
            whole.push(
                &a,
                CHUNK,
                &mut |c: &[u8], _: &'static Mode, r0: i32, r1: i32| {
                    assert!(r0 == 0 && r1 == m.rows);
                    frames0.push(c.to_vec());
                },
                None,
            );
            strips.push(
                &a,
                CHUNK,
                &mut |c: &[u8], md: &'static Mode, r0: i32, r1: i32| {
                    joining(&mut j1, c, md, r0, r1)
                },
                None,
            );
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            switched.set_strips(if !(rng >> 33).is_multiple_of(3) {
                ROWS
            } else {
                0
            });
            switched.push(
                &a,
                CHUNK,
                &mut |c: &[u8], md: &'static Mode, r0: i32, r1: i32| {
                    joining(&mut j2, c, md, r0, r1)
                },
                None,
            );
            done += CHUNK;
        }
        eprintln!(
            "strips, {}: {} frames whole, {} from {} strips, {} from {} with the strips switched",
            m.name,
            frames0.len(),
            j1.frames.len(),
            j1.parts,
            j2.frames.len(),
            j2.parts
        );
        assert!(frames0.len() >= 13, "{}", m.name);
        assert!(*whole.status().mode == *m);
        assert!(j1.frames == frames0, "{}", m.name);
        assert!(j2.frames == frames0, "{}", m.name);
        assert!(j1.parts >= frames0.len() as i32 * (m.rows / ROWS));
        assert!(j1.gaps == 0 && j1.short_strips == 0 && j2.gaps == 0);
        assert!(j1.odd_cells == 0 && j2.odd_cells == 0);
    }
}

/// The band told from the samples before any lock: the transmitter in each band at 30 and 10 dB; the probe a watch
/// runs moves after two stretches; noise alone and a tone tell neither.
#[test]
fn the_band_told() {
    const PAIRS: usize = BandProbe::PAIRS;
    let mut a = vec![0i16; 2 * PAIRS];
    let at = |a: &[i16], i: usize| Cf::new(a[2 * i] as f32, a[2 * i + 1] as f32);
    for m in [&K720P60, &K540P60] {
        for snr in [30.0, 10.0] {
            let mut tx = Transmitter::new(opts(m, 1e6, snr));
            tx.next(&mut a, None, PAIRS);
            let wide = prefix_score(PAIRS, Band::Wide, |i| at(&a, i));
            let narrow = prefix_score(PAIRS, Band::Narrow, |i| at(&a, i));
            eprintln!(
                "band: {} at {snr:.0} dB, scores wide {wide:.3} narrow {narrow:.3}",
                m.name
            );
            assert_eq!(band_shown(PAIRS, |i| at(&a, i)), Some(m.band));
            let mut probe = BandProbe::new();
            let oth = other(m.band);
            assert_eq!(probe.check(oth, &a, None), oth);
            assert_eq!(probe.check(oth, &a, None), m.band);
            assert_eq!(probe.check(m.band, &a, None), m.band);
            let mut watch = BandProbe::new();
            let mut watched = oth;
            let mut pushed = 0;
            while watched == oth && pushed < 2 * PAIRS + 2 * BandProbe::EVERY {
                let from = pushed % PAIRS;
                watched = watch.push(watched, &a[2 * from..2 * (from + 8192)], None, 8192);
                pushed += 8192;
            }
            assert!(
                watched == m.band
                    && pushed > PAIRS + BandProbe::EVERY
                    && pushed <= 2 * PAIRS + BandProbe::EVERY + 8192
            );
        }
    }
    Noise::new(7).fill(&mut a, 40.0);
    assert_eq!(band_shown(PAIRS, |i| at(&a, i)), None);
    for i in 0..PAIRS {
        let ph = 2.0 * std::f64::consts::PI * 2e6 / FS * i as f64;
        a[2 * i] = (a[2 * i] as f64 + 3000.0 * ph.cos()) as i16;
        a[2 * i + 1] = (a[2 * i + 1] as f64 + 3000.0 * ph.sin()) as i16;
    }
    assert_eq!(band_shown(PAIRS, |i| at(&a, i)), None);
}

/// The front end fed resampled samples (the radio's threads: the resampler on one, the front end on another) gives
/// what `push` gives, frame for frame, one antenna and two.
#[test]
fn resampled_as_the_threads_have_it() {
    for ants in [Antennas::One, Antennas::Two] {
        let mut tx = Transmitter::new(opts(&K720P60, 1e6, 30.0));
        let pairs = (0.2 * FS) as usize;
        let mut a = vec![0i16; 2 * pairs];
        let mut b = vec![0i16; 2 * pairs];
        tx.next(
            &mut a,
            if ants == Antennas::Two {
                Some(&mut b)
            } else {
                None
            },
            pairs,
        );
        if ants == Antennas::Two {
            AntennaPrep::new().process(&mut b, pairs);
        }
        let mut direct: Vec<Vec<u8>> = Vec::new();
        let mut fe = FrontEnd::new(1e6, 8, ants, Band::Wide);
        let bb = if ants == Antennas::Two {
            Some(&b[..])
        } else {
            None
        };
        fe.push(
            &a,
            pairs,
            &mut |c: &[u8], _: &'static Mode, _: i32, _: i32| direct.push(c.to_vec()),
            bb,
        );
        let (mut ra, mut rb) = (
            Resampler::new(1e6, Band::Wide),
            Resampler::new(1e6, Band::Wide),
        );
        let mut y = vec![Cf::default(); ra.capacity(pairs)];
        let mut yb = vec![Cf::default(); ra.capacity(pairs)];
        let n = ra.process(&a, pairs, &mut y);
        if ants == Antennas::Two {
            rb.process(&b, pairs, &mut yb);
        }
        let mut threaded: Vec<Vec<u8>> = Vec::new();
        let mut fe2 = FrontEnd::new(1e6, 8, ants, Band::Wide);
        let yb2 = if ants == Antennas::Two {
            Some(&yb[..n])
        } else {
            None
        };
        fe2.push_resampled(
            &y[..n],
            &mut |c: &[u8], _: &'static Mode, _: i32, _: i32| threaded.push(c.to_vec()),
            yb2,
        );
        assert!(direct.len() >= 9, "{ants:?}: {} frames", direct.len());
        assert!(threaded == direct, "{ants:?}");
    }
}
