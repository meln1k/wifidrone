//! The decoder on a weak signal made here (ported from fpvDROID native/tests/weak_signal_tests.cpp): the hold, a
//! fade, a weak signal from the start, nothing for a moment, a dropout, a block missing, colour in noise, the channel
//! filter and the colour behind it, how noisy a clean signal's sync reads, and a signal upside down. Each case asserts
//! what the C++ case does; `-- --nocapture` shows each run's numbers in the C++'s words. The C++ cases on the
//! decoder's parts alone (the fold, acquisition, the noise latch, the channel filter's steering, the burst lock, the
//! filter's colour) are unit tests in those modules.
mod common;

use analog::cmath::remainder;
use analog::{Cf, DecoderOpts, DecoderStats, FrontEnd, PictureOpts};
use common::*;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

/// A faded signal through a decoder with the switches o, once (whole: the clean signal's pictures). What came out, how
/// many of its pictures begin where the clean signal's do, whether the last 8 are the clean signal's to a rounding,
/// and whether the signal was kept all through.
struct Kept {
    w: Watched,
    placed: usize,
    same: bool,
    ok: bool,
}

fn kept_through(whole: &[Picture], f: &Signal, o: DecoderOpts) -> Kept {
    let w = watched_late(f, PictureOpts::default(), o, 18.0);
    let st = &w.st;
    let placed = in_place(whole, &w.pics);
    let same = same_pictures(whole, &w.pics, 8, 3);
    let ok = st.losses == 0
        && st.acquisitions == 1
        && st.rephases == 0
        && w.pics.len() == whole.len()
        && placed == w.pics.len()
        && same;
    Kept {
        w,
        placed,
        same,
        ok,
    }
}

fn stripes(seconds: f64) -> Signal {
    moving_stripes(seconds, &NTSC_TV)
}

/// 0.4 s of a signal in which a line's own hsync is a matter of chance: the lock is not lost, every picture comes out
/// and begins where the signal's does, and afterwards the pictures are the clean signal's again, to the pixel.
/// Without the hold the lock goes, and pictures with it.
#[test]
fn the_grid_is_held_through_a_fade() {
    let s = stripes(1.0);
    let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    for sd in [3.0, 6.0] {
        let f = faded(s.clone(), 0.3, 0.7, 0.5, sd, 0.5);
        let k = kept_through(&whole, &f, DecoderOpts::default());
        let st = &k.w.st;
        let bare = decode(&f, no_hold());
        eprintln!(
            "  a fade, noise {sd:.0} MHz: {} pictures of {}, {} in place, the last 8 the same {}; {} holds, {} losses, \
             {} re-phases, {} coasted; without the hold {} pictures, {} losses",
            k.w.pics.len(),
            whole.len(),
            k.placed,
            k.same as i32,
            st.holds,
            st.losses,
            st.rephases,
            st.fields_coasted,
            bare.frames,
            bare.losses
        );
        assert!(k.ok && st.holds >= 1 && !st.holding);
        assert!(bare.losses >= 1 && bare.frames as usize + 5 <= whole.len());
    }
}

/// Such a signal from the first sample: it is acquired, the fold holds its lines, and its fields are found by what
/// their half lines are: nearly every picture comes out, in its place. Without the hold next to none does.
#[test]
fn a_weak_signal_from_the_start() {
    let s = stripes(1.0);
    let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    let f = faded(s, 0.0, 1.0, 0.5, 6.0, 0.5);
    let k = kept_through(&whole, &f, DecoderOpts::default());
    let st = &k.w.st;
    let bare = decode(&f, no_hold());
    let got = k.w.pics.len();
    eprintln!(
        "  weak from the start: {got} pictures of {}, {} in place; {} acquisitions, {} losses, {} holds; without the \
         hold {} pictures",
        whole.len(),
        k.placed,
        st.acquisitions,
        st.losses,
        st.holds,
        bare.frames
    );
    assert!(st.losses == 0 && st.holding && got + 8 >= whole.len() && k.placed + 2 >= got);
    assert!((bare.frames as usize) * 2 < got);
}

/// No signal at all, only noise, for 0.2 s: the grid runs on at the line period, pictures of noise come out in their
/// places, and when the signal is back so are its pictures, to the pixel. For 0.8 s, after a lock of 0.6 s: the lock
/// is given up after as long as it had lasted, and found again when the signal is back.
#[test]
fn nothing_for_a_moment_and_for_long() {
    let s = stripes(1.8);
    let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    let k = kept_through(
        &whole,
        &faded(s.clone(), 0.6, 0.8, 0.0, 6.0, 0.5),
        DecoderOpts::default(),
    );
    let st = &k.w.st;
    let gone = decode(&faded(s, 0.6, 1.4, 0.0, 6.0, 0.5), DecoderOpts::default());
    eprintln!(
        "  nothing for 0.2 s: {} pictures of {}, {} in place, the last 8 the same {}, {} losses, {} re-phases; for \
         0.8 s: {} losses, {} acquisitions, lock {:.2}",
        k.w.pics.len(),
        whole.len(),
        k.placed,
        k.same as i32,
        st.losses,
        st.rephases,
        gone.losses,
        gone.acquisitions,
        gone.lock_recent
    );
    assert!(k.ok);
    assert!(
        gone.losses == 1 && gone.acquisitions == 2 && !gone.acquiring && gone.lock_recent > 0.9
    );
}

/// The signal gone altogether for a second, after 1.4 s of it: the lines and the fields coast through the noise, the
/// lock is kept, and when the signal is back so are its pictures, in their places, to the pixel. Without coasting the
/// lock is given up after half a second and found again only after the signal is back: pictures are missing.
#[test]
fn a_dropout_is_coasted_through() {
    let s = stripes(2.8);
    let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    let f = faded(s, 1.4, 2.4, 0.0, 6.0, 0.5);
    let k = kept_through(&whole, &f, DecoderOpts::default());
    let st = &k.w.st;
    let bare = decode(&f, no_coast());
    eprintln!(
        "  gone for 1 s: {} pictures of {}, {} in place, the last 8 the same {}; {} losses, {} re-phases, {} coasted; \
         without coasting {} pictures, {} losses, {} acquisitions",
        k.w.pics.len(),
        whole.len(),
        k.placed,
        k.same as i32,
        st.losses,
        st.rephases,
        st.fields_coasted,
        bare.frames,
        bare.losses,
        bare.acquisitions
    );
    assert!(
        k.ok && bare.losses == 1
            && bare.acquisitions == 2
            && bare.frames as usize + 5 <= whole.len()
    );
}

/// The pictures of v begun from t0 s on, and before t1, as when they began, without their pixels (in_place).
fn begun(v: &[Picture], t0: f64, t1: f64) -> Vec<Picture> {
    v.iter()
        .filter(|p| p.times.t_first >= T0 + t0 && p.times.t_first < T0 + t1)
        .map(|p| Picture {
            px: Vec::new(),
            times: p.times,
        })
        .collect()
}

/// A block of samples missing from such a signal, as when the phone drops one: 30 lines and a part of a line. The
/// fold of the whole line shows where the hsync has gone, and the grid is put there; the pictures go on coming
/// meanwhile, and 0.2 s on they begin where the signal's do. Two ways for it to go: nothing like a pulse is left
/// where the grid is (stripes, the signal 20 us early); or there is the dark edge of something in the picture there,
/// which passes for a pulse (a bar 15 us into each line, the signal 15 us early).
#[test]
fn a_block_missing_from_a_weak_signal() {
    let dark_bar =
        |s: &mut Signal, _: i64, start: f64| s.put(start + 15.0 * US, start + 20.0 * US, 0.2);
    let bar = video(1.6, on_the_grid, Some(&dark_bar), &NTSC_TV);
    for (name, mut s, us) in [
        ("stripes, 20 us early", stripes(1.6), 20.0),
        ("a dark bar where the grid is", bar, 15.0),
    ] {
        let at = (0.6 * FS) as usize;
        s.d.drain(at..at + (30.0 * T + us * US) as usize);
        // (as a strong signal, its lines found again at once, no field is begun between the jump and the next
        // vertical sync found: the picture in hand at the jump comes out a field late)
        let whole = watched_late(&s, PictureOpts::default(), DecoderOpts::default(), 300.0).pics;
        let f = faded(s, 0.0, 1.6, 0.5, 6.0, 0.5);
        let w = watched_late(&f, PictureOpts::default(), DecoderOpts::default(), 18.0);
        let st = &w.st;
        let after = begun(&w.pics, 0.8, 1.6);
        let meanwhile = begun(&w.pics, 0.6, 0.8).len();
        let due = begun(&whole, 0.8, 1.6).len();
        let placed = in_place(&whole, &after);
        eprintln!(
            "  a block missing, {name}: {} re-phases, {} losses; {meanwhile} pictures in the 0.2 s after it, then {} \
             of {due}, {placed} in place",
            st.rephases,
            st.losses,
            after.len()
        );
        assert!(st.losses == 0 && st.acquisitions == 1 && st.rephases >= 1 && st.rephases <= 2);
        assert!(meanwhile >= 10 && after.len() + 1 >= due && placed + 1 >= after.len());
    }
}

// ---------------------------------------------------------------------------------------- colour in noise

/// A wave of `cycles` cycles a line (on the samples' clock) added to the signal over [from_us, to_us) of the line that
/// begins at start, as far as that lies inside the signal.
fn wave(s: &mut Signal, start: f64, from_us: f64, to_us: f64, cycles: f64, amp: f64, ph: f64) {
    let w = 2.0 * PI * cycles / T;
    let a = (start + from_us * US).round().max(0.0) as usize;
    let b = ((start + to_us * US).round() as i64).clamp(0, s.d.len() as i64) as usize;
    for i in a..b {
        s.d[i] += (amp * (w * i as f64 + ph).cos()) as f32;
    }
}

/// The grey picture in one colour: a burst on every picture line's back porch (40 IRE peak to peak, as the sync is
/// deep) and a subcarrier across the picture, `hue` radians from the burst. NTSC: 227.5 cycles a line. more: what
/// else is done to each picture line.
fn coloured(seconds: f64, hue: f64, more: impl Fn(&mut Signal, i64, f64)) -> Signal {
    let paint = |s: &mut Signal, line: i64, start: f64| {
        wave(s, start, 5.3, 7.8, 227.5, 1.0, PI);
        wave(s, start, 9.4, 62.0, 227.5, 0.6, PI + hue);
        more(s, line, start);
    };
    video(seconds, on_the_grid, Some(&paint), &NTSC_TV)
}

fn nothing_more(_: &mut Signal, _: i64, _: f64) {}

/// What colour the middle of the last `back` pictures has on average: red and blue against green, 0..255.
fn tint(v: &[Picture], back: usize) -> (f64, f64) {
    let (mut rg, mut bg, mut n) = (0.0, 0.0, 0f64);
    for p in v.iter().rev().take(back) {
        let (w, h) = (720, p.px.len() / 4 / 720);
        for y in (h / 4..3 * h / 4).step_by(2) {
            for x in (w / 4..3 * w / 4).step_by(2) {
                let q = &p.px[4 * (y * w + x)..];
                rg += q[0] as f64 - q[1] as f64;
                bg += q[2] as f64 - q[1] as f64;
                n += 1.0;
            }
        }
    }
    (rg / n.max(1.0), bg / n.max(1.0))
}

/// How noisy the sync is, is read where a line is flat. A clean signal in colour reads clean: its burst does not
/// count, and neither does a picture that begins bright 8.7 us after the sync's edge, as one camera's does, nor a sync
/// tip that is not flat on a quarter of the lines. With a ripple on every tip the porch alone has to: its burst and
/// the early picture still leave the reading over 36, where the channel filter stays out.
#[test]
fn a_clean_signal_reads_clean() {
    // the picture from 8.7 us on, bright; a ripple of 0.9 MHz on the sync tip
    let early = |s: &mut Signal, start: f64| s.put(start + 8.7 * US, start + 9.4 * US, GREY + 1.5);
    let ripple = |s: &mut Signal, start: f64| {
        wave(
            s,
            start,
            0.5,
            4.2,
            0.9e6 * T / FS,
            0.15 * (BLANK - TIP) as f64,
            0.0,
        )
    };
    let o = DecoderOpts::default;
    let a = decode(&coloured(1.0, 1.0, nothing_more), o());
    let b = decode(
        &coloured(1.0, 1.0, |s: &mut Signal, _, start| early(s, start)),
        o(),
    );
    let c = decode(
        &coloured(1.0, 1.0, |s: &mut Signal, line, start| {
            if line % 4 == 0 {
                ripple(s, start)
            }
        }),
        o(),
    );
    let d = decode(
        &coloured(1.0, 1.0, |s: &mut Signal, _, start| {
            early(s, start);
            ripple(s, start);
        }),
        o(),
    );
    eprintln!(
        "  sync snr of a clean signal in colour {:.0}, with a bright picture from 8.7 us {:.0}, with a ripple on a \
         quarter of the sync tips {:.0}, on all of them and with that picture {:.0}",
        a.sync_snr, b.sync_snr, c.sync_snr, d.sync_snr
    );
    assert!(a.sync_snr > 60.0 && b.sync_snr > 60.0 && c.sync_snr > 60.0 && d.sync_snr > 36.0);
    assert!(
        a.losses + b.losses + c.losses + d.losses == 0
            && a.colour
            && b.colour
            && c.colour
            && d.colour
    );
}

/// A noisy signal keeps its colour: the bursts are averaged over many lines, and the picture's colour is the clean
/// signal's: the same hue, and the paler the larger the noise. A noisy signal without a burst gets no colour from its
/// noise.
#[test]
fn a_noisy_signal_keeps_its_colour() {
    for hue in [0.6, 2.4, 4.4] {
        let s = coloured(1.0, hue, nothing_more);
        let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
        let (r0, b0) = tint(&whole, 8);
        let size0 = r0.hypot(b0);
        assert!(!clean().colour && size0 > 20.0);
        let mut left = [0.0; 2];
        for (i, sd) in [1.5, 3.0].into_iter().enumerate() {
            let f = faded(s.clone(), 0.0, 1.0, 0.5, sd, 0.5);
            let w = watched_late(&f, PictureOpts::default(), DecoderOpts::default(), 18.0);
            let (got, st) = (&w.pics, &w.st);
            let (r1, b1) = tint(got, 16);
            let turn = remainder(b1.atan2(r1) - b0.atan2(r0), 2.0 * PI).abs();
            left[i] = r1.hypot(b1) / size0.max(1e-9);
            eprintln!(
                "  colour in noise {sd:.1} MHz, hue {hue:.1}: clean red-green {r0:+.0} blue-green {b0:+.0}; noisy \
                 {r1:+.0} {b1:+.0} ({:.0} % of the size, {turn:.2} rad off), colour {}, {} pictures of {}",
                100.0 * left[i],
                if st.colour { "on" } else { "off" },
                got.len(),
                whole.len()
            );
            assert!(st.colour && got.len() + 2 >= whole.len() && turn < 0.3);
        }
        assert!(left[0] < 1.1 && left[0] > left[1] && left[1] > 0.05);
    }
    let grey = decode(
        &faded(plain(1.0), 0.0, 1.0, 0.5, 3.0, 0.5),
        DecoderOpts::default(),
    );
    assert!(!grey.colour && grey.holding);
}

// ---------------------------------------------------------------------------------------- the channel filter

/// The signal on its carrier, as the adapter gives it: FM with the discriminator's output as its frequency, the
/// carrier `above` MHz over the stream's middle, and white noise `cnr_db` under the carrier (in the whole stream).
fn on_a_carrier(s: &Signal, cnr_db: f64, above: f64) -> Vec<Cf> {
    let mut noise = Noise(0x2545f4914f6cdd1d);
    let sd = if cnr_db > 90.0 {
        0.0
    } else {
        (0.5 / 10f64.powf(cnr_db / 10.0)).sqrt()
    };
    let mut ph = 0.0;
    s.d.iter()
        .map(|&v| {
            ph = remainder(ph + 2.0 * PI * (v as f64 + above) * 1e6 / FS, 2.0 * PI);
            let (nr, ni) = noise.normal2(sd);
            Cf::new((ph.cos() + nr) as f32, (ph.sin() + ni) as f32)
        })
        .collect()
}

/// What a whole front end made of a stream: its finished pictures, its counts, and its channel filter at its widest.
struct Front {
    st: DecoderStats,
    pics: Vec<Picture>,
    widest: f32,
}

/// The stream through a whole front end (the discriminator too), the carrier `above` MHz over its middle. each(fe):
/// after every block.
fn watch_each(
    x: &[Cf],
    above: f64,
    o: DecoderOpts,
    p: PictureOpts,
    mut each: impl FnMut(&FrontEnd),
) -> Front {
    let pics = Arc::new(Mutex::new(Vec::new()));
    let sink = {
        let pics = pics.clone();
        move |f: &analog::Frame| {
            if f.finished() {
                pics.lock().unwrap().push(Picture {
                    px: f.bytes().to_vec(),
                    times: f.times,
                });
            }
        }
    };
    let mut fe = FrontEnd::new(FS, above * 1e6, Box::new(sink), o, p);
    let mut d = Vec::new();
    let mut widest = 0f32;
    for (k, block) in x.chunks(4096).enumerate() {
        fe.demod.demod(block, &mut d);
        fe.decode
            .decode(&d, T0 + (k * 4096 + block.len() - 1) as f64 / FS);
        widest = widest.max(fe.stats().filter_mhz);
        each(&fe);
    }
    let st = fe.stats();
    drop(fe);
    Front {
        st,
        pics: Arc::try_unwrap(pics).ok().unwrap().into_inner().unwrap(),
        widest,
    }
}

fn watch(x: &[Cf], above: f64, o: DecoderOpts, p: PictureOpts) -> Front {
    watch_each(x, above, o, p, |_| {})
}

fn no_filter() -> DecoderOpts {
    DecoderOpts {
        channel_filter: false,
        ..Default::default()
    }
}

/// A clean signal never has the filter in, and its pictures are the ones a front end without the filter draws. A
/// noisy one has it in within a tenth of a second, as wide as six of the transmitter's sync depths, not retuned over
/// and over, with the decoder's levels where they were, and more of the lines find their hsync than without it. From
/// the first sample too.
#[test]
fn a_noisy_signal_gets_a_channel_filter() {
    let s = stripes(0.8);
    let above = 1.5;
    let (o, p) = (DecoderOpts::default(), PictureOpts::default());
    {
        let x = on_a_carrier(&s, 99.0, above);
        let (with, without) = (watch(&x, above, o, p), watch(&x, above, no_filter(), p));
        eprintln!(
            "  clean: filter {:.0} MHz at its widest, {} changes, {} pictures (without: {}), sync snr {:.0}",
            with.widest,
            with.st.filter_changes,
            with.pics.len(),
            without.pics.len(),
            with.st.sync_snr
        );
        assert!(with.widest == 0.0 && with.st.filter_changes == 0 && with.st.losses == 0);
        assert!(
            with.pics.len() == without.pics.len()
                && same_pictures(&with.pics, &without.pics, 20, 3)
        );
    }
    for cnr in [6.0, 3.0] {
        // clean for 0.25 s, then the noise; and the noise from the start
        for from_start in [false, true] {
            let mut x = on_a_carrier(&s, cnr, above);
            if !from_start {
                let n = (0.25 * FS) as usize;
                x[..n].copy_from_slice(&on_a_carrier(&s, 99.0, above)[..n]);
            }
            let (with, without) = (watch(&x, above, o, p), watch(&x, above, no_filter(), p));
            let depth = BLANK - TIP;
            eprintln!(
                "  carrier {cnr:.0} dB over the noise{}: filter {:.0} MHz, {} changes, lines locked {} (without: {}), \
                 tip {:.2} blank {:.2} (without: {:.2} {:.2}), sync snr {:.1} (without: {:.1}), {} pictures (without: \
                 {}), {} losses",
                if from_start { " from the start" } else { "" },
                with.st.filter_mhz,
                with.st.filter_changes,
                with.st.lines_locked,
                without.st.lines_locked,
                with.st.tip,
                with.st.blank,
                without.st.tip,
                without.st.blank,
                with.st.sync_snr,
                without.st.sync_snr,
                with.pics.len(),
                without.pics.len(),
                with.st.losses
            );
            assert!(
                with.st.filter_mhz >= 7.0
                    && with.st.filter_mhz <= 13.0
                    && with.st.filter_changes <= 4
            );
            assert!(with.st.losses == 0 && with.st.lines_locked > without.st.lines_locked);
            assert!((with.st.tip - without.st.tip).abs() < 0.25 * depth);
            assert!((with.st.blank - without.st.blank).abs() < 0.25 * depth);
            assert!(with.pics.len() + 3 >= without.pics.len());
        }
    }
}

/// A weak signal whose carrier sits 3 MHz under the frequency the stream is tuned to, with a VTX's levels, the carrier
/// 1 and 3 dB over the noise of the whole stream. It is acquired within half a second, nine of its pictures in ten
/// begin where they do with the stream tuned to its carrier, to two microseconds, and at least half as many of its
/// lines find their hsync. And where there is only noise, with its power off the middle: the filter goes no further
/// than 5 MHz after it, and is out for about half of the time at least.
#[test]
fn a_weak_signal_under_its_tuning_is_acquired() {
    let mut s = stripes(1.2);
    for v in s.d.iter_mut() {
        *v = 1.15 * *v - 2.0;
    }
    let (us, off) = (1e-6, 3.0);
    let (o, p) = (DecoderOpts::default(), PictureOpts::default());
    for cnr in [1.0, 3.0] {
        let x = on_a_carrier(&s, cnr, -off);
        let (at, under) = (watch(&x, -off, o, p), watch(&x, 0.0, o, p));
        let placed = under
            .pics
            .iter()
            .filter(|g| {
                at.pics
                    .iter()
                    .map(|c| (c.times.t_first - g.times.t_first).abs())
                    .fold(1e9, f64::min)
                    < 2.0 * us
            })
            .count();
        let want = at.pics.len() - 30; // (half a second's pictures late at most)
        eprintln!(
            "  {cnr:.0} dB, the carrier {off:.0} MHz under the tuning: {} pictures, {placed} of them in place (tuned \
             to it: {}), lines locked {} (tuned to it: {}), {} acquisitions, {} losses",
            under.pics.len(),
            at.pics.len(),
            under.st.lines_locked,
            at.st.lines_locked,
            under.st.acquisitions,
            under.st.losses
        );
        assert!(under.st.acquisitions == 1 && under.st.losses == 0 && under.pics.len() >= want);
        assert!(
            placed * 10 >= under.pics.len() * 9 && under.st.lines_locked * 2 >= at.st.lines_locked
        );
    }
    // noise alone, its power 8 MHz over the middle: white noise and as much again in a band 4 MHz wide around there
    let n = (3.0 * FS) as usize;
    let mut noise = Noise(0x9e3779b97f4a7c15);
    let (mut br, mut bi) = (0f32, 0f32);
    let a = 1.0 - 2.0 * PI * 2e6 / FS; // (a one-pole low-pass, 2 MHz to its corner)
    let x: Vec<Cf> = (0..n)
        .map(|i| {
            let (r, q) = noise.normal2(1.0);
            let (r2, q2) = noise.normal2(1.0);
            br = (a * br as f64 + (1.0 - a) * r2 * 4.0) as f32;
            bi = (a * bi as f64 + (1.0 - a) * q2 * 4.0) as f32;
            let ph = 2.0 * PI * 8e6 / FS * i as f64;
            Cf::new(r as f32, q as f32)
                + Cf::new(br, bi) * Cf::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let (mut blocks, mut inn, mut furthest) = (0, 0, 0f32);
    let w = watch_each(&x, 0.0, o, p, |fe| {
        blocks += 1;
        inn += (fe.stats().filter_mhz > 0.0) as usize;
        furthest = furthest.max(fe.stats().filter_centre.abs());
    });
    eprintln!(
        "  noise alone, its power off the middle: the filter in for {inn} of {blocks} blocks, at most {furthest:.2} \
         MHz off the middle, {} acquisitions",
        w.st.acquisitions
    );
    assert!(w.st.acquisitions == 0 && furthest <= 5.0 && inn > 0 && inn * 10 <= blocks * 6);
}

// ---------------------------------------------------------------------------------------- the colour behind it

/// ... and in the picture: the grey picture in one pale colour, once dark and once bright, on a carrier through a
/// whole front end. The signal is clean, so the filter is held in (channel_filter_in). As the filter leaves the
/// colour, the bright picture's is a seventh and more paler than the dark one's. Evened out the two are alike to 3 %,
/// and as large as without the filter to 5 %. The hue stays where it was all through. Both ways a line is drawn: by
/// the line drawer (the comb filter off) and by the whole-line comb (on).
#[test]
fn the_colour_is_evened_out_behind_the_filter() {
    struct Seen {
        size: f64,
        hue: f64,
        st: DecoderStats,
    }
    let seen = |level: f32, o: DecoderOpts, comb: bool| {
        let paint = |sig: &mut Signal, _: i64, start: f64| {
            sig.put(start + 9.4 * US, start + 62.0 * US, level);
            wave(sig, start, 5.3, 7.8, 227.5, 1.0, PI);
            wave(sig, start, 9.4, 62.0, 227.5, 0.3, PI + 1.0);
        };
        let s = video(0.6, on_the_grid, Some(&paint), &NTSC_TV);
        let above = 1.5;
        let pic = PictureOpts {
            comb,
            ..Default::default()
        };
        let w = watch(&on_a_carrier(&s, 99.0, above), above, o, pic);
        let (rg, bg) = tint(&w.pics, 8);
        Seen {
            size: rg.hypot(bg),
            hue: bg.atan2(rg),
            st: w.st,
        }
    };
    let out = DecoderOpts::default();
    let left = DecoderOpts {
        filter_colour: false,
        channel_filter_in: true,
        ..Default::default()
    };
    let evened = DecoderOpts {
        channel_filter_in: true,
        ..Default::default()
    };
    const DARK: f32 = 0.75; // (blanking at 0, white at 5)
    const BRIGHT: f32 = 4.0;
    for comb in [false, true] {
        let (out_d, out_b) = (seen(DARK, out, comb), seen(BRIGHT, out, comb));
        let (left_d, left_b) = (seen(DARK, left, comb), seen(BRIGHT, left, comb));
        let (even_d, even_b) = (seen(DARK, evened, comb), seen(BRIGHT, evened, comb));
        let near = |a: f64, b: f64, by: f64| (a / b - 1.0).abs() < by;
        eprintln!(
            "  comb filter {}: the colour's size, dark and bright: without the filter {:.1} {:.1}, behind it as it \
             leaves them {:.1} {:.1}, evened out {:.1} {:.1} (hues {:.2} {:.2}, {:.2} {:.2}, {:.2} {:.2}; filter \
             {:.0} MHz)",
            if comb { "on" } else { "off" },
            out_d.size,
            out_b.size,
            left_d.size,
            left_b.size,
            even_d.size,
            even_b.size,
            out_d.hue,
            out_b.hue,
            left_d.hue,
            left_b.hue,
            even_d.hue,
            even_b.hue,
            even_d.st.filter_mhz
        );
        assert!(out_d.st.filter_mhz == 0.0 && out_b.st.filter_mhz == 0.0);
        for s in [&left_d, &left_b, &even_d, &even_b] {
            assert_eq!(s.st.filter_mhz, 12.0);
        }
        for s in [&out_d, &out_b, &left_d, &left_b, &even_d, &even_b] {
            assert!(
                s.st.colour
                    && s.st.losses == 0
                    && s.size > 10.0
                    && (s.hue - out_d.hue).abs() < 0.08
            );
        }
        assert!(near(out_b.size, out_d.size, 0.03) && left_b.size < 0.86 * left_d.size);
        assert!(near(even_b.size, even_d.size, 0.03));
        assert!(near(even_d.size, out_d.size, 0.05) && near(even_b.size, out_b.size, 0.05));
    }
}

// ---------------------------------------------------------------------------------------- a signal upside down

/// The stream turned over (every sample's Q negated): the same signal with the same noise the other way up.
fn over(x: &[Cf]) -> Vec<Cf> {
    x.iter().map(|v| v.conj()).collect()
}

/// A transmitter with inverted video sends the signal upside down: the sync at the high-frequency end. The decoder has
/// to make the same pictures of it, every one, to a level of any byte. It is tuned 1 MHz under the carrier, so that
/// neither blanking nor the middle of the signal's swing is at 0: a clean signal in colour, by the line drawer and by
/// the whole-line comb; and a noisy one, with the channel filter in, and its middle where the signal's is.
#[test]
fn a_signal_upside_down_is_the_same_picture() {
    let (above, tuned) = (1.5, 0.5); // the carrier, and where the decoder is tuned (MHz over the middle)
    let o = DecoderOpts::default();
    {
        let up = on_a_carrier(&coloured(0.6, 1.0, nothing_more), 99.0, above);
        let down = over(&up);
        for comb in [false, true] {
            let pic = PictureOpts {
                comb,
                ..Default::default()
            };
            let (u, d) = (watch(&up, tuned, o, pic), watch(&down, -tuned, o, pic));
            let (rg, bg) = tint(&d.pics, 8);
            let same = same_pictures(&u.pics, &d.pics, 0, 1);
            eprintln!(
                "  upside down, comb filter {}: sign {:+.0} (upright {:+.0}), tip {:.2} blank {:.2}, {} pictures \
                 (upright {}), the same: {}",
                if comb { "on" } else { "off" },
                d.st.sign,
                u.st.sign,
                d.st.tip,
                d.st.blank,
                d.pics.len(),
                u.pics.len(),
                if same { "yes" } else { "no" }
            );
            assert!(u.st.sign > 0.0 && d.st.sign < 0.0 && (d.st.blank - 1.0).abs() < 0.05);
            assert!(u.st.colour && d.st.colour && d.st.losses == 0 && rg.hypot(bg) > 10.0 && same);
        }
    }
    let up = on_a_carrier(&stripes(0.8), 6.0, above);
    let down = over(&up);
    let p = PictureOpts::default();
    let (u, d) = (watch(&up, tuned, o, p), watch(&down, -tuned, o, p));
    let same = same_pictures(&u.pics, &d.pics, 0, 1);
    eprintln!(
        "  upside down, carrier 6 dB over the noise: filter {:.0} MHz (upright {:.0}), lines locked {} (upright {}), \
         {} pictures (upright {}), the same: {}",
        d.st.filter_mhz,
        u.st.filter_mhz,
        d.st.lines_locked,
        u.st.lines_locked,
        d.pics.len(),
        u.pics.len(),
        if same { "yes" } else { "no" }
    );
    assert!(
        u.st.sign > 0.0
            && d.st.sign < 0.0
            && u.st.filter_mhz >= 7.0
            && d.st.filter_mhz == u.st.filter_mhz
    );
    assert!(d.st.lines_locked == u.st.lines_locked && d.st.losses == u.st.losses && same);
}

/// ... and a signal acquired upside down that is the right way up after it (a VTX powering up passed acquisition with
/// its sync at the wrong end). The first 0.1 s of a clean signal in colour are upside down, and the rest upright: the
/// decoder sees that it is plainly the other way up now, acquires it again within a few tenths of a second, and from
/// half a second on every picture is there, in its place, the last 8 the upright signal's to a rounding.
#[test]
fn acquired_upside_down_then_upright() {
    let (above, tuned) = (1.5, 0.5);
    let s = coloured(1.2, 1.0, nothing_more);
    let mut f = s.clone();
    for v in &mut f.d[..(0.1 * FS) as usize] {
        *v = -*v;
    }
    let (o, p) = (DecoderOpts::default(), PictureOpts::default());
    let up = watch(&on_a_carrier(&s, 99.0, above), tuned, o, p);
    let w = watch(&on_a_carrier(&f, 99.0, above), tuned, o, p);
    let st = &w.st;
    let after = begun(&w.pics, 0.5, 1e9);
    let due = begun(&up.pics, 0.5, 1e9).len();
    let placed = in_place(&up.pics, &after);
    let same = same_pictures(&up.pics, &w.pics, 8, 3);
    eprintln!(
        "  acquired upside down, then upright: {} losses, {} acquisitions, sign {:+.0}, lock {:.2}; {} pictures in all \
         (upright {}), from 0.5 s {} of {due}, {placed} in place, the last 8 the same: {}",
        st.losses,
        st.acquisitions,
        st.sign,
        st.lock_recent,
        w.pics.len(),
        up.pics.len(),
        after.len(),
        if same { "yes" } else { "no" }
    );
    assert!(
        st.losses == 1
            && st.acquisitions == 2
            && st.sign > 0.0
            && st.colour
            && st.lock_recent > 0.9
    );
    assert!(after.len() == due && placed == due && same);
}
