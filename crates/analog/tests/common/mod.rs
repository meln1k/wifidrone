//! What the decoder's two test files share (ported from fpvDROID native/tests/decoder_tests.h): a test signal made
//! here, discriminator output at 20 MS/s as the decoder gets it, and what a decoder makes of it. Each case prints its
//! numbers as the C++ case does (`-- --nocapture`), so that the two can be put side by side.
#![allow(dead_code)]

use analog::{
    DecoderOpts, DecoderStats, Frame, FrontEnd, LineTimes, PictureOpts, VideoStd, NTSC, PAL,
    STRIP_ROWS,
};
use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

/// Noise that is the same from run to run: numbers spread evenly over [0, 1) (xorshift), and pairs of normal ones
/// with the standard deviation sd (Box-Muller).
pub struct Noise(pub u64);

impl Noise {
    pub fn uniform(&mut self) -> f64 {
        let x = &mut self.0;
        *x ^= *x << 13;
        *x ^= *x >> 7;
        *x ^= *x << 17;
        (*x >> 11) as f64 * (1.0 / 9007199254740992.0)
    }
    pub fn normal2(&mut self, sd: f64) -> (f64, f64) {
        let r = sd * (-2.0 * (1.0 - self.uniform()).ln()).sqrt();
        let ph = 2.0 * PI * self.uniform();
        (r * ph.cos(), r * ph.sin())
    }
}

// ---------------------------------------------------------------------------------------- the signal
// A grey picture as the decoder gets it: discriminator output in MHz at 20 MS/s, sync at the low end. Interlaced,
// with the vertical interval's equalising and broad pulses; no colour, no noise. NTSC, unless PAL is asked for.
pub const FS: f64 = 20e6;
pub const US: f64 = FS * 1e-6;
pub const T: f64 = 63.5556 * US; // samples
pub const TIP: f32 = -2.0;
pub const BLANK: f32 = 0.0;
pub const GREY: f32 = 1.5;
pub const HALF_LINES_PER_FIELD: i64 = 525;

/// A standard as the signals here are made to it (microseconds: after the hsync's edge).
#[derive(Clone, Copy)]
pub struct Tv {
    /// the decoder's name for it, and its picture window
    pub std: &'static VideoStd,
    pub line_us: f64,
    /// half lines in a field (odd: interlaced, each field half a line off the one before)
    pub per_field: i64,
    /// the vertical interval's half lines: equalising pulses, broad ones, equalising ones again
    pub eq: i64,
    pub broad: i64,
    /// the picture on a line
    pub pic0: f64,
    pub pic1: f64,
    /// colour: the subcarrier, its burst on the back porch, and PAL's way with it: V the other way round on every
    /// second line, and the burst 45 degrees either side of the reference to say which
    pub sub_hz: f64,
    pub burst0: f64,
    pub burst1: f64,
    pub v_switch: bool,
}

impl Tv {
    /// ... with so many half lines in a field (an even number: fields that are all alike)
    pub fn fields_of(&self, half_lines: i64) -> Tv {
        Tv {
            per_field: half_lines,
            ..*self
        }
    }
    /// How many fields so many seconds of it hold.
    pub fn fields(&self, seconds: f64) -> f64 {
        seconds * 1e6 / (self.line_us * self.per_field as f64 / 2.0)
    }
}

pub const NTSC_TV: Tv = Tv {
    std: &NTSC,
    line_us: 63.5556,
    per_field: HALF_LINES_PER_FIELD,
    eq: 6,
    broad: 6,
    pic0: 9.4,
    pic1: 62.0,
    sub_hz: 3.579545e6,
    burst0: 5.3,
    burst1: 7.8,
    v_switch: false,
};
pub const PAL_TV: Tv = Tv {
    std: &PAL,
    line_us: 64.0,
    per_field: 625,
    eq: 5,
    broad: 5,
    pic0: 10.5,
    pic1: 62.5,
    sub_hz: 4433618.75,
    burst0: 5.6,
    burst1: 7.85,
    v_switch: true,
};
pub const BOTH_TV: [&Tv; 2] = [&NTSC_TV, &PAL_TV];
/// A decoder takes about this long to lock on, in seconds: a signal has a picture for every field after that.
pub const LOCK_S: f64 = 0.1;

#[derive(Clone)]
pub struct Signal {
    pub d: Vec<f32>,
}

impl Signal {
    /// [from, to) in samples, as far as it lies inside the signal
    pub fn put(&mut self, from: f64, to: f64, level: f32) {
        let a = from.round().max(0.0) as usize;
        let b = (to.round() as i64).clamp(0, self.d.len() as i64) as usize;
        for i in a..b {
            self.d[i] = level;
        }
    }
}

/// What is done to a picture line once the signal is complete: (signal, line, the sample its hsync begins at).
pub type Damage<'a> = &'a dyn Fn(&mut Signal, i64, f64);

/// seconds of it. late(line): how many samples after its place on the grid that line (counted from the start)
/// begins, for a transmitter whose line timing steps. damage(signal, line, start): called for every picture line
/// once the signal is complete, with the sample its hsync begins at.
pub fn video(seconds: f64, late: impl Fn(i64) -> f64, damage: Option<Damage>, tv: &Tv) -> Signal {
    let t = tv.line_us * US; // samples
    let mut s = Signal {
        d: vec![BLANK; (seconds * FS) as usize],
    };
    let half_lines = (s.d.len() as f64 / (t / 2.0)) as i64 + 2;
    let at = |g: i64| g as f64 * (t / 2.0) + late(g / 2);
    let vertical = |g: i64| g % tv.per_field < 2 * tv.eq + tv.broad;
    for g in (0..half_lines).step_by(2) {
        // the picture of every line
        s.put(at(g) + tv.pic0 * US, at(g) + tv.pic1 * US, GREY);
    }
    for g in 0..half_lines {
        // the pulses
        let t0 = at(g);
        if vertical(g) {
            let inn = g % tv.per_field;
            s.put(t0, t0 + t / 2.0, BLANK);
            let broad = inn >= tv.eq && inn < tv.eq + tv.broad;
            s.put(
                t0,
                t0 + if broad { t / 2.0 - 4.7 * US } else { 2.3 * US },
                TIP,
            );
        } else if g % 2 == 0 {
            s.put(t0, t0 + 4.7 * US, TIP);
        }
    }
    if let Some(damage) = damage {
        for g in (0..half_lines).step_by(2) {
            if !vertical(g) && !vertical(g + 1) && !vertical(g - 1) {
                damage(&mut s, g / 2, at(g));
            }
        }
    }
    s
}

pub fn on_the_grid(_: i64) -> f64 {
    0.0
}

/// The clean NTSC grey picture.
pub fn plain(seconds: f64) -> Signal {
    video(seconds, on_the_grid, None, &NTSC_TV)
}

/// when sample 0 was taken, as the decoder is told (sample i at T0 + i / FS)
pub const T0: f64 = 1000.0;

/// A decoder on discriminator output at FS.
pub fn front_end(
    sink: impl FnMut(&Frame) + Send + 'static,
    o: DecoderOpts,
    p: PictureOpts,
) -> FrontEnd {
    FrontEnd::new(FS, 0.0, Box::new(sink), o, p)
}

/// The signal into a decoder in blocks of 4096 (or `size`), each with the time its last sample was taken.
/// before(fe, at): called ahead of each block, with the sample the block begins at.
pub fn feed(
    fe: &mut FrontEnd,
    s: &Signal,
    mut before: impl FnMut(&mut FrontEnd, usize),
    size: usize,
) {
    let mut at = 0;
    while at < s.d.len() {
        before(fe, at);
        let block = &s.d[at..s.d.len().min(at + size)];
        fe.decode
            .decode(block, T0 + (at + block.len() - 1) as f64 / FS);
        at += size;
    }
}

pub fn decode(s: &Signal, o: DecoderOpts) -> DecoderStats {
    let mut fe = front_end(|_| {}, o, PictureOpts::default());
    feed(&mut fe, s, |_, _| {}, 4096);
    fe.stats()
}

/// What the decoder makes of 0.4 s of the clean signal.
pub fn clean() -> &'static DecoderStats {
    static CLEAN: std::sync::OnceLock<DecoderStats> = std::sync::OnceLock::new();
    CLEAN.get_or_init(|| decode(&plain(0.4), DecoderOpts::default()))
}

/// A picture that differs from line to line, across each line, and from one field to the next (diagonal stripes
/// moving down), so that a line out of place or a frame's line from the wrong field shows.
pub fn moving_stripes(seconds: f64, tv: &Tv) -> Signal {
    let (pic0, pic1) = (tv.pic0, tv.pic1);
    let stripes = move |s: &mut Signal, line: i64, start: f64| {
        let mut us = pic0;
        while us < pic1 {
            let ph = us * 0.9 + line as f64 * 0.71;
            s.put(
                start + us * US,
                start + (us + 0.05) * US,
                (0.3 + 4.0 * (0.5 + 0.5 * ph.sin())) as f32,
            );
            us += 0.05;
        }
    };
    video(seconds, on_the_grid, Some(&stripes), tv)
}

// ---------------------------------------------------------------------------------------- its pictures

#[derive(Clone)]
pub struct Picture {
    pub px: Vec<u8>,
    /// of the whole picture: its first line drawn, and its last
    pub times: LineTimes,
}

/// What a decoder made of a signal: its finished pictures, and its counts at the end.
pub struct Watched {
    pub st: DecoderStats,
    pub pics: Vec<Picture>,
    /// the most frames (strips) a picture came out in
    pub strips_per_frame: usize,
}

/// (late: how many lines after its newest line a frame may come out. LATE_COASTED: where a field's vertical sync
/// does not show, the field is waited on for two lines more, and a start that is found waits a line itself.)
pub const LATE: f64 = 10.0;
pub const LATE_COASTED: f64 = 13.0;

#[derive(Default)]
struct Watch {
    pics: Vec<Picture>,
    next_y: usize,
    strips: usize,
    most: usize,
    /// when the first sample of the block being decoded was taken
    t_block: f64,
    /// when the top of the picture in hand was
    t_top: f64,
    order_ok: bool,
    early_ok: bool,
}

/// The signal through a decoder with the switches p: its finished pictures and its counts. Checks as it goes that a
/// picture's frames (several with strips) run down the picture without gaps or overlaps, and come out a strip's
/// worth at a time as the lines are decoded.
pub fn watched_late(s: &Signal, p: PictureOpts, o: DecoderOpts, late: f64) -> Watched {
    let w = Arc::new(Mutex::new(Watch {
        order_ok: true,
        early_ok: true,
        ..Default::default()
    }));
    let sink = {
        let w = w.clone();
        move |f: &Frame| {
            let w = &mut *w.lock().unwrap();
            w.order_ok &=
                f.y0 == w.next_y && f.y1 > f.y0 && f.y1 <= f.height && (p.strips || f.finished());
            w.next_y = if f.finished() { 0 } else { f.y1 };
            if f.y0 == 0 {
                w.t_top = f.times.t_first;
            }
            // drawn in order; out within a few lines of the newest of them being drawn (a field's last lines wait
            // for the field to end)
            w.early_ok &= f.times.t_first >= T0
                && f.times.t_first <= f.times.t_last
                && f.times.t_last + late * T / FS > w.t_block;
            w.strips += 1;
            if !f.finished() {
                return;
            }
            let times = LineTimes {
                t_first: w.t_top,
                t_last: f.times.t_last,
            };
            w.pics.push(Picture {
                px: f.bytes().to_vec(),
                times,
            });
            w.most = w.most.max(w.strips);
            w.strips = 0;
        }
    };
    let mut fe = front_end(sink, o, p);
    feed(
        &mut fe,
        s,
        |_, at| w.lock().unwrap().t_block = T0 + at as f64 / FS,
        4096,
    );
    let st = fe.stats();
    drop(fe);
    let w = Arc::try_unwrap(w).ok().unwrap().into_inner().unwrap();
    assert!(w.order_ok, "frames out of order");
    assert!(w.early_ok, "frames late");
    Watched {
        st,
        pics: w.pics,
        strips_per_frame: w.most,
    }
}

pub fn watched(s: &Signal, p: PictureOpts) -> Watched {
    watched_late(s, p, DecoderOpts::default(), LATE)
}

/// ... its pictures alone
pub fn frames_of(s: &Signal, p: PictureOpts, o: DecoderOpts) -> Vec<Picture> {
    watched_late(s, p, o, LATE).pics
}

/// The decoder without its vertical flywheel, without its following of level jumps, with neither. Each without the
/// hold as well, which keeps the lock through a jump of the levels too (a few lines later than following them does);
/// no_hold(): without the hold alone.
pub fn no_flywheel() -> DecoderOpts {
    DecoderOpts {
        flywheel: false,
        hold: false,
        ..Default::default()
    }
}
pub fn no_levels() -> DecoderOpts {
    DecoderOpts {
        follow_levels: false,
        hold: false,
        ..Default::default()
    }
}
pub fn neither() -> DecoderOpts {
    DecoderOpts {
        follow_levels: false,
        flywheel: false,
        hold: false,
        ..Default::default()
    }
}
pub fn no_hold() -> DecoderOpts {
    DecoderOpts {
        hold: false,
        ..Default::default()
    }
}
pub fn no_coast() -> DecoderOpts {
    DecoderOpts {
        coast: false,
        ..Default::default()
    }
}

/// back: only that many of the last pictures of each are compared (0: all of them, and as many of them). within: how
/// far a pixel's red, green or blue may differ.
pub fn same_pictures(a: &[Picture], b: &[Picture], back: usize, within: i32) -> bool {
    if back == 0 && a.len() != b.len() {
        return false;
    }
    let n = if back > 0 { back } else { a.len() };
    if a.len() < n || b.len() < n {
        return false;
    }
    (1..=n).all(|i| {
        let (x, y) = (&a[a.len() - i].px, &b[b.len() - i].px);
        x.len() == y.len()
            && x.iter()
                .zip(y)
                .all(|(&p, &q)| (p as i32 - q as i32).abs() <= within)
    })
}

/// The signal as a receiver far from the transmitter gives it, from t0 to t1 (seconds). The discriminator is
/// captured by the noise part of the time, which pulls every level towards the middle of the band (left: how much
/// of the signal's swing is left), and the noise is on top (sd MHz a sample, white).
pub fn faded(mut s: Signal, t0: f64, t1: f64, left: f32, sd: f32, centre: f32) -> Signal {
    let mut noise = Noise(0x9e3779b97f4a7c15);
    let a = (t0 * FS) as usize;
    let b = s.d.len().min((t1 * FS) as usize);
    let mut i = a;
    while i < b {
        let (n0, n1) = noise.normal2(sd as f64);
        s.d[i] = centre + left * (s.d[i] - centre) + n0 as f32;
        if i + 1 < b {
            s.d[i + 1] = centre + left * (s.d[i + 1] - centre) + n1 as f32;
        }
        i += 2;
    }
    s
}

/// How many of the pictures in got begin where one of the clean signal's does, to 0.3 of a line.
pub fn in_place(clean: &[Picture], got: &[Picture]) -> usize {
    got.iter()
        .filter(|g| {
            let best = clean
                .iter()
                .map(|c| (c.times.t_first - g.times.t_first).abs())
                .fold(1e9, f64::min);
            best < 0.3 * T / FS
        })
        .count()
}

/// A field's lines, STRIP_ROWS to a strip.
pub fn strips_of(std: &VideoStd) -> usize {
    std.window.lines.div_ceil(STRIP_ROWS)
}

/// The whole signal, sync and picture alike, moved by by(seconds) MHz.
pub fn moved(mut s: Signal, by: impl Fn(f64) -> f64) -> Signal {
    for (i, v) in s.d.iter_mut().enumerate() {
        *v += by(i as f64 / FS) as f32;
    }
    s
}
