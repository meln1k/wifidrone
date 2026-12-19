//! The channel filter (fpvDROID channel_filter.h): while the decoder finds the sync noisy, the stream goes through a
//! low-pass DEPTHS sync depths wide around the middle of the signal's swing, ahead of the discriminator; less noise
//! reaches it, and a weak signal's picture has fewer sparkles. In within a tenth of a second, out once the sync has
//! been clean for about a second. While acquiring, a stretch whose mean lies well off the middle puts the filter
//! there, which walks it onto a weak signal tuned off its carrier.
//!
//! Two sides, as the front end has two, each on its own thread: the decode side says what is wanted
//! (ChannelSteer::steer), the demod side does it (ChannelRun::retune, run) and looks at the spectrum. What is wanted,
//! what is in use and what the spectrum shows cross from one to the other whole, through `Shared`.

use crate::carrier_span::{CarrierSpan, Span};
use crate::cmath::{clamp, max, min};
use crate::f4::F4;
use crate::sync_noise::NoisyLatch;
use std::f64::consts::PI;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;

pub const TAPS: usize = 23;
/// Samples of the stream that run() wants room for ahead of a chunk.
pub const HISTORY: usize = TAPS - 1;

/// A filter: how wide (MHz; 0: out), and its middle, MHz above the carrier.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shape {
    pub width: f32,
    pub centre: f32,
}

/// Two floats stored and read whole.
#[derive(Default)]
struct Pair(AtomicU64);

impl Pair {
    fn load(&self) -> (f32, f32) {
        let v = self.0.load(Relaxed);
        (f32::from_bits(v as u32), f32::from_bits((v >> 32) as u32))
    }
    fn store(&self, a: f32, b: f32) {
        self.0
            .store(a.to_bits() as u64 | (b.to_bits() as u64) << 32, Relaxed);
    }
}

/// What crosses between the two sides.
pub struct Shared {
    want: Pair,
    used: Pair,
    span: Pair,
    changes: AtomicU64,
    dc: f32,
}

impl Shared {
    fn want(&self) -> Shape {
        let (width, centre) = self.want.load();
        Shape { width, centre }
    }
    fn set_want(&self, s: Shape) {
        self.want.store(s.width, s.centre);
    }
    /// As wanted, MHz (0: out).
    pub fn width(&self) -> f32 {
        self.want().width
    }
    /// The filter the demod side last took: what the samples it is giving out now went through.
    pub fn in_use(&self) -> Shape {
        let (width, centre) = self.used.load();
        Shape { width, centre }
    }
    /// Times it came in, went out or was retuned.
    pub fn changes(&self) -> u64 {
        self.changes.load(Relaxed)
    }
    /// Where the carrier goes, as the spectrum last showed it.
    pub fn span(&self) -> Span {
        let (lo, hi) = self.span.load();
        Span { lo, hi }
    }
}

/// The taps of one `width` MHz wide at the sample rate fs: a windowed-sinc low-pass, the same from either end.
pub fn taps(width: f32, fs: f64) -> [f32; TAPS] {
    let fc = 0.5e6 * width as f64 / fs;
    let mut h = [0f32; TAPS];
    let mut sum = 0f64;
    let n1 = (TAPS - 1) as f64;
    for (i, hi) in h.iter_mut().enumerate() {
        let k = i as f64 - n1 / 2.0;
        let fi = i as f64;
        let win = 0.42 - 0.5 * (2.0 * PI * fi / n1).cos() + 0.08 * (4.0 * PI * fi / n1).cos();
        *hi = ((if k == 0.0 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * k).sin() / (PI * k)
        }) * win) as f32;
        sum += *hi as f64;
    }
    for hi in h.iter_mut() {
        *hi = (*hi as f64 / sum) as f32;
    }
    h
}

/// The sync as the decoder has it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sync {
    pub acquiring: bool,
    /// the sync depth over its noise (0: not known)
    pub snr: f32,
    /// the levels, MHz of discriminator output, the signal the right way up
    pub tip: f32,
    pub blank: f32,
    /// the sync depth of better times (MHz; 0: none yet)
    pub depth_ref: f32,
    /// the polarity: -1 for a signal that is upside down in the stream
    pub sign: f32,
    /// acquisitions that found nothing, so far, and the mean of the last one's stretch, MHz of the stream
    pub missed: u64,
    pub missed_mean: f32,
}

const ON: f32 = 24.0;
const OFF: f32 = 36.0;
const DEPTHS: f32 = 6.0;
const MIN_MHZ: f32 = 7.0;
const MAX_MHZ: f32 = 13.0;
const MIN_DEPTH: f32 = 1.0;
const ACQ_OFF: f32 = 0.5;
const ACQ_REACH: f32 = 5.0;
const ACQ_GIVE_UP_S: f64 = 1.0;
const ACQ_REST_S: f64 = 1.0;
const JUDGE_S: f64 = 0.1;
const LEAVE_S: f64 = 1.0;
const LOST_S: f64 = 1.0;
const SMOOTH_S: f64 = 0.3;
const TIP_ROOM_MHZ: f32 = 1.25;
const TIP_DEPTHS: f32 = 1.75;
const DEEPEST_MHZ: f32 = 2.6;

#[derive(Default)]
struct Acquiring {
    missed: u64,
    on: bool,
    on_for: f64,
    rest: f64,
}

/// The decode side: what is wanted.
pub struct ChannelSteer {
    shared: Arc<Shared>,
    always_in: bool,
    noise: NoisyLatch,
    lost: f64,
    acq: Acquiring,
    at: f32,
    now: f32,
    depth: f32,
    tip_reach: f32,
    at_n: i32,
}

/// The demod side: the filter itself.
pub struct ChannelRun {
    shared: Arc<Shared>,
    fs: f64,
    width: f32,
    centre: f32,
    h: [f32; TAPS],
    hist_r: [f32; HISTORY],
    hist_q: [f32; HISTORY],
    carrier: CarrierSpan,
}

/// The filter's two sides. fs: the stream's rate where the filter sits; fs_in: its rate as it came; shift_hz: how far
/// the stream's own 0 Hz lies under the carrier; always_in: in whatever the sync's noise (the bench's --filter-in).
pub fn channel_filter(
    fs: f64,
    fs_in: f64,
    shift_hz: f64,
    always_in: bool,
) -> (ChannelRun, ChannelSteer) {
    let carrier = CarrierSpan::new(fs, fs_in, shift_hz);
    let shared = Arc::new(Shared {
        want: Pair::default(),
        used: Pair::default(),
        span: Pair::default(),
        changes: AtomicU64::new(0),
        dc: carrier.dc(),
    });
    let sp = Span::default();
    shared.span.store(sp.lo, sp.hi);
    (
        ChannelRun {
            shared: shared.clone(),
            fs,
            width: 0.0,
            centre: 0.0,
            h: [0.0; TAPS],
            hist_r: [0.0; HISTORY],
            hist_q: [0.0; HISTORY],
            carrier,
        },
        ChannelSteer {
            shared,
            always_in,
            noise: NoisyLatch::new(ON, OFF),
            lost: 0.0,
            acq: Acquiring::default(),
            at: 0.0,
            now: 0.0,
            depth: 0.0,
            tip_reach: 0.0,
            at_n: 0,
        },
    )
}

impl ChannelSteer {
    pub fn shared(&self) -> &Arc<Shared> {
        &self.shared
    }

    /// After every block (`seconds` of signal): in or out, by how noisy the decoder finds the sync, and how wide and
    /// where, by the levels it has.
    pub fn steer(&mut self, s: &Sync, seconds: f64) {
        let mut want = self.shared.want();
        let width = want.width;
        if s.snr <= 0.0 {
            if s.acquiring && self.steer_acquiring(s, seconds, &mut want) {
                return;
            }
            if s.acquiring && width > 0.0 {
                self.lost += seconds;
                if self.lost > LOST_S {
                    self.out(&mut want);
                }
            }
            return;
        }
        self.lost = 0.0;
        self.acq.on = false;
        let depth = s.blank - s.tip;
        let at = s.sign * (s.tip + 1.75 * depth);
        let sm = if self.at_n == 0 {
            1.0
        } else {
            min(1.0, seconds / SMOOTH_S) as f32
        };
        self.at_n += 1;
        self.at += sm * (at - self.at);
        self.now += sm * (depth - self.now);
        let decay = (1.0 - seconds / 60.0) as f32;
        self.depth = max(max(self.depth * decay, self.now), s.depth_ref);
        self.tip_reach = max(self.tip_reach * decay, self.tip_reach_now(s.sign));
        let noisy = self.noise.update(
            s.snr,
            min(1.0, seconds / JUDGE_S) as f32,
            min(1.0, seconds / LEAVE_S) as f32,
        );
        if !noisy && !self.always_in {
            if width > 0.0 {
                want.width = 0.0;
                self.shared.set_want(want);
            }
            return;
        }
        let by_levels = if self.depth >= MIN_DEPTH {
            clamp((DEPTHS * self.depth).round(), MIN_MHZ, MAX_MHZ)
        } else {
            MAX_MHZ
        };
        let by_spectrum = if self.tip_reach > 0.0 {
            min((2.0 * (self.tip_reach + TIP_ROOM_MHZ)).round(), MAX_MHZ)
        } else {
            0.0
        };
        let w = max(by_levels, by_spectrum);
        if width <= 0.0 || (w - width).abs() >= 2.0 {
            want.width = w;
        }
        if width <= 0.0 || (self.at - want.centre).abs() > 0.5 {
            want.centre = (self.at * 4.0).round() / 4.0;
        }
        self.shared.set_want(want);
    }

    fn steer_acquiring(&mut self, s: &Sync, seconds: f64, want: &mut Shape) -> bool {
        self.acq.rest -= seconds;
        if self.acq.on {
            self.acq.on_for += seconds;
        }
        if s.missed == self.acq.missed {
            return self.acq.on;
        }
        self.acq.missed = s.missed;
        let m = s.missed_mean;
        if self.acq.on && (m.abs() > ACQ_REACH || self.acq.on_for > ACQ_GIVE_UP_S) {
            self.acq.on = false;
            self.acq.rest = ACQ_REST_S;
            self.out(want);
            return true;
        }
        if !self.acq.on {
            if self.acq.rest > 0.0 || m.abs() < ACQ_OFF || m.abs() > ACQ_REACH {
                return false;
            }
            self.acq.on = true;
            self.acq.on_for = 0.0;
        }
        self.lost = 0.0;
        let c = (m * 4.0).round() / 4.0;
        if want.width <= 0.0 || c != want.centre {
            if want.width <= 0.0 {
                want.width = MAX_MHZ;
                self.noise.set_noisy();
            }
            want.centre = c;
            self.shared.set_want(*want);
            self.at_n = 0;
        }
        true
    }

    fn out(&mut self, want: &mut Shape) {
        want.width = 0.0;
        self.shared.set_want(*want);
        self.at_n = 0;
        self.noise.reset();
    }

    /// From the filter's middle out to the tip where the spectrum has it (or at the adapter's DC, where the spectrum
    /// cannot show it); 0: no carrier shows.
    fn tip_reach_now(&self, sign: f32) -> f32 {
        let sp = self.shared.span();
        if !sp.found() {
            return 0.0;
        }
        let dc = self.shared.dc;
        let mut tip = if sign > 0.0 { sp.lo } else { sp.hi };
        if sign * (tip - dc) > 0.0 && sign * (self.at - dc) <= TIP_DEPTHS * DEEPEST_MHZ {
            tip = dc;
        }
        max(0.0, sign * (self.at - tip))
    }
}

impl ChannelRun {
    pub fn shared(&self) -> &Arc<Shared> {
        &self.shared
    }

    /// The filter as steer() last wanted it. True: it has changed (the caller tunes its mixer again: centre()).
    pub fn retune(&mut self) -> bool {
        let want = self.shared.want();
        let w = want.width;
        let c = if w > 0.0 { want.centre } else { 0.0 };
        if w == self.width && c == self.centre {
            return false;
        }
        self.width = w;
        self.centre = c;
        self.shared.changes.fetch_add(1, Relaxed);
        if w > 0.0 {
            self.h = taps(w, self.fs);
        }
        self.shared.used.store(w, c);
        self.carrier.restart();
        true
    }

    /// The filter's middle, MHz above the carrier (0 with the filter out).
    pub fn centre(&self) -> f32 {
        self.centre
    }

    /// A chunk of the mixed samples, for the spectrum.
    pub fn look(&mut self, r: &[f32], q: &[f32]) {
        self.carrier.look(r, q, self.centre);
        let sp = self.carrier.span();
        self.shared.span.store(sp.lo, sp.hi);
    }

    /// A chunk of the stream: r and q hold HISTORY entries in front (this one's to fill) and then n samples. Fills
    /// `out_r`, `out_q` with what the discriminator reads: the chunk through the filter, or with the filter out the
    /// chunk delayed by half its length.
    pub fn run(
        &mut self,
        r: &mut [f32],
        q: &mut [f32],
        n: usize,
        out_r: &mut Vec<f32>,
        out_q: &mut Vec<f32>,
    ) {
        r[..HISTORY].copy_from_slice(&self.hist_r);
        q[..HISTORY].copy_from_slice(&self.hist_q);
        self.hist_r.copy_from_slice(&r[n..n + HISTORY]);
        self.hist_q.copy_from_slice(&q[n..n + HISTORY]);
        out_r.clear();
        out_q.clear();
        if self.width <= 0.0 {
            out_r.extend_from_slice(&r[HISTORY / 2..HISTORY / 2 + n]);
            out_q.extend_from_slice(&q[HISTORY / 2..HISTORY / 2 + n]);
            return;
        }
        Self::fir(&self.h, &r[..n + HISTORY], n, out_r);
        Self::fir(&self.h, &q[..n + HISTORY], n, out_q);
    }

    /// One half of the stream through the filter: the middle tap's product first, then each pair of taps the same
    /// from either end, in order.
    fn fir(h: &[f32; TAPS], s: &[f32], n: usize, out: &mut Vec<f32>) {
        const D: usize = HISTORY / 2;
        out.resize(n, 0.0);
        // GROUPS groups of four outputs a pass, side by side; each output through the same arithmetic as one alone
        const GROUPS: usize = 3;
        const W: usize = 4 * GROUPS;
        let whole = n - n % W;
        for j in (0..whole).step_by(W) {
            let sw: &[f32; W + HISTORY] = s[j..j + W + HISTORY].try_into().unwrap();
            let mut acc: [F4; GROUPS] =
                std::array::from_fn(|g| F4::splat(h[D]) * F4::load(&sw[4 * g + D..]));
            for t in 0..D {
                let ht = F4::splat(h[t]);
                for (g, a) in acc.iter_mut().enumerate() {
                    *a += ht * (F4::load(&sw[4 * g + t..]) + F4::load(&sw[4 * g + HISTORY - t..]));
                }
            }
            for (g, a) in acc.iter().enumerate() {
                a.store(&mut out[j + 4 * g..]);
            }
        }
        for j in whole..n {
            let mut acc = h[D] * s[j + D];
            for t in 0..D {
                acc += h[t] * (s[j + t] + s[j + HISTORY - t]);
            }
            out[j] = acc;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 20e6;
    const BLOCK: f64 = 65536.0 / FS;

    pub(crate) fn sync(snr: f32, tip: f32, blank: f32, depth_ref: f32, sign: f32) -> Sync {
        Sync {
            acquiring: false,
            snr,
            tip,
            blank,
            depth_ref,
            sign,
            ..Default::default()
        }
    }

    /// The channel filter goes by the sync's noise with two measures of "lately": in within a tenth of a second of a
    /// noisy sync, out only when the sync has been clean for about a second. A sync that is noisy for 0.2 s and clean
    /// for 0.3 s, over and over, keeps the filter in all through. (fpvDROID weak_signal_tests.cpp,
    /// the_channel_filter_stays_through_a_wavering_sync)
    #[test]
    fn the_channel_filter_stays_through_a_wavering_sync() {
        let (_, mut f) = channel_filter(FS, FS, 0.0, false);
        let feed = |f: &mut ChannelSteer, snr: f32, seconds: f64| {
            let mut t = 0.0;
            while t < seconds {
                f.steer(&sync(snr, -2.0, 0.0, 2.0, 1.0), BLOCK);
                t += BLOCK;
            }
        };
        feed(&mut f, 60.0, 0.5);
        assert_eq!(f.shared().width(), 0.0);
        feed(&mut f, 15.0, 0.15);
        assert!(f.shared().width() > 0.0); // in
        for _ in 0..8 {
            feed(&mut f, 15.0, 0.2);
            feed(&mut f, 60.0, 0.3);
            assert!(f.shared().width() > 0.0);
        }
        feed(&mut f, 60.0, 0.5);
        assert!(f.shared().width() > 0.0); // not yet
        feed(&mut f, 60.0, 1.0);
        assert_eq!(f.shared().width(), 0.0); // out, a second and a half after the sync turned clean for good
    }

    /// The filter's middle: 1.75 sync depths above the tip for an upright signal, at minus that for one upside down.
    /// (fpvDROID weak_signal_tests.cpp, a_signal_upside_down_is_the_same_picture)
    #[test]
    fn the_middle_of_a_signal_upside_down() {
        for sign in [1.0, -1.0] {
            let (mut run, mut steer) = channel_filter(FS, FS, 0.0, false);
            for _ in 0..100 {
                steer.steer(&sync(15.0, -1.0, 1.0, 2.0, sign), BLOCK);
            }
            run.retune();
            let s = run.shared().in_use();
            assert!(s.width == 12.0 && s.centre == sign * 2.5, "{s:?}");
        }
    }
}
