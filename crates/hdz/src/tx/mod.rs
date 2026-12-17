//! A synthetic HDZero transmitter as 40 MS/s IQ (port of fpvDROID's native/tools/hdz_tx.h), for test signals.
//!
//! It is built from what the decoder takes, not from the VTX's firmware: a signal the decoder locks to and decodes.
//! What it shares with the real thing is what the decoder reads:
//! - OFDM at 27 MS/s (the narrow band's 540p60: 17): 1024 carriers, a cyclic prefix of 32, carriers -444..444 in
//!   use, the centre ones (-8..3) empty.
//! - 24 continual pilots, and scattered pilots on every 8th carrier (4 mod 8), a quarter of them in each symbol,
//!   stepping one quarter down the comb each symbol.
//! - Frames of the mode's length: 3 symbols, 13 of four points on the axes (the header), then more of the header's
//!   kind as a real VTX sends them (`header_end`, `header_late`), then the picture: its cells on each symbol's data
//!   carriers from the highest down, XORed with the pattern, as 16QAM. Some picture symbols are of the header's kind
//!   and carry no cells, as the real VTX's were seen to (`carries_cells`); the rest of a frame's cells go in the next
//!   frame's first symbols.
//! - The picture's blocks: only each block's mean is sent, so the picture is flat 8 x 8 blocks of brightness and
//!   16 x 8 of colour.
//! - The data link (carriers -9..-11), when `Options::status` asks for it: the VTX's status packet over and over
//!   (`StatusLink`). Without it those carriers hold random points.
//!
//! Not sent: the OSD's packets beyond one character, and the VTX's modes the decoder does not take. The noise and
//! random points come from a generator of this crate's own, so the samples are not the C++ tool's.

use crate::band::msps;
use crate::carriers::{bin, layout, LINK, N_BAND, N_COMB, N_PILOTS};
use crate::complex::Cf;
use crate::fft::fft1024_complex;
use crate::mode::{
    Mode, K1080P30, K540P60, K540P90, K540P90CROP, K720P60, K960X720P60, MAX_ROWS, MAX_W,
    STATUS_MODES, TAIL_END,
};
use crate::resample::FS;
use crate::tables::{CP, DL_IDLE, DL_PERM, N, PILOT_SIGNS, T};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// The status byte a VTX sends in the mode (hdzero-vtx msp_displayport.c video_format_lut): its code in
/// `STATUS_MODES`, the later of 720p60's two (0x99, as today's firmware sends it).
pub fn vtx_byte(m: &Mode) -> u8 {
    STATUS_MODES
        .iter()
        .rev()
        .find(|s| s.name == m.name)
        .expect("every mode the decoder takes has a status code")
        .code
}

mod link;
mod picture;
mod rng;
mod schedule;

pub use link::*;
pub use picture::*;
pub use rng::Rng;
pub use schedule::*;

// ---- the carriers ----

/// The 16QAM point whose decision bits (re > 0, im > 0, |re| outer, |im| outer) are `bits`: levels 0.447 and 0.894,
/// a mean power of 1.
pub fn qam(bits: u32) -> Cf {
    let re = if bits & 4 != 0 { 0.894 } else { 0.447 } * if bits & 1 != 0 { 1.0 } else { -1.0 };
    let im = if bits & 8 != 0 { 0.894 } else { 0.447 } * if bits & 2 != 0 { 1.0 } else { -1.0 };
    Cf::new(re, im)
}
/// A point of a symbol of the header's kind, two bits: one of four on the axes at 1.3 the 16QAM's mean power (as a
/// real VTX's are measured).
pub fn axis_point(bits: u32) -> Cf {
    const A: f32 = 1.14; // sqrt(1.3)
    let s = if bits & 2 != 0 { A } else { -A };
    if bits & 1 != 0 {
        Cf::new(s, 0.0)
    } else {
        Cf::new(0.0, s)
    }
}

// ---- the transmitter ----

/// A function of time (s) to an antenna's amplitude.
pub type Fade = Box<dyn Fn(f64) -> f64 + Send>;

pub struct Options {
    /// Its video mode.
    pub mode: &'static Mode,
    /// The mode it says it is in: the status packet's first byte on its data link (need not be `mode`'s: the decoder
    /// holds back the frames of a VTX that says a mode it does not take). None: no data link.
    pub status: Option<u8>,
    /// The camera's shape its status packet gives (0xAA 4:3, 0x55 16:9).
    pub ratio: u8,
    /// With the data link, an OSD character it sends at the screen's top left; 0: none.
    pub osd_char: i32,
    /// Its centre (the channel) from the samples' centre, Hz.
    pub offset_hz: f64,
    /// The signal's rms in 12-bit ADC units (the radio's gain aims at 150).
    pub level: f64,
    /// Its power density over the noise's: what the decoder reads as an antenna's signal over noise.
    pub snr_db: f64,
    /// Its sample clock against the adapter's, as the decoder reads it (+ = slower).
    pub clock_ppm: f64,
    /// The second antenna (path B), when `next` is asked for it: the same signal b_gain as strong, turned by b_phase
    /// (radians), b_lead samples ahead of A (the 8812BU's B leads A by 5.9 at 40 MS/s), with noise of its own.
    pub b_gain: f64,
    pub b_phase: f64,
    pub b_lead: usize,
    /// B's input dead: its samples all zeros (its noise is drawn all the same, so A's is as with B live).
    pub b_dead: bool,
    /// Each antenna's amplitude against time (s from the first sample), for fades; None: 1.
    pub fade_a: Option<Fade>,
    pub fade_b: Option<Fade>,
    /// The adapter's own offset on each antenna's samples (its LO leak past the DC canceller): I, Q in ADC units.
    pub leak_a: (f64, f64),
    pub leak_b: (f64, f64),
    /// The adapter's DC canceller as a one-pole high pass at this corner, Hz; 0: none.
    pub dc_notch_hz: f64,
    /// Symbols sent of the header's kind in place of picture symbols, by frame and symbol in it (a fade's turned
    /// symbols). They carry no cells; the frame's last cells are then not sent. None: none.
    pub header_kind: Option<Box<dyn Fn(i32, i32) -> bool + Send>>,
    /// The picture of each frame; None: `test_card` of the mode.
    pub picture: Option<Box<dyn Fn(i32) -> Picture + Send>>,
    /// The frames whose header comes a symbol late; None: `header_late`.
    pub late: Option<Box<dyn Fn(i32) -> bool + Send>>,
    pub seed: u64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            mode: &K720P60,
            status: None,
            ratio: 0xAA,
            osd_char: 0,
            offset_hz: 0.0,
            level: 150.0,
            snr_db: 30.0,
            clock_ppm: 0.0,
            b_gain: 1.0,
            b_phase: 0.7,
            b_lead: 6,
            b_dead: false,
            fade_a: None,
            fade_b: None,
            leak_a: (0.0, 0.0),
            leak_b: (0.0, 0.0),
            dc_notch_hz: 0.0,
            header_kind: None,
            picture: None,
            late: None,
            seed: 1,
        }
    }
}

/// The 27 (17) -> 40 MS/s interpolator: phases, taps per phase.
const PHASES: usize = 512;
const TAPS: usize = 32;

pub struct Transmitter {
    o: Options,
    rng: Rng,
    link: Option<StatusLink>,
    h: Vec<f32>, // interpolator taps, (PHASES + 1) x TAPS
    sigma: f64,
    step: f64,
    /// The OFDM-rate stream from sample in0 on (silence before its first sample).
    inp: Vec<Cf>,
    in0: i64,
    /// 40 MS/s samples of the signal made ahead (path B's lead).
    clean: VecDeque<Cf>,
    k: u64,
    k_clean: u64,
    osc: (f64, f64),
    dc_a: (f64, f64),
    dc_b: (f64, f64),
    sym: u64,
    frame: i32,
    fsym: i32,
    /// The picture stream being sent and how much of it is.
    cells: Vec<u8>,
    ncell: usize,
}

impl Transmitter {
    pub fn new(o: Options) -> Self {
        let link = o.status.map(|s| StatusLink::new(s, o.ratio, o.osd_char));
        // windowed sinc cut off at the OFDM's Nyquist: flat to the outermost carrier, 60 dB down where the images of
        // the OFDM samples start (Kaiser, beta 5.65)
        let bessel0 = |x: f64| {
            let (mut s, mut t) = (1.0, 1.0);
            for k in 1..30 {
                let q = x / (2 * k) as f64;
                t *= q * q;
                s += t;
            }
            s
        };
        let (beta, half) = (5.65, TAPS as f64 / 2.0);
        let mut h = vec![0f32; (PHASES + 1) * TAPS];
        for ph in 0..=PHASES {
            let mut sum = 0f64;
            for t in 0..TAPS {
                let u = (t as f64 - (TAPS / 2 - 1) as f64) - ph as f64 / PHASES as f64;
                let sinc = if u.abs() < 1e-12 {
                    1.0
                } else {
                    (PI * u).sin() / (PI * u)
                };
                let r = u / half;
                let w = if r.abs() >= 1.0 {
                    0.0
                } else {
                    bessel0(beta * (1.0 - r * r).sqrt()) / bessel0(beta)
                };
                let v = (sinc * w) as f32;
                h[ph * TAPS + t] = v;
                sum += v as f64;
            }
            for t in 0..TAPS {
                h[ph * TAPS + t] /= sum as f32;
            }
        }
        let fs_ofdm = msps(o.mode.band) as f64 * 1e6;
        let band = N_BAND as f64 * fs_ofdm / N as f64; // Hz the carriers take
        let sigma = o.level * (FS / band / 10f64.powf(o.snr_db / 10.0) / 2.0).sqrt(); // per component
        let step = fs_ofdm / FS * (1.0 - o.clock_ppm * 1e-6);
        Transmitter {
            rng: Rng::new(o.seed),
            link,
            h,
            sigma,
            step,
            inp: vec![Cf::default(); TAPS / 2 - 1],
            in0: -((TAPS / 2 - 1) as i64),
            clean: VecDeque::new(),
            k: 0,
            k_clean: 0,
            osc: (1.0, 0.0),
            dc_a: (0.0, 0.0),
            dc_b: (0.0, 0.0),
            sym: 0,
            frame: 0,
            fsym: 0,
            cells: Vec::new(),
            ncell: 0,
            o,
        }
    }

    /// The next `pairs` samples of antenna A, and of B when given: int16 I, Q, the 12-bit value x 16, as a .cs16
    /// recording has them.
    pub fn next(&mut self, a: &mut [i16], mut b: Option<&mut [i16]>, pairs: usize) {
        let quant = |v: f64| (v.round().clamp(-2047.0, 2047.0) as i16) * 16;
        let w = 2.0 * PI * self.o.offset_hz / FS;
        let (sw, cw) = w.sin_cos();
        // B is the signal b_lead samples on: at the mixer's phase that far on too
        let turn_b = Cf::polar(
            self.o.b_gain as f32,
            (self.o.b_phase + w * self.o.b_lead as f64) as f32,
        );
        let (mut ga, mut gb) = (1f32, 1f32);
        let notch = 2.0 * PI * self.o.dc_notch_hz / FS; // the DC canceller's step towards each sample
        let sigma = self.sigma;
        // an antenna's sample with its noise, through the DC canceller, with the adapter's leak, quantized into iq
        let put = |rng: &mut Rng, s: Cf, dc: &mut (f64, f64), leak: (f64, f64), iq: &mut [i16]| {
            let (ni, nq) = (rng.normal() * sigma, rng.normal() * sigma);
            let (mut xr, mut xi) = (s.re as f64 + ni, s.im as f64 + nq);
            if notch > 0.0 {
                dc.0 += notch * (xr - dc.0);
                dc.1 += notch * (xi - dc.1);
                xr -= dc.0;
                xi -= dc.1;
            }
            iq[0] = quant(xr + leak.0);
            iq[1] = quant(xi + leak.1);
        };
        for i in 0..pairs {
            while self.clean.len() < self.o.b_lead + 1 {
                let s = self.clean_sample();
                self.clean.push_back(s);
            }
            if self.k.is_multiple_of(4096) {
                // the oscillator re-seeded from its exact phase
                let (s, c) = (w * self.k as f64).sin_cos();
                self.osc = (c, s);
            }
            if self.k.is_multiple_of(256) {
                // fades are slow: their amplitude every 6.4 us
                let t = self.k as f64 / FS;
                ga = self.o.fade_a.as_ref().map_or(1.0, |f| f(t) as f32);
                gb = self
                    .o
                    .fade_b
                    .as_ref()
                    .map_or(1.0, |f| f(t + self.o.b_lead as f64 / FS) as f32);
            }
            let osc = Cf::new(self.osc.0 as f32, self.osc.1 as f32);
            put(
                &mut self.rng,
                (self.clean[0] * osc).scale(ga),
                &mut self.dc_a,
                self.o.leak_a,
                &mut a[2 * i..2 * i + 2],
            );
            if let Some(b) = b.as_deref_mut() {
                let s = (self.clean[self.o.b_lead] * osc * turn_b).scale(gb);
                put(
                    &mut self.rng,
                    s,
                    &mut self.dc_b,
                    self.o.leak_b,
                    &mut b[2 * i..2 * i + 2],
                );
                if self.o.b_dead {
                    b[2 * i] = 0;
                    b[2 * i + 1] = 0;
                }
            }
            self.clean.pop_front();
            let (or, oi) = self.osc;
            self.osc = (or * cw - oi * sw, or * sw + oi * cw);
            self.k += 1;
        }
    }

    /// Frames begun so far.
    pub fn frames_begun(&self) -> i32 {
        self.frame + (self.fsym > 0) as i32
    }
    /// The cells of frame f as sent (`encode` of its picture), to compare the decoder's frames with.
    pub fn cells_of(&self, f: i32) -> Vec<u8> {
        let mut c = Vec::new();
        encode(&self.picture(f), self.o.mode, &mut c);
        c
    }
    pub fn mode(&self) -> &'static Mode {
        self.o.mode
    }

    fn picture(&self, f: i32) -> Picture {
        match &self.o.picture {
            Some(p) => p(f),
            None => test_card(f, self.o.mode),
        }
    }

    /// One 40 MS/s sample of the signal at the transmitter's centre, before the channel.
    fn clean_sample(&mut self) -> Cf {
        let p = self.k_clean as f64 * self.step; // its place in the OFDM-rate stream
        self.k_clean += 1;
        let base = p.floor() as i64;
        let ph = ((p - base as f64) * PHASES as f64).round() as usize;
        let first = base - (TAPS / 2 - 1) as i64;
        while self.in0 + (self.inp.len() as i64) < first + TAPS as i64 {
            self.add_symbol();
        }
        if first - self.in0 > 1 << 16 {
            // what is behind every tap from here on
            self.inp.drain(..(first - self.in0) as usize);
            self.in0 = first;
        }
        let x = &self.inp[(first - self.in0) as usize..][..TAPS];
        let h = &self.h[ph * TAPS..][..TAPS];
        let (mut re, mut im) = (0f32, 0f32);
        for t in 0..TAPS {
            re += x[t].re * h[t];
            im += x[t].im * h[t];
        }
        Cf::new(re, im)
    }

    /// The next symbol of the frame under way, with its prefix, onto the OFDM-rate stream.
    fn add_symbol(&mut self) {
        let l = layout();
        let m = self.o.mode;
        // One stream of cells, a picture after the other: until a frame's own picture symbols the stream is still the
        // frame before's.
        if self.fsym == header_end(m, self.frame) {
            let p = self.picture(self.frame);
            encode(&p, m, &mut self.cells);
            self.ncell = 0;
        }
        let late = match &self.o.late {
            Some(f) => f(self.frame),
            None => header_late(m, self.frame),
        };
        let header_kind = self
            .o
            .header_kind
            .as_ref()
            .is_some_and(|f| f(self.frame, self.fsym));
        let cells = carries_cells(m, self.frame, self.fsym, self.sym, late) && !header_kind;
        let mut v = [Cf::default(); N];
        let ph = pilot_phase(self.sym);
        let mut scattered = [false; N];
        let mut n = ph;
        while n < N_COMB {
            let j = l.comb[n];
            n += 4;
            if l.hole[j] {
                continue; // carrier -4: in the empty centre, which the decoder reads its noise from
            }
            // stronger than the data: the decoder finds the quarter by power
            v[j] = Cf::new(
                if self.rng.coin() {
                    4.0 / 3.0
                } else {
                    -4.0 / 3.0
                },
                0.0,
            );
            scattered[j] = true;
        }
        for i in 0..N_PILOTS {
            v[l.pil[i]] = Cf::new(PILOT_SIGNS[i] as f32, 0.0);
        }
        for j in 0..N {
            if !l.band[j] || l.pilot[j] || scattered[j] || l.hole[j] {
                continue;
            }
            // a symbol of the header's kind: its points on the axes
            let r = self.rng.bits4();
            v[j] = if !cells && l.data[j] {
                axis_point(r)
            } else {
                qam(r)
            };
        }
        if cells {
            for i in 0..l.n_cell[ph] {
                let j = l.cell[ph][i] as usize;
                let c = if self.ncell < self.cells.len() {
                    self.ncell += 1;
                    self.cells[self.ncell - 1] as u32
                } else {
                    self.rng.bits4() // past the stream's end: any
                };
                v[j] = qam(c ^ l.gx[ph][j] as u32);
            }
        }
        if let Some(link) = &mut self.link {
            for k in LINK.rev() {
                v[bin(k) as usize] = link.next_cell();
            }
        }
        // the symbol in time: carrier K at FFT index K (an inverse FFT by the forward one, conjugated)
        let mut x = [Cf::default(); N];
        let mut used = 0;
        for j in 0..N {
            x[(j + N - bin(0) as usize) % N] = v[j].conj();
            used += (v[j].norm() > 0.0) as i32;
        }
        fft1024_complex(&mut x);
        // one scale for every symbol: the mean power of a symbol's points (1, the scattered pilots 16/9) in use
        let g = (self.o.level / (used as f64 + 28.0 * (16.0 / 9.0 - 1.0)).sqrt()) as f32;
        self.inp
            .extend((0..T).map(|i| x[(i + N - CP) % N].conj().scale(g)));
        self.sym += 1;
        self.fsym += 1;
        if self.fsym == frame_length(m, self.frame) {
            self.fsym = 0;
            self.frame += 1;
        }
    }
}
