//! Front end: 40 MS/s IQ samples -> the picture stream of each video frame. Streaming port of kepyur's
//! spike/ofdm.py and thumb.picture_symbols / stream_bits, as fpvDROID's native/dsp/hdz/frontend.cpp and prefix.cpp.
//!
//! It is two halves. The sync side (`FrontEndSync`) finds and corrects each symbol: acquisition by the cyclic prefix,
//! then per symbol the FFT, the continual pilots' phase and timing, the scattered pilots' sums over the channel
//! window. The equalizer side (`Equalizer`) equalizes each symbol half a channel window later, tells its kind, lays
//! out the frames and gives their picture cells. `FrontEnd` runs both on one thread; `FrontEnd::split` gives the two
//! halves for two threads (as fpvDROID's radio runs `push_sync` and `equalize`), joined by `EqBatch`es of `EqIn`.

mod equalizer;
mod fastmath;
mod framing;
mod layout;
mod prefix;
mod sync;

pub use equalizer::Equalizer;
pub use sync::FrontEndSync;

use crate::band::Band;
use crate::carriers::{N_BAND as NB, N_COMB as NC};
use crate::complex::Cf;
use crate::datalink::Osd;
use crate::mode::{Mode, VtxMode, MODES};
use crate::resample::Resampler;
use std::num::NonZeroUsize;
use std::ops::Range;
use std::sync::atomic::{AtomicU32, AtomicU64, AtomicU8, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use sync::OwnSink;
/// What the equalizer is given for some of a frame's picture rows: their cells (one byte each: the four stream bits,
/// doubt.rs's doubts above them), the VTX's mode, the rows.
pub type FrameFn<'a> = dyn FnMut(&[u8], &'static Mode, Range<usize>) + 'a;

#[derive(Clone, Copy, Debug)]
pub struct Status {
    pub locked: bool,
    /// Relative to the tuned centre.
    pub carrier_hz: f64,
    /// The VTX's sample clock against ours.
    pub clock_ppm: f64,
    /// Constellation error, as ofdm.py prints it.
    pub evm_db: f64,
    /// Whole frames; frames begun and lost.
    pub frames: u64,
    pub dropped: u64,
    /// Of `frames`, those not given: the VTX said it was in a mode the decoder does not take.
    pub held: u64,
    /// Per antenna: channel power over the noise on the empty carriers (0: none yet, or unlocked).
    pub ant_snr_db: [f32; 2],
    /// How many of ant_snr_db are set.
    pub antennas: Antennas,
    /// The VTX's mode, as its frames settled it.
    pub mode: &'static Mode,
}

impl Default for Status {
    fn default() -> Self {
        Status {
            locked: false,
            carrier_hz: 0.0,
            clock_ppm: 0.0,
            evm_db: 0.0,
            frames: 0,
            dropped: 0,
            held: 0,
            ant_snr_db: [0.0; 2],
            antennas: Antennas::One,
            mode: MODES[0],
        }
    }
}

/// Seconds spent per stage. Only `FrontEnd::push` / `push_resampled` (one thread) and the block decoder count; the two
/// halves apart count none. Each stage counts its own; the whole is their sum.
#[derive(Clone, Copy, Debug, Default)]
pub struct Profile {
    pub resample: f64,
    pub sync_fft: f64,
    pub equalize: f64,
    pub blocks: f64,
    pub colour: f64,
}

impl std::ops::Add for Profile {
    type Output = Profile;
    fn add(self, o: Profile) -> Profile {
        Profile {
            resample: self.resample + o.resample,
            sync_fft: self.sync_fft + o.sync_fft,
            equalize: self.equalize + o.equalize,
            blocks: self.blocks + o.blocks,
            colour: self.colour + o.colour,
        }
    }
}

/// How many of the adapter's antennas a front end takes: A alone, or A and B combined carrier by carrier.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Antennas {
    #[default]
    One,
    Two,
}

impl Antennas {
    pub const fn count(self) -> usize {
        match self {
            Antennas::One => 1,
            Antennas::Two => 2,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub(crate) enum EqKind {
    #[default]
    Symbol,
    Lock,
    Unlock,
    /// The window moved onto the symbols again after missing samples, for the how-manyth time.
    Moved(u32),
}

/// What the equalizer takes per symbol: the band of symbol `sym` as the sync side wrote it, and for the symbol half a
/// channel window before it (the one equalized now) the scattered pilots' sums over the window around it and its
/// pilot phase. Or a lock / unlock / move, in order with the symbols. Per antenna, its band and sums (`ant[1]` with two
/// antennas only).
#[derive(Clone)]
pub(crate) struct EqIn {
    pub kind: EqKind,
    pub ph: u8,
    pub sym: u64,
    pub antennas: Antennas,
    pub ant: [AntIn; 2],
    /// How many pilots each comb carrier's sums hold (the same for both antennas).
    pub cnt: [f32; NC],
    /// The samples' 0 Hz (the adapter's DC) as a carrier of the band.
    pub dc: f32,
    /// Per antenna: power on the empty centre carriers, a running mean (with two antennas).
    pub noise: [f32; 2],
}

impl Default for EqIn {
    fn default() -> Self {
        EqIn {
            kind: EqKind::Symbol,
            ph: 0,
            sym: 0,
            antennas: Antennas::One,
            ant: Default::default(),
            cnt: [0.0; NC],
            dc: 0.0,
            noise: [0.0; 2],
        }
    }
}

/// One antenna's part of an `EqIn`: its band, and its scattered pilots squared, summed over the window.
#[derive(Clone)]
pub(crate) struct AntIn {
    pub band: [Cf; NB],
    pub h2r: [f32; NC],
    pub h2i: [f32; NC],
}

impl Default for AntIn {
    fn default() -> Self {
        AntIn {
            band: [Cf::default(); NB],
            h2r: [0.0; NC],
            h2i: [0.0; NC],
        }
    }
}

/// A batch of `EqIn` from `FrontEndSync::push_sync` to `Equalizer::equalize`. Its entries are kept when it is cleared
/// and written over when it is filled again, so a batch that goes round costs no allocation and no zeroing.
#[derive(Default)]
pub struct EqBatch {
    syms: Vec<EqIn>,
    len: usize,
}

impl EqBatch {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn clear(&mut self) {
        self.len = 0;
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub(crate) fn as_slice(&self) -> &[EqIn] {
        &self.syms[..self.len]
    }
    fn next(&mut self) -> &mut EqIn {
        if self.len == self.syms.len() {
            self.syms.push(EqIn::default());
        }
        self.len += 1;
        &mut self.syms[self.len - 1]
    }
}

const ACQ_SYMS: i32 = 200;
/// Pairs `FrontEnd::push` resamples at a time.
const PUSH_PAIRS: usize = 4096; // symbols a lock's cp_start averages

/// The values the two halves share (the equalizer writes, the sync side reads).
struct Shared {
    frames: AtomicU64,
    dropped: AtomicU64,
    held: AtomicU64,
    /// The picture symbols' constellation error, a running mean (None: none yet).
    evm: Mutex<Option<f64>>,
    signal: [AtomicU32; 2],
    shown_mode: AtomicU8,
    prefix_asks: AtomicU32,
    moves_read: AtomicU32,
}

impl Shared {
    fn new(mode: &Mode) -> Self {
        Shared {
            frames: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            held: AtomicU64::new(0),
            evm: Mutex::new(None),
            signal: [AtomicU32::new(0), AtomicU32::new(0)],
            shown_mode: AtomicU8::new(mode.id),
            prefix_asks: AtomicU32::new(0),
            moves_read: AtomicU32::new(0),
        }
    }
    fn signal(&self, x: usize) -> f32 {
        f32::from_bits(self.signal[x].load(Relaxed))
    }
    fn set_signal(&self, x: usize, v: f32) {
        self.signal[x].store(v.to_bits(), Relaxed)
    }
}

/// The front end on one thread: samples in (`push`, or `push_resampled`), picture cells out.
pub struct FrontEnd {
    sync: FrontEndSync,
    eq: Equalizer,
    own: Vec<EqIn>,
    rs: Resampler,
    rs_b: Option<Resampler>,
    out: Vec<Cf>,
    out_b: Vec<Cf>,
    /// time resampling
    prof: Profile,
}

impl FrontEnd {
    /// offset_hz: where the carrier sits in the input; avg_cycles: scattered-pilot cycles (4 symbols each) the channel
    /// estimate averages, centred on the symbol it equalizes (8 in the radio); antennas: One, or Two for the adapter's two
    /// paths combined carrier by carrier (every push then takes the second antenna's samples too, as `AntennaPrep`
    /// leaves them); band: the wide (every mode but one) or the narrow (540p60).
    pub fn new(offset_hz: f64, avg_cycles: i32, antennas: Antennas, band: Band) -> Self {
        let shared = Arc::new(Shared::new(VtxMode::new(band).mode()));
        let sync = FrontEndSync::new(offset_hz, avg_cycles, antennas, band, shared.clone());
        let eq = Equalizer::new(avg_cycles, band, shared);
        let own = vec![EqIn::default(); sync.look + 1];
        let rs = Resampler::new(offset_hz, band);
        let cap = rs.capacity(PUSH_PAIRS);
        let two = antennas == Antennas::Two;
        FrontEnd {
            sync,
            eq,
            own,
            rs,
            rs_b: two.then(|| Resampler::new(offset_hz, band)),
            out: vec![Cf::default(); cap],
            out_b: vec![Cf::default(); if two { cap } else { 0 }],
            prof: Profile::default(),
        }
    }

    /// The two halves, for two threads: `FrontEndSync::push_sync` on one, `Equalizer::equalize` on the other.
    pub fn split(self) -> (FrontEndSync, Equalizer) {
        (self.sync, self.eq)
    }

    /// 40 MS/s int16 I, Q (the 12-bit value x 16, as a .cs16 recording has them) of `pairs` pairs; with two antennas
    /// `iq_b` too, as many. on_frame gets the picture cells of every frame (or strip) whose preamble and picture were
    /// received while locked, in the VTX's mode.
    pub fn push(
        &mut self,
        mut iq: &[i16],
        mut pairs: usize,
        on_frame: &mut FrameFn<'_>,
        mut iq_b: Option<&[i16]>,
    ) {
        assert_eq!(
            iq_b.is_some(),
            self.sync.antennas == Antennas::Two,
            "the second antenna's samples, with two antennas only"
        );
        while pairs > 0 {
            let n = pairs.min(PUSH_PAIRS);
            let t0 = Instant::now();
            let got = self.rs.process(iq, n, &mut self.out);
            let y_b = match (&mut self.rs_b, iq_b) {
                (Some(rs_b), Some(b)) => {
                    rs_b.process(b, n, &mut self.out_b); // the same count: the same state and input length
                    iq_b = Some(&b[2 * n..]);
                    Some(&self.out_b[..got])
                }
                _ => None,
            };
            self.prof.resample += t0.elapsed().as_secs_f64();
            iq = &iq[2 * n..];
            pairs -= n;
            let mut sink = OwnSink {
                eq: &mut self.eq,
                own: &mut self.own,
                on_frame: &mut *on_frame,
            };
            self.sync.push_into(&self.out[..got], y_b, &mut sink);
        }
    }

    /// The same after the resampler: the band's samples with the carrier at 0 Hz, as a `Resampler` of the band writes
    /// them (so the resampler can run on another thread).
    pub fn push_resampled(&mut self, y: &[Cf], on_frame: &mut FrameFn<'_>, y_b: Option<&[Cf]>) {
        let mut sink = OwnSink {
            eq: &mut self.eq,
            own: &mut self.own,
            on_frame,
        };
        self.sync.push_into(y, y_b, &mut sink);
    }

    pub fn antennas(&self) -> Antennas {
        self.sync.antennas()
    }
    pub fn set_strips(&mut self, rows: Option<NonZeroUsize>) {
        self.eq.set_strips(rows);
    }
    pub fn set_doubt(&mut self, on: bool) {
        self.eq.set_doubt(on);
    }
    pub fn status(&self) -> Status {
        self.sync.status()
    }
    pub fn osd(&self) -> &Osd {
        self.eq.osd()
    }
    pub fn profile(&self) -> Profile {
        self.prof + self.sync.prof + self.eq.prof
    }
}
