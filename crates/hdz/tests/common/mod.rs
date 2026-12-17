//! What the HDZero tests share (fpvDROID native/tests/hdz_tests.h): the transmitter's frames to hold the decoder's
//! against, and a run of the transmitter through the front end as the radio runs it.
#![allow(dead_code)]

use hdz::blocks::decode_frame;
use hdz::doubt::CELL_BITS;
use hdz::tx::{encode, Options, Picture, Transmitter};
use hdz::{AntennaPrep, AntennaSelect, FrontEnd, Mode, Osd, Status};
use hdz::{Antennas, FS};

/// What a transmitter has sent: each frame's cells, made as the decoder gets that far.
#[derive(Default)]
pub struct Sent {
    frames: Vec<Vec<u8>>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Match {
    /// The share of cells equal to the sent frame they are nearest, and the most of them in the right quadrant.
    pub equal: f64,
    pub quadrant: f64,
    /// Which frame that is (-1: none sent yet).
    pub frame: i32,
}

impl Sent {
    pub fn nearest(&mut self, tx: &Transmitter, cells: &[u8], mode: &Mode) -> Match {
        while (self.frames.len() as i32) < tx.frames_begun() {
            self.frames.push(tx.cells_of(self.frames.len() as i32));
        }
        let mut best = Match {
            frame: -1,
            ..Default::default()
        };
        let total = mode.stream() as f64;
        for (f, s) in self.frames.iter().enumerate() {
            let (mut eq, mut eq_q) = (0usize, 0usize);
            for (c, x) in cells.iter().zip(s) {
                eq += ((c & CELL_BITS) == *x) as usize;
                eq_q += ((c ^ x) & 3 == 0) as usize;
            }
            if eq as f64 / total > best.equal {
                best.equal = eq as f64 / total;
                best.frame = f as i32;
            }
            best.quadrant = best.quadrant.max(eq_q as f64 / total);
        }
        best
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Ants {
    A,
    Combine,
    Best,
}

pub struct Run {
    /// Frames the decoder delivered.
    pub frames: i32,
    /// Of those, the share of cells equal to the frame sent that they are nearest.
    pub worst: f64,
    pub mean: f64,
    pub st: Status,
    pub link: Osd,
    pub switches: u64,
    /// Frames delivered in another mode than the transmitter's.
    pub other_mode: i32,
    pub each: Vec<f64>,
    pub quads: Vec<f64>,
}

pub const BANK: usize = 16384;

/// `seconds` of the transmitter through the front end, whole banks at a time, the front end told where the channel
/// is (decoder_offset_hz; None: the transmitter's offset).
pub fn decode(o: Options, seconds: f64, ants: Ants, decoder_offset_hz: Option<f64>) -> Run {
    let offset = decoder_offset_hz.unwrap_or(o.offset_hz);
    let band = o.mode.band;
    let mut tx = Transmitter::new(o);
    let two = ants != Ants::A;
    let mut fe = FrontEnd::new(
        offset,
        8,
        if ants == Ants::Combine {
            Antennas::Two
        } else {
            Antennas::One
        },
        band,
    );
    let mut prep = AntennaPrep::new();
    let mut sel = AntennaSelect::new();
    let mut sent = Sent::default();
    let mut r = Run {
        frames: 0,
        worst: 1.0,
        mean: 0.0,
        st: Status::default(),
        link: Osd::default(),
        switches: 0,
        other_mode: 0,
        each: Vec::new(),
        quads: Vec::new(),
    };
    let mut sum = 0.0;
    let mut a = vec![0i16; 2 * BANK];
    let mut b = vec![0i16; if two { 2 * BANK } else { 0 }];
    // (the frames are held against what was sent after each bank: the transmitter is busy during the push)
    let mut got: Vec<(Vec<u8>, &'static Mode)> = Vec::new();
    let mut done = 0;
    while done < (seconds * FS) as usize {
        tx.next(&mut a, if two { Some(&mut b) } else { None }, BANK);
        let mut on_frame = |cells: &[u8], mode: &'static Mode, _| got.push((cells.to_vec(), mode));
        match ants {
            Ants::Combine => {
                prep.process(&mut b, BANK);
                fe.push(&a, BANK, &mut on_frame, Some(&b));
            }
            Ants::Best => {
                let st = fe.status();
                sel.process(&mut a, &mut b, BANK, st.locked, st.ant_snr_db[0]);
                fe.push(&a, BANK, &mut on_frame, None);
            }
            Ants::A => fe.push(&a, BANK, &mut on_frame, None),
        }
        for (cells, mode) in got.drain(..) {
            let m = sent.nearest(&tx, &cells, mode);
            r.other_mode += (*mode != *tx.mode()) as i32;
            r.each.push(m.equal);
            r.quads.push(m.quadrant);
            r.frames += 1;
            r.worst = r.worst.min(m.equal);
            sum += m.equal;
        }
        done += BANK;
    }
    r.st = fe.status();
    r.link = fe.osd().clone();
    r.mean = if r.frames > 0 {
        sum / r.frames as f64
    } else {
        0.0
    };
    if r.frames == 0 {
        r.worst = 0.0;
    }
    r.switches = sel.switches();
    r
}

pub fn show(what: &str, r: &Run) {
    eprintln!(
        "{what}: {} frames, cells equal worst {:.4} mean {:.4}, locked {} carrier {:.0} Hz clock {:.1} ppm evm {:.1} dB, \
         dropped {}, snr {:.1}/{:.1} dB, switches {}",
        r.frames,
        r.worst,
        r.mean,
        r.st.locked,
        r.st.carrier_hz,
        r.st.clock_ppm,
        r.st.evm_db,
        r.st.dropped,
        r.st.ant_snr_db[0],
        r.st.ant_snr_db[1],
        r.switches
    );
}

/// Gaussian noise for the tests' own signals (the transmitter's generator).
pub struct Noise(hdz::tx::Rng);
impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise(hdz::tx::Rng::new(seed))
    }
    pub fn normal(&mut self, sd: f64) -> f64 {
        sd * self.0.normal()
    }
    /// int16 I, Q pairs of noise of `sd` ADC units, as the radio gives them (x 16).
    pub fn fill(&mut self, x: &mut [i16], sd: f64) {
        for v in x {
            *v = (self.normal(sd).round() as i16) * 16;
        }
    }
}

/// The picture through the block coder and decoder: its stream's cells, then their mode.w x mode.h x 4 bytes.
pub fn through_blocks(p: &Picture, m: &Mode) -> Vec<u8> {
    let mut cells = Vec::new();
    encode(p, m, &mut cells);
    assert_eq!(cells.len(), m.stream(), "{}", m.name);
    let mut rgbx = vec![0u8; m.w * m.h * 4];
    decode_frame(m, &cells, &mut rgbx, None, None);
    rgbx
}
