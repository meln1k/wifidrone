//! The decoder on one thread: 40 MS/s IQ of an HDZero VTX -> its frames as RGBX. Nothing is delivered while unlocked
//! (the caller keeps showing its last frame).

use crate::band::Band;
use crate::blocks::{decode_frame, HideState, HIDE_COLOUR};
use crate::datalink::Osd;
use crate::frontend::{Antennas, FrontEnd, Profile, Status};
use crate::mode::{Mode, MAX_H, MAX_W};

#[derive(Clone, Copy, Debug)]
pub struct DecoderOptions {
    /// Where the carrier sits in the input, Hz.
    pub offset_hz: f64,
    /// Scattered-pilot cycles the channel estimate averages.
    pub avg_cycles: i32,
    /// Two: push takes the second antenna's samples too (`FrontEnd`).
    pub antennas: Antennas,
    pub band: Band,
    /// Blocks received badly shown as they were before (`blocks::Hide`: its limit); 0: none.
    pub hide: f32,
    /// ... and a colour block by itself.
    pub hide_colour: f32,
}

impl Default for DecoderOptions {
    fn default() -> Self {
        DecoderOptions {
            offset_hz: -1.98e6,
            avg_cycles: 8,
            antennas: Antennas::One,
            band: Band::Wide,
            hide: 0.0,
            hide_colour: HIDE_COLOUR,
        }
    }
}

pub struct Decoder {
    fe: FrontEnd,
    rgbx: Vec<u8>,
    hidden: Option<HideState>,
    hide: f32,
    hide_colour: f32,
    prof: Profile,
}

impl Decoder {
    pub fn new(o: DecoderOptions) -> Self {
        let mut fe = FrontEnd::new(o.offset_hz, o.avg_cycles, o.antennas, o.band);
        fe.set_doubt(o.hide > 0.0);
        Decoder {
            fe,
            rgbx: vec![0; (MAX_W * MAX_H * 4) as usize],
            hidden: (o.hide > 0.0).then(HideState::new),
            hide: o.hide,
            hide_colour: o.hide_colour,
            prof: Profile::default(),
        }
    }

    /// `pairs` pairs of int16 I, Q (with two antennas `iq_b` too). on_frame gets each frame: mode.w x mode.h x 4 bytes
    /// and its mode.
    pub fn push(
        &mut self,
        iq: &[i16],
        pairs: usize,
        on_frame: &mut dyn FnMut(&[u8], &'static Mode),
        iq_b: Option<&[i16]>,
    ) {
        let (rgbx, hidden, prof) = (&mut self.rgbx, &mut self.hidden, &mut self.prof);
        let (hide, hide_colour) = (self.hide, self.hide_colour);
        let mut on_cells = |cells: &[u8], mode: &'static Mode, _: i32, _: i32| {
            let n = (mode.w * mode.h * 4) as usize;
            let mut h = hidden.as_mut().map(|s| s.from(mode, 0, hide, hide_colour));
            decode_frame(mode, cells, &mut rgbx[..n], Some(&mut *prof), h.as_mut());
            on_frame(&rgbx[..n], mode);
        };
        self.fe.push(iq, pairs, &mut on_cells, iq_b);
    }

    pub fn status(&self) -> Status {
        self.fe.status()
    }
    /// The data link's state.
    pub fn osd(&self) -> &Osd {
        self.fe.osd()
    }
    /// Seconds per stage so far.
    pub fn profile(&self) -> Profile {
        let mut p = self.fe.profile();
        p.blocks = self.prof.blocks;
        p.colour = self.prof.colour;
        p
    }
}
