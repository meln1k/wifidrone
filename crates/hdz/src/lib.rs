//! HDZero decoder: 40 MS/s IQ samples of an HDZero VTX in, RGBX frames out. A Rust port of fpvDROID's
//! native/dsp/hdz (itself kepyur's decoder, github.com/gilankpam/kepyur), GPL-2.0.
//!
//! ```text
//! samples ─▶ Resampler ─▶ FrontEndSync::push_sync ─▶ Equalizer::equalize ─▶ picture cells ─▶ decode_rows ─▶ RGBX
//! ```
//!
//! `Decoder` runs it all on one thread. For the radio's threads: a `Resampler` (and `AntennaPrep` / `AntennaSelect`
//! for two antennas, `BandProbe` while unlocked) on the DSP thread, `FrontEnd::new(..).split()` for the sync side and
//! the equalizer on a thread each, joined by `EqBatch`es, and `blocks::decode_rows` with a `blocks::Hide` on the decode
//! threads.

pub mod band;
pub mod blocks;
mod carriers;
mod channel;
pub mod complex;
pub mod datalink;
pub mod doubt;
mod f4;
mod fft;
pub mod frontend;
pub mod hdz;
pub mod mode;
mod mrc;
pub mod resample;
pub mod select;
mod symbol_kind;
mod tables;
#[cfg(feature = "tx")]
pub mod tx;

pub use band::{band_of, band_shown, msps, other, prefix_score, Band, BandProbe};
pub use blocks::{decode_frame, decode_rows, Hide, HideState};
pub use complex::Cf;
pub use datalink::{DataLink, Osd};
pub use frontend::{
    Antennas, EqBatch, Equalizer, FrameFn, FrontEnd, FrontEndSync, Profile, Status,
};
pub use hdz::{Decoder, DecoderOptions};
pub use mode::{
    picture_aspect, told_mode, undecoded_mode, Aspect, Mode, StatusMode, VtxMode, MODES,
};
pub use resample::{AntennaPrep, Resampler, FS};
pub use select::AntennaSelect;
