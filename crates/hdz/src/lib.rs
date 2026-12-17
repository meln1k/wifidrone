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

// Ported loop for loop from the C++: index loops over several arrays at once read as the C++ does; the DSP kernels
// take their buffers as arguments, as there; and `!(a < b)` is kept where it differs from `a >= b` for NaN.
#![allow(
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod band;
pub mod blocks;
pub mod carriers;
pub mod channel;
pub mod complex;
pub mod datalink;
pub mod doubt;
mod f4;
pub mod fft;
pub mod frontend;
pub mod hdz;
pub mod mode;
pub mod mrc;
pub mod resample;
pub mod select;
pub mod symbol_kind;
pub mod tables;
#[cfg(feature = "tx")]
pub mod tx;

pub use band::{band_of, band_shown, msps, other, prefix_score, Band, BandProbe};
pub use blocks::{decode_frame, decode_rows, Hide, HideState};
pub use complex::Cf;
pub use datalink::{DataLink, Osd};
pub use frontend::{EqBatch, EqIn, Equalizer, FrameFn, FrontEnd, FrontEndSync, Profile, Status};
pub use hdz::{Decoder, DecoderOptions};
pub use mode::{
    picture_aspect, told_mode, undecoded_mode, Aspect, Mode, StatusMode, VtxMode, MODES,
};
pub use resample::{AntennaPrep, Resampler, FS};
pub use select::AntennaSelect;
