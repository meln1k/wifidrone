//! Analog FPV video decoder: IQ samples of an FM composite video transmitter (NTSC or PAL) in, RGBX frames out. A
//! Rust port of fpvDROID's native/dsp (github.com/Auburn/fpvDROID), GPL-2.0.
//!
//! ```text
//! IQ ─▶ Demod (DC, mixer, halfband, channel filter, discriminator) ─▶ Decode (sync, hold, colour, lines) ─▶ RGBX
//! ```

// The port keeps the C++'s literals (its filter Q of 0.7071, its polynomial's float constants written out to more
// digits than an f32 holds) and its comparisons written so that a NaN goes the C++'s way (!(a < b)); and indexes
// several arrays at once in the C++'s loops.
#![allow(
    clippy::approx_constant,
    clippy::excessive_precision,
    clippy::neg_cmp_op_on_partial_ord
)]
#![allow(clippy::needless_range_loop)]

mod acquire;
mod biquad;
mod burst_lock;
mod carrier_span;
mod channel_filter;
pub mod cmath;
mod deinterlace;
mod demod;
mod f4;
mod field_picture;
mod field_rhythm;
mod filter_colour;
mod fold;
mod line_draw;
mod line_hold;
mod line_separator;
mod picture_filters;
mod pixels;
mod rings;
mod sync_levels;
mod sync_noise;
#[cfg(test)]
mod test_noise;
mod vert_sync;
mod video;
pub mod video_std;

pub use cmath::Cf;
pub use demod::Demod;
pub use video::{
    as_bytes, Decode, DecoderOpts, DecoderStats, Frame, FrameSink, FrontEnd, LineTimes,
    PictureOpts, PictureSwitch, STRIP_ROWS,
};
pub use video_std::{VideoStd, NTSC, PAL};
