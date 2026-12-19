//! What the HDZero and analog decoders share: `Cf`, a complex float laid out as C++'s `std::complex<float>`, and
//! `F4`, four floats in one SSE register. Both do their arithmetic in the C++'s order, so that the decoders' output
//! is the C++'s to the bit.

mod complex;
mod f4;

pub use complex::Cf;
pub use f4::F4;
