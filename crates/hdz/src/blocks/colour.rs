//! Y, Cb, Cr lines -> RGBX.

use super::*;

pub(super) const KR: f32 = 1.402;
pub(super) const KGB: f32 = 0.344;
pub(super) const KGR: f32 = 0.714;
pub(super) const KB: f32 = 1.772;

/// One line of a picture row to pixels: brightness - 128 and the two colour differences -> R, G, B, 255, each level
/// the value clipped to 0..255 and truncated, as thumb has it.
#[inline(never)]
pub(super) fn colour_line(y: &[f32], cb: &[f32], cr: &[f32], out: &mut [u8], w: usize) {
    let (y, cb, cr, out) = (&y[..w], &cb[..w], &cr[..w], &mut out[..4 * w]);
    // four pixels a pass, as fpvDROID's (LLVM left the plain loop scalar)
    let (zero, top) = (F4::splat(0.0), F4::splat(255.0));
    let level = |v: F4| v.max(zero).min(top).trunc_i32();
    for (x, px) in out.as_chunks_mut::<16>().0.iter_mut().enumerate() {
        let l = F4::load(&y[4 * x..]) + F4::splat(128.0);
        let (b, r) = (F4::load(&cb[4 * x..]), F4::load(&cr[4 * x..]));
        let (rr, gg, bb) = (
            level(l + r * KR),
            level(l - b * KGB - r * KGR),
            level(l + b * KB),
        );
        for k in 0..4 {
            let p = rr[k] as u32 | (gg[k] as u32) << 8 | (bb[k] as u32) << 16 | 0xff00_0000;
            px[4 * k..4 * k + 4].copy_from_slice(&p.to_le_bytes());
        }
    }
}
