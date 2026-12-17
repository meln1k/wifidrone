//! The frames' lengths: how many frames of a mode a gap of symbols is.

use crate::band::Band;
use crate::mode::{Mode, MODES};

pub(super) fn any_cycle(m: &Mode) -> u32 {
    (1u32 << m.long_every) - 1
}

/// `gap` symbols as frames of mode m: how many they are, and the symbols over (one per long frame among them).
pub(super) fn frames_in(m: &Mode, gap: u64) -> (i64, i64) {
    let cyc = m.cycle() as u64;
    let n = ((gap * m.long_every as u64 + cyc / 2) / cyc) as i64;
    (n, gap as i64 - n * m.frame as i64)
}
pub(super) fn whole_frames_of(m: &Mode, gap: u64) -> bool {
    let (n, longs) = frames_in(m, gap);
    n >= 1 && longs >= 0 && longs <= n / m.long_every as i64 + 1
}
pub(super) fn whole_frames(gap: u64, band: Band) -> bool {
    MODES
        .iter()
        .any(|m| m.band == band && whole_frames_of(m, gap))
}
/// A header `gap` symbols after a frame's start, late against whole frames of m by no more than a header can be seen
/// late.
pub(super) fn late_header(m: &Mode, gap: u64) -> bool {
    let (n, longs) = frames_in(m, gap);
    let late = longs - (n / m.long_every as i64 + 1);
    n >= 1 && late > 0 && late <= (m.picture_from - 16) as i64
}
