//! Which of a frame's symbols carry what, as a real VTX's frames were seen to.

use super::*;

/// The scattered pilots' quarter in symbol number sym (among all the transmitter has sent).
pub fn pilot_phase(sym: u64) -> usize {
    ((4 - sym % 4) % 4) as usize
}

/// Symbols in frame number `frame`: every long_every-th is one longer.
pub fn frame_length(m: &Mode, frame: i32) -> i32 {
    m.frame + (frame % m.long_every == m.long_every - 1) as i32
}

/// Frame number `frame`'s first symbol of its own picture (960x720p60, not measured: as many as leave its last cells
/// to the next frame's first symbols).
pub fn header_end(m: &Mode, frame: i32) -> i32 {
    if *m == K720P60 {
        19
    } else if *m == K960X720P60 {
        58
    } else if *m == K540P90 {
        if frame % m.long_every < 4 {
            38
        } else {
            39
        }
    } else if *m == K540P60 {
        if frame % 30 == 12 {
            38
        } else {
            39
        }
    } else if *m == K1080P30 {
        35
    } else {
        m.picture_from
    }
}

/// Whether frame number `frame`'s header comes a symbol late, as a real 1080p30 VTX's does through stretches of
/// frames in the long frame of each cycle: here through every other three cycles, the first three without.
pub fn header_late(m: &Mode, frame: i32) -> bool {
    *m == K1080P30
        && frame % m.long_every == m.long_every - 1
        && frame / (3 * m.long_every) % 2 == 1
}

/// Whether frame number `frame`'s symbol fsym carries cells of the picture stream; the others are of the header's
/// kind. sym: the symbol's number among all sent; late: the frame's header comes a symbol late.
pub fn carries_cells(m: &Mode, frame: i32, fsym: i32, sym: u64, late: bool) -> bool {
    let as_crop90 = *m == K540P90CROP || *m == K540P60;
    let tail = TAIL_END + late as i32;
    if fsym <= tail {
        return as_crop90 || fsym == tail; // the frame before's last cells
    }
    let from = header_end(m, frame);
    if fsym < from {
        return false; // the header
    }
    if *m == K540P90 {
        // as many odd symbols as leave the frame 241 symbols of cells, a long frame's last among those with cells
        let odd = frame_length(m, frame) - from - 241;
        let k = fsym - from - 3;
        return !(k >= 0 && k % 55 == 0 && k / 55 < odd);
    }
    if fsym >= m.frame {
        return false; // a long frame's last symbol
    }
    if as_crop90 {
        return !sym.is_multiple_of(62);
    }
    if *m == K1080P30 {
        return fsym < 40 || (fsym - 40) % 39 != 0;
    }
    fsym != if *m == K960X720P60 { 200 } else { 23 }
}
