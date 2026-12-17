//! The frames laid out over the equalized symbols (`Framer`), and their lengths: how many frames of a mode a gap of
//! symbols is.

use super::layout::{lay, PIECE};
use super::Shared;
use crate::band::Band;
use crate::datalink::Osd;
use crate::mode::{
    told_mode, Mode, PictureStart, VtxMode, HEADER_SPAN, MAX_STREAM, MODES, TAIL_END,
};
use crate::symbol_kind::Place;
use std::num::NonZeroUsize;
use std::ops::Range;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::Arc;

fn any_cycle(m: &Mode) -> u32 {
    (1u32 << m.long_every) - 1
}

/// `gap` symbols as frames of mode m: how many they are, and the symbols over (one per long frame among them).
fn frames_in(m: &Mode, gap: u64) -> (i64, i64) {
    let cyc = m.cycle() as u64;
    let n = ((gap * m.long_every as u64 + cyc / 2) / cyc) as i64;
    (n, gap as i64 - n * m.frame as i64)
}
fn whole_frames_of(m: &Mode, gap: u64) -> bool {
    let (n, longs) = frames_in(m, gap);
    n >= 1 && longs >= 0 && longs <= n / m.long_every as i64 + 1
}
fn whole_frames(gap: u64, band: Band) -> bool {
    MODES
        .iter()
        .any(|m| m.band == band && whole_frames_of(m, gap))
}
/// A header `gap` symbols after a frame's start, late against whole frames of m by no more than a header can be seen
/// late.
fn late_header(m: &Mode, gap: u64) -> bool {
    let (n, longs) = frames_in(m, gap);
    let late = longs - (n / m.long_every as i64 + 1);
    n >= 1 && late > 0 && late <= (m.picture_from - 16) as i64
}

/// Frames started on schedule without their header being seen, in a row at most.
const FLY_MAX: i32 = 30;

/// Picture rows of the frame under way ready to be given on (none when empty).
pub(super) type Rows = Range<usize>;

/// Where a symbol is to the frames.
pub(super) enum Within {
    /// Not in a frame's picture.
    Outside,
    /// In the picture of the frame under way: where in it, when its cells may be the frame's.
    Picture(Option<Place>),
}

/// The frames laid out over the equalized symbols: where each begins (its header, or the schedule), the VTX's mode
/// they go by, and the picture stream each collects, given on whole or in strips.
pub(super) struct Framer {
    band: Band,
    shared: Arc<Shared>,
    vtx_mode: VtxMode,
    picture: PictureStart,
    /// The places in the mode's cycle of long frames the last frame may have had, a bit each (one bit: known).
    cycle: u32,
    /// Frames started on schedule in a row.
    fly: i32,
    /// Headers came whole frames apart: the frames' rhythm is known.
    rhythm: bool,
    /// Symbols of the header's kind in a row.
    special_run: i32,
    /// The last frame's start (None: none since the stream broke) ...
    start: Option<u64>,
    /// ... and that frame is under way.
    in_frame: bool,
    /// A header seen where no frame could begin.
    odd_start: Option<u64>,
    /// The frame under way was started on schedule, not by its header.
    sched: bool,
    /// The frame's picture symbols: all, those that are bad, those of noise alone.
    frame_syms: i32,
    frame_bad: i32,
    frame_noise: i32,
    /// The data link's packets when its status was last looked at.
    told_packets: u64,
    /// The frame's picture stream so far.
    cells: Vec<u8>,
    n_cells: usize,
    /// Strips of this many rows (`set_strips`), or whole frames.
    strip_rows: Option<NonZeroUsize>,
    /// Rows given on of the frame under way; the strip's symbols, and those of noise alone.
    row_out: usize,
    strip_syms: i32,
    strip_noise: i32,
}

impl Framer {
    pub fn new(band: Band, shared: Arc<Shared>) -> Self {
        let vtx_mode = VtxMode::new(band);
        let picture = PictureStart::new(vtx_mode.mode());
        Framer {
            band,
            shared,
            vtx_mode,
            picture,
            cycle: 0x7f,
            fly: 0,
            rhythm: false,
            special_run: 0,
            start: None,
            in_frame: false,
            odd_start: None,
            sched: false,
            frame_syms: 0,
            frame_bad: 0,
            frame_noise: 0,
            told_packets: 0,
            cells: vec![0; MAX_STREAM + PIECE],
            n_cells: 0,
            strip_rows: None,
            row_out: 0,
            strip_syms: 0,
            strip_noise: 0,
        }
    }

    pub fn set_strips(&mut self, rows: Option<NonZeroUsize>) {
        self.strip_rows = rows;
    }

    /// The stream of symbols broke (a lock, an unlock, a move, lost batches): the frame under way goes (counted
    /// as dropped when `lost`), and the next start is awaited.
    pub fn broken(&mut self, lost: bool) {
        if lost && self.in_frame {
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        self.in_frame = false;
        self.special_run = 0;
        self.start = None;
        self.odd_start = None;
        self.rhythm = false;
        self.cycle = any_cycle(self.vtx_mode.mode());
        self.fly = 0;
        self.vtx_mode.stream_broken();
    }

    /// Symbol s, a picture symbol or of the header's kind (`picture`); `quiet`: the symbols' kinds are told apart
    /// cleanly now; `noise`: it is noise alone; `bad`: its constellation error is a noisy symbol's.
    pub fn symbol(&mut self, s: u64, picture: bool, quiet: bool, noise: bool, bad: bool) -> Within {
        // frames: each from its header, then the picture symbols' cells, on into the next frame's picture symbols
        // before its header
        self.start_frame(s, picture);
        // a frame whose header was seen says its mode by its symbol 26 or 50: one that says another is given up there
        if let Some(start) = self.start.filter(|_| self.in_frame && !self.sched) {
            if !self.vtx_mode.symbol((s - start) as i32, picture) {
                self.in_frame = false;
                self.shared.dropped.fetch_add(1, Relaxed);
            }
        }
        let m = self.vtx_mode.mode();
        let Some(start) = self.start.filter(|_| self.in_frame) else {
            return Within::Outside;
        };
        if s < start + m.picture_from as u64 {
            return Within::Outside;
        }
        self.frame_syms += 1;
        self.frame_bad += bad as i32;
        self.frame_noise += noise as i32;
        self.strip_syms += 1;
        self.strip_noise += noise as i32;
        self.picture.symbol((s - start) as i32, picture, quiet);
        // cells from a picture symbol, and from one a fade has pushed under the line, inside the frame's own picture
        let at = if !self.picture.begun() {
            Place::Before
        } else if s + 2 < start + m.frame as u64 {
            Place::Inside
        } else {
            Place::End
        };
        Within::Picture((s >= start + self.picture.from() as u64).then_some(at))
    }

    /// A picture symbol's decisions (carrier j's at [END - 1 - j], as `take_cells` lays them out) of pilot phase ph:
    /// its data cells onto the frame's stream, from the highest carrier down, a piece of neighbouring carriers at a
    /// time.
    pub fn take(&mut self, ph: usize, c: &[u8]) {
        let l = lay();
        let n = l.c.n_cell[ph].min(self.vtx_mode.mode().stream() - self.n_cells);
        let out = &mut self.cells[self.n_cells..];
        let mut done = 0;
        for &(from, len) in &l.piece[ph] {
            if done >= n {
                break;
            }
            out[done..done + PIECE].copy_from_slice(&c[from as usize..from as usize + PIECE]);
            done += len as usize;
        }
        self.n_cells += n;
    }

    /// After a picture symbol (`symbol` gave `Within::Picture`) and its cells: the rows ready now.
    pub fn end_symbol(&mut self, s: u64) -> Rows {
        let m = self.vtx_mode.mode();
        let start = self.start.expect("a frame under way");
        // the frame is whole when its stream is, normally in the next frame's symbol TAIL_END; one whose cells a fade
        // cut short goes when that one is past, the rest of its stream zero
        if self.n_cells < m.stream() && s != start + (m.frame + TAIL_END + 1) as u64 {
            // strips: the rows whose cells are all here, once there are enough and the frame has said its mode; a
            // strip of mostly noise is passed over
            let rows = self.n_cells / m.row_cells();
            let Some(strip) = self.strip_rows else {
                return Rows::default();
            };
            if !self.vtx_mode.frame_said() || rows - self.row_out < strip.get() {
                return Rows::default();
            }
            let passed_over = 2 * self.strip_noise > self.strip_syms;
            self.strip_syms = 0;
            self.strip_noise = 0;
            let from = std::mem::replace(&mut self.row_out, rows);
            return if passed_over {
                Rows::default()
            } else {
                from..rows
            };
        }
        self.in_frame = false;
        // started without a header and mostly noise, or noise alone with a header: the last picture stays instead
        if (self.sched && 2 * self.frame_bad > self.frame_syms)
            || 2 * self.frame_noise > self.frame_syms
        {
            self.shared.dropped.fetch_add(1, Relaxed);
            return Rows::default();
        }
        self.shared.frames.fetch_add(1, Relaxed);
        self.row_out..m.rows
    }

    /// The rows' cells, and the mode they are of.
    pub fn cells(&self, rows: &Rows) -> (&[u8], &'static Mode) {
        let m = self.vtx_mode.mode();
        let from = rows.start * m.row_cells();
        let to = self.n_cells.min(rows.end * m.row_cells());
        (&self.cells[from..to.max(from)], m)
    }

    /// The VTX's status packets name its mode: the frames go by it from the first two in a row on. True when they
    /// changed the mode. (Looked at once a packet.)
    pub fn told(&mut self, o: &Osd) -> bool {
        if o.packets == self.told_packets {
            return false;
        }
        self.told_packets = o.packets;
        let Some(t) = told_mode(o, self.band) else {
            return false;
        };
        if !self.vtx_mode.told(t) {
            return false;
        }
        if self.in_frame {
            self.in_frame = false;
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        self.mode_changed();
        true
    }

    /// Begins the frame that starts 15 symbols before s, if one does: s ends its header (a run of 13 of the header's
    /// kind), or no header shows and a frame is due there on schedule (one place left in the mode's cycle of long
    /// frames, FLY_MAX frames in a row at most, the last frame read having said the mode). A header that ends a symbol
    /// after a frame was begun on schedule is that frame's. Once the frames' rhythm is known, a header where no frame
    /// can begin begins nothing unless the header before it was such one too and this one is whole frames after it;
    /// one late against the rhythm by no more than a header can be seen late is its frame's own.
    fn start_frame(&mut self, s: u64, picture: bool) {
        self.special_run = if picture { 0 } else { self.special_run + 1 };
        let m = self.vtx_mode.mode();
        let (le, cyc) = (m.long_every, m.cycle());
        let start = s.wrapping_sub(15);
        let gap = self.start.map_or(0, |f| start.wrapping_sub(f));
        let mut seen = self.special_run == 13 && s >= 15;
        if seen && self.start.is_some() && gap < self.own_span() {
            // that frame's own
            if gap == 1 && self.in_frame && self.sched {
                self.sched = false;
                self.fly = 0;
            }
            return;
        }
        let fits = whole_frames(gap, self.band);
        let mut moved = false;
        if seen && self.rhythm && !fits && gap < 64 * cyc as u64 {
            if late_header(m, gap) {
                seen = false;
            } else {
                moved = self
                    .odd_start
                    .is_some_and(|o| whole_frames(start.wrapping_sub(o), self.band));
                seen = moved;
                self.odd_start = Some(start);
            }
        }
        let known = self.cycle & self.cycle.wrapping_sub(1) == 0;
        let due = !seen
            && known
            && self.vtx_mode.agreed()
            && self.fly < FLY_MAX
            && self.start.is_some_and(|f| {
                s == f + m.frame as u64 + (self.cycle == 1u32 << (le - 1)) as u64 + 15
            });
        if !seen && !due {
            return;
        }
        if self.vtx_mode.frame_begins(seen, gap) {
            // the VTX's mode is another now, and this frame the first laid out by it
            self.mode_changed();
        } else {
            let (n, longs) = frames_in(m, gap);
            let mut next = 0u32;
            for c in 0..le {
                if (self.cycle >> c) & 1 != 0 && (c as i64 + n) / le as i64 == longs {
                    next |= 1u32 << ((c as i64 + n) % le as i64);
                }
            }
            self.cycle = if self.start.is_some() && gap < 64 * cyc as u64 && next != 0 {
                next
            } else {
                any_cycle(m)
            };
        }
        self.odd_start = None;
        if !due {
            self.rhythm = fits || moved;
        }
        self.fly = if due { self.fly + 1 } else { 0 };
        self.sched = due;
        self.frame_syms = 0;
        self.frame_bad = 0;
        self.frame_noise = 0;
        self.picture.frame_begins(seen);
        if self.in_frame {
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        self.in_frame = true;
        self.start = Some(start);
        self.n_cells = 0;
        self.row_out = 0;
        self.strip_syms = 0;
        self.strip_noise = 0;
    }

    /// The symbols after the last frame's start within which a header seen is that frame's own: HEADER_SPAN, or all
    /// its picture when the frame has said the VTX's mode by the run of the header's kind after its header.
    fn own_span(&self) -> u64 {
        let m = self.vtx_mode.mode();
        if self.vtx_mode.frame_says_long_header() {
            (m.frame - (m.picture_from - 16)) as u64
        } else {
            HEADER_SPAN as u64
        }
    }

    fn mode_changed(&mut self) {
        let m = self.vtx_mode.mode();
        self.cycle = any_cycle(m);
        self.shared.shown_mode.store(m.id, Relaxed);
        self.picture.mode(m);
    }
}
