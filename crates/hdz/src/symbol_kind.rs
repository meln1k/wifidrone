//! What kind a symbol is: a picture symbol (16QAM: a quarter of its cells on the inner points) or of the header's kind
//! (four points on the axes). The front end finds the frames' headers by it, reads their mode and takes the picture's
//! cells from the picture symbols alone.
//!
//! Noise moves cells of both kinds over the line between inner and outer points, so the share's line follows the noise
//! (kepyur's). How the cells lie (`Shares::axes`) tells the kinds where no line does, and comes first wherever it is
//! sure. The measurements behind every constant are in fpvDROID's native/dsp/hdz/symbol_kind.h.

/// Where in its frame a symbol is that `picture_cells` is asked about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// Before the frame's picture has begun (the header's kind before it).
    Before,
    /// Inside the picture.
    Inside,
    /// At its end (the frame's last two symbols and the next frame's first).
    End,
}

/// What the equalizer measures of every symbol, over the cells every pilot phase carries.
#[derive(Clone, Copy, Debug, Default)]
pub struct Shares {
    /// The share on the 16QAM's inner points, by the equalizer's running scale.
    pub inner: f32,
    /// How they lie: 2 x the share within 22.5 degrees of an axis, less 1. The header's kind +1, 16QAM -1 (about -0.6
    /// in noise at -14 dB EVM). Neither the scale nor a cell far off the others moves it.
    pub axes: f32,
}

#[derive(Clone, Copy)]
struct Came {
    sym: u64,
    power: f32,
}

const CLEAN: f32 = 0.258;
const MIN: f32 = 0.1;
const MAX: f32 = 0.3;
const NOISE: f32 = 0.42;
const LOUD: f32 = 1.08;
const QUIET: f32 = 0.14;
const AXES_QAM: f32 = -0.15;
const AXES_KIND: f32 = 0.2;
const AXES_NOISE: f32 = -0.04;
const AXES_ON: f32 = 0.45;
const NEAR: f32 = 0.03;
const LOUD_AXES: f32 = 1.1;
const LOUDER: f32 = 1.15;
const FAR: f32 = 0.1;
const AXES_EDGE: f32 = 0.1;
const EVERY: u64 = 8;
const NONE: u64 = u64::MAX;

/// The kind of each symbol of a run of them (since a lock, an unlock or a gap: `reset`), from its power over the band
/// as it came (`came`) and, once equalized half a channel window later, its `Shares`.
pub struct SymbolKinds {
    share: [f32; Self::WIN],
    mid: f32,
    /// Symbols since reset(), up to WIN.
    since: usize,
    came: Vec<Came>,
}

impl SymbolKinds {
    /// The window the median is of (540p90 crop's header has 52 symbols of its kind in a row).
    pub const WIN: usize = 128;

    /// look: how many symbols have come after one when it is asked about.
    pub fn new(look: usize) -> Self {
        let mut k = SymbolKinds {
            share: [0.0; Self::WIN],
            mid: 0.0,
            since: 0,
            came: vec![
                Came {
                    sym: NONE,
                    power: 0.0
                };
                look + 3
            ],
        };
        k.reset();
        k
    }

    pub fn reset(&mut self) {
        self.share = [CLEAN; Self::WIN];
        self.mid = CLEAN;
        self.since = 0;
        for c in &mut self.came {
            c.sym = NONE;
        }
    }

    /// Symbol `sym` as it came: its power over the band, both antennas'.
    pub fn came(&mut self, sym: u64, power: f32) {
        let n = self.came.len() as u64;
        self.came[(sym % n) as usize] = Came { sym, power };
    }

    /// Whether symbol s is a picture symbol: by how its cells lie where that is sure, else by its share over the line,
    /// which follows the noise (halfway between the two kinds, from the median of the last WIN shares, worked out
    /// every EVERY symbols). Every symbol, in order.
    pub fn picture(&mut self, s: u64, c: &Shares) -> bool {
        self.share[(s % Self::WIN as u64) as usize] = c.inner;
        self.since += (self.since < Self::WIN) as usize;
        if s.is_multiple_of(EVERY) {
            let mut w = self.share;
            let (_, m, _) = w.select_nth_unstable_by(Self::WIN / 2, |a, b| a.total_cmp(b));
            self.mid = *m;
        }
        c.axes < AXES_QAM || (c.axes <= AXES_KIND && c.inner >= self.line())
    }

    /// Whether symbol s, its share under the line, is a picture symbol all the same: one a fade pushed outwards (the
    /// scale lags the signal). The header's kind are louder (1.3 the picture's power), so: a picture symbol unless it
    /// is LOUD x the symbols around it.
    pub fn faded_picture(&self, s: u64, share: f32) -> bool {
        let loud = self.loudness(s);
        share >= MIN && loud.is_some_and(|l| l < LOUD)
    }

    /// Whether symbol s, inside a frame, brings picture cells: first by how its cells lie, then by the share's line
    /// and, inside the picture, `faded_picture`. One symbol taken or left out wrongly moves the rest of its frame's
    /// cells, so more is asked here than of the symbol's kind. Before the frame's picture has begun, points on the
    /// axes over AXES_EDGE are the header's kind whatever the share and loudness say. `own`: the share by the symbol's
    /// own power, worked out only for the symbols that need it.
    pub fn picture_cells(&self, s: u64, c: &Shares, at: Place, own: impl FnOnce() -> f32) -> bool {
        if c.axes < AXES_QAM {
            return true;
        }
        if at == Place::Before && c.axes > AXES_EDGE {
            return false;
        }
        let loud = self.loudness(s);
        let on_axes = c.axes > AXES_ON;
        if on_axes && loud.is_some_and(|l| l >= LOUD_AXES) {
            return false;
        }
        if (on_axes || loud.is_some_and(|l| l >= LOUDER))
            && c.inner.min(own()) - self.line() < if on_axes { NEAR } else { FAR }
        {
            return false;
        }
        c.inner >= self.line() || (at == Place::Inside && self.faded_picture(s, c.inner))
    }

    /// How loud symbol s came against the symbols around it: its power over the mean of the middle two of the four
    /// (two each side); None: not known.
    pub fn loudness(&self, s: u64) -> Option<f32> {
        if s < 2 {
            return None;
        }
        let mut around = [
            self.power(s - 2),
            self.power(s - 1),
            self.power(s + 1),
            self.power(s + 2),
        ];
        around.sort_by(|a, b| a.total_cmp(b));
        let me = self.power(s);
        let mid = 0.5 * (around[1] + around[2]);
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // !(a < b): true for NaN, unlike a >= b
        if me < 0.0 || around[0] < 0.0 || !(mid > 0.0) {
            None
        } else {
            Some(me / mid)
        }
    }

    /// The line `picture` puts the share against.
    pub fn line(&self) -> f32 {
        (1.5 * self.mid - CLEAN).clamp(MIN, MAX)
    }

    /// Whether the signal is clean enough to learn from where a frame's picture begins (`mode::PictureStart`).
    pub fn quiet(&self) -> bool {
        self.since == Self::WIN && self.line() < QUIET
    }

    /// Whether a symbol is noise alone, by its share (0.43 of its cells on the inner points) or by how its cells lie
    /// (noise's axes are 0, which no scale moves).
    pub fn noise_alone(c: &Shares) -> bool {
        c.inner > NOISE || (c.axes > AXES_NOISE && c.axes < AXES_KIND)
    }

    /// Whether a symbol's cells lie as neither kind's: so lies noise, and every symbol when the front end's window is
    /// off the symbols (`FrontEnd::track` asks the cyclic prefix after a run of them).
    pub fn neither(c: &Shares) -> bool {
        c.axes >= AXES_QAM && c.axes <= AXES_ON
    }

    fn power(&self, sym: u64) -> f32 {
        let c = &self.came[(sym % self.came.len() as u64) as usize];
        if c.sym == sym {
            c.power
        } else {
            -1.0
        }
    }
}
