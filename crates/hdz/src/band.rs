//! Which of HDZero's two bands a signal is in, before a front end can lock to it: the wide band, symbols at 27 MS/s
//! (every mode but one), or the narrow, at 17 (540p60). A front end locks only to its own band's symbols, so the band
//! is told first, from the samples as they come (40 MS/s IQ): each symbol's cyclic prefix is a copy of its end, N
//! samples of the band later. (kepyur's band detection, thresholds measured on a Nano 90.)

use crate::complex::Cf;
use crate::tables::{N, T};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Band {
    #[default]
    Wide,
    Narrow,
}

/// The band's OFDM sample rate, MS/s.
pub const fn msps(b: Band) -> i32 {
    match b {
        Band::Narrow => 17,
        Band::Wide => 27,
    }
}
pub const fn band_name(b: Band) -> &'static str {
    match b {
        Band::Narrow => "narrow",
        Band::Wide => "wide",
    }
}
pub const fn other(b: Band) -> Band {
    match b {
        Band::Narrow => Band::Wide,
        Band::Wide => Band::Narrow,
    }
}

/// The cyclic prefix's correlation at a band's symbols over `pairs` samples of 40 MS/s (`at(i)`: sample i, every third
/// taken): each sample against the one N samples of the band later, folded at the band's symbol period into 64
/// phases, normalized by their power. The prefix's phase stands out; a tone or a DC offset correlates at every phase,
/// so the median comes off. About 0 where the band's symbols are not.
pub fn prefix_score(pairs: usize, band: Band, at: impl Fn(usize) -> Cf) -> f64 {
    const BINS: usize = 64;
    let (mut re, mut im, mut power, mut score) =
        ([0f64; BINS], [0f64; BINS], [0f64; BINS], [0f64; BINS]);
    let rate = msps(band);
    let delay = ((N as i32 * 40 + rate / 2) / rate) as usize;
    let step = 3.0 * BINS as f64 * rate as f64 / (T as f64 * 40.0);
    let mut phase = 0f64;
    let mut i = 0;
    while i + delay < pairs {
        let b = phase as usize;
        let (x, u) = (at(i), at(i + delay));
        re[b] += x.re as f64 * u.re as f64 + x.im as f64 * u.im as f64;
        im[b] += x.re as f64 * u.im as f64 - x.im as f64 * u.re as f64;
        power[b] += x.norm() as f64 + u.norm() as f64;
        phase += step;
        if phase >= BINS as f64 {
            phase -= BINS as f64;
        }
        i += 3;
    }
    for b in 0..BINS {
        if power[b] > 0.0 {
            score[b] = 2.0 * re[b].hypot(im[b]) / power[b];
        }
    }
    score.sort_by(|a, b| a.total_cmp(b));
    score[BINS - 1] - score[BINS / 2]
}

/// The band two scores show, or none when they show neither clearly: the better band's score at least 0.24 and 0.14
/// over the other's. 16 x 8192 pairs (3.3 ms) of samples are enough.
pub fn band_of(wide: f64, narrow: f64) -> Option<Band> {
    if wide.max(narrow) < 0.24 || (wide - narrow).abs() < 0.14 {
        return None;
    }
    Some(if narrow > wide {
        Band::Narrow
    } else {
        Band::Wide
    })
}

pub fn band_shown(pairs: usize, at: impl Fn(usize) -> Cf + Copy) -> Option<Band> {
    band_of(
        prefix_score(pairs, Band::Wide, at),
        prefix_score(pairs, Band::Narrow, at),
    )
}

fn of(x: &[i16]) -> impl Fn(usize) -> Cf + Copy + '_ {
    move |i| Cf::new(x[2 * i] as f32, x[2 * i + 1] as f32)
}

/// A watch's check while its front end has no lock: a stretch of `PAIRS` of its samples every quarter of a second,
/// and the other band once two stretches in a row have shown it clearly (a fade alone must not move the watch).
#[derive(Default)]
pub struct BandProbe {
    a: Vec<i16>,
    b: Vec<i16>,
    wait: usize,
    previous: bool,
}

impl BandProbe {
    pub const PAIRS: usize = 16 * 8192;
    /// Pairs let by after a stretch: a quarter of a second at 40 MS/s.
    pub const EVERY: usize = 10_000_000;

    pub fn new() -> Self {
        Self::default()
    }

    /// The watch's next `pairs` of each antenna's int16 I, Q (`b`: the second's, if any), while its front end has no
    /// lock; `watched`: the band watched. Returns the band to watch from now on.
    pub fn push(&mut self, watched: Band, a: &[i16], b: Option<&[i16]>, pairs: usize) -> Band {
        if self.wait > 0 {
            self.wait -= self.wait.min(pairs);
            return watched;
        }
        let n = (Self::PAIRS - self.a.len() / 2).min(pairs);
        self.a.extend_from_slice(&a[..2 * n]);
        if let Some(b) = b {
            self.b.extend_from_slice(&b[..2 * n]);
        }
        if self.a.len() / 2 < Self::PAIRS {
            return watched;
        }
        let (sa, sb) = (std::mem::take(&mut self.a), std::mem::take(&mut self.b));
        let next = self.check(watched, &sa, b.map(|_| &sb[..]));
        self.a = sa;
        self.b = sb;
        self.a.clear();
        self.b.clear();
        self.wait = Self::EVERY;
        next
    }

    /// The front end has a lock: the next stretch begins with the next samples after it is lost.
    pub fn locked(&mut self) {
        self.a.clear();
        self.b.clear();
        self.wait = 0;
    }

    /// One stretch of `PAIRS` (b: the second antenna's): `watched`, or the other band when this stretch and the one
    /// before both show it.
    pub fn check(&mut self, watched: Band, a: &[i16], b: Option<&[i16]>) -> Band {
        let mut wide = prefix_score(Self::PAIRS, Band::Wide, of(a));
        let mut narrow = prefix_score(Self::PAIRS, Band::Narrow, of(a));
        if let Some(b) = b {
            wide = wide.max(prefix_score(Self::PAIRS, Band::Wide, of(b)));
            narrow = narrow.max(prefix_score(Self::PAIRS, Band::Narrow, of(b)));
        }
        let shown = band_of(wide, narrow);
        let moved = shown.is_some_and(|s| s != watched);
        if moved && self.previous {
            self.previous = false;
            return shown.unwrap_or(watched);
        }
        self.previous = moved;
        watched
    }
}
