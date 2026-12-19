//! The decoder's sync tracking on a signal made here (ported from fpvDROID native/tests/decoder_tests.cpp): the lock,
//! strips, the picture window, levels that jump or slide, the vertical flywheel, and the comb filter's picture. Each
//! case asserts what the C++ case does; `cargo test -p analog --release --test decoder -- --nocapture` shows each
//! run's numbers, in the C++'s words. (The C++'s cases on its DVR keeper are not here: the port has no keeper.)
mod common;

use analog::{DecoderOpts, DecoderStats, FrontEnd, PictureOpts};
use common::*;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex, OnceLock};

#[test]
fn locks_on_a_clean_signal() {
    let st = clean();
    assert!(
        !st.acquiring && st.acquisitions == 1 && st.losses == 0,
        "{st:?}"
    );
    assert_eq!(st.rephases, 0);
    assert!(st.lock_recent > 0.95);
    assert!((st.line_us - 63.5556).abs() < 0.01);
    assert!((st.tip - TIP).abs() < 0.1 && (st.blank - BLANK).abs() < 0.1);
}

/// A dip that runs into the hsync from the front (the black edge of an OSD character at the end of a line, a
/// click): the pulse begins 0.85 us early and is that much longer. The grid stays where it is: no line is lost,
/// and nothing re-phases.
#[test]
fn a_dip_ahead_of_the_hsync() {
    let dip = |s: &mut Signal, line: i64, start: f64| {
        if line % 97 == 40 {
            s.put(start - 0.85 * US, start, TIP - 1.0);
        }
    };
    let st = decode(
        &video(0.4, on_the_grid, Some(&dip), &NTSC_TV),
        DecoderOpts::default(),
    );
    assert_eq!(st.rephases, 0);
    assert!(st.acquisitions == 1 && st.losses == 0);
    assert_eq!(st.lines_locked, clean().lines_locked);
}

/// One that splits the hsync: 1.3 us of it, a gap, and the rest, which alone is long enough to be an hsync and
/// begins 1.6 us late.
#[test]
fn a_gap_in_the_hsync() {
    let gap = |s: &mut Signal, line: i64, start: f64| {
        if line % 97 == 40 {
            s.put(start + 1.3 * US, start + 1.6 * US, BLANK + 1.0);
        }
    };
    let st = decode(
        &video(0.4, on_the_grid, Some(&gap), &NTSC_TV),
        DecoderOpts::default(),
    );
    assert_eq!(st.rephases, 0);
    assert_eq!(st.lines_locked, clean().lines_locked);
}

/// The transmitter's line timing steps: every line from one on comes later. Inside the window (5.1 us either side
/// of where the hsync is due) the line PLL follows without losing a line; past it the grid re-phases, once.
#[test]
fn a_step_in_the_line_timing() {
    for us in [0.5, 1.5, 4.0, -0.5, -4.0] {
        let late = move |line: i64| if line >= 3000 { us * US } else { 0.0 };
        let st = decode(&video(0.4, late, None, &NTSC_TV), DecoderOpts::default());
        eprintln!(
            "  step {us:+.1} us: {} re-phases, {} lines locked (clean: {})",
            st.rephases,
            st.lines_locked,
            clean().lines_locked
        );
        assert_eq!(st.rephases, 0);
        assert_eq!(st.lines_locked, clean().lines_locked);
    }
    let late = |line: i64| if line >= 3000 { 12.0 * US } else { 0.0 };
    let st = decode(&video(0.4, late, None, &NTSC_TV), DecoderOpts::default());
    assert_eq!(st.rephases, 1);
    assert!(st.acquisitions == 1 && st.losses == 0);
}

// ---------------------------------------------------------------------------------------- strips

/// With strips on, the pictures are the same as without them, lines and times, and every field goes out in strips
/// that add up to it: whatever smooth lines and the comb filter (which draws each line a line late, a PAL line two
/// lines late) do.
#[test]
fn strips_add_up_to_the_frames() {
    // (each signal ends in the middle of a field: in strips a field is done with its last line, whole when the next
    // one begins, so at a field's end the strips would be a picture ahead)
    for (tv, seconds) in [(&NTSC_TV, 0.3), (&PAL_TV, 0.31)] {
        let s = moving_stripes(seconds, tv);
        // a field's lines, STRIP_ROWS to a strip (a strip may wait a line for smooth lines)
        let strips = strips_of(tv.std);
        for combo in 0..4 {
            let mut p = PictureOpts {
                smooth_lines: combo & 1 != 0,
                comb: combo & 2 != 0,
                ..Default::default()
            };
            let plain = frames_of(&s, p, DecoderOpts::default());
            p.strips = true;
            let w = watched(&s, p);
            let (in_strips, per_frame) = (&w.pics, w.strips_per_frame);
            eprintln!(
                "  {}, smooth {} comb {}: {} / {} frames, {} strips a frame",
                tv.std.name,
                p.smooth_lines as i32,
                p.comb as i32,
                plain.len(),
                in_strips.len(),
                per_frame
            );
            assert!(
                plain.len() as f64 >= tv.fields(seconds - LOCK_S) && plain.len() == in_strips.len()
            );
            assert!(
                plain.iter().zip(in_strips).all(|(a, b)| a.px == b.px),
                "pictures differ"
            );
            assert!(
                plain.iter().zip(in_strips).all(|(a, b)| a.times == b.times),
                "times differ"
            );
            assert!(per_frame + 1 >= strips && per_frame <= strips + 1);
        }
    }
}

/// A frame's times: its first line was taken about a field (262.5 lines) before its last, and after the frame
/// before's last. A decoder that is not told when its samples were taken says nothing.
#[test]
fn frames_say_when_their_lines_were_taken() {
    let s = moving_stripes(0.3, &NTSC_TV);
    let f = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    assert!(f.len() >= 8);
    for i in 2..f.len() {
        let lines = (f[i].times.t_last - f[i].times.t_first) * FS / T;
        assert!(lines > 235.0 && lines < 245.0, "{lines}"); // first row to last row: 241 lines apart
        if i > 2 {
            assert!(f[i].times.t_first > f[i - 1].times.t_last);
        }
    }
    let count = Arc::new(Mutex::new((0, 0)));
    let c = count.clone();
    let mut fe = front_end(
        move |fr| {
            let c = &mut *c.lock().unwrap();
            c.0 += 1;
            c.1 += (fr.times.t_first != 0.0 || fr.times.t_last != 0.0) as i32;
        },
        DecoderOpts::default(),
        PictureOpts::default(),
    );
    fe.decode.decode(&s.d, 0.0);
    let (frames, timed) = *count.lock().unwrap();
    assert!(frames >= 8 && timed == 0, "{frames} {timed}");
}

// ---------------------------------------------------------------------------------------- the picture window

/// A camera sends more than the standard's active picture. On a lit NTSC recording its picture ran 8.85-62.3 us
/// after the hsync, on lines 19-258 or 20-259 (by field) after the line of the field's first broad pulse. All of that
/// is in the frame, with blanking either side: each field's 240 lines, and each line its whole width.
#[test]
fn the_window_keeps_the_whole_picture() {
    const WHITE: f32 = 4.0; // 0.8 of black to white
    const LIT: u8 = 140;
    const DARK: u8 = 40;
    let lit = |s: &mut Signal, line: i64, start: f64| {
        s.put(start + 9.4 * US, start + 62.0 * US, BLANK);
        // the line's number after the line of its field's first broad pulse (the field's half line 6)
        let field = 2 * line / HALF_LINES_PER_FIELD;
        let broad = (field * HALF_LINES_PER_FIELD + 6) / 2;
        let (top, n) = (if field % 2 != 0 { 20 } else { 19 }, line - broad);
        if n >= top && n < top + 240 {
            s.put(start + 8.85 * US, start + 62.3 * US, WHITE);
        }
    };
    let s = video(0.3, on_the_grid, Some(&lit), &NTSC_TV);
    let f = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    assert!(f.len() >= 12);
    // a field's row (each is two lines of the frame) at x: its red
    let px = |p: &Picture, row: usize, x: usize| p.px[(2 * row * 720 + x) * 4];
    let (mut tops, mut left, mut right) = ([0; 2], 720, -1i32);
    let mut ok = true;
    for p in &f[4..] {
        let (mut first, mut last, mut lit) = (-1i32, -1i32, 0);
        for r in 0..analog::NTSC.window.lines {
            if px(p, r, 360) <= LIT {
                continue;
            }
            lit += 1;
            if first < 0 {
                first = r as i32;
            }
            last = r as i32;
            // across: one lit run, with dark columns at both ends
            let (mut x0, mut x1) = (0, 719);
            while x0 < 720 && px(p, r, x0) <= LIT {
                x0 += 1;
            }
            while x1 > x0 && px(p, r, x1) <= LIT {
                x1 -= 1;
            }
            ok &= (x0..=x1).all(|x| px(p, r, x) > LIT);
            ok &= px(p, r, 0) < DARK && px(p, r, 719) < DARK;
            left = left.min(x0);
            right = right.max(x1 as i32);
        }
        ok &= lit == 240 && last - first == 239 && px(p, 0, 360) < DARK;
        if first == 1 || first == 2 {
            tops[first as usize - 1] += 1;
        } else {
            ok = false;
        }
    }
    eprintln!(
        "  {} frames: picture from row 1 in {}, from row 2 in {}; lit columns {left}..{right}",
        f.len(),
        tops[0],
        tops[1]
    );
    // both fields: the one with its picture a line lower reaches the last row
    assert!(ok && tops[0] > 0 && tops[1] > 0);
}

// ---------------------------------------------------------------------------------------- level jumps

/// by() for a light flashing at 7 Hz: the signal down by mhz while it is lit (the second half of each flash), and
/// each move taking tau seconds (an RC coupling's exponential; 0: at once). A transmitter whose video input is
/// AC-coupled moves the whole signal so when the picture's brightness changes.
fn flashing(mhz: f64, tau: f64) -> impl Fn(f64) -> f64 {
    move |t| {
        let ph = t * 7.0 - (t * 7.0).floor(); // 0..1 through a flash
        if t * 7.0 < 0.5 {
            return 0.0; // not lit before the first flash
        }
        let lit = ph >= 0.5;
        let since = (if lit { ph - 0.5 } else { ph }) / 7.0;
        let (to, from) = if lit { (-mhz, 0.0) } else { (0.0, -mhz) };
        if tau > 0.0 {
            to + (from - to) * (-since / tau).exp()
        } else {
            to
        }
    }
}

const JUMPS_A_SECOND: u64 = 13; // at 7 Hz, the first after half a flash
const DEPTH: f64 = (BLANK - TIP) as f64;

/// The lock holds through them, whichever way the signal moves, by less or more than the sync depth, at once or
/// over a few milliseconds: the line grid stays, no field is started that is none, and all but a few lines at each
/// jump find their hsync.
#[test]
fn the_levels_jump_with_a_flashing_light() {
    let plain = plain(1.0);
    let steady = decode(&plain, DecoderOpts::default());
    assert!(steady.acquisitions == 1 && steady.losses == 0);
    for depths in [0.6, 1.3, 2.0, -0.6, -1.3, -2.0] {
        for tau in [0.0, 0.5e-3, 2e-3, 5e-3] {
            let st = decode(
                &moved(plain.clone(), flashing(depths * DEPTH, tau)),
                DecoderOpts::default(),
            );
            let missed = steady.lines_locked as i64 - st.lines_locked as i64;
            eprintln!(
                "  {depths:+.1} depths over {:.1} ms: {} acquisitions, {} losses, {} re-phases, {} fields (steady: \
                 {}), {missed} lines without their hsync, {} level jumps",
                tau * 1e3,
                st.acquisitions,
                st.losses,
                st.rephases,
                st.fields,
                steady.fields,
                st.level_jumps
            );
            assert!(
                st.acquisitions == 1
                    && st.losses == 0
                    && st.rephases == 0
                    && st.fields == steady.fields
            );
            assert!(missed <= JUMPS_A_SECOND as i64 * 8);
            assert!(tau > 0.0 || st.level_jumps == JUMPS_A_SECOND); // (a slow move is partly followed without)
        }
    }
}

/// A picture's pixel in the middle of a row.
fn mid(p: &Picture, row: usize) -> &[u8] {
    &p.px[(row * 720 + 360) * 4..][..3]
}

/// How many rows of the pictures from the fifth on are off the grey by more than `by` in the middle.
fn off_rows(f: &[Picture], grey: &[u8], by: i32) -> usize {
    f.iter()
        .skip(4)
        .flat_map(|p| (16..464).map(move |row| mid(p, row)))
        .filter(|m| {
            m.iter()
                .zip(grey)
                .any(|(&a, &b)| (a as i32 - b as i32).abs() > by)
        })
        .count()
}

/// And the picture keeps its brightness: its grey is drawn against the levels as they are after the jump, the lines
/// that showed the jump against their own.
#[test]
fn the_picture_keeps_its_grey_through_a_jump() {
    let plain = plain(1.0);
    let steady = frames_of(&plain, PictureOpts::default(), DecoderOpts::default());
    assert!(steady.len() >= 50);
    let grey = mid(&steady[20], 240).to_vec();
    assert_eq!(off_rows(&steady, &grey, 6), 0);
    for depths in [1.3, -1.3] {
        let s = moved(plain.clone(), flashing(depths * DEPTH, 0.0));
        let f = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
        let off = off_rows(&f, &grey, 6);
        eprintln!(
            "  {depths:+.1} depths: {} frames (steady: {}), {off} rows off their grey",
            f.len(),
            steady.len()
        );
        // the line the jump is in is off from there on; a field's line is two of the frame's, and smooth lines
        // spread it over one more either side
        assert!(f.len() == steady.len() && off <= JUMPS_A_SECOND as usize * 4);
    }
}

/// The same AC coupling under a bright sky over dark ground: the levels slide down through the upper part of every
/// field and up again through the lower, by most of a sync depth. Followed line by line there is nothing to jump
/// to: the lock holds, no jump is counted, and the picture keeps its grey all the way down. Without the following
/// the kept levels are a quarter of the depth behind before anything is done about it.
#[test]
fn the_levels_slide_down_every_field() {
    let sliding = |mhz: f64| {
        move |t: f64| {
            let ph = t * 59.94 - (t * 59.94).floor(); // 0..1 through a field
            -mhz * if ph < 0.45 {
                ph / 0.45
            } else {
                (1.0 - ph) / 0.55
            }
        }
    };
    let plain = plain(1.0);
    let base = watched(&plain, PictureOpts::default());
    let (steady, still) = (&base.st, &base.pics);
    assert!(still.len() >= 50);
    let grey = mid(&still[20], 240).to_vec();
    for depths in [0.5, 0.85, 1.2] {
        let s = moved(plain.clone(), sliding(depths * DEPTH));
        let w = watched(&s, PictureOpts::default());
        let (st, f) = (&w.st, &w.pics);
        let bare = frames_of(&s, PictureOpts::default(), no_levels());
        let (off, off_bare) = (off_rows(f, &grey, 8), off_rows(&bare, &grey, 8));
        let missed = steady.lines_locked as i64 - st.lines_locked as i64;
        eprintln!(
            "  {depths:.2} depths down and up a field: {} losses, {} re-phases, {} fields (steady: {}), {missed} lines \
             without their hsync, {} level jumps, {} pictures (steady: {}), {off} rows off their grey (without the \
             following: {off_bare}, in {} pictures)",
            st.losses,
            st.rephases,
            st.fields,
            steady.fields,
            st.level_jumps,
            f.len(),
            still.len(),
            bare.len()
        );
        assert!(
            st.acquisitions == 1
                && st.losses == 0
                && st.rephases == 0
                && st.fields == steady.fields
        );
        assert!(st.level_jumps <= 1 && missed <= 64 && f.len() == still.len() && off == 0);
        assert!(depths < 0.8 || off_bare > 2000 || bare.len() + 10 < still.len());
    }
}

// ---------------------------------------------------------------------------------------- the vertical flywheel

/// The signal with the vertical sync of some fields damaged: of its 6 half lines of broad pulses, the first
/// gone(field) are blanked. 6: the field has no vertical sync; 2 or 3: it shows a line late; 1: it shows as the
/// other kind of field's.
fn without_vertical_sync(mut s: Signal, gone: impl Fn(i64) -> i64, per_field: i64) -> Signal {
    let fields = (s.d.len() as f64 / (T / 2.0)) as i64 / per_field + 1;
    for f in 0..fields {
        let t = (f * per_field + 6) as f64 * (T / 2.0);
        s.put(t, t + gone(f) as f64 * (T / 2.0), BLANK);
    }
    s
}

fn two_of_three(f0: i64) -> impl Fn(i64) -> i64 {
    move |f| if f >= f0 && f % 3 != 0 { 6 } else { 0 }
}

/// Two fields of three without their vertical sync: every picture comes out, and the same as with it. Interlaced
/// fields, the rhythm taken as read; and fields that are all alike, a rhythm the source has to show first. Without
/// the flywheel the fields with no vertical sync are not drawn.
#[test]
fn fields_coast_through_a_missing_vertical_sync() {
    for per_field in [525, 524] {
        let s = moving_stripes(1.0, &NTSC_TV.fields_of(per_field));
        let from = if per_field == 525 { 8 } else { 20 }; // once the rhythm is had
        let hit = without_vertical_sync(s.clone(), two_of_three(from), per_field);
        let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
        let coasted = watched_late(
            &hit,
            PictureOpts::default(),
            DecoderOpts::default(),
            LATE_COASTED,
        );
        // ... and gone from the very start: the rhythm is had from the fields that are found, a few fields apart
        let sparse = decode(
            &without_vertical_sync(s.clone(), two_of_three(0), per_field),
            DecoderOpts::default(),
        );
        eprintln!(
            "  {per_field} half lines a field, two vertical syncs in three gone from the start: {} pictures of {} ({} \
             coasted)",
            sparse.frames,
            whole.len(),
            sparse.fields_coasted
        );
        assert!(sparse.frames as usize + 30 >= whole.len() && sparse.losses == 0);
        let st = &coasted.st;
        let bare = decode(&hit, no_flywheel());
        let learnt = same_pictures(
            &whole,
            &frames_of(&s, PictureOpts::default(), no_flywheel()),
            40,
            0,
        );
        eprintln!(
            "  {per_field} half lines a field: {} pictures (the last 40 as without the flywheel: {}), {} with two \
             vertical syncs in three gone ({} coasted), {} without the flywheel",
            whole.len(),
            learnt as i32,
            coasted.pics.len(),
            st.fields_coasted,
            bare.frames
        );
        assert!(whole.len() >= 50 && same_pictures(&whole, &coasted.pics, 0, 0) && learnt);
        assert!(st.fields_coasted >= 20 && st.acquisitions == 1 && st.losses == 0);
        assert!(bare.frames as usize + 20 <= whole.len() && bare.fields_coasted == 0);
    }
}

/// The vertical sync damaged at its start, so that it is found a line late, or as the other kind of field's: the
/// field begins where it is due all the same, and the pictures are the same. Without the flywheel they are not.
#[test]
fn a_field_start_found_off_is_put_right() {
    let s = moving_stripes(1.0, &NTSC_TV);
    let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    for gone in [1, 2, 3] {
        let hit = without_vertical_sync(
            s.clone(),
            |f| if f >= 8 && f % 3 != 0 { gone } else { 0 },
            525,
        );
        let w = watched_late(
            &hit,
            PictureOpts::default(),
            DecoderOpts::default(),
            LATE_COASTED,
        );
        let st = &w.st;
        let same = same_pictures(&whole, &w.pics, 0, 0);
        let bare = watched_late(&hit, PictureOpts::default(), no_flywheel(), LATE_COASTED).pics;
        let bare = same_pictures(&whole, &bare, 0, 0);
        eprintln!(
            "  {gone} half lines of the vertical sync gone: pictures the same {} (without the flywheel {}), {} starts \
             put right, {} fields coasted",
            same as i32, bare as i32, st.starts_put_right, st.fields_coasted
        );
        assert!(same && !bare && st.starts_put_right + st.fields_coasted >= 15 && st.losses == 0);
    }
}

/// The source's fields move: 125 lines of it are cut out (a whole number of samples, so the line grid is unbroken).
/// The field starts found are then all elsewhere than the rhythm says. Three of them in a row and they are
/// believed: the pictures after that are the source's.
#[test]
fn a_new_rhythm_is_believed() {
    let s = moving_stripes(1.0, &NTSC_TV);
    let (at, cut) = (
        (40.0 * 125.0 * T).round() as usize,
        (125.0 * T).round() as usize,
    );
    let moved_on = Signal {
        d: [&s.d[..at], &s.d[at + cut..]].concat(),
    };
    let whole = frames_of(&s, PictureOpts::default(), DecoderOpts::default());
    let w = watched_late(
        &moved_on,
        PictureOpts::default(),
        DecoderOpts::default(),
        LATE_COASTED,
    );
    let same = same_pictures(&whole, &w.pics, 30, 3);
    eprintln!(
        "  125 lines cut out: {} pictures (whole: {}), the last 30 the same {}, {} coasted",
        w.pics.len(),
        whole.len(),
        same as i32,
        w.st.fields_coasted
    );
    assert!(same && w.pics.len() + 6 >= whole.len() && w.st.losses == 0);
}

/// The two together and each by itself, on the light flashing at 7 Hz: following the levels keeps the lock, and the
/// flywheel begins the field whose vertical sync a jump landed on. The flywheel alone does not help there.
#[test]
fn levels_and_flywheel_together_and_apart() {
    let plain = plain(1.0);
    let steady = decode(&plain, DecoderOpts::default());
    for depths in [1.3, -1.3, -2.0] {
        let s = moved(plain.clone(), flashing(depths * DEPTH, 0.5e-3));
        let (both, levels) = (
            decode(&s, DecoderOpts::default()),
            decode(&s, no_flywheel()),
        );
        let (fly, neither) = (decode(&s, no_levels()), decode(&s, neither()));
        eprintln!(
            "  {depths:+.1} depths: fields / losses with both {} / {}, levels alone {} / {}, flywheel alone {} / {}, \
             neither {} / {} (steady: {})",
            both.fields,
            both.losses,
            levels.fields,
            levels.losses,
            fly.fields,
            fly.losses,
            neither.fields,
            neither.losses,
            steady.fields
        );
        assert!(both.losses == 0 && both.fields == steady.fields);
        assert!(levels.losses == 0 && levels.fields + 1 >= steady.fields);
        assert!(fly.losses >= 5 && neither.losses >= 5 && fly.frames + 20 < both.frames);
    }
}

// ---------------------------------------------------------------------------------------- the comb filter

/// Brightness (MHz), and U and V on the subcarrier (MHz each way), against the burst.
#[derive(Clone, Copy)]
struct Yuv {
    y: f64,
    u: f64,
    v: f64,
}

/// The clean signal in colour, every line alike: a burst on the back porch, and across the picture what paint(us)
/// gives for the place us microseconds after the hsync's edge. burst_share: the burst's size, of a whole one's.
fn colour_video(tv: &Tv, seconds: f64, paint: impl Fn(f64) -> Yuv, burst_share: f64) -> Signal {
    let sub = 2.0 * PI * tv.sub_hz / FS; // the subcarrier, rad a sample
    let burst = burst_share * 0.5 * DEPTH; // (a whole one: half the sync depth each way)
    let tv2 = *tv;
    let colour = move |s: &mut Signal, line: i64, start: f64| {
        let len = s.d.len() as i64;
        let at = |us: f64| len.min((start + us * US).round() as i64);
        let sw = if tv2.v_switch && line % 2 != 0 {
            -1.0
        } else {
            1.0
        }; // V's sign on this line
        let swing = if tv2.v_switch { sw * PI / 4.0 } else { 0.0 };
        for i in at(tv2.burst0)..at(tv2.burst1) {
            s.d[i as usize] += (burst * (sub * i as f64 - swing).cos()) as f32;
        }
        for i in at(tv2.pic0)..at(tv2.pic1) {
            let c = paint((i as f64 - start) / US);
            let fi = i as f64;
            s.d[i as usize] = (c.y - c.u * (sub * fi).cos() + sw * c.v * (sub * fi).sin()) as f32;
        }
    };
    video(seconds, on_the_grid, Some(&colour), tv)
}

/// A stretch of a picture, from the place `from` to the place `to` microseconds after the hsync's edge, rows 100 to
/// 380: its mean red, green and blue; how far its green ripples along the rows (rms about each row's mean); and how
/// far its pixels are from grey.
#[derive(Default, Debug)]
struct Stretch {
    r: f64,
    g: f64,
    b: f64,
    ripple: f64,
    tint: f64,
}

fn stretch(p: &Picture, from: f64, to: f64, std: &analog::VideoStd) -> Stretch {
    const WIDTH: usize = 720;
    const ROW0: usize = 100;
    const ROW1: usize = 380;
    let px = |us: f64| {
        ((us - std.window.start_us) / std.window.width_us * WIDTH as f64).round() as usize
    };
    let (x0, x1) = (px(from), px(to));
    let across = (x1 - x0) as f64;
    let n = across * (ROW1 - ROW0) as f64;
    let mut m = Stretch::default();
    for y in ROW0..ROW1 {
        let row = &p.px[y * WIDTH * 4..];
        let (mut g, mut gg) = (0.0, 0.0);
        for x in x0..x1 {
            let (r, gr, bl) = (
                row[4 * x] as i32,
                row[4 * x + 1] as i32,
                row[4 * x + 2] as i32,
            );
            m.r += r as f64;
            m.b += bl as f64;
            g += gr as f64;
            gg += (gr * gr) as f64;
            m.tint += (r - gr).abs().max((bl - gr).abs()) as f64;
        }
        m.g += g;
        m.ripple += gg / across - (g / across) * (g / across);
    }
    Stretch {
        r: m.r / n,
        g: m.g / n,
        b: m.b / n,
        ripple: (m.ripple / (ROW1 - ROW0) as f64).sqrt(),
        tint: m.tint / n,
    }
}

const COMB: PictureOpts = PictureOpts {
    comb: true,
    smooth_lines: false,
    strips: false,
};

/// Stripes as fine as the subcarrier, the same on every line, are brightness: colour is the other way round on the
/// next line (PAL: on the next but one). The notch chain cannot tell; the comb filter keeps them as the grey stripes
/// they are. (The decoder finds which standard it is by itself.)
#[test]
fn stripes_at_the_subcarrier_stay_brightness() {
    for tv in BOTH_TV {
        let sub_hz = tv.sub_hz;
        let paint = move |us: f64| {
            let y = if us > 20.0 && us < 50.0 {
                0.8 * (2.0 * PI * sub_hz * 1e-6 * us).sin()
            } else {
                0.0
            };
            Yuv {
                y: 1.5 + y,
                u: 0.0,
                v: 0.0,
            }
        };
        let s = colour_video(tv, 0.2, paint, 1.0);
        let (comb, notch) = (watched(&s, COMB), watched(&s, PictureOpts::default()));
        assert!(
            comb.st.std_name == tv.std.name && comb.st.acquisitions == 1 && comb.st.losses == 0
        );
        assert!(comb.st.colour && notch.st.colour);
        assert!(
            comb.pics.len() as f64 >= tv.fields(0.2 - LOCK_S)
                && comb.pics.len() == notch.pics.len()
        );
        let c = stretch(comb.pics.last().unwrap(), 24.0, 46.0, tv.std);
        let n = stretch(notch.pics.last().unwrap(), 24.0, 46.0, tv.std);
        eprintln!(
            "  {}, stripes at the subcarrier: with the comb filter ripple {:.1}, from grey {:.1}; with the notch chain \
             {:.1}, {:.1}",
            tv.std.name, c.ripple, c.tint, n.ripple, n.tint
        );
        // (0.8 MHz each way is 41 of 255 levels: a ripple of 29 when all of it is drawn)
        assert!(c.ripple > 24.0 && c.tint < 3.0 && n.ripple < 6.0 && n.tint > 20.0);
    }
}

/// Five bars of flat colour, the last one white, on every line.
const BARS: [Yuv; 5] = [
    Yuv {
        y: 3.0,
        u: 0.5,
        v: 0.0,
    },
    Yuv {
        y: 2.0,
        u: 0.0,
        v: 0.5,
    },
    Yuv {
        y: 2.5,
        u: -0.4,
        v: -0.4,
    },
    Yuv {
        y: 1.0,
        u: 0.3,
        v: -0.3,
    },
    Yuv {
        y: 3.5,
        u: 0.0,
        v: 0.0,
    },
];
const BAR_US: f64 = 10.0; // each this wide, the first from here, microseconds after the hsync's edge
const BAR0: f64 = 10.0;

/// ... so many seconds of them, with the burst and the colours at a share of their size
fn bar_video(tv: &Tv, seconds: f64, share: f64) -> Signal {
    let paint = move |us: f64| {
        let bar = ((us - BAR0) / BAR_US) as i64;
        if us < BAR0 || bar >= 5 {
            return Yuv {
                y: 0.4,
                u: 0.0,
                v: 0.0,
            };
        }
        let b = BARS[bar as usize];
        Yuv {
            y: b.y,
            u: share * b.u,
            v: share * b.v,
        }
    };
    colour_video(tv, seconds, paint, share)
}

/// ... 0.4 s of them, and what a decoder makes of that with the comb filter and with the notch chain
struct Bars {
    s: Signal,
    comb: Watched,
    notch: Watched,
}

fn bars(tv: &Tv) -> &'static Bars {
    static MADE: [OnceLock<Bars>; 2] = [OnceLock::new(), OnceLock::new()];
    MADE[tv.std.pal as usize].get_or_init(|| {
        let s = bar_video(tv, 0.4, 1.0);
        let (comb, notch) = (watched(&s, COMB), watched(&s, PictureOpts::default()));
        Bars { s, comb, notch }
    })
}

/// ... a bar of a picture of them (its middle, clear of its edges): as drawn, the colour sent, and how far the one's
/// red, green or blue is from the other's.
struct BarDrawn {
    m: Stretch,
    rgb: [f64; 3],
    off: f64,
}

fn bar_drawn(p: &Picture, tv: &Tv, bar: usize) -> BarDrawn {
    let (white, burst) = (2.5 * DEPTH, 0.5 * DEPTH);
    let from = BAR0 + BAR_US * bar as f64 + 3.0;
    let m = stretch(p, from, from + 4.0, tv.std);
    let sent = BARS[bar];
    let (y, u, v) = (
        (sent.y - BLANK as f64) / white,
        0.215 * sent.u / burst,
        0.215 * sent.v / burst,
    );
    let rgb = [
        255.0 * (y + 1.140 * v),
        255.0 * (y - 0.395 * u - 0.581 * v),
        255.0 * (y + 2.032 * u),
    ];
    let off = (m.r - rgb[0])
        .abs()
        .max((m.g - rgb[1]).abs())
        .max((m.b - rgb[2]).abs());
    BarDrawn { m, rgb, off }
}

/// Flat colours come out at the colours that were sent, flat, with the comb filter and without: the comb is another
/// way to the same picture, not another picture.
#[test]
fn flat_colours_come_out_as_sent() {
    for tv in BOTH_TV {
        for on in [true, false] {
            let w = if on { &bars(tv).comb } else { &bars(tv).notch };
            assert!(w.st.colour && w.st.losses == 0);
            for bar in 0..5 {
                let d = bar_drawn(w.pics.last().unwrap(), tv, bar);
                eprintln!(
                    "  {} bar {bar}, comb filter {}: drawn {:.0} {:.0} {:.0} (ripple {:.1}), sent {:.0} {:.0} {:.0}: \
                     off by {:.1}",
                    tv.std.name,
                    if on { "on" } else { "off" },
                    d.m.r,
                    d.m.g,
                    d.m.b,
                    d.m.ripple,
                    d.rgb[0],
                    d.rgb[1],
                    d.rgb[2],
                    d.off
                );
                assert!(d.off < 2.0 && d.m.ripple < 2.0);
            }
        }
    }
}

/// Behind the front end's channel filter a weak signal's burst comes out smaller, and its colours with it: at 8 MHz
/// a third of PAL's burst is left. The colour killer still takes that for a burst, and the comb filter keeps the
/// colour on as the notch chain does, at the colours sent.
#[test]
fn a_third_of_the_burst_keeps_the_colour() {
    for tv in BOTH_TV {
        let s = bar_video(tv, 0.3, 1.0 / 3.0);
        for on in [true, false] {
            let w = watched(&s, if on { COMB } else { PictureOpts::default() });
            assert!(w.st.acquisitions == 1 && w.st.losses == 0 && !w.pics.is_empty());
            let off = (0..5)
                .map(|bar| bar_drawn(w.pics.last().unwrap(), tv, bar).off)
                .fold(0.0, f64::max);
            eprintln!(
                "  {}, a third of the burst, comb filter {}: colour {}, the bars at most {off:.1} off the colours sent",
                tv.std.name,
                if on { "on" } else { "off" },
                if w.st.colour { "on" } else { "off" }
            );
            assert!(w.st.colour && off < 2.0);
        }
    }
}

fn furthest(a: &[u8], b: &[u8]) -> i32 {
    a.iter()
        .zip(b)
        .map(|(&p, &q)| (p as i32 - q as i32).abs())
        .max()
        .unwrap_or(0)
}

/// The comb filter switched on and off again while the decoder runs: the lock is kept, no picture is lost, the
/// pictures up to the first change are the notch chain's to the byte, and from the second picture after a change
/// they are what a decoder makes that had the switch that way all along.
#[test]
fn the_comb_comes_and_goes_while_decoding() {
    const ON: f64 = 0.15;
    const OFF: f64 = 0.28;
    const SETTLED: f64 = 2.0 / 59.94; // seconds
    let s = &bars(&NTSC_TV).s;
    let got = Arc::new(Mutex::new(Vec::new()));
    let g = got.clone();
    let mut fe = front_end(
        move |f| {
            if f.finished() {
                g.lock().unwrap().push(Picture {
                    px: f.bytes().to_vec(),
                    times: f.times,
                });
            }
        },
        DecoderOpts::default(),
        PictureOpts::default(),
    );
    let switch = |fe: &mut FrontEnd, at: usize| {
        let t = at as f64 / FS;
        fe.picture().set(if (ON..OFF).contains(&t) {
            COMB
        } else {
            PictureOpts::default()
        });
    };
    feed(&mut fe, s, switch, 4096);
    let st = fe.stats();
    let got = got.lock().unwrap();
    let (comb, notch) = (&bars(&NTSC_TV).comb.pics, &bars(&NTSC_TV).notch.pics);
    assert!(st.acquisitions == 1 && st.losses == 0 && st.colour);
    assert!(got.len() >= 16 && got.len() == comb.len() && got.len() == notch.len());
    let (mut before, mut on, mut off) = (0, 0, 0); // pictures checked in each stretch
    let mut ok = true;
    for (i, p) in got.iter().enumerate() {
        let t = p.times.t_last - T0; // when its last line was taken
        let (dc, dn) = (furthest(&p.px, &comb[i].px), furthest(&p.px, &notch[i].px));
        eprintln!("  picture {i} ({t:.3} s): furthest from the comb filter's {dc} levels, from the notch chain's {dn}");
        if t < ON {
            before += 1;
            ok &= dn == 0;
        } else if (ON + SETTLED..OFF).contains(&t) {
            on += 1;
            ok &= dc <= 3;
        } else if t >= OFF + SETTLED {
            off += 1;
            ok &= dn <= 3;
        }
    }
    assert!(ok);
    assert!(before >= 3 && on >= 4 && off >= 4);
}

/// The filters run a piece of samples ahead of the pulse tracking, and a change to them falls on a sample inside a
/// piece: the standard, found as the decoder locks on (PAL), and the comb filter, switched on or off at a line's
/// start. It is taken back to that sample, so where the pieces fall makes no difference: blocks of 300 samples give
/// the same pictures as blocks of 4096, with the comb filter switched every 15 ms.
#[test]
fn the_pieces_do_not_show_in_the_picture() {
    const SWITCH: usize = 307200; // samples between switches: a block start in both
    let o = DecoderOpts {
        channel_filter: false,
        ..Default::default()
    }; // (it is steered block by block)
    for tv in BOTH_TV {
        let s = &bars(tv).s;
        let run = |size: usize| -> (Vec<Vec<u8>>, DecoderStats) {
            let got = Arc::new(Mutex::new(Vec::new()));
            let g = got.clone();
            let mut fe = front_end(
                move |f| {
                    if f.finished() {
                        g.lock().unwrap().push(f.bytes().to_vec());
                    }
                },
                o,
                PictureOpts::default(),
            );
            let switch = |fe: &mut FrontEnd, at: usize| {
                fe.picture().set(if !(at / SWITCH).is_multiple_of(2) {
                    COMB
                } else {
                    PictureOpts::default()
                })
            };
            feed(&mut fe, s, switch, size);
            let st = fe.stats();
            drop(fe);
            (Arc::try_unwrap(got).unwrap().into_inner().unwrap(), st)
        };
        let ((big, _), (small, st)) = (run(4096), run(300));
        assert!(st.std_name == tv.std.name && st.acquisitions == 1 && st.losses == 0);
        let differ: usize = big
            .iter()
            .zip(&small)
            .map(|(a, b)| a.iter().zip(b).filter(|(p, q)| p != q).count())
            .sum();
        let most = big
            .iter()
            .zip(&small)
            .map(|(a, b)| furthest(a, b))
            .max()
            .unwrap_or(0);
        eprintln!(
            "  {}: {} pictures in blocks of 4096, {} in blocks of 300: {differ} bytes differ, by {most} at most",
            tv.std.name,
            big.len(),
            small.len()
        );
        // (to the byte: without fast-math, as the port is)
        assert!(big.len() >= 16 && big.len() == small.len() && most == 0);
    }
}
