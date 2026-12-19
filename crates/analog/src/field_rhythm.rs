//! The vertical flywheel (fpvDROID field_rhythm.h): the fields come at a fixed rhythm, so a field whose vertical sync
//! has not shown NEAR lines after it was due is begun where it was due, and a start found a little late or as the
//! other kind is put there. Only line numbers come in here.

/// Where a field begins, and which kind it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FieldStart {
    /// 0: odd (its broad pulses begin where a line does), 1: even (half a line in); -1: no field
    pub kind: i32,
    /// its first line, the first of its vertical sync, as the decoder counts lines
    pub line: i64,
}

#[derive(Clone, Copy, Debug, Default)]
struct Step {
    len: i64,
    next: i32,
    seen: i32,
}

/// What kind of signal a vertical sync is seen in (seen).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    Steady,
    Faint,
    Held,
}

#[derive(Clone, Copy, Debug)]
pub struct FieldRhythm {
    step: [Step; 2],
    off: i32,
    odd_n: i32,
    odd: FieldStart,
    plain: bool,
    doubt: bool,
}

impl Default for FieldRhythm {
    fn default() -> Self {
        FieldRhythm {
            step: [Step::default(); 2],
            off: 0,
            odd_n: 0,
            odd: FieldStart { kind: -1, line: 0 },
            plain: false,
            doubt: false,
        }
    }
}

const NEAR: i64 = 2;
const OFF: i32 = 3;
const OFF_FAINT: i32 = 2;
const LEAD_FIELDS: i32 = 8;
const LEAD_FIELDS_FAINT: i32 = 16;
const BELIEVED: i32 = 2;
const MAX_FIELDS: i64 = 16;

impl FieldRhythm {
    pub fn reset(&mut self) {
        *self = FieldRhythm::default();
    }
    /// The count of lines is lost (a jump in the stream).
    pub fn forget(&mut self) {
        self.step[0].seen = 0;
        self.step[1].seen = 0;
        self.off = 0;
        self.odd_n = 0;
        self.doubt = false;
    }
    /// The count of lines is lost in a faint signal: the fields go on as they were, and the next start found is
    /// taken as it is.
    pub fn doubt(&mut self) {
        self.off = 0;
        self.odd_n = 0;
        self.doubt = true;
    }
    pub fn knows(&self, kind: i32) -> bool {
        self.believed(kind)
    }
    fn believed(&self, kind: i32) -> bool {
        kind >= 0 && self.step[kind as usize].seen >= BELIEVED
    }
    fn due_after(&self, f: FieldStart) -> FieldStart {
        let s = self.step[f.kind as usize];
        FieldStart {
            kind: s.next,
            line: f.line + s.len,
        }
    }

    /// A vertical sync found by what its half lines are.
    pub fn seen(
        &mut self,
        in_hand: FieldStart,
        s: FieldStart,
        field_lines: i64,
        signal: Signal,
    ) -> Option<FieldStart> {
        let held = signal == Signal::Held;
        let faint = signal != Signal::Steady;
        if !self.believed(in_hand.kind) {
            self.odd_n = 0;
            self.doubt = false;
            if in_hand == s {
                return None;
            }
            self.learn(in_hand, s, field_lines);
            return Some(s);
        }
        if self.doubt {
            self.doubt = false;
            if in_hand == s {
                return None;
            }
            return Some(s);
        }
        let due = self.due_after(in_hand);
        let begun = (s.line - in_hand.line).abs() < (s.line - due.line).abs();
        if s == (if begun { in_hand } else { due }) {
            self.odd_n = 0;
            self.off = 0;
            if begun {
                return None;
            }
            return Some(s);
        }
        let mut leads = false;
        if self.odd_n > 0 {
            let mut at = self.odd;
            let fields = if faint {
                LEAD_FIELDS_FAINT
            } else {
                LEAD_FIELDS
            };
            let mut i = 0;
            while i < fields && at.line < s.line {
                at = FieldStart {
                    kind: 1 - at.kind,
                    line: at.line + field_lines + at.kind as i64,
                };
                i += 1;
            }
            leads = at == s;
        }
        self.odd_n = if leads { self.odd_n + 1 } else { 1 };
        self.odd = s;
        if self.odd_n >= (if faint { OFF_FAINT } else { OFF }) {
            self.odd_n = 0;
            self.off = 0;
            return Some(s);
        }
        if held && !begun && (s.line - due.line).abs() <= NEAR {
            return Some(due);
        }
        None
    }

    /// A field start has been found by the broad pulses' run: where the field begins (None: passed over).
    pub fn found(
        &mut self,
        in_hand: FieldStart,
        s: FieldStart,
        field_lines: i64,
    ) -> Option<FieldStart> {
        if !self.believed(in_hand.kind) {
            self.doubt = false;
            self.learn(in_hand, s, field_lines);
            return Some(s);
        }
        if self.doubt {
            self.doubt = false;
            return Some(s);
        }
        let due = self.due_after(in_hand);
        let late = s.line - due.line;
        if s == due {
            self.off = 0;
        } else if !(0..=NEAR).contains(&late) {
            self.off += 1;
            if self.off >= OFF {
                // early, or far off, OFF times running: the source's rhythm is another
                self.forget();
                self.plain = true;
                return Some(s);
            }
        }
        if late.abs() > NEAR {
            return None;
        }
        Some(due)
    }

    fn learn(&mut self, in_hand: FieldStart, s: FieldStart, field_lines: i64) {
        let kind = in_hand.kind;
        let len = if kind < 0 { 0 } else { s.line - in_hand.line };
        let fields = (len as f64 / (field_lines as f64 + 0.5)).round() as i64;
        let leads = kind >= 0
            && (0..=MAX_FIELDS).contains(&fields)
            && len == fields * field_lines + (fields + kind as i64) / 2
            && (kind as i64 + fields) % 2 == s.kind as i64;
        if !self.plain || leads {
            self.plain = false;
            for k in 0..2 {
                self.step[k] = Step {
                    len: field_lines + k as i64,
                    next: 1 - k as i32,
                    seen: BELIEVED,
                };
            }
        } else if kind >= 0
            && (1..=MAX_FIELDS).contains(&fields)
            && (fields == 1 || s.kind == kind)
            && len % fields == 0
            && (len / fields - field_lines).abs() <= 3
        {
            let now = Step {
                len: len / fields,
                next: s.kind,
                seen: 1,
            };
            let st = &mut self.step[kind as usize];
            if st.seen > 0 && st.len == now.len && st.next == now.next {
                st.seen = BELIEVED;
            } else {
                *st = now;
            }
        }
    }

    /// Line `line` has ended with no start found: the start of the field after in_hand, once NEAR lines overdue.
    pub fn overdue(&self, in_hand: FieldStart, line: i64) -> Option<FieldStart> {
        if !self.believed(in_hand.kind) {
            return None;
        }
        let due = self.due_after(in_hand);
        if line < due.line + NEAR {
            return None;
        }
        Some(due)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn at(kind: i32, line: i64) -> FieldStart {
        FieldStart { kind, line }
    }

    /// The rhythm on line numbers alone (fpvDROID decoder_tests.cpp, the_rhythm_on_line_numbers): where a field
    /// begins for the starts found, or for none found. NTSC: an odd field (kind 0) of 262 lines, then an even one
    /// (kind 1) of 263.
    #[test]
    fn the_rhythm_on_line_numbers() {
        const LINES: i64 = 262;
        const NONE: FieldStart = at(-1, 0);
        const ODD: FieldStart = at(0, 100);
        const EVEN: FieldStart = at(1, 362);
        const NEXT_ODD: FieldStart = at(0, 625);
        {
            let mut r = FieldRhythm::default();
            assert_eq!(r.overdue(NONE, 5000), None); // no rhythm before the first start
                                                     // the standard's rhythm is taken as read from the first start found
            assert_eq!(r.found(NONE, ODD, LINES), Some(ODD));
            assert_eq!(r.overdue(ODD, EVEN.line + 1), None); // a start may yet be found a line late
            assert_eq!(r.overdue(ODD, EVEN.line + 2), Some(EVEN)); // none two lines on: the field begins where due
            assert_eq!(r.found(ODD, EVEN, LINES), Some(EVEN));
            // a start a line or two off, or on its line as the other kind, is put where it was due
            assert_eq!(r.found(EVEN, at(0, 626), LINES), Some(NEXT_ODD));
            assert_eq!(r.found(EVEN, at(0, 627), LINES), Some(NEXT_ODD));
            assert_eq!(r.found(EVEN, at(1, 625), LINES), Some(NEXT_ODD));
            assert_eq!(r.found(EVEN, at(0, 624), LINES), Some(NEXT_ODD));
            assert_eq!(r.found(EVEN, NEXT_ODD, LINES), Some(NEXT_ODD));
            // far off: passed over. The third in a row is where the field begins, and the standard's rhythm is
            // forgotten
            assert_eq!(r.found(EVEN, at(0, 500), LINES), None);
            assert_eq!(r.found(EVEN, at(0, 501), LINES), None);
            assert_eq!(r.found(EVEN, at(0, 502), LINES), Some(at(0, 502)));
            assert_eq!(r.overdue(at(0, 502), 5000), None);
            // the source's own is learnt once it is seen twice running: here fields that are all alike, 262 lines
            // each, the first of them found three fields on
            assert_eq!(r.found(at(0, 502), at(0, 1288), LINES), Some(at(0, 1288)));
            assert_eq!(r.overdue(at(0, 1288), 5000), None);
            assert_eq!(r.found(at(0, 1288), at(0, 1550), LINES), Some(at(0, 1550)));
            assert_eq!(r.overdue(at(0, 1550), 1812 + 2), Some(at(0, 1812)));
            // ... and the standard's again when it leads from one start found to the next
            r.forget();
            assert_eq!(r.found(at(0, 1550), at(1, 1812), LINES), Some(at(1, 1812)));
            assert_eq!(r.overdue(at(1, 1812), 2075 + 2), Some(at(0, 2075)));
        }
        {
            // a jump in the stream loses the count of lines: nothing is due, and the next start found is taken as
            // it is
            let mut r = FieldRhythm::default();
            assert_eq!(r.found(NONE, ODD, LINES), Some(ODD));
            r.forget();
            assert_eq!(r.overdue(ODD, 5000), None);
            assert_eq!(r.found(ODD, at(1, 437), LINES), Some(at(1, 437)));
            assert_eq!(r.overdue(at(1, 437), 700 + 2), Some(at(0, 700)));
        }
        {
            // ... and in a faint signal, whose next vertical sync may be many fields off, the fields go on as they
            // were until one shows: that one is taken as it is, and the rhythm runs on from it
            let mut r = FieldRhythm::default();
            assert_eq!(r.found(NONE, ODD, LINES), Some(ODD));
            r.doubt();
            assert_eq!(r.overdue(ODD, EVEN.line + 2), Some(EVEN));
            assert_eq!(
                r.seen(EVEN, at(0, 600), LINES, Signal::Held),
                Some(at(0, 600))
            );
            assert_eq!(r.overdue(at(0, 600), 862 + 2), Some(at(1, 862)));
            assert_eq!(r.seen(at(0, 600), at(1, 880), LINES, Signal::Held), None);
            // (no longer)
        }
        // Vertical syncs seen off the rhythm, 15 lines early here and ten fields apart: in a faint signal, which
        // shows few of them, the second is where the fields begin; in any other it takes three, and each within
        // eight fields of the one before.
        for signal in [Signal::Held, Signal::Faint, Signal::Steady] {
            let mut r = FieldRhythm::default();
            assert_eq!(r.found(NONE, ODD, LINES), Some(ODD));
            assert_eq!(r.seen(EVEN, at(0, 610), LINES, signal), None);
            let second = r.seen(at(1, 2987), at(0, 3235), LINES, signal);
            assert_eq!(
                second,
                if signal != Signal::Steady {
                    Some(at(0, 3235))
                } else {
                    None
                }
            );
        }
    }
}
