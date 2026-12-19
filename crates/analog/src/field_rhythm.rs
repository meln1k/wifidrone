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
