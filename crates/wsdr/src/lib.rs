//! Safe Rust bindings to wifi-sdr's `wsdr::Receiver` (src/receiver.h): an RTL8812BU (or 8812CU / 8812EU) USB
//! Wi-Fi adapter as a tunable receiver that hands over raw IQ in 64 KiB banks.
//!
//! The C++ is built by Nix (the flake's `wsdr` package, `$WSDR_PREFIX`); `src/shim.cpp` puts a C ABI over it.
//!
//! - [`Receiver`]: open an adapter, start a stream with a sink called for every bank, retune, read the status.
//! - [`la_i`], [`la_q`], [`path_b_i`], [`path_b_q`]: the bank's 64-bit LA words to 12-bit I/Q (pure Rust).
//! - [`list_adapters`], [`request_usb3`], [`ensure_usb3`]: a cold-plugged 8812BU enumerates at USB 2, and
//!   40 MS/s needs USB 3; this switches it, as rtw88 does at probe (wifi-sdr's usbmode.h).
use std::ffi::{c_char, c_void, CString};
use std::fmt;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::NonNull;

mod bank;
mod ffi;
mod usb;

pub use bank::{la_i, la_q, path_b_i, path_b_q, words, BANK_BYTES, BANK_SAMPLES};
pub use usb::{
    ensure_usb3, list_adapters, request_usb2, request_usb3, Adapter, Switched, Usb3Error, UsbError,
    UsbSpeed,
};

use ffi::{c_str, call, ERR_LEN};

// ---- USB ids (session.h) ----

/// Realtek's USB vendor id.
pub const REALTEK_VID: u16 = 0x0bda;
/// RTL8812BU (RTL8822B die): the HDZero adapter, USB 3 capable.
pub const PID_8812BU: u16 = 0xb812;
/// RTL8812CU (RTL8822C die, Jaguar3): USB 2 rates only.
pub const PID_8812CU: u16 = 0xc812;
/// RTL8812EU (RTL8822E die): runs the 8822C code unchanged.
pub const PID_8812EU: u16 = 0xa81a;

// ---- the plain structs (receiver.h) ----

/// What the receiver is asked to do (receiver.h `RxSettings`). `#[repr(C)]`: handed to the shim as it is.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RxSettings {
    /// Requested centre (Hz).
    pub freq: f64,
    /// Where to put the hardware centre instead (the channel nearest it); 0: nearest `freq`.
    pub centre: f64,
    /// fs = 80 MHz >> rate_sel: 5 = 2.5, 4 = 5, 3 = 10, 2 = 20, 1 = 40 MS/s; 0 = 80 MS/s (gapped only).
    pub rate_sel: i32,
    /// At 40 MS/s (and on the 8812BU at 20 MS/s): a 40 MHz channel.
    pub wide: bool,
    /// The chip's AGC; false: fixed gain.
    pub agc: bool,
    pub gain_db: f64,
    /// Rates below `min_rate_sel` stream gapped.
    pub allow_gapped: bool,
    /// Bulk-IN transfers kept queued (~16 kB each); 0: the receiver's default.
    pub depth: i32,
}

impl Default for RxSettings {
    fn default() -> Self {
        RxSettings {
            freq: 5180e6,
            centre: 0.0,
            rate_sel: 5,
            wide: true,
            agc: false,
            gain_db: 30.0,
            allow_gapped: false,
            depth: 0,
        }
    }
}

/// The opened adapter (receiver.h `RxCaps`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RxCaps {
    pub pid: u16,
    /// Jaguar3 (8822C / 8822E): path B elsewhere in the LA word, USB 2 rates only.
    pub cu: bool,
    pub superspeed: bool,
    pub chip: String,
    /// Fastest rate streamed continuously.
    pub min_rate_sel: i32,
    /// Fastest rate in gapped mode; 6 = none.
    pub gapped_min_rate_sel: i32,
    pub paths: i32,
    pub gain_max: f64,
    pub gain_step: f64,
}

/// What came with a bank (receiver.h `BankMeta`). `#[repr(C)]`: the shim's struct, handed to the sink as it is.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BankMeta {
    /// Banks since start(), counting those a run dropped: a step of more than 1 within a gen is missing samples.
    pub seq: u64,
    /// Stream run: changes on every restart (reset DSP state when it does).
    pub gen: u32,
    /// Settings generation.
    pub cfg: u32,
    pub fs: f64,
    /// Hardware centre (Hz).
    pub centre_hz: f64,
    /// Requested freq - hardware centre.
    pub shift_hz: f64,
    pub paths: i32,
    pub cu: bool,
    /// Banks are complete captures but not contiguous.
    pub gapped: bool,
    /// Sweep step of this run (-1: not sweeping).
    pub step: i32,
    pub pass: u32,
    /// Fixed gain the bank was taken at; < 0: AGC, or a gain change under way.
    pub gain_db: f64,
    /// On the adapter's clock, from the bank's last sample to its last packet shipped (µs).
    pub end_us: f64,
}

/// receiver.h `RxState`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxState {
    Closed,
    Opening,
    Starting,
    Streaming,
    /// Unplugged or dead: the worker ended.
    Lost,
    Error,
}

/// Why the worker ended by itself with state Error (receiver.h `RxGaveUp`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxGaveUp {
    No,
    /// The 8822B's C2H engine wedged and would not come free: open the adapter again.
    Wedged,
    /// Five failed starts in a row.
    StreamFailing,
}

/// receiver.h `RxStatus`.
#[derive(Clone, Debug, PartialEq)]
pub struct RxStatus {
    pub state: RxState,
    pub gave_up: RxGaveUp,
    pub banks: u64,
    pub restarts: u64,
    /// The RF's centre channel.
    pub channel: i32,
    pub width: i32,
    pub centre_hz: f64,
    pub fs: f64,
    /// Last fault (cleared on a clean run start).
    pub error: String,
    /// Why the stream last restarted (kept until the next open).
    pub last_fault: String,
    pub gen: u32,
    pub cfg: u32,
    /// The worker is alive.
    pub running: bool,
    /// A settings change is waiting to be applied.
    pub settling: bool,
    pub gapped: bool,
    pub start_retries: u32,
    pub reopens: u64,
    pub gain_retries: u32,
    pub step: i32,
    pub pass: u32,
    pub start_late_skips: u64,
    pub mid_drops: u64,
    pub unwedged: u64,
    pub stale: u64,
    pub polls: u64,
    pub submit_ns: u64,
    pub pass_ns: u64,
}

// ---- errors ----

/// Why [`Receiver::open`] failed (session.h `OpenError::Kind`, plus bring-up failures as `Other`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpenErrorKind {
    /// No such adapter on the bus.
    NotFound,
    /// The device node is not writable: install the udev rule (udev/70-hdzrx.rules).
    PermissionDenied,
    /// Another process (or a kernel driver that could not be detached) holds it.
    Busy,
    Other,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OpenError {
    pub kind: OpenErrorKind,
    pub message: String,
}

impl fmt::Display for OpenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let k = match self.kind {
            OpenErrorKind::NotFound => "not found",
            OpenErrorKind::PermissionDenied => "permission denied",
            OpenErrorKind::Busy => "busy",
            OpenErrorKind::Other => "error",
        };
        write!(f, "{k}: {}", self.message)
    }
}

impl std::error::Error for OpenError {}

/// A failure of any other call (a C++ exception's message, or a value the shim gave that this crate does not
/// know). Its text is its Display.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    message: String,
}

impl Error {
    pub(crate) fn new(message: impl Into<String>) -> Error {
        Error {
            message: message.into(),
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

// ---- the receiver ----

type Sink = Box<dyn FnMut(&[u8], &BankMeta) + Send + 'static>;

/// Called by the stream thread for every bank. A panic in the sink is a bug the stream cannot recover from: it is
/// caught here so the process aborts with a message saying where.
unsafe extern "C" fn on_bank(
    user: *mut c_void,
    bank: *const u8,
    bytes: usize,
    meta: *const BankMeta,
) {
    let r = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: user is the Box<Sink> wsdr_rx_start was given, alive until the shim frees it after the stream
        // thread (its only caller, one bank at a time) is joined; bank/meta are valid for the call.
        let sink = unsafe { &mut *(user as *mut Sink) };
        let bank = if bank.is_null() {
            &[][..]
        } else {
            unsafe { std::slice::from_raw_parts(bank, bytes) }
        };
        sink(bank, unsafe { &*meta });
    }));
    if r.is_err() {
        eprintln!("wsdr: the bank sink panicked on the stream thread; aborting");
        std::process::abort();
    }
}

/// Drops the sink once the shim lets go of it (a dropped closure may panic too).
unsafe extern "C" fn free_sink(user: *mut c_void) {
    // SAFETY: user came from Box::into_raw in Receiver::start, and the shim frees it exactly once
    let r = catch_unwind(AssertUnwindSafe(|| {
        drop(unsafe { Box::from_raw(user as *mut Sink) })
    }));
    if r.is_err() {
        eprintln!("wsdr: dropping the bank sink panicked; aborting");
        std::process::abort();
    }
}

/// One adapter as a tunable receiver (wifi-sdr's `wsdr::Receiver`). Closed when dropped.
pub struct Receiver {
    raw: NonNull<ffi::Rx>,
    /// As open() found them (only open() writes wsdr::Receiver's).
    caps: RxCaps,
}

// SAFETY: wsdr::Receiver guards its settings and status with a mutex, and caps is written only by open. The calls
// that must not overlap (start, stop) take &mut self.
unsafe impl Send for Receiver {}
unsafe impl Sync for Receiver {}

impl Receiver {
    /// A wsdr::Receiver that is not open yet.
    fn new() -> Option<Receiver> {
        // devourer's log at Info (2) on stderr, its JSON events too
        let raw = NonNull::new(unsafe { ffi::wsdr_rx_new(2) })?;
        Some(Receiver {
            raw,
            caps: RxCaps::default(),
        })
    }

    /// Opens and brings up the adapter (blocking, ~5 s). `pid`: the Realtek pid ([`PID_8812BU`]; an OEM alias of
    /// it is found too). `bus` / `port` (port path "1" or "1.2") pick one of several; `None`: any.
    /// A kernel driver bound to the adapter (rtw88_8822bu) is detached.
    pub fn open(
        pid: u16,
        settings: &RxSettings,
        bus: Option<u8>,
        port: Option<&str>,
    ) -> Result<Receiver, OpenError> {
        let other = |m: &str| OpenError {
            kind: OpenErrorKind::Other,
            message: m.to_owned(),
        };
        let port = CString::new(port.unwrap_or("")).map_err(|_| other("port has a NUL byte"))?;
        let mut rx = Receiver::new().ok_or_else(|| other("could not create the receiver"))?;
        let mut err = [0 as c_char; ERR_LEN];
        let rc = unsafe {
            ffi::wsdr_rx_open(
                rx.raw.as_ptr(),
                pid,
                settings,
                bus.map_or(-1, i32::from),
                port.as_ptr(),
                err.as_mut_ptr(),
                err.len(),
            )
        };
        let kind = match rc {
            ffi::OK => {
                rx.caps = rx
                    .read_caps()
                    .map_err(|e| other(&format!("reading the caps: {e}")))?;
                return Ok(rx);
            }
            ffi::E_NOT_FOUND => OpenErrorKind::NotFound,
            ffi::E_PERMISSION => OpenErrorKind::PermissionDenied,
            ffi::E_BUSY => OpenErrorKind::Busy,
            _ => OpenErrorKind::Other,
        };
        Err(OpenError {
            kind,
            message: c_str(&err),
        })
    }

    fn read_caps(&self) -> Result<RxCaps, Error> {
        let mut c = ffi::Caps {
            pid: 0,
            cu: false,
            superspeed: false,
            chip: [0; 64],
            min_rate_sel: 0,
            gapped_min_rate_sel: 0,
            paths: 0,
            gain_max: 0.0,
            gain_step: 0.0,
        };
        call(|e, n| unsafe { ffi::wsdr_rx_caps(self.raw.as_ptr(), &mut c, e, n) })?;
        Ok(RxCaps {
            pid: c.pid,
            cu: c.cu,
            superspeed: c.superspeed,
            chip: c_str(&c.chip),
            min_rate_sel: c.min_rate_sel,
            gapped_min_rate_sel: c.gapped_min_rate_sel,
            paths: c.paths,
            gain_max: c.gain_max,
            gain_step: c.gain_step,
        })
    }

    /// The adapter as open() found it (read once there: they do not change while it is open, so this cannot fail).
    pub fn caps(&self) -> RxCaps {
        self.caps.clone()
    }

    /// Starts the worker; `sink` gets every bank on the stream thread, which is also libusb's event thread: it
    /// must only copy the bank out (a stall there faults the stream). The sink must not stop or drop this
    /// Receiver (both join the stream thread it runs on).
    ///
    /// The sink is dropped once nothing calls it any more: at [`stop`](Self::stop), at the next start that goes
    /// ahead, or when the Receiver is dropped; at once if the start fails, or is a no-op because a worker already
    /// runs. A worker that ended by itself (state Lost / Error) keeps it until then: a new start() makes a new
    /// worker.
    pub fn start(
        &mut self,
        sink: impl FnMut(&[u8], &BankMeta) + Send + 'static,
    ) -> Result<(), Error> {
        let user = Box::into_raw(Box::new(Box::new(sink) as Sink)) as *mut c_void;
        // (the shim owns user from here on, failure or not, and frees it with free_sink)
        call(|e, n| unsafe {
            ffi::wsdr_rx_start(self.raw.as_ptr(), on_bank, user, free_sink, e, n)
        })
    }

    /// Stops the stream, joins the worker and drops the sink.
    pub fn stop(&mut self) -> Result<(), Error> {
        call(|e, n| unsafe { ffi::wsdr_rx_stop(self.raw.as_ptr(), e, n) })
    }

    /// New settings; they take effect between stream runs (a gain change alone on an 8812BU while it runs).
    pub fn set(&self, s: &RxSettings) -> Result<(), Error> {
        call(|e, n| unsafe { ffi::wsdr_rx_set(self.raw.as_ptr(), s, e, n) })
    }

    pub fn settings(&self) -> Result<RxSettings, Error> {
        let mut s = RxSettings::default();
        call(|e, n| unsafe { ffi::wsdr_rx_settings(self.raw.as_ptr(), &mut s, e, n) })?;
        Ok(s)
    }

    /// The settings as the hardware takes them (rate and gain clamped to this adapter's caps). Arithmetic on a
    /// copy with the caps open() found (no lock, no allocation): it cannot fail.
    pub fn normalized(&self, s: &RxSettings) -> RxSettings {
        let mut o = *s;
        unsafe { ffi::wsdr_rx_normalized(self.raw.as_ptr(), s, &mut o) };
        o
    }

    pub fn status(&self) -> Result<RxStatus, Error> {
        let mut s = ffi::Status::default();
        let mut error = [0 as c_char; ERR_LEN];
        let mut fault = [0 as c_char; ERR_LEN];
        call(|e, n| unsafe {
            ffi::wsdr_rx_status(
                self.raw.as_ptr(),
                &mut s,
                error.as_mut_ptr(),
                error.len(),
                fault.as_mut_ptr(),
                fault.len(),
                e,
                n,
            )
        })?;
        // (shim.cpp asserts these values of wsdr::RxState and wsdr::RxGaveUp)
        let state = match s.state {
            0 => RxState::Closed,
            1 => RxState::Opening,
            2 => RxState::Starting,
            3 => RxState::Streaming,
            4 => RxState::Lost,
            5 => RxState::Error,
            v => return Err(Error::new(format!("unknown RxState {v} from the shim"))),
        };
        let gave_up = match s.gave_up {
            0 => RxGaveUp::No,
            1 => RxGaveUp::Wedged,
            2 => RxGaveUp::StreamFailing,
            v => return Err(Error::new(format!("unknown RxGaveUp {v} from the shim"))),
        };
        Ok(RxStatus {
            state,
            gave_up,
            banks: s.banks,
            restarts: s.restarts,
            channel: s.channel,
            width: s.width,
            centre_hz: s.centre_hz,
            fs: s.fs,
            error: c_str(&error),
            last_fault: c_str(&fault),
            gen: s.gen,
            cfg: s.cfg,
            running: s.running,
            settling: s.settling,
            gapped: s.gapped,
            start_retries: s.start_retries,
            reopens: s.reopens,
            gain_retries: s.gain_retries,
            step: s.step,
            pass: s.pass,
            start_late_skips: s.start_late_skips,
            mid_drops: s.mid_drops,
            unwedged: s.unwedged,
            stale: s.stale,
            polls: s.polls,
            submit_ns: s.submit_ns,
            pass_ns: s.pass_ns,
        })
    }

    /// Steps the hardware through these centres (Hz), one run of `dwell_s` each, wrapping around, with `gap_s`
    /// idle between steps. An empty list stops the sweep.
    pub fn sweep(&self, centres: &[f64], dwell_s: f64, gap_s: f64) -> Result<(), Error> {
        call(|e, n| unsafe {
            ffi::wsdr_rx_sweep(
                self.raw.as_ptr(),
                centres.as_ptr(),
                centres.len(),
                dwell_s,
                gap_s,
                e,
                n,
            )
        })
    }

    pub fn sweeping(&self) -> Result<bool, Error> {
        let mut out = false;
        call(|e, n| unsafe { ffi::wsdr_rx_sweeping(self.raw.as_ptr(), &mut out, e, n) })?;
        Ok(out)
    }

    // ---- receiver.h's pure helpers ----

    /// The rate_sels the chip has: 0 (80 MS/s, gapped only) to 5 (2.5 MS/s).
    pub const RATE_SELS: std::ops::RangeInclusive<i32> = 0..=5;

    /// Sample rate of a rate_sel: 80 MHz >> rate_sel. None outside `RATE_SELS` (receiver.h shifts by it, and a shift
    /// out of range is undefined behaviour in C++).
    pub fn rate_of(rate_sel: i32) -> Option<f64> {
        Self::RATE_SELS
            .contains(&rate_sel)
            .then(|| unsafe { ffi::wsdr_rate_of(rate_sel) })
    }
    /// The channel width (MHz) these settings put the chip at.
    pub fn width_of(s: &RxSettings, cu: bool) -> i32 {
        unsafe { ffi::wsdr_width_of(s, cu) }
    }
    /// The hardware centre (Hz); freq - centre_for is BankMeta::shift_hz.
    pub fn centre_for(s: &RxSettings, cu: bool) -> f64 {
        unsafe { ffi::wsdr_centre_for(s, cu) }
    }
    /// freq lies inside the captured band, centre_for ± fs/2.
    pub fn in_reach(s: &RxSettings, cu: bool) -> bool {
        Self::RATE_SELS.contains(&s.rate_sel) && unsafe { ffi::wsdr_in_reach(s, cu) }
    }
    /// The band is the channel's whole width.
    pub fn full_width(s: &RxSettings, cu: bool) -> bool {
        Self::RATE_SELS.contains(&s.rate_sel) && unsafe { ffi::wsdr_full_width(s, cu) }
    }
    /// The RF's centre channel (5 MHz grid) for a requested centre (Hz) at a width (MHz).
    pub fn channel_for(freq: f64, width: i32) -> i32 {
        unsafe { ffi::wsdr_channel_for(freq, width) }
    }
    /// A channel's centre (Hz).
    pub fn centre_of(channel: i32) -> f64 {
        unsafe { ffi::wsdr_centre_of(channel) }
    }
    pub fn igi_for(db: f64, cu: bool) -> i32 {
        unsafe { ffi::wsdr_igi_for(db, cu) }
    }
    pub fn gain_step(cu: bool) -> f64 {
        unsafe { ffi::wsdr_gain_step(cu) }
    }
    /// The gain (dB) an IGI gives.
    pub fn gain_of(igi: i32, cu: bool) -> f64 {
        unsafe { ffi::wsdr_gain_of(igi, cu) }
    }
    pub fn gain_max(cu: bool) -> f64 {
        unsafe { ffi::wsdr_gain_max(cu) }
    }
}

impl Drop for Receiver {
    /// Stops the stream, releases the adapter, frees the sink.
    fn drop(&mut self) {
        unsafe { ffi::wsdr_rx_free(self.raw.as_ptr()) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;

    #[test]
    fn helpers_match_receiver_h() {
        assert_eq!(Receiver::rate_of(1), Some(40e6));
        assert_eq!(Receiver::rate_of(5), Some(2.5e6));
        // out of range: never shifted by in C++ (undefined behaviour there)
        assert_eq!(Receiver::rate_of(-1), None);
        assert_eq!(Receiver::rate_of(40), None);
        let wild = RxSettings {
            rate_sel: 40,
            ..Default::default()
        };
        assert!(!Receiver::in_reach(&wild, false) && !Receiver::full_width(&wild, false));
        assert_eq!(Receiver::gain_step(false), 0.95);
        assert_eq!(Receiver::gain_of(0x50, true), 0.0);
        assert!((Receiver::gain_max(false) - 52.0 * 0.95).abs() < 1e-9);
        assert_eq!(Receiver::igi_for(0.0, false), 0x50);
        // 5 GHz channels: 5000 + 5 * ch MHz
        assert_eq!(Receiver::channel_for(5769e6, 40), 154);
        assert_eq!(Receiver::centre_of(154), 5770e6);
        let s = RxSettings {
            freq: 5769e6,
            rate_sel: 1,
            ..Default::default()
        };
        assert_eq!(Receiver::width_of(&s, false), 40);
        assert_eq!(Receiver::centre_for(&s, false), 5770e6);
        assert!(Receiver::in_reach(&s, false));
        assert!(Receiver::full_width(&s, false));
    }

    // No adapter: these use a wsdr::Receiver that was never opened.

    #[test]
    fn stop_without_start_is_fine() {
        let mut rx = Receiver::new().unwrap();
        rx.stop().unwrap();
        rx.stop().unwrap();
        let st = rx.status().unwrap();
        assert_eq!(st.state, RxState::Closed);
        assert!(!st.running);
        assert!(!rx.sweeping().unwrap());
    }

    #[test]
    fn a_failed_start_drops_the_sink() {
        let mut rx = Receiver::new().unwrap();
        let (tx, got) = mpsc::channel::<u64>();
        // wsdr::Receiver::start throws before open(): the error comes back, and the sink (holding tx) is gone
        let e = rx
            .start(move |_, m| {
                let _ = tx.send(m.seq);
            })
            .unwrap_err();
        assert!(e.to_string().contains("before open"), "{e}");
        assert_eq!(got.recv(), Err(mpsc::RecvError));
    }

    #[test]
    fn settings_round_trip_through_the_shim() {
        let rx = Receiver::new().unwrap();
        // before open() the receiver has its default settings, as receiver.h's RxSettings{} (same layout both ways)
        assert_eq!(rx.settings().unwrap(), RxSettings::default());
    }
}
