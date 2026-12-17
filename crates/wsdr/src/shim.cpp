// SPDX-License-Identifier: GPL-2.0-only
// A C ABI over wifi-sdr's wsdr::Receiver (receiver.h) and its USB mode switch (usbmode.h), for the Rust bindings
// (src/ffi.rs). The structs here are mirrored there with #[repr(C)]: both sides assert the same sizes and offsets
// (LAYOUT below, layout! in ffi.rs), and the enum values the Rust side decodes are asserted here.
//
// No C++ exception leaves this file. The entry points that can fail catch them and return a code (WSDR_E_*) with
// the message copied into the caller's buffer; the ones that cannot (pure arithmetic) are noexcept, so a throw
// there would end the process in C++ rather than unwind into Rust.
#include <libusb.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "receiver.h"
#include "session.h"
#include "usbmode.h"

namespace {

enum : int32_t {
  WSDR_OK = 0,
  WSDR_E_NOT_FOUND = 1,
  WSDR_E_PERMISSION = 2,
  WSDR_E_BUSY = 3,
  WSDR_E_OTHER = 4,
};

void put(char *buf, size_t len, const std::string &s) {
  if (!buf || len == 0)
    return;
  const size_t n = s.size() < len - 1 ? s.size() : len - 1;
  std::memcpy(buf, s.data(), n);
  buf[n] = 0;
}

// Runs f, turning any exception into a code and its message.
template <typename F> int32_t guarded(char *err, size_t err_len, F &&f) {
  try {
    f();
    return WSDR_OK;
  } catch (const wsdr::OpenError &e) {
    put(err, err_len, e.what());
    switch (e.kind) {
    case wsdr::OpenError::NotFound: return WSDR_E_NOT_FOUND;
    case wsdr::OpenError::Permission: return WSDR_E_PERMISSION;
    case wsdr::OpenError::Busy: return WSDR_E_BUSY;
    case wsdr::OpenError::Other: return WSDR_E_OTHER;
    }
    return WSDR_E_OTHER;
  } catch (const std::exception &e) {
    put(err, err_len, e.what());
    return WSDR_E_OTHER;
  } catch (...) {
    put(err, err_len, "unknown C++ exception");
    return WSDR_E_OTHER;
  }
}

std::string port_path(libusb_device *d) {
  uint8_t p[8];
  const int n = libusb_get_port_numbers(d, p, sizeof p);
  std::string s;
  for (int i = 0; i < n; i++)
    s += (i ? "." : "") + std::to_string(p[i]);
  return s;
}

} // namespace

extern "C" {

// = the Rust RxSettings (#[repr(C)], lib.rs)
struct wsdr_settings {
  double freq, centre;
  int32_t rate_sel;
  bool wide, agc;
  double gain_db;
  bool allow_gapped;
  int32_t depth;
};

struct wsdr_caps {
  uint16_t pid;
  bool cu, superspeed;
  char chip[64];
  int32_t min_rate_sel, gapped_min_rate_sel, paths;
  double gain_max, gain_step;
};

// = the Rust BankMeta (#[repr(C)], lib.rs)
struct wsdr_bank_meta {
  uint64_t seq;
  uint32_t gen, cfg;
  double fs, centre_hz, shift_hz;
  int32_t paths;
  bool cu, gapped;
  int32_t step;
  uint32_t pass;
  double gain_db, end_us;
};

struct wsdr_status {
  int32_t state;   // wsdr::RxState
  int32_t gave_up; // wsdr::RxGaveUp
  uint64_t banks, restarts;
  int32_t channel, width;
  double centre_hz, fs;
  uint32_t gen, cfg;
  bool running, settling, gapped;
  uint32_t start_retries;
  uint64_t reopens;
  uint32_t gain_retries;
  int32_t step;
  uint32_t pass;
  uint64_t start_late_skips, mid_drops, unwedged, stale, polls, submit_ns, pass_ns;
};

struct wsdr_adapter {
  uint16_t vid, pid, rtl_pid;
  uint8_t bus;
  int32_t speed; // libusb_speed
  char port[32];
};

} // extern "C"

// ---- layouts: the same numbers as layout! in ffi.rs ----
#define LAYOUT_SIZE(T, n) static_assert(sizeof(T) == (n), "size of " #T " (ffi.rs has the same)")
#define AT(T, f, n) static_assert(offsetof(T, f) == (n), "offset of " #T "::" #f " (ffi.rs has the same)")
LAYOUT_SIZE(wsdr_settings, 40);
AT(wsdr_settings, freq, 0); AT(wsdr_settings, centre, 8); AT(wsdr_settings, rate_sel, 16);
AT(wsdr_settings, wide, 20); AT(wsdr_settings, agc, 21); AT(wsdr_settings, gain_db, 24);
AT(wsdr_settings, allow_gapped, 32); AT(wsdr_settings, depth, 36);
LAYOUT_SIZE(wsdr_bank_meta, 72);
AT(wsdr_bank_meta, seq, 0); AT(wsdr_bank_meta, gen, 8); AT(wsdr_bank_meta, cfg, 12); AT(wsdr_bank_meta, fs, 16);
AT(wsdr_bank_meta, centre_hz, 24); AT(wsdr_bank_meta, shift_hz, 32); AT(wsdr_bank_meta, paths, 40);
AT(wsdr_bank_meta, cu, 44); AT(wsdr_bank_meta, gapped, 45); AT(wsdr_bank_meta, step, 48);
AT(wsdr_bank_meta, pass, 52); AT(wsdr_bank_meta, gain_db, 56); AT(wsdr_bank_meta, end_us, 64);
LAYOUT_SIZE(wsdr_caps, 96);
AT(wsdr_caps, pid, 0); AT(wsdr_caps, cu, 2); AT(wsdr_caps, superspeed, 3); AT(wsdr_caps, chip, 4);
AT(wsdr_caps, min_rate_sel, 68); AT(wsdr_caps, gapped_min_rate_sel, 72); AT(wsdr_caps, paths, 76);
AT(wsdr_caps, gain_max, 80); AT(wsdr_caps, gain_step, 88);
LAYOUT_SIZE(wsdr_status, 144);
AT(wsdr_status, state, 0); AT(wsdr_status, gave_up, 4); AT(wsdr_status, banks, 8); AT(wsdr_status, restarts, 16);
AT(wsdr_status, channel, 24); AT(wsdr_status, width, 28); AT(wsdr_status, centre_hz, 32); AT(wsdr_status, fs, 40);
AT(wsdr_status, gen, 48); AT(wsdr_status, cfg, 52); AT(wsdr_status, running, 56); AT(wsdr_status, settling, 57);
AT(wsdr_status, gapped, 58); AT(wsdr_status, start_retries, 60); AT(wsdr_status, reopens, 64);
AT(wsdr_status, gain_retries, 72); AT(wsdr_status, step, 76); AT(wsdr_status, pass, 80);
AT(wsdr_status, start_late_skips, 88); AT(wsdr_status, mid_drops, 96); AT(wsdr_status, unwedged, 104);
AT(wsdr_status, stale, 112); AT(wsdr_status, polls, 120); AT(wsdr_status, submit_ns, 128);
AT(wsdr_status, pass_ns, 136);
LAYOUT_SIZE(wsdr_adapter, 44);
AT(wsdr_adapter, vid, 0); AT(wsdr_adapter, pid, 2); AT(wsdr_adapter, rtl_pid, 4); AT(wsdr_adapter, bus, 6);
AT(wsdr_adapter, speed, 8); AT(wsdr_adapter, port, 12);
#undef LAYOUT_SIZE
#undef AT

// wifi-sdr's own structs that wsdr_settings / wsdr_bank_meta copy field by field: a field added upstream (a pin
// bump) changes their size and stops the build here, where the copies below must learn it
static_assert(sizeof(wsdr::RxSettings) == 40, "wsdr::RxSettings changed: update wsdr_settings and RxSettings");
static_assert(sizeof(wsdr::BankMeta) == 72, "wsdr::BankMeta changed: update wsdr_bank_meta and BankMeta");

// ---- the enum values the Rust side decodes (lib.rs, usb.rs) ----
static_assert(int(wsdr::RxState::Closed) == 0 && int(wsdr::RxState::Opening) == 1 &&
              int(wsdr::RxState::Starting) == 2 && int(wsdr::RxState::Streaming) == 3 &&
              int(wsdr::RxState::Lost) == 4 && int(wsdr::RxState::Error) == 5);
static_assert(int(wsdr::RxGaveUp::No) == 0 && int(wsdr::RxGaveUp::Wedged) == 1 &&
              int(wsdr::RxGaveUp::StreamFailing) == 2);
static_assert(int(wsdr::Usb3Switch::NotNeeded) == 0 && int(wsdr::Usb3Switch::Unsupported) == 1 &&
              int(wsdr::Usb3Switch::AlreadyTried) == 2 && int(wsdr::Usb3Switch::Requested) == 3 &&
              int(wsdr::Usb3Switch::Failed) == 4);
static_assert(LIBUSB_SPEED_UNKNOWN == 0 && LIBUSB_SPEED_LOW == 1 && LIBUSB_SPEED_FULL == 2 &&
              LIBUSB_SPEED_HIGH == 3 && LIBUSB_SPEED_SUPER == 4);

extern "C" {

typedef void (*wsdr_bank_fn)(void *user, const uint8_t *bank, size_t bytes, const wsdr_bank_meta *meta);
typedef void (*wsdr_free_fn)(void *user);

struct wsdr_rx {
  // The bank sink's owner. Declared before rx, so destroyed after it: ~Receiver joins the stream thread first.
  // wsdr::Receiver keeps the sink it was started with until the next start (stop() only joins the worker), so the
  // closure would outlive stop(); this one is released by wsdr_rx_stop. The lambda the Receiver holds has only
  // the raw pointer, and is never called again once stop() has joined the worker.
  std::shared_ptr<void> sink;
  wsdr::Receiver rx;
  explicit wsdr_rx(Logger_t log) : rx(std::move(log)) {}
};

static wsdr::RxSettings to_cpp(const wsdr_settings &c) {
  wsdr::RxSettings s;
  s.freq = c.freq;
  s.centre = c.centre;
  s.rate_sel = c.rate_sel;
  s.wide = c.wide;
  s.agc = c.agc;
  s.gain_db = c.gain_db;
  s.allow_gapped = c.allow_gapped;
  s.depth = c.depth;
  return s;
}

static wsdr_settings to_c(const wsdr::RxSettings &s) {
  return wsdr_settings{s.freq, s.centre, s.rate_sel, s.wide, s.agc, s.gain_db, s.allow_gapped, s.depth};
}

// log_level: devourer's Logger::Level (0 trace .. 5 silent). Its JSON event stream goes to stderr, not stdout.
wsdr_rx *wsdr_rx_new(int32_t log_level) {
  try {
    auto log = std::make_shared<Logger>();
    log->set_level(static_cast<Logger::Level>(log_level < 0 ? 0 : log_level > 5 ? 5 : log_level));
    log->events().configure(stderr);
    return new wsdr_rx(std::move(log));
  } catch (...) {
    return nullptr;
  }
}

// ~Receiver stops the worker and releases the adapter; then the sink is freed
void wsdr_rx_free(wsdr_rx *r) { delete r; }

int32_t wsdr_rx_open(wsdr_rx *r, uint16_t pid, const wsdr_settings *s, int32_t bus, const char *port, char *err,
                     size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.open(pid, to_cpp(*s), bus, port ? port : ""); });
}

int32_t wsdr_rx_caps(const wsdr_rx *r, wsdr_caps *out, char *err, size_t err_len) {
  return guarded(err, err_len, [&] {
    const wsdr::RxCaps c = r->rx.caps();
    *out = wsdr_caps{};
    out->pid = c.pid;
    out->cu = c.cu;
    out->superspeed = c.superspeed;
    put(out->chip, sizeof out->chip, c.chip);
    out->min_rate_sel = c.min_rate_sel;
    out->gapped_min_rate_sel = c.gapped_min_rate_sel;
    out->paths = c.paths;
    out->gain_max = c.gain_max;
    out->gain_step = c.gain_step;
  });
}

// user is owned by the shim from here on, whatever the outcome: free_user(user) runs once nothing will call fn with
// it again: at once if the start fails or is a no-op (a worker runs), else at wsdr_rx_stop, at a later start that
// goes ahead, or at wsdr_rx_free.
int32_t wsdr_rx_start(wsdr_rx *r, wsdr_bank_fn fn, void *user, wsdr_free_fn free_user, char *err,
                      size_t err_len) {
  std::shared_ptr<void> owned;
  // (if this throws, the shared_ptr constructor has already called free_user(user))
  if (const int32_t rc = guarded(err, err_len, [&] { owned = std::shared_ptr<void>(user, free_user); }); rc)
    return rc;
  return guarded(err, err_len, [&] {
    // Receiver::start is a no-op while its worker runs, and keeps the old sink: so does this one. Only start()
    // makes a worker run, and the Rust side holds &mut for it, so the answer cannot change before the call.
    if (r->rx.status().running)
      return; // (owned frees user on the way out)
    r->rx.start([fn, user](const uint8_t *bank, size_t bytes, const wsdr::BankMeta &m) {
      const wsdr_bank_meta c{m.seq,   m.gen,    m.cfg,  m.fs,   m.centre_hz, m.shift_hz, m.paths,
                             m.cu,    m.gapped, m.step, m.pass, m.gain_db,   m.end_us};
      fn(user, bank, bytes, &c);
    });
    r->sink = std::move(owned); // the old sink (its worker joined inside start) is freed here
  });
}

int32_t wsdr_rx_stop(wsdr_rx *r, char *err, size_t err_len) {
  return guarded(err, err_len, [&] {
    r->rx.stop();    // joins the worker: the sink is not called after this
    r->sink.reset(); // so a sink holding a channel's sender disconnects it now
  });
}

int32_t wsdr_rx_set(wsdr_rx *r, const wsdr_settings *s, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.set(to_cpp(*s)); });
}

int32_t wsdr_rx_settings(const wsdr_rx *r, wsdr_settings *out, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { *out = to_c(r->rx.settings()); });
}

// Clamps to the caps open() found: arithmetic on a copy, no lock, no allocation.
void wsdr_rx_normalized(const wsdr_rx *r, const wsdr_settings *s, wsdr_settings *out) noexcept {
  *out = to_c(r->rx.normalized(to_cpp(*s)));
}

int32_t wsdr_rx_status(const wsdr_rx *r, wsdr_status *out, char *error, size_t error_len, char *last_fault,
                       size_t last_fault_len, char *err, size_t err_len) {
  return guarded(err, err_len, [&] {
    const wsdr::RxStatus s = r->rx.status();
    *out = wsdr_status{};
    out->state = static_cast<int32_t>(s.state);
    out->gave_up = static_cast<int32_t>(s.gave_up);
    out->banks = s.banks;
    out->restarts = s.restarts;
    out->channel = s.channel;
    out->width = s.width;
    out->centre_hz = s.centre_hz;
    out->fs = s.fs;
    out->gen = s.gen;
    out->cfg = s.cfg;
    out->running = s.running;
    out->settling = s.settling;
    out->gapped = s.gapped;
    out->start_retries = s.start_retries;
    out->reopens = s.reopens;
    out->gain_retries = s.gain_retries;
    out->step = s.step;
    out->pass = s.pass;
    out->start_late_skips = s.start_late_skips;
    out->mid_drops = s.mid_drops;
    out->unwedged = s.unwedged;
    out->stale = s.stale;
    out->polls = s.polls;
    out->submit_ns = s.submit_ns;
    out->pass_ns = s.pass_ns;
    put(error, error_len, s.error);
    put(last_fault, last_fault_len, s.last_fault);
  });
}

int32_t wsdr_rx_sweep(wsdr_rx *r, const double *centres, size_t n, double dwell_s, double gap_s, char *err,
                      size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.sweep(std::vector<double>(centres, centres + n), dwell_s, gap_s); });
}

int32_t wsdr_rx_sweeping(const wsdr_rx *r, bool *out, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { *out = r->rx.sweeping(); });
}

// ---- the static helpers: arithmetic only (noexcept). rate_of, in_reach and full_width shift by rate_sel: the Rust
// side checks it is in 0..=5 first (an out-of-range shift is undefined behaviour, which no try can catch) ----
double wsdr_rate_of(int32_t rate_sel) noexcept { return wsdr::Receiver::rate_of(rate_sel); }
int32_t wsdr_width_of(const wsdr_settings *s, bool cu) noexcept { return wsdr::Receiver::width_of(to_cpp(*s), cu); }
double wsdr_centre_for(const wsdr_settings *s, bool cu) noexcept {
  return wsdr::Receiver::centre_for(to_cpp(*s), cu);
}
bool wsdr_in_reach(const wsdr_settings *s, bool cu) noexcept { return wsdr::Receiver::in_reach(to_cpp(*s), cu); }
bool wsdr_full_width(const wsdr_settings *s, bool cu) noexcept {
  return wsdr::Receiver::full_width(to_cpp(*s), cu);
}
int32_t wsdr_channel_for(double freq, int32_t width) noexcept { return wsdr::Receiver::channel_for(freq, width); }
double wsdr_centre_of(int32_t centre) noexcept { return wsdr::Receiver::centre_of(centre); }
int32_t wsdr_igi_for(double db, bool cu) noexcept { return wsdr::Receiver::igi_for(db, cu); }
double wsdr_gain_step(bool cu) noexcept { return wsdr::Receiver::gain_step(cu); }
double wsdr_gain_of(int32_t igi, bool cu) noexcept { return wsdr::Receiver::gain_of(igi, cu); }
double wsdr_gain_max(bool cu) noexcept { return wsdr::Receiver::gain_max(cu); }

// ---- the adapters on the bus, and the USB 2 <-> 3 switch ----

// Every supported adapter (its Realtek pid one of 8812BU / CU / EU, OEM aliases included: session.h's
// realtek_pid), up to max of them into out. Returns how many there are (which may be more than max), or -1 with
// the message in err. Needs no access to the devices themselves (the descriptors come from sysfs).
int32_t wsdr_list_adapters(wsdr_adapter *out, size_t max, char *err, size_t err_len) {
  int32_t found = 0;
  const int32_t rc = guarded(err, err_len, [&] {
    libusb_context *ctx = nullptr;
    if (const int e = libusb_init(&ctx); e != 0)
      throw std::runtime_error(std::string("libusb_init: ") + libusb_error_name(e));
    std::unique_ptr<libusb_context, void (*)(libusb_context *)> ctx_guard(ctx, libusb_exit);
    libusb_device **list = nullptr;
    const ssize_t n = libusb_get_device_list(ctx, &list);
    if (n < 0)
      throw std::runtime_error(std::string("libusb_get_device_list: ") + libusb_error_name(static_cast<int>(n)));
    std::unique_ptr<libusb_device *, void (*)(libusb_device **)> list_guard(
        list, [](libusb_device **l) { libusb_free_device_list(l, 1); });
    for (ssize_t i = 0; i < n; i++) {
      libusb_device_descriptor dd{};
      if (libusb_get_device_descriptor(list[i], &dd) != 0)
        continue;
      const uint16_t rtl = wsdr::realtek_pid(dd.idVendor, dd.idProduct);
      if (rtl != wsdr::kPid8812bu && !wsdr::jaguar3_pid(rtl))
        continue;
      if (static_cast<size_t>(found) < max) {
        wsdr_adapter &a = out[found];
        a = wsdr_adapter{};
        a.vid = dd.idVendor;
        a.pid = dd.idProduct;
        a.rtl_pid = rtl;
        a.bus = libusb_get_bus_number(list[i]);
        a.speed = libusb_get_device_speed(list[i]);
        put(a.port, sizeof a.port, port_path(list[i]));
      }
      found++;
    }
  });
  return rc == WSDR_OK ? found : -1;
}

// to: 3 or 2. Returns wsdr::Usb3Switch (Failed with the detail on an exception).
int32_t wsdr_request_usb_mode(uint16_t pid, int32_t bus, const char *port, int32_t to, bool force, char *detail,
                              size_t detail_len) {
  try {
    std::string d;
    const wsdr::Usb3Switch r = to == 3 ? wsdr::request_usb3(pid, bus, port ? port : "", &d, force)
                                       : wsdr::request_usb2(pid, bus, port ? port : "", &d);
    put(detail, detail_len, d);
    return static_cast<int32_t>(r);
  } catch (const std::exception &e) {
    put(detail, detail_len, e.what());
  } catch (...) {
    put(detail, detail_len, "unknown C++ exception");
  }
  return static_cast<int32_t>(wsdr::Usb3Switch::Failed);
}

} // extern "C"
