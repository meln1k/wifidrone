// SPDX-License-Identifier: GPL-2.0-only
// A C ABI over wifi-sdr's wsdr::Receiver (receiver.h) and its USB mode switch (usbmode.h), for the Rust bindings
// in lib.rs. The structs here are mirrored there with #[repr(C)]; change both together.
//
// No C++ exception leaves this file: every entry point catches them and returns a code (WSDR_E_*) with the
// message copied into the caller's buffer. The Rust side catches its panics in the bank callback and in the
// sink's free function, so none unwinds into C++ either.
#include <libusb.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <new>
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

typedef void (*wsdr_bank_fn)(void *user, const uint8_t *bank, size_t bytes, const wsdr_bank_meta *meta);
typedef void (*wsdr_free_fn)(void *user);

struct wsdr_rx {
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

void wsdr_rx_free(wsdr_rx *r) {
  try {
    delete r; // ~Receiver stops the worker and releases the adapter
  } catch (...) {
  }
}

int32_t wsdr_rx_open(wsdr_rx *r, uint16_t pid, const wsdr_settings *s, int32_t bus, const char *port, char *err,
                     size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.open(pid, to_cpp(*s), bus, port ? port : ""); });
}

int32_t wsdr_rx_close(wsdr_rx *r, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.close(); });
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

// user is owned by the sink from here on, whatever the outcome: free_user(user) runs once the Receiver no longer
// needs it (replaced by a later start, the Receiver deleted, start a no-op because a worker runs, or a failure).
int32_t wsdr_rx_start(wsdr_rx *r, wsdr_bank_fn fn, void *user, wsdr_free_fn free_user, char *err,
                      size_t err_len) {
  std::shared_ptr<void> owned;
  // (if this throws, the shared_ptr constructor has already called free_user(user))
  if (const int32_t rc = guarded(err, err_len, [&] { owned = std::shared_ptr<void>(user, free_user); }); rc)
    return rc;
  return guarded(err, err_len, [&] {
    r->rx.start([fn, owned](const uint8_t *bank, size_t bytes, const wsdr::BankMeta &m) {
      const wsdr_bank_meta c{m.seq,   m.gen,    m.cfg,  m.fs,   m.centre_hz, m.shift_hz, m.paths,
                             m.cu,    m.gapped, m.step, m.pass, m.gain_db,   m.end_us};
      fn(owned.get(), bank, bytes, &c);
    });
  });
}

int32_t wsdr_rx_stop(wsdr_rx *r, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.stop(); });
}

int32_t wsdr_rx_set(wsdr_rx *r, const wsdr_settings *s, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { r->rx.set(to_cpp(*s)); });
}

int32_t wsdr_rx_settings(const wsdr_rx *r, wsdr_settings *out, char *err, size_t err_len) {
  return guarded(err, err_len, [&] { *out = to_c(r->rx.settings()); });
}

int32_t wsdr_rx_normalized(const wsdr_rx *r, const wsdr_settings *s, wsdr_settings *out, char *err,
                           size_t err_len) {
  return guarded(err, err_len, [&] { *out = to_c(r->rx.normalized(to_cpp(*s))); });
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

bool wsdr_rx_sweeping(const wsdr_rx *r) {
  try {
    return r->rx.sweeping();
  } catch (...) {
    return false;
  }
}

// ---- the static helpers. rate_of, in_reach and full_width shift by rate_sel: the Rust side checks it is in 0..=5
// first (an out-of-range shift is undefined behaviour, which no try can catch) ----
double wsdr_rate_of(int32_t rate_sel) { return wsdr::Receiver::rate_of(rate_sel); }
int32_t wsdr_width_of(const wsdr_settings *s, bool cu) { return wsdr::Receiver::width_of(to_cpp(*s), cu); }
double wsdr_centre_for(const wsdr_settings *s, bool cu) {
  try {
    return wsdr::Receiver::centre_for(to_cpp(*s), cu);
  } catch (...) {
    return 0;
  }
}
bool wsdr_in_reach(const wsdr_settings *s, bool cu) {
  try {
    return wsdr::Receiver::in_reach(to_cpp(*s), cu);
  } catch (...) {
    return false;
  }
}
bool wsdr_full_width(const wsdr_settings *s, bool cu) {
  try {
    return wsdr::Receiver::full_width(to_cpp(*s), cu);
  } catch (...) {
    return false;
  }
}
int32_t wsdr_channel_for(double freq, int32_t width) {
  try {
    return wsdr::Receiver::channel_for(freq, width);
  } catch (...) {
    return 0;
  }
}
double wsdr_centre_of(int32_t centre) {
  try {
    return wsdr::Receiver::centre_of(centre);
  } catch (...) {
    return 0;
  }
}
int32_t wsdr_igi_for(double db, bool cu) {
  try {
    return wsdr::Receiver::igi_for(db, cu);
  } catch (...) {
    return 0;
  }
}
double wsdr_gain_step(bool cu) { return wsdr::Receiver::gain_step(cu); }
double wsdr_gain_of(int32_t igi, bool cu) { return wsdr::Receiver::gain_of(igi, cu); }
double wsdr_gain_max(bool cu) { return wsdr::Receiver::gain_max(cu); }

// ---- the adapters on the bus, and the USB 2 <-> 3 switch ----

// Every supported adapter (its Realtek pid one of 8812BU / CU / EU, OEM aliases included), up to max of them into
// out. Returns how many there are (which may be more than max), or -1 if libusb cannot start. Needs no access to
// the devices themselves (the descriptors come from sysfs).
int32_t wsdr_list_adapters(wsdr_adapter *out, size_t max) {
  try {
    libusb_context *ctx = nullptr;
    if (libusb_init(&ctx) != 0)
      return -1;
    std::unique_ptr<libusb_context, void (*)(libusb_context *)> ctx_guard(ctx, libusb_exit);
    libusb_device **list = nullptr;
    const ssize_t n = libusb_get_device_list(ctx, &list);
    int32_t found = 0;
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
    if (list)
      libusb_free_device_list(list, 1);
    return found;
  } catch (...) {
    return -1;
  }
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
