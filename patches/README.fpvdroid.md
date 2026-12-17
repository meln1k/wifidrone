# Patches to the submodules

Changes to `third_party/wifi-sdr` and its `external/devourer` that are not (yet) upstream. They come from
[Play RX](https://github.com/scerstt/PlayRX) (GPL-2.0, like fpvDROID), a Windows receiver built on kepyur, and
were regenerated against the submodule commits this repository pins. The wifi-sdr patch also carries
additions of fpvDROID's own (below), on top of Play RX's content, which is otherwise as Play RX has it.

| Patch | Applies in | What it carries |
|---|---|---|
| `wifi-sdr-0001-playrx-stream.patch` | `third_party/wifi-sdr` | `RxSettings::centre` (put the hardware centre beside the pilot, off the chip's DC point; `shift_hz` stays `freq - centre`); late or short banks in the first few of a run dropped instead of restarting the stream (behind a USB hub the first bank ships late every time); mid-run, an occasional late or overrun bank dropped instead of a restart (Play RX ends the run on a burst of them; here see "A framing fault costs its bank" below); `request_usb3(..., force)`; the `WSDR_FW_TABLE_OFLD` override, the firmware table offload on by default only on Windows. From [Uncle-Wade's Play RX fork](https://github.com/Uncle-Wade/PlayRX) (its `wifi-sdr-0006`): a bank with a trailer stamp more than 1 s from when it was due is dropped before it can be judged late, and counted apart (`StreamStats::bogus_stamps`) (twice on Windows, bank 8 of a run read 7 minutes late: 2^31 clock ticks, a stamp that is no time; it ended the run, and the receiver gave up); here in gapped mode too, so that its times never reach the picture's delay. **fpvDROID's additions** are listed below |
| `devourer-0001-playrx-usb.patch` | `third_party/wifi-sdr/external/devourer` | control reads retried with a back-off; a circuit breaker that fails every control transfer at once after 8 failures in a row (or one NO_DEVICE), instead of minutes of retries on a vanished adapter; on Windows only: synchronous EP0 writes and retried writes |

The `#ifdef _WIN32` parts are inert on Android, Linux and the web build.

The submodule follows wifi-sdr's `kepyur-base` branch (kepyur's own pin: wifi-sdr's main of 2026-12-01 and the
web bulk-IN reader). What fpvDROID relies on wifi-sdr itself for, beside the patch:

- **The gain changed while the stream runs** (`StreamCfg::live_igi`): the wanted byte is read from a table first,
  so that the write lands with it, then read back, one transfer per bank; a transfer the chip refuses is sent again
  (`RxStatus::gain_retries`, in the status and the log). Each bank says the gain it was taken at
  (`BankMeta::gain_db`, -1 while a change may be part-way through it).
- **The posted bulk-IN transfers** as a setting (`RxSettings::depth`: the radio asks for 768 for a watch at
  40 MS/s, and for what the `WSDR_URB_DEPTH` debug switch says), and a run that posts what the kernel's usbfs
  memory allows (64 at least) instead of failing when it runs short.
- **A start retry cycles RXDMA_EN** (wifi-sdr's FINDINGS, "The RX-DMA stall"). That stall is the C2H wedge below
  (the request left pending at 0x294, freed by the same REG_CR pulse), and the patch's check for it comes first: a
  run that waits in vain with the request pending ends there and is pulsed on its way out. So here the retry
  cycles RXDMA_EN only for a first packet missed with no request pending.
- **The adapter re-opened in place** after the 2nd and 4th stream fault in a row. Not on Android: an adapter opened
  from a granted fd cannot be re-opened by the receiver, and the app does that itself (FallbackPolicy).

## fpvDROID's additions to the wifi-sdr patch

Their comments are marked `fpvDROID:`. How each was found, and what it measured on the phones, is in
[c2h-wedge.md](c2h-wedge.md).

- **Dropped banks are reported while a run goes on**, in `RxStatus::mid_drops` and `RxStatus::start_late_skips`
  (through `StreamCfg::on_drop`), and `BankMeta::seq` steps over them. Without that nothing above the stream
  could tell that banks were missing: a run that keeps dropping one now and then never ends, so never returns
  its `StreamStats`.
- **The C2H wedge is freed without opening the adapter again.** On some USB 3 hosts the chip's C2H engine stops
  taking requests (wifi-sdr's FINDINGS §4). The onboard program (`src/fw/stream8822b.S`, `SEND`) switches the
  RX DMA enables off and on when a request has been pending for `StreamCfg::unwedge_us`: 100 us on Android at
  USB 3 once a run has ended wedged on this host, off elsewhere (`WSDR_WEDGE_US` sets it from the start, 0 for
  off). The stream puts the freed packet back together, drops only the bank of a packet that came cut short,
  and skips transfers that are none of its own. A run that ends wedged all the same is pulsed from the host on
  its way out (`unwedge()`), and the Receiver starts it once more.
- **That this host wedges is kept for the process** (`g_wedge_seen` in `receiver.cpp`). An app makes a new
  Receiver at every open of the adapter, and each used to find out for itself: one wedged run, ~0.3 s of stream,
  a second or so into every open. Now only the first open of a process pays it, and a Receiver made after it has
  the pulse armed from its first run. `WSDR_WEDGE_KEEP=0` makes each find out for itself again.
  `WSDR_GIVE_UP_S=N` (debug) ends a Receiver N seconds after its first bank as a wedge that would not come free
  ends it (`RxGaveUp::Wedged`), so that its owner opens the adapter again: the way to see a second open in one
  process without waiting for one.
- **A bank is late part by part:** when one of its four data packets started after the ADC came back to it, by
  the times the trailer now carries (`TrailerStamps`). Before, it was late when the whole bank ended after the
  ADC came back to its start, which dropped every bank of a host that sends a little slower.
- **The onboard program skips a bank that starts too late** to go out whole before the ADC is back at it (36 us
  late at 40 MS/s, ~225 us at 20 MS/s), and the next bank goes on time. The stream counts skipped banks as
  dropped (`StreamCfg::skip_late`; `WSDR_SKIP=0` turns it off).
- **A framing fault costs its bank, not the run.** The framing is a class of its own, `BankAssembler` in
  `stream88xx.h`: `Stream8822b::run` hands it each transfer, and `native/tests/stream_tests.cpp` feeds it the
  shapes a phone's stream came in, with no adapter. A bank is handed on by the same rule as before: four data
  packets with their descriptor, then a trailer with the bank's number, in time. What changed is what follows
  when that is not met:
  - a trailer at the end of a transfer, after K x 1024 bytes that ran on into it, still ends its bank (before,
    only K = 15360 at the last data packet);
  - a bank whose trailer does not come is dropped, and so is the next, which did not begin after a trailer; the
    stream is in step again from that one's trailer;
  - a trailer up to 64 banks ahead of the count is believed: the banks between went by unseen and are counted;
  - banks dropped close together no longer end the run (Play RX: more than 4, each within 64 banks of the one
    before). 50 ms of banks lost in a row, with none handed on between, does, and so does a stream that has
    handed on fewer than one bank in ten for 200 ms (banks the chip skipped are not counted in that; a bank
    dropped for a trailer stamp that is no time, Play RX's rule in the table above, is);
  - a data packet that is byte for byte the one before it is that packet sent again, and is skipped. Before it
    was taken for the next one: a bank with a packet too many ended the run, and one that had lost another
    packet as well was handed on with a quarter of it wrong;
  - a short bank's trailer with a number the count cannot place (a trailer that came twice reads as one) leaves
    the count a guess: the bank after it is not handed on, and its trailer puts the count right. Before, the
    count went on by one regardless, to a new start at the next whole bank.

  Each of the first three and the burst used to be a new start, a hole of ~97 ms at 40 MS/s. Still a new start:
  a trailer numbered zero, behind the count or further ahead, counts that run backwards, a packet that is none
  of the stream's where a data packet is due, more than 256 strays in one bank. Every bank lost is in
  `RxStatus::mid_drops` and a step of `BankMeta::seq`, as before.
- **At 40 MS/s a bank starts going out 4 us after the ADC has left it,** not 20 (`StreamCfg::guard_us`, set by
  the Receiver; `WSDR_GUARD_US` sets it instead, at every rate). While a bank is still going out after the ADC is
  back at its first byte, the ADC's samples there are lost, and the bank's first samples come out two banks
  later as what was there before. On an LG G7 that was 1.9 % of all samples, and 0.04 % with the 4 us; a Pixel
  8 Pro has none either way. Other rates keep the 20 us, and so does 40 MS/s gapped, where the capture is
  stopped while its bank goes out.
- **Banks that came with such samples are counted** in `RxStatus::stale` (the stream has always found them, by
  a descriptor of the revolution before left in the bank). The app's status line in the log has the count.
- **The stream's reader counts its passes through libusb** (`ReaderTally` in `bulkin88xx.h`, `BankInfo::polls`,
  `RxStatus::polls`), and with `WSDR_TIMES=1` (`StreamCfg::time_reader`) times its resubmits and those passes
  (`RxStatus::submit_ns`, `pass_ns`). With the stream thread's own count of its CPU and its sleeps they are the
  thread's account of itself in the app's status line: what the thread costs, and where it goes.
- **Why a receiver gave up** is in `RxStatus::gave_up` (`RxGaveUp::Wedged`: open the adapter again;
  `StreamFailing`: five failed starts in a row), so its owner need not read the error text.
  `RxStatus::unwedged` counts the wedges freed.
- **A restart leaves a shorter hole:** 10 ms between starts instead of 100, and a drain of 10 ms instead of 30.
- **Whether the link is SuperSpeed** comes from the descriptors when the kernel cannot say (older Android
  kernels).
- **When a bank's samples were taken:** `BankMeta::end_us` (from the user's Play RX fork) is each bank's shipping
  time on the adapter's own clock, from its last sample to its last packet. With the time the bank came in, that
  says when its samples were taken (the picture-delay readout).
- **The 8812BU's 20 MHz receive filter at 20 MS/s.** A 20 MS/s stream runs on a 40 MHz channel (at 20 MHz width
  the chip's packet detection freezes the capture), and its digital receive filter was left as devourer sets it,
  which is by the channel's width: the 40 MHz one. The 20 MS/s tap is every other sample of what that filter
  passes, so whatever lay 10 to 20 MHz from the centre folded into the stream. The Receiver now writes the BW20
  set wherever the rate does not carry the channel's whole width. Measured on air: [rate-20-filter.md](rate-20-filter.md).

## Applying

The build applies them: `native/CMakeLists.txt` and `web/CMakeLists.txt` include `native/cmake/patches.cmake`,
which applies each patch unless it is already in, and stops the configure if one neither applies nor is in (the
submodule pin moved without the patch). To build wifi-sdr some other way, run `scripts/apply-patches.sh` first:
it runs the same file as a script (`cmake -P native/cmake/patches.cmake`).
`.gitmodules` has `ignore = dirty` for wifi-sdr, so the patched working trees do not show in `git status`.

It works on the sources as plain directories too (no submodule metadata: an archive, or fpvDROID copied into
another repository), and on a copy of a checkout made without its top `.git` directory, whose submodules still
have a `.git` file that now leads nowhere. It checks after the fact that a line each patch adds is really in
the tree: the marker, at the end of `patches.cmake`. A patch that adds or removes that line needs its marker
changed with it.

## Regenerating one

After changing the patched code, or after moving a submodule pin and fixing whatever no longer applies:

    git -C third_party/wifi-sdr diff --ignore-submodules > patches/wifi-sdr-0001-playrx-stream.patch
    git -C third_party/wifi-sdr/external/devourer diff --ignore-submodules > patches/devourer-0001-playrx-usb.patch
