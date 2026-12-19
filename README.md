# hdzrx

A 5.8 GHz FPV video receiver for Linux, written in Rust. A cheap USB Wi-Fi adapter serves as the software radio. hdzrx
decodes both digital HDZero and analog (FM NTSC and PAL) video.

| | HDZero | Analog |
|---|---|---|
| Decoder | `crates/hdz`, byte-identical to fpvDROID's C++ in every mode | `crates/analog`, byte-identical to fpvDROID's C++ in every mode, on clean and weak signals |
| Modes | 720p60, 960×720p60, 540p90 and its crop, 1080p30, narrow-band 540p60 | NTSC and PAL, found by itself; colour, sync flywheel, line hold for weak signals |
| Live in the app | `hdzrx watch`, `scan`, `replay` | not yet: decode recordings with the `analog_replay` example |

Both decoders are Rust ports of [fpvDROID](https://github.com/Auburn/fpvDROID)'s C++. Its HDZero receiver started in
[kepyur](https://github.com/gilankpam/kepyur), which had it until v0.1.0. The adapter's RTL8812BU chip streams 40 MS/s
of raw samples through [wifi-sdr](https://github.com/gilankpam/wifi-sdr) and
[devourer](https://github.com/snokvist/devourer) (C/C++, built by Nix). Everything after that is Rust.

## What you need

- An RTL8812BU adapter: TP-Link Archer T4U v3 (`2357:0115`), T3U (`2357:012d`), T3U Plus (`2357:0138`), or one with
  Realtek's own ID (`0bda:b812`).
- **A USB 3 port.** 40 MS/s is 160 MB/s; at USB 2 the adapter tops out near 5 MS/s. hdzrx switches a cold-plugged
  adapter to USB 3 itself.
- Nix with flakes, on x86_64-linux or aarch64-linux.
- Two or more reasonably fast cores: the decoder runs on four to five threads.

## Setup

The adapter must be yours to open, and the kernel's `rtw88_8822bu` driver must leave it alone.

NixOS:

```nix
# flake inputs: hdzrx.url = "github:<you>/hdzrx";
imports = [ hdzrx.nixosModules.default ];
programs.hdzrx.enable = true;   # the package, the udev rule, and rtw88_8822bu blacklisted
```

Other distributions: copy `udev/70-hdzrx.rules` to `/etc/udev/rules.d/`, blacklist the driver
(`echo blacklist rtw88_8822bu | sudo tee /etc/modprobe.d/hdzrx.conf`), and replug the adapter.

## Use

### HDZero

```sh
nix run . -- channels                 # HDZero's channels
nix run . -- scan                     # which channels have an HDZero VTX on them
nix run . -- watch R1                 # watch Raceband 1 in a window (or a frequency: watch 5658)
nix run . -- watch R1 --record flight --record-seconds 20   # also save the raw samples
nix run . -- replay flight.cs16       # watch a recording again
```

Window keys: `F` full screen, `O` OSD on or off, `Esc` or `Q` quit.

Options for `watch` and `replay`:

- `--antennas combine|best|off` uses both antennas carrier by carrier (default), the better one at a time, or A alone.
- `--strips` shows each frame in strips as it is decoded, for lower latency.
- `--gain DB` sets a fixed gain. The default follows the signal's level.
- `--no-hide` shows badly received blocks as they came, instead of keeping the picture before.
- `--frames-out FILE` (or `-`) writes raw RGBX frames, for example to
  `ffplay -f rawvideo -pixel_format rgb0 -video_size 960x720 -framerate 60 -i -`. With `--no-window` this is a
  headless receiver.

The decoder finds the mode by itself, the narrow band's 540p60 included.

### Analog

The analog decoder runs on recordings for now; `hdzrx watch` does not tune analog channels yet. Record the channel
with `hdzrx watch CH --record NAME` (or with fpvDROID, kepyur or wifi-sdr), then decode it, giving the analog
carrier's offset from the recording's centre in Hz:

```sh
nix develop -c cargo run --release -p analog --example analog_replay -- NAME.cs16 --offset 0 --frames |
  ffplay -f rawvideo -pixel_format rgb0 -video_size 720x484 -framerate 60 -i -
```

The frames are 720×484 for NTSC and 720×576 for PAL, one per field. The decoder detects the standard; `--ntsc` or
`--pal` forces it. Its status line and events (lock, loss, standard) go to stderr.

## Development

```sh
nix develop                        # cargo, clippy, the built driver (WSDR_PREFIX), the window libraries
cargo test --release               # the decoders' tests: a synthetic HDZero transmitter, fpvDROID's analog cases
nix build .#reference              # fpvDROID's C++ hdz_replay, kp_replay and kp_gen, to compare against
./result/bin/kp_gen r1 --hdz --mhz 5658 --seconds 1   # a 1 s test recording, r1.cs16 + r1.json
cargo run --release -- replay r1.cs16 --fast
```

- `crates/hdz` is the decoder, with the synthetic transmitter behind the `tx` feature. Its output matches the C++
  decoder byte for byte on test recordings in every mode.
- `crates/analog` is the analog (FM NTSC / PAL) decoder, a port of fpvDROID's `native/dsp`. Its frames match the
  reference's `kp_replay` byte for byte (that build turns `-ffast-math` off), in every mode, on clean and weak
  signals: `cargo run --release -p analog --example analog_replay -- REC.cs16 --offset HZ --frames > out.rgbx`.
  Its tests are fpvDROID's own decoder and weak-signal cases, ported; `-- --nocapture` prints their numbers, which
  are the C++ suite's line for line.
- `crates/dsp` is what the two decoders share: the complex float and the four-float SSE vector.
- `crates/wsdr` is the safe bindings to wifi-sdr's `Receiver`, through a small C ABI shim.
- `crates/hdzrx` is the app: the threaded watch, auto gain, scan, recordings, and the window with the OSD.
- `patches/` holds fpvDROID's patches to wifi-sdr and devourer. The flake applies them.

## License

GPL-2.0-only, as wifi-sdr, kepyur and fpvDROID are. `assets/BTFL_000.bmp` is the HDZero goggles' Betaflight OSD
font, from [hdzero-goggle](https://github.com/hd-zero/hdzero-goggle) (MIT).
