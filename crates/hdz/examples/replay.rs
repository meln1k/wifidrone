//! replay: the HDZero decoder over a .cs16 recording (int16 I, Q at 40 MS/s), as fpvDROID's hdz_replay.
//!
//!   replay REC.cs16 [--offset HZ] [--b REC_b.cs16 [--select]] [--band 27|17] [--start S] [--seconds S] [--avg N]
//!                   [--chunk PAIRS] [--hide LEVELS] [--hide-colour LEVELS] [--snr DB] [--osd] [--frames | --bench]
//!
//! --frames: RGBX frames to stdout (the status to stderr); while no frame comes the last is repeated every frame
//! period of input. --bench: the recording loaded into memory, decoded three times, the best speed and the time per
//! stage. --snr adds white noise (its own generator: the noise is not the C++ tool's).
use hdz::{
    band_shown, AntennaPrep, AntennaSelect, Band, BandProbe, Cf, Decoder, DecoderOptions, Mode,
    Status,
};
use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};
use std::time::Instant;

struct Args {
    rec: String,
    b: Option<String>,
    offset: f64,
    start: f64,
    seconds: f64,
    snr: Option<f64>,
    avg: i32,
    band: Option<Band>,
    chunk: usize,
    frames: bool,
    bench: bool,
    osd: bool,
    select: bool,
    hide: f32,
    hide_colour: f32,
}

fn die(msg: &str) -> ! {
    eprintln!("replay: {msg}");
    std::process::exit(2)
}

fn print_status(s: &Status, speed: f64, to: &mut dyn Write) {
    writeln!(
        to,
        "frames {} locked {} carrier {:.0} Hz clock {:.1} ppm evm {:.1} dB dropped {} mode {} speed {:.1} x real time",
        s.frames, s.locked as i32, s.carrier_hz, s.clock_ppm, s.evm_db, s.dropped, s.mode.name, speed
    )
    .unwrap();
}

fn open_at(name: &str, start: f64) -> File {
    let mut f = File::open(name).unwrap_or_else(|_| die(&format!("cannot open {name}")));
    if start > 0.0 {
        f.seek(SeekFrom::Start((start * 40e6) as u64 * 4)).unwrap();
    }
    f
}

/// Up to `pairs` pairs into buf; returns the pairs read.
fn read_pairs(f: &mut File, buf: &mut [i16], pairs: usize) -> usize {
    let mut bytes = vec![0u8; pairs * 4];
    let mut got = 0;
    while got < bytes.len() {
        match f.read(&mut bytes[got..]) {
            Ok(0) => break,
            Ok(n) => got += n,
            Err(e) => die(&format!("read: {e}")),
        }
    }
    let n = got / 4;
    for (i, v) in buf[..2 * n].iter_mut().enumerate() {
        *v = i16::from_le_bytes([bytes[2 * i], bytes[2 * i + 1]]);
    }
    n
}

fn band_of_recording(a: &Args) -> Band {
    if let Some(b) = a.band {
        return b;
    }
    let mut f = open_at(&a.rec, a.start);
    let mut iq = vec![0i16; 2 * BandProbe::PAIRS];
    let got = read_pairs(&mut f, &mut iq, BandProbe::PAIRS);
    let shown =
        band_shown(got, |i| Cf::new(iq[2 * i] as f32, iq[2 * i + 1] as f32)).unwrap_or(Band::Wide);
    if shown == Band::Narrow {
        eprintln!("replay: the narrow band (17 MS/s)");
    }
    shown
}

/// A small Gaussian generator (xorshift + Box-Muller) for --snr.
struct Noise {
    s: u64,
    sd: f32,
}
impl Noise {
    fn uniform(&mut self) -> f64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        ((self.s >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn add(&mut self, x: &mut [i16], snr: f64) {
        let n = x.len() / 2;
        if self.sd < 0.0 {
            let (mut p, mut mi, mut mq) = (0f64, 0f64, 0f64);
            for i in 0..n {
                let (a, b) = (x[2 * i] as f64, x[2 * i + 1] as f64);
                mi += a;
                mq += b;
                p += a * a + b * b;
            }
            let nf = n as f64;
            p = p / nf - (mi / nf).powi(2) - (mq / nf).powi(2);
            self.sd = (p / 10f64.powf(snr / 10.0) * 40e6 / 23e6 / 2.0).sqrt() as f32;
        }
        for v in x.iter_mut() {
            let g = (-2.0 * self.uniform().ln()).sqrt()
                * (2.0 * std::f64::consts::PI * self.uniform()).cos();
            *v = (*v as f32 + self.sd * g as f32)
                .clamp(-32768.0, 32767.0)
                .round() as i16;
        }
    }
}

fn options(a: &Args, ants: i32) -> DecoderOptions {
    DecoderOptions {
        offset_hz: a.offset,
        avg_cycles: a.avg,
        antennas: ants,
        band: band_of_recording(a),
        hide: a.hide,
        hide_colour: a.hide_colour,
    }
}

fn replay(a: &Args) {
    let mut fa = open_at(&a.rec, a.start);
    let mut fb = a.b.as_ref().map(|b| open_at(b, a.start));
    if a.select && fb.is_none() {
        die("--select needs --b");
    }
    let ants = if fb.is_some() && !a.select { 2 } else { 1 };
    let mut dec = Decoder::new(options(a, ants));
    let mut sel = AntennaSelect::new();
    let mut prep = AntennaPrep::new();
    let (mut on_b, mut chunks) = (0u64, 0u64);
    let mut buf = vec![0i16; 2 * a.chunk];
    let mut buf_b = vec![0i16; if fb.is_some() { 2 * a.chunk } else { 0 }];
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::with_capacity(1 << 22, stdout.lock());
    let mut last: Vec<u8> = vec![];
    let mut last_mode: Option<&'static Mode> = None;
    let (mut pairs, mut last_at, mut repeats) = (0u64, 0u64, 0u64);
    let mut left = (a.seconds * 40e6).min(1e18) as u64;
    let mut wall = 0f64;
    let mut noise = [
        Noise {
            s: 0x9e37_79b9_7f4a_7c15,
            sd: -1.0,
        },
        Noise {
            s: 0xd1b5_4a32_d192_ed03,
            sd: -1.0,
        },
    ];
    while left > 0 {
        let mut got = read_pairs(&mut fa, &mut buf, left.min(a.chunk as u64) as usize);
        if got == 0 {
            break;
        }
        if let Some(snr) = a.snr {
            noise[0].add(&mut buf[..2 * got], snr);
        }
        if let Some(f) = fb.as_mut() {
            let got_b = read_pairs(f, &mut buf_b, got);
            if let Some(snr) = a.snr {
                noise[1].add(&mut buf_b[..2 * got_b], snr);
            }
            if got_b < got {
                eprintln!(
                    "replay: the B recording is shorter: stopped after {:.3} s",
                    (pairs + got_b as u64) as f64 / 40e6
                );
                left = got_b as u64;
                got = got_b;
                if got == 0 {
                    break;
                }
            }
            if a.select {
                let st = dec.status();
                sel.process(&mut buf, &mut buf_b, got, st.locked, st.ant_snr_db[0]);
                on_b += sel.active() as u64;
                chunks += 1;
            } else {
                prep.process(&mut buf_b, got);
            }
        }
        let b = if ants == 2 {
            Some(&buf_b[..2 * got])
        } else {
            None
        };
        let t0 = Instant::now();
        let frames = a.frames;
        let mut on_frame = |rgbx: &[u8], mode: &'static Mode| {
            if !frames {
                return;
            }
            last.clear();
            last.extend_from_slice(rgbx);
            out.write_all(rgbx)
                .unwrap_or_else(|_| die("cannot write frames"));
            last_mode = Some(mode);
            last_at = pairs;
            repeats = 0;
        };
        dec.push(&buf[..2 * got], got, &mut on_frame, b);
        wall += t0.elapsed().as_secs_f64();
        left -= got as u64;
        pairs += got as u64;
        // frame periods since the last real frame, less one for the frame that would have come next
        while let Some(m) = last_mode {
            if ((pairs - last_at) as f64 * m.fps()) < (repeats + 2) as f64 * 40e6 {
                break;
            }
            out.write_all(&last)
                .unwrap_or_else(|_| die("cannot write frames"));
            repeats += 1;
        }
    }
    out.flush().unwrap_or_else(|_| die("cannot write frames"));
    drop(out);
    let st = dec.status();
    let mut to: Box<dyn Write> = if a.frames {
        Box::new(std::io::stderr())
    } else {
        Box::new(std::io::stdout())
    };
    print_status(
        &st,
        if wall > 0.0 {
            pairs as f64 / 40e6 / wall
        } else {
            0.0
        },
        &mut *to,
    );
    if let Some(said) = hdz::undecoded_mode(dec.osd()) {
        if st.held > 0 {
            writeln!(to, "held {} of the {} frames: the VTX said it was in {} (status 0x{:02x}), which the decoder does not take", st.held, st.frames, said.name, said.code).unwrap();
        }
    }
    if a.osd {
        let o = dec.osd();
        write!(to, "link packets {} bad {} status", o.packets, o.bad).unwrap();
        if o.have_status {
            for v in o.status {
                write!(to, " {v:02x}").unwrap();
            }
        }
        writeln!(
            to,
            "{} osd {} x {}",
            if o.have_status { "" } else { " none" },
            o.cols,
            o.rows
        )
        .unwrap();
        for row in &o.cell[..o.rows as usize] {
            let line: String = row[..o.cols as usize]
                .iter()
                .map(|&c| {
                    if c == 0 {
                        ' '
                    } else if c > 32 && c < 127 {
                        c as u8 as char
                    } else {
                        '#'
                    }
                })
                .collect();
            writeln!(to, "|{line}|").unwrap();
        }
    }
    if a.select {
        eprintln!(
            "select: {} switches, {:.0} % of the time on B",
            sel.switches(),
            100.0 * on_b as f64 / chunks.max(1) as f64
        );
    }
}

fn bench(a: &Args) {
    let load = |name: &str| {
        let mut f = open_at(name, a.start);
        let most = (a.seconds * 40e6).min(1e18) as usize;
        let mut iq = vec![];
        let mut buf = vec![0i16; 2 * 65536];
        loop {
            let want = (most - iq.len() / 2).min(65536);
            if want == 0 {
                break;
            }
            let got = read_pairs(&mut f, &mut buf, want);
            if got == 0 {
                break;
            }
            iq.extend_from_slice(&buf[..2 * got]);
        }
        iq
    };
    let mut iq = load(&a.rec);
    let mut iq_b = vec![];
    if let Some(b) = &a.b {
        iq_b = load(b);
        let n = iq.len().min(iq_b.len());
        iq.truncate(n);
        iq_b.truncate(n);
        AntennaPrep::new().process(&mut iq_b, n / 2);
    }
    let pairs = iq.len() / 2;
    let ants = if a.b.is_some() { 2 } else { 1 };
    let mut best = f64::MAX;
    let (mut prof, mut st) = (hdz::Profile::default(), Status::default());
    for _ in 0..3 {
        let mut dec = Decoder::new(options(a, ants));
        let mut sink = 0u64;
        let mut on_frame = |rgbx: &[u8], _: &'static Mode| sink += rgbx[0] as u64;
        let t0 = Instant::now();
        let mut at = 0;
        while at < pairs {
            let n = a.chunk.min(pairs - at);
            let b = (ants == 2).then(|| &iq_b[2 * at..2 * (at + n)]);
            dec.push(&iq[2 * at..2 * (at + n)], n, &mut on_frame, b);
            at += n;
        }
        let wall = t0.elapsed().as_secs_f64();
        std::hint::black_box(sink);
        if wall < best {
            best = wall;
            prof = dec.profile();
            st = dec.status();
        }
    }
    print_status(&st, pairs as f64 / 40e6 / best, &mut std::io::stdout());
    let parts = [
        prof.resample,
        prof.sync_fft,
        prof.equalize,
        prof.blocks,
        prof.colour,
    ];
    let names = [
        "resample",
        "sync + FFT",
        "equalize + demap",
        "block decode",
        "colour",
    ];
    for (p, n) in parts.iter().zip(names) {
        println!("  {:<17} {:5.1} %  {:.3} s", n, 100.0 * p / best, p);
    }
    println!(
        "  {:<17} {:5.1} %",
        "other",
        100.0 * (best - parts.iter().sum::<f64>()) / best
    );
}

fn main() {
    let argv: Vec<String> = std::env::args().collect();
    if argv.len() < 2 || argv[1].starts_with('-') {
        die("usage: replay REC.cs16 [--b REC_b.cs16 [--select]] [--offset HZ] [--start S] [--seconds S] [--snr DB] [--avg N] [--chunk PAIRS] [--osd] [--frames | --bench] [--band 27|17] [--hide LEVELS] [--hide-colour LEVELS]");
    }
    let mut a = Args {
        rec: argv[1].clone(),
        b: None,
        offset: -1.98e6,
        start: 0.0,
        seconds: 1e30,
        snr: None,
        avg: 8,
        band: None,
        chunk: 65536,
        frames: false,
        bench: false,
        osd: false,
        select: false,
        hide: hdz::blocks::HIDE_LIMIT,
        hide_colour: hdz::blocks::HIDE_COLOUR,
    };
    let mut i = 2;
    let num = |i: usize| -> f64 {
        argv.get(i)
            .and_then(|s| s.parse().ok())
            .unwrap_or_else(|| die(&format!("{} wants a number", argv[i - 1])))
    };
    while i < argv.len() {
        match argv[i].as_str() {
            "--offset" => (a.offset, i) = (num(i + 1), i + 1),
            "--b" => (a.b, i) = (argv.get(i + 1).cloned(), i + 1),
            "--start" => (a.start, i) = (num(i + 1), i + 1),
            "--seconds" => (a.seconds, i) = (num(i + 1), i + 1),
            "--avg" => (a.avg, i) = (num(i + 1) as i32, i + 1),
            "--snr" => (a.snr, i) = (Some(num(i + 1)), i + 1),
            "--chunk" => (a.chunk, i) = ((num(i + 1) as usize).max(1), i + 1),
            "--hide" => (a.hide, i) = (num(i + 1).max(0.0) as f32, i + 1),
            "--hide-colour" => (a.hide_colour, i) = (num(i + 1).max(0.0) as f32, i + 1),
            "--band" => {
                a.band = Some(match num(i + 1) as i32 {
                    27 => Band::Wide,
                    17 => Band::Narrow,
                    _ => die("--band: 27 or 17"),
                });
                i += 1;
            }
            "--frames" => a.frames = true,
            "--bench" => a.bench = true,
            "--osd" => a.osd = true,
            "--select" => (a.select, a.chunk) = (true, 4096),
            other => die(&format!("unknown argument {other}")),
        }
        i += 1;
    }
    if a.bench {
        bench(&a)
    } else {
        replay(&a)
    }
}
