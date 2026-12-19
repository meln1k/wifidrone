//! analog_replay: the analog decoder over a .cs16 recording (int16 I, Q), as fpvDROID's kp_replay decodes one:
//! blocks of 65536 samples, demod then decode.
//!
//!   analog_replay REC.cs16 --offset HZ [--fs HZ] [--start S] [--seconds S] [--frames] [--woven] [--comb] [--smooth]
//!                   [--no-levels] [--no-flywheel] [--no-hold] [--no-coast] [--no-filter] [--filter-in]
//!                   [--no-filter-colour] [--ntsc | --pal]
//!
//! --dump: the discriminator's output to stdout instead (f32), for comparing the front end with the C++'s.
//! --frames: every frame to stdout as RGBX (720 x 484 NTSC, 720 x 576 PAL); the status to stderr once a second.
use analog::{as_bytes, Cf, DecoderOpts, FrontEnd, PictureOpts};
use std::io::{Read, Seek, SeekFrom, Write};

fn main() {
    let mut args = std::env::args().skip(1);
    let mut file = None;
    let (mut offset, mut fs, mut start, mut seconds) = (None, 40e6, 0.0, 0.0);
    let mut frames = false;
    let mut dump = false;
    let mut o = DecoderOpts::default();
    let mut p = PictureOpts::default();
    while let Some(k) = args.next() {
        let mut v = || -> f64 { args.next().and_then(|s| s.parse().ok()).expect("a number") };
        match k.as_str() {
            "--offset" => offset = Some(v()),
            "--fs" => fs = v(),
            "--start" => start = v(),
            "--seconds" => seconds = v(),
            "--frames" => frames = true,
            "--dump" => dump = true,
            "--woven" => o.fields = false,
            "--comb" => p.comb = true,
            "--smooth" => p.smooth_lines = true,
            "--no-levels" => o.follow_levels = false,
            "--no-flywheel" => o.flywheel = false,
            "--no-hold" => o.hold = false,
            "--no-coast" => o.coast = false,
            "--no-filter" => o.channel_filter = false,
            "--filter-in" => o.channel_filter_in = true,
            "--no-filter-colour" => o.filter_colour = false,
            "--ntsc" => o.std_force = 1,
            "--pal" => o.std_force = 2,
            _ if !k.starts_with('-') && file.is_none() => file = Some(k),
            _ => {
                eprintln!("analog_replay: unknown {k}");
                std::process::exit(2)
            }
        }
    }
    let file = file.expect("analog_replay REC.cs16 --offset HZ");
    let offset = offset.expect("--offset HZ: the carrier from the recording's centre");
    let mut f = std::fs::File::open(&file).expect("the recording");
    f.seek(SeekFrom::Start((start * fs) as u64 * 4)).unwrap();
    let total = if seconds > 0.0 {
        (seconds * fs) as usize
    } else {
        usize::MAX
    };
    let mut out = std::io::BufWriter::new(std::io::stdout());
    let sink = Box::new(move |fr: &analog::Frame| {
        if frames {
            out.write_all(as_bytes(fr.data)).unwrap();
        }
    });
    let mut fe = FrontEnd::new(fs, offset, sink, o, p);
    let mut raw = vec![0u8; 65536 * 4];
    let mut x = vec![Cf::default(); 65536];
    let (mut done, mut next_report) = (0usize, fs as usize);
    let t0 = std::time::Instant::now();
    let (mut dbuf, mut t_demod, mut t_decode) = (Vec::new(), 0f64, 0f64);
    while done < total {
        let want = (total - done).min(65536);
        let mut got = 0;
        while got < want * 4 {
            match f.read(&mut raw[got..want * 4]).unwrap() {
                0 => break,
                n => got += n,
            }
        }
        let n = got / 4;
        if n == 0 {
            break;
        }
        for i in 0..n {
            let re = i16::from_le_bytes([raw[4 * i], raw[4 * i + 1]]);
            let im = i16::from_le_bytes([raw[4 * i + 2], raw[4 * i + 3]]);
            x[i] = Cf::new(re as f32 / 16.0, im as f32 / 16.0);
        }
        if dump {
            let mut d = Vec::new();
            fe.demod.demod(&x[..n], &mut d);
            let b: Vec<u8> = d.iter().flat_map(|v| v.to_le_bytes()).collect();
            std::io::stdout().write_all(&b).unwrap();
            fe.decode.decode(&d, 0.0);
            for e in fe.decode.events() {
                eprintln!("{e}");
            }
        } else {
            let ta = std::time::Instant::now();
            fe.demod.demod(&x[..n], &mut dbuf);
            let tb = std::time::Instant::now();
            fe.decode.decode(&dbuf, 0.0);
            for e in fe.decode.events() {
                eprintln!("{e}");
            }
            t_demod += (tb - ta).as_secs_f64();
            t_decode += tb.elapsed().as_secs_f64();
        }
        done += n;
        if done >= next_report {
            next_report += fs as usize;
            let s = fe.stats();
            eprintln!(
                "t={:5.1}s {} {} lock(recent) {:.2} lines {}/{} fields {} frames {} acq {} lost {} tip {:.2} blank {:.2} \
                 sync snr {:.1} filter {:.0} MHz colour {}",
                done as f64 / fs,
                if s.acquiring { "ACQ " } else { "LOCK" },
                s.std_name,
                s.lock_recent,
                s.lines_locked,
                s.lines,
                s.fields,
                s.frames,
                s.acquisitions,
                s.losses,
                s.tip,
                s.blank,
                s.sync_snr,
                s.filter_mhz,
                if s.colour { "on" } else { "off" }
            );
        }
    }
    let s = fe.stats();
    eprintln!(
        "done: {:.2} s of IQ in {:.2} s, frames {}, lines {}/{}",
        done as f64 / fs,
        t0.elapsed().as_secs_f64(),
        s.frames,
        s.lines_locked,
        s.lines
    );
    let secs = done as f64 / fs;
    eprintln!(
        "cpu per second of IQ: demod {:.0} ms, decode {:.0} ms",
        t_demod / secs * 1e3,
        t_decode / secs * 1e3
    );
}
