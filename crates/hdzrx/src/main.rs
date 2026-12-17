//! hdzrx: watch an HDZero VTX on Linux through an RTL8812BU USB adapter (or a recording of one).

mod channels;
mod display;
mod gain;
mod osd;
mod queue;
mod recording;
mod run;
mod watch;

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use clap::{Parser, Subcommand, ValueEnum};

#[derive(Parser)]
#[command(version, about = "HDZero video receiver for an RTL8812BU USB adapter")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Clone, Copy, PartialEq, Eq, ValueEnum, Debug)]
pub enum Antennas {
    /// antenna A alone
    Off,
    /// both antennas combined carrier by carrier (the cleanest picture, the most CPU)
    Combine,
    /// the better antenna at a time
    Best,
}

/// What every watch takes, from the air or from a recording.
#[derive(clap::Args, Clone, Debug)]
pub struct Picture {
    /// how the adapter's two antennas are used
    #[arg(long, value_enum, default_value_t = Antennas::Combine)]
    pub antennas: Antennas,
    /// show each frame in strips as it is decoded (lower latency)
    #[arg(long)]
    pub strips: bool,
    /// show blocks received badly as they came, instead of keeping the picture before for a frame or two
    #[arg(long)]
    pub no_hide: bool,
    /// no OSD over the picture (key O toggles it in the window)
    #[arg(long)]
    pub no_osd: bool,
    /// no window: status on stderr only (with --frames-out, a headless receiver)
    #[arg(long)]
    pub no_window: bool,
    /// write every finished frame as raw RGBX to this file ("-": stdout), e.g. for
    /// `ffplay -f rawvideo -pixel_format rgb0 -video_size 960x720 -framerate 60 -i -`
    #[arg(long)]
    pub frames_out: Option<PathBuf>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Watch an HDZero channel live
    Watch {
        /// HDZero channel (R1-R8, E1, F1, F2, F4, L1-L8) or frequency in MHz
        #[arg(value_parser = channels::parse)]
        channel: f64,
        /// receiver gain in dB; default: automatic, following the signal's level
        #[arg(long)]
        gain: Option<f64>,
        /// save the raw samples as PREFIX.cs16 (+ PREFIX_b.cs16) and PREFIX.json, for `hdzrx replay`
        #[arg(long, value_name = "PREFIX")]
        record: Option<PathBuf>,
        /// seconds to record (default: until the watch ends)
        #[arg(long, default_value_t = 0.0)]
        record_seconds: f64,
        /// pick one of several adapters by USB bus number
        #[arg(long)]
        bus: Option<i32>,
        /// ... and port path ("1" or "1.2")
        #[arg(long)]
        port: Option<String>,
        #[command(flatten)]
        picture: Picture,
    },
    /// Find the HDZero channels in use: a short try of each channel's signal
    Scan {
        #[arg(long)]
        bus: Option<i32>,
        #[arg(long)]
        port: Option<String>,
    },
    /// Watch a recording (.cs16 with its .json, as hdzrx, fpvDROID, kepyur or wifi-sdr write them)
    Replay {
        file: PathBuf,
        /// antenna B's recording (default: the .json's path_b)
        #[arg(long)]
        b: Option<PathBuf>,
        /// where the carrier is from the recording's centre, Hz (default: from the .json)
        #[arg(long, allow_hyphen_values = true)]
        offset: Option<f64>,
        /// the recording's sample rate (default: from the .json; the decoder needs 40 MS/s)
        #[arg(long)]
        fs: Option<f64>,
        /// as fast as the decoder goes, instead of in real time
        #[arg(long)]
        fast: bool,
        /// start again at the end
        #[arg(long = "loop")]
        repeat: bool,
        #[command(flatten)]
        picture: Picture,
    },
    /// List HDZero's channels
    Channels,
}

/// A mode's work, on the receiver's thread.
type Job = Box<dyn FnOnce(Arc<run::Out>) -> anyhow::Result<()> + Send>;

fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = stop.clone();
        ctrlc::set_handler(move || stop.store(true, Ordering::Relaxed))?;
    }
    let (picture, job): (Picture, Job) = match cli.cmd {
        Cmd::Channels => {
            for c in &channels::CHANNELS {
                println!("{:3} {:.0} MHz", c.name, c.hz / 1e6);
            }
            return Ok(());
        }
        Cmd::Scan { bus, port } => return run::scan(bus, port, stop),
        Cmd::Watch {
            channel,
            gain,
            record,
            record_seconds,
            bus,
            port,
            picture,
        } => {
            let o = run::LiveOpts {
                hz: channel,
                gain,
                record,
                record_seconds,
                bus,
                port,
                antennas: picture.antennas,
            };
            (picture, Box::new(move |out| run::live(o, out)))
        }
        Cmd::Replay {
            file,
            b,
            offset,
            fs,
            fast,
            repeat,
            picture,
        } => {
            let o = run::ReplayOpts {
                file,
                b,
                offset,
                fs,
                fast,
                repeat,
                antennas: picture.antennas,
            };
            (picture, Box::new(move |out| run::replay(o, out)))
        }
    };
    let screen = (!picture.no_window).then(display::Screen::new);
    let out = run::Out::new(&picture, screen.clone(), stop)?;
    let worker = {
        let out = out.clone();
        std::thread::Builder::new()
            .name("hdzrx".into())
            .spawn(move || {
                let r = job(out.clone());
                // the window stays on the last picture until it is closed, but not on a failure
                if let (Some(s), Err(_)) = (&out.screen, &r) {
                    s.close();
                }
                r
            })?
    };
    if let Some(screen) = screen {
        display::run(screen)?;
        out.stop.store(true, Ordering::Relaxed);
    }
    worker
        .join()
        .map_err(|_| anyhow::anyhow!("the receiver's thread panicked"))?
}
