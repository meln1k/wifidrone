//! Recordings of the raw samples, in the format fpvDROID, kepyur and wifi-sdr share: PREFIX.cs16 (int16 I, Q pairs,
//! the 12-bit value × 16), PREFIX_b.cs16 for antenna B, and PREFIX.json beside them on one line:
//!   {"format":"cs16","sample_rate":40000000,"centre_hz":5660000000,"shift_hz":-2000000,"samples":40000000,
//!    "source":"hdzrx watch","gain_db":15,"path_b":"PREFIX_b.cs16"}
//! fpvDROID's kp_gen writes "vtx_hz" in place of "shift_hz"; both are read.

use std::fs::File;
use std::io::{BufWriter, Read, Write};
use std::path::{Path, PathBuf};

use anyhow::{bail, Context, Result};

/// What a recording's .json says.
#[derive(Clone, Debug, PartialEq)]
pub struct Meta {
    pub sample_rate: f64,
    pub centre_hz: f64,
    /// where the carrier is from the centre
    pub shift_hz: f64,
    pub path_b: Option<PathBuf>,
}

/// PREFIX.json for a PREFIX.cs16 (or for the path without its extension).
pub fn json_path(cs16: &Path) -> PathBuf {
    cs16.with_extension("json")
}

pub fn read_meta(cs16: &Path) -> Result<Meta> {
    let path = json_path(cs16);
    let text =
        std::fs::read_to_string(&path).with_context(|| format!("reading {}", path.display()))?;
    let v: serde_json::Value =
        serde_json::from_str(&text).with_context(|| format!("parsing {}", path.display()))?;
    let num = |k: &str| v.get(k).and_then(|x| x.as_f64());
    let sample_rate = num("sample_rate").context("no sample_rate in the recording's .json")?;
    let centre_hz = num("centre_hz").unwrap_or(0.0);
    let shift_hz = match (num("shift_hz"), num("vtx_hz")) {
        (Some(s), _) => s,
        (None, Some(vtx)) => vtx - centre_hz,
        (None, None) => {
            bail!("the recording's .json says neither shift_hz nor vtx_hz: give --offset")
        }
    };
    let path_b = v
        .get("path_b")
        .and_then(|x| x.as_str())
        .map(|b| cs16.with_file_name(b));
    Ok(Meta {
        sample_rate,
        centre_hz,
        shift_hz,
        path_b,
    })
}

/// A .cs16 file read a block of pairs at a time.
pub struct Cs16Reader {
    f: std::io::BufReader<File>,
    bytes: Vec<u8>,
}

impl Cs16Reader {
    pub fn open(path: &Path) -> Result<Self> {
        let f = File::open(path).with_context(|| format!("opening {}", path.display()))?;
        Ok(Self {
            f: std::io::BufReader::with_capacity(1 << 20, f),
            bytes: Vec::new(),
        })
    }

    /// Up to `pairs` pairs into `out` (interleaved I, Q); false at the end of the file.
    pub fn read(&mut self, pairs: usize, out: &mut Vec<i16>) -> Result<bool> {
        self.bytes.resize(pairs * 4, 0);
        let mut n = 0;
        while n < self.bytes.len() {
            match self.f.read(&mut self.bytes[n..])? {
                0 => break,
                k => n += k,
            }
        }
        let n = n / 4 * 4;
        out.clear();
        out.extend(
            self.bytes[..n]
                .as_chunks::<2>()
                .0
                .iter()
                .map(|b| i16::from_le_bytes(*b)),
        );
        Ok(n > 0)
    }
}

/// Saves a watch's samples: `bank` with each bank's pairs, `finish` writes the .json.
pub struct Recorder {
    prefix: PathBuf,
    a: BufWriter<File>,
    b: Option<BufWriter<File>>,
    left: u64,
    samples: u64,
    meta: (f64, f64, f64),
    gain_db: f64,
}

impl Recorder {
    /// `seconds` of samples at `fs` (0: until `finish`), antenna B too when `two`.
    pub fn create(
        prefix: &Path,
        two: bool,
        fs: f64,
        centre_hz: f64,
        shift_hz: f64,
        seconds: f64,
    ) -> Result<Self> {
        let open = |p: PathBuf| -> Result<BufWriter<File>> {
            let f = File::create(&p).with_context(|| format!("creating {}", p.display()))?;
            Ok(BufWriter::with_capacity(1 << 20, f))
        };
        let a = open(prefix.with_extension("cs16"))?;
        let b = if two {
            Some(open(b_path(prefix))?)
        } else {
            None
        };
        let left = if seconds > 0.0 {
            (seconds * fs) as u64
        } else {
            u64::MAX
        };
        Ok(Self {
            prefix: prefix.to_path_buf(),
            a,
            b,
            left,
            samples: 0,
            meta: (fs, centre_hz, shift_hz),
            gain_db: 0.0,
        })
    }

    /// One bank's pairs (B's when recording both). False once the recording's length is in: then `finish`.
    pub fn bank(&mut self, a: &[i16], b: Option<&[i16]>, gain_db: f64) -> Result<bool> {
        let pairs = (a.len() as u64 / 2).min(self.left) as usize;
        write_i16(&mut self.a, &a[..2 * pairs])?;
        if let (Some(w), Some(b)) = (&mut self.b, b) {
            write_i16(w, &b[..2 * pairs])?;
        }
        self.left -= pairs as u64;
        self.samples += pairs as u64;
        self.gain_db = gain_db;
        Ok(self.left > 0)
    }

    pub fn finish(mut self) -> Result<PathBuf> {
        self.a.flush()?;
        if let Some(b) = &mut self.b {
            b.flush()?;
        }
        let (fs, centre, shift) = self.meta;
        let mut j = serde_json::json!({
            "format": "cs16", "sample_rate": fs, "centre_hz": centre, "shift_hz": shift,
            "samples": self.samples, "source": "hdzrx watch", "gain_db": self.gain_db,
        });
        if self.b.is_some() {
            j["path_b"] = b_path(&self.prefix)
                .file_name()
                .unwrap()
                .to_string_lossy()
                .into();
        }
        let path = self.prefix.with_extension("json");
        std::fs::write(&path, format!("{j}\n"))
            .with_context(|| format!("writing {}", path.display()))?;
        Ok(self.prefix.with_extension("cs16"))
    }
}

fn b_path(prefix: &Path) -> PathBuf {
    let mut name = prefix.file_name().unwrap_or_default().to_os_string();
    name.push("_b.cs16");
    prefix.with_file_name(name)
}

fn write_i16(w: &mut impl Write, v: &[i16]) -> Result<()> {
    let mut bytes = Vec::with_capacity(v.len() * 2);
    for x in v {
        bytes.extend_from_slice(&x.to_le_bytes());
    }
    Ok(w.write_all(&bytes)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_recording_reads_back_with_its_meta() {
        let dir = std::env::temp_dir().join(format!("hdzrx-rec-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let prefix = dir.join("flight");
        // 3 pairs asked for: the second bank is cut to fit
        let mut r = Recorder::create(&prefix, true, 3.0, 5660e6, -2e6, 1.0).unwrap();
        assert!(r.bank(&[1, -2, 3, -4], Some(&[5, 6, 7, 8]), 12.0).unwrap());
        assert!(!r
            .bank(&[9, 10, 11, 12], Some(&[13, 14, 15, 16]), 12.0)
            .unwrap());
        let cs16 = r.finish().unwrap();
        let meta = read_meta(&cs16).unwrap();
        assert_eq!(
            meta,
            Meta {
                sample_rate: 3.0,
                centre_hz: 5660e6,
                shift_hz: -2e6,
                path_b: Some(dir.join("flight_b.cs16"))
            }
        );
        let mut out = Vec::new();
        let mut a = Cs16Reader::open(&cs16).unwrap();
        assert!(a.read(10, &mut out).unwrap());
        assert_eq!(out, [1, -2, 3, -4, 9, 10]);
        assert!(!a.read(10, &mut out).unwrap());
        Cs16Reader::open(meta.path_b.as_ref().unwrap())
            .unwrap()
            .read(10, &mut out)
            .unwrap();
        assert_eq!(out, [5, 6, 7, 8, 13, 14]);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn kp_gens_vtx_hz_gives_the_shift() {
        let dir = std::env::temp_dir().join(format!("hdzrx-gen-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(
            dir.join("r1.json"),
            r#"{"sample_rate": 40000000, "centre_hz": 5660000000, "vtx_hz": 5658000000, "hdzero": true}"#,
        )
        .unwrap();
        let meta = read_meta(&dir.join("r1.cs16")).unwrap();
        assert_eq!(meta.shift_hz, -2e6);
        assert_eq!(meta.path_b, None);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
