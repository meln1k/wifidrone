//! HDZero's channels, as its goggles name them: Raceband R1-R8 with E1, F1, F2 and F4, and the Lowband L1-L8
//! (fpvDROID dsp/spectrum.h kHdzChannels).

pub struct Channel {
    pub name: &'static str,
    pub hz: f64,
}

pub const CHANNELS: [Channel; 20] = [
    Channel {
        name: "L1",
        hz: 5362e6,
    },
    Channel {
        name: "L2",
        hz: 5399e6,
    },
    Channel {
        name: "L3",
        hz: 5436e6,
    },
    Channel {
        name: "L4",
        hz: 5473e6,
    },
    Channel {
        name: "L5",
        hz: 5510e6,
    },
    Channel {
        name: "L6",
        hz: 5547e6,
    },
    Channel {
        name: "L7",
        hz: 5584e6,
    },
    Channel {
        name: "L8",
        hz: 5621e6,
    },
    Channel {
        name: "R1",
        hz: 5658e6,
    },
    Channel {
        name: "R2",
        hz: 5695e6,
    },
    Channel {
        name: "E1",
        hz: 5705e6,
    },
    Channel {
        name: "R3",
        hz: 5732e6,
    },
    Channel {
        name: "F1",
        hz: 5740e6,
    },
    Channel {
        name: "F2",
        hz: 5760e6,
    },
    Channel {
        name: "R4",
        hz: 5769e6,
    },
    Channel {
        name: "F4",
        hz: 5800e6,
    },
    Channel {
        name: "R5",
        hz: 5806e6,
    },
    Channel {
        name: "R6",
        hz: 5843e6,
    },
    Channel {
        name: "R7",
        hz: 5880e6,
    },
    Channel {
        name: "R8",
        hz: 5917e6,
    },
];

/// A channel by name ("R1", case-insensitive) or a frequency in MHz ("5658").
pub fn parse(s: &str) -> Result<f64, String> {
    if let Some(c) = CHANNELS.iter().find(|c| c.name.eq_ignore_ascii_case(s)) {
        return Ok(c.hz);
    }
    match s.parse::<f64>() {
        Ok(mhz) if (4900.0..=6100.0).contains(&mhz) => Ok(mhz * 1e6),
        _ => Err(format!("'{s}' is neither an HDZero channel (R1-R8, E1, F1, F2, F4, L1-L8) nor a frequency in MHz")),
    }
}

/// The channel's name at `hz`, if it is one of HDZero's.
pub fn name_of(hz: f64) -> Option<&'static str> {
    CHANNELS
        .iter()
        .find(|c| (c.hz - hz).abs() < 0.5e6)
        .map(|c| c.name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels_and_frequencies_parse() {
        assert_eq!(parse("r1"), Ok(5658e6));
        assert_eq!(parse("F4"), Ok(5800e6));
        assert_eq!(parse("5769"), Ok(5769e6));
        assert!(parse("R9").is_err());
        assert!(parse("58").is_err());
        assert_eq!(name_of(5917e6), Some("R8"));
        assert_eq!(name_of(5918.4e6), None);
    }
}
