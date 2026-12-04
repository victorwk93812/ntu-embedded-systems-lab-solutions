//! Wire format shared with the firmware (`firmware/src/net.rs`).
//!
//! One JSON object per line, board → PC, two kinds:
//!
//! ```text
//! {"seq":812,"t":8120,"raw":[-12,8,1003],"flt":[-10,7,1001]}
//! {"fft":"x","kind":"raw","seq":6,"fs":100,"n":256,"amp":[0,31,...128 values]}
//! ```

use serde::Deserialize;

pub const DEFAULT_PORT: u16 = 5000;
pub const AXES: [&str; 3] = ["x", "y", "z"];

/// One accelerometer sample before and after the board's low-pass filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub struct Sample {
    /// Sample counter since boot; gaps mean samples were dropped on the board.
    pub seq: u32,
    /// Board time, milliseconds since boot.
    pub t: u64,
    /// Acceleration as read, mg.
    pub raw: [i32; 3],
    /// Acceleration after the low-pass filter, mg.
    pub flt: [i32; 3],
}

impl Sample {
    pub fn time_s(&self) -> f64 {
        self.t as f64 / 1000.0
    }

    pub fn raw_g(&self) -> [f64; 3] {
        self.raw.map(|v| f64::from(v) / 1000.0)
    }

    pub fn flt_g(&self) -> [f64; 3] {
        self.flt.map(|v| f64::from(v) / 1000.0)
    }
}

/// The amplitude spectrum of one axis over the last `n` samples.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Spectrum {
    /// "x", "y" or "z".
    #[serde(rename = "fft")]
    pub axis: String,
    /// "raw" or "flt".
    pub kind: String,
    /// Spectrum counter; the six lines of one window share it.
    pub seq: u32,
    /// Sampling rate, Hz.
    pub fs: f64,
    /// FFT length.
    pub n: usize,
    /// One-sided amplitude per bin, 0.1 mg. Bin k is at k × fs / n Hz.
    pub amp: Vec<u32>,
}

impl Spectrum {
    pub fn axis_index(&self) -> Option<usize> {
        AXES.iter().position(|&a| a == self.axis)
    }

    pub fn is_filtered(&self) -> bool {
        self.kind == "flt"
    }

    /// (frequency in Hz, amplitude in mg) for every bin.
    pub fn points(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        let bin_hz = self.fs / self.n as f64;
        self.amp
            .iter()
            .enumerate()
            .map(move |(k, &a)| [k as f64 * bin_hz, f64::from(a) / 10.0])
    }

    /// The strongest bin above 0.5 Hz (below that is slow tilt): (Hz, mg).
    pub fn peak(&self) -> Option<[f64; 2]> {
        self.points()
            .filter(|p| p[0] > 0.5)
            .max_by(|a, b| a[1].total_cmp(&b[1]))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Line {
    Sample(Sample),
    Spectrum(Spectrum),
}

impl Line {
    pub fn parse(line: &str) -> Result<Self, serde_json::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Any {
            Spectrum(Spectrum),
            Sample(Sample),
        }
        Ok(match serde_json::from_str(line)? {
            Any::Spectrum(s) => Line::Spectrum(s),
            Any::Sample(s) => Line::Sample(s),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Exactly what `fmt_sample` in the firmware writes (minus the newline).
    const SAMPLE_LINE: &str = r#"{"seq":812,"t":8120,"raw":[-12,8,1003],"flt":[-10,7,1001]}"#;
    /// What `fmt_spectrum` writes, shortened to four bins.
    const SPECTRUM_LINE: &str =
        r#"{"fft":"y","kind":"flt","seq":6,"fs":100,"n":8,"amp":[0,31,500,7]}"#;

    #[test]
    fn parses_sample() {
        let Line::Sample(s) = Line::parse(SAMPLE_LINE).expect("sample parses") else {
            panic!("not a sample");
        };
        assert_eq!((s.seq, s.t), (812, 8120));
        assert_eq!(s.raw, [-12, 8, 1003]);
        assert_eq!(s.flt, [-10, 7, 1001]);
        assert!((s.raw_g()[2] - 1.003).abs() < 1e-9);
    }

    #[test]
    fn parses_spectrum() {
        let Line::Spectrum(s) = Line::parse(SPECTRUM_LINE).expect("spectrum parses") else {
            panic!("not a spectrum");
        };
        assert_eq!(s.axis_index(), Some(1));
        assert!(s.is_filtered());
        let points: Vec<_> = s.points().collect();
        // 100 Hz / 8 = 12.5 Hz per bin; 500 × 0.1 mg = 50 mg.
        assert_eq!(points[2], [25.0, 50.0]);
        assert_eq!(s.peak(), Some([25.0, 50.0]));
    }

    #[test]
    fn rejects_garbage() {
        assert!(Line::parse("OK").is_err());
        assert!(Line::parse(r#"{"seq":1}"#).is_err());
    }
}
