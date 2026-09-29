//! Wire format shared with the firmware (`firmware/src/net.rs`).
//!
//! One JSON object per line, board → PC:
//! `{"seq":812,"t":16240,"a":[-12,8,1003],"g":[140,-70,0],"temp":2731,"sm":2}`

use serde::Deserialize;

pub const DEFAULT_PORT: u16 = 5000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub struct Sample {
    /// Sample counter since boot; gaps mean samples were dropped on the board.
    pub seq: u32,
    /// Board time, milliseconds since boot.
    pub t: u64,
    /// Acceleration, mg.
    pub a: [i32; 3],
    /// Angular rate, mdps.
    pub g: [i32; 3],
    /// Die temperature, hundredths of °C.
    pub temp: i32,
    /// Significant-motion events since boot (cumulative, so none are lost).
    pub sm: u32,
}

impl Sample {
    pub fn parse(line: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(line)
    }

    pub fn time_s(&self) -> f64 {
        self.t as f64 / 1000.0
    }

    pub fn accel_g(&self) -> [f64; 3] {
        self.a.map(|v| f64::from(v) / 1000.0)
    }

    pub fn gyro_dps(&self) -> [f64; 3] {
        self.g.map(|v| f64::from(v) / 1000.0)
    }

    pub fn temp_c(&self) -> f64 {
        f64::from(self.temp) / 100.0
    }

    /// Roll and pitch in degrees from the gravity vector. Valid while the
    /// board is not accelerating; enough for a live tilt readout.
    pub fn roll_pitch_deg(&self) -> (f64, f64) {
        let [x, y, z] = self.accel_g();
        let roll = y.atan2(z).to_degrees();
        let pitch = (-x).atan2((y * y + z * z).sqrt()).to_degrees();
        (roll, pitch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Exactly what `fmt_sample` in the firmware writes (minus the newline).
    const FIRMWARE_LINE: &str =
        r#"{"seq":812,"t":16240,"a":[-12,8,1003],"g":[140,-70,0],"temp":2731,"sm":2}"#;

    #[test]
    fn parses_firmware_line() {
        let s = Sample::parse(FIRMWARE_LINE).expect("firmware format parses");
        assert_eq!(s.seq, 812);
        assert_eq!(s.t, 16_240);
        assert_eq!(s.a, [-12, 8, 1003]);
        assert_eq!(s.g, [140, -70, 0]);
        assert_eq!(s.temp, 2731);
        assert_eq!(s.sm, 2);
    }

    #[test]
    fn converts_units() {
        let s = Sample::parse(FIRMWARE_LINE).expect("firmware format parses");
        assert!((s.accel_g()[2] - 1.003).abs() < 1e-9);
        assert!((s.gyro_dps()[0] - 0.14).abs() < 1e-9);
        assert!((s.temp_c() - 27.31).abs() < 1e-9);
        assert!((s.time_s() - 16.24).abs() < 1e-9);
    }

    #[test]
    fn flat_board_has_no_tilt() {
        let s = Sample {
            seq: 0,
            t: 0,
            a: [0, 0, 1000],
            g: [0; 3],
            temp: 0,
            sm: 0,
        };
        let (roll, pitch) = s.roll_pitch_deg();
        assert!(roll.abs() < 1e-9 && pitch.abs() < 1e-9);
    }

    #[test]
    fn rejects_garbage() {
        assert!(Sample::parse("OK").is_err());
        assert!(Sample::parse(r#"{"seq":1}"#).is_err());
    }
}
