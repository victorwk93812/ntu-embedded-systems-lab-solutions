//! Fake board: serves the same NDJSON stream as the firmware, so the GUI can
//! be developed and demonstrated without hardware. Filtering and FFT use the
//! `lab8-dsp` crate, the same code the firmware runs.
//!
//! ```text
//! cargo run --release --bin mock_board            # listens on 127.0.0.1:5000
//! cargo run --release --bin mock_board -- 0.0.0.0:5000
//! ```
//! Signals: x = slow 0.5 Hz tilt + 12 Hz vibration, y = 2 Hz motion + 20 Hz
//! vibration, z = gravity + 3 Hz bounce + noise. The filter should keep the
//! slow parts and remove the 12 Hz and 20 Hz ones.

use std::f64::consts::TAU;
use std::fmt::Write as _;
use std::io::Write;
use std::net::{TcpListener, TcpStream};
use std::time::{Duration, Instant};

use lab8_dsp::{BINS, CUTOFF_HZ, FS_HZ, HOP, LowPass3, N, Spectrum};

const PERIOD: Duration = Duration::from_millis(10);
const AXES: [&str; 3] = ["x", "y", "z"];

fn main() -> std::io::Result<()> {
    let addr = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "127.0.0.1:5000".to_owned());
    let listener = TcpListener::bind(&addr)?;
    eprintln!("mock board listening on {addr}");
    for stream in listener.incoming() {
        let stream = stream?;
        eprintln!("client {} connected", stream.peer_addr()?);
        if let Err(e) = serve(stream) {
            eprintln!("client gone: {e}");
        }
    }
    Ok(())
}

/// Tiny deterministic noise source, so no `rand` dependency is needed.
struct Noise(u32);

impl Noise {
    /// Roughly uniform in -1..1.
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f64::from(self.0 >> 8) / f64::from(1u32 << 23) - 1.0
    }
}

fn serve(mut stream: TcpStream) -> std::io::Result<()> {
    stream.set_nodelay(true)?;
    let boot = Instant::now();
    let mut low_pass = LowPass3::new(FS_HZ, CUTOFF_HZ);
    let spectrum = Spectrum::new();
    let mut history = [[0.0f32; N]; 6];
    let mut noise = Noise(1);
    let mut next = Instant::now();
    let mut frame_seq = 0u32;

    for seq in 0u32.. {
        let t = f64::from(seq) / f64::from(FS_HZ);
        let raw = [
            300.0 * (TAU * 0.5 * t).sin() + 80.0 * (TAU * 12.0 * t).sin(),
            150.0 * (TAU * 2.0 * t).sin() + 60.0 * (TAU * 20.0 * t).sin(),
            1000.0 + 100.0 * (TAU * 3.0 * t).sin() + 20.0 * noise.next(),
        ]
        .map(|v| v.round() as i16);
        let flt = low_pass.run(raw.map(f32::from));

        let slot = seq as usize % N;
        for axis in 0..3 {
            history[axis][slot] = f32::from(raw[axis]);
            history[3 + axis][slot] = flt[axis];
        }

        let mut out = format!(
            "{{\"seq\":{seq},\"t\":{},\"raw\":[{},{},{}],\"flt\":[{},{},{}]}}\n",
            boot.elapsed().as_millis(),
            raw[0],
            raw[1],
            raw[2],
            flt[0].round(),
            flt[1].round(),
            flt[2].round()
        );
        if seq as usize + 1 >= N && (seq as usize + 1).is_multiple_of(HOP) {
            for (i, signal) in history.iter().enumerate() {
                // Oldest sample first: the ring starts one past the newest.
                let window: [f32; N] = std::array::from_fn(|k| signal[(slot + 1 + k) % N]);
                let amp = spectrum.amplitude(&window);
                let kind = if i < 3 { "raw" } else { "flt" };
                let values: Vec<String> = amp[..BINS]
                    .iter()
                    .map(|a| ((a * 10.0).round() as u16).to_string())
                    .collect();
                let _ = writeln!(
                    out,
                    "{{\"fft\":\"{}\",\"kind\":\"{kind}\",\"seq\":{frame_seq},\"fs\":{},\"n\":{N},\"amp\":[{}]}}",
                    AXES[i % 3],
                    FS_HZ as u32,
                    values.join(",")
                );
            }
            frame_seq += 1;
        }
        stream.write_all(out.as_bytes())?;

        next += PERIOD;
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
    Ok(())
}
