//! Fake board: serves the same NDJSON stream as the firmware, so the GUI can
//! be developed and demonstrated without hardware.
//!
//! ```text
//! cargo run --release --bin mock_board            # listens on 127.0.0.1:5000
//! cargo run --release --bin mock_board -- 0.0.0.0:5000
//! ```
//! Emits 50 Hz synthetic motion and a significant-motion event every 15 s.

use std::io::Write;
use std::net::{TcpListener, TcpStream};
use std::time::{Duration, Instant};

const PERIOD: Duration = Duration::from_millis(20);
const MOTION_EVERY: Duration = Duration::from_secs(15);

fn main() -> std::io::Result<()> {
    let addr = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "127.0.0.1:5000".to_owned());
    let listener = TcpListener::bind(&addr)?;
    eprintln!("mock board listening on {addr}");
    let boot = Instant::now();
    let mut seq: u32 = 0;
    for stream in listener.incoming() {
        let stream = stream?;
        eprintln!("client {} connected", stream.peer_addr()?);
        match serve(stream, boot, &mut seq) {
            Ok(()) => {}
            Err(e) => eprintln!("client gone: {e}"),
        }
    }
    Ok(())
}

fn serve(mut stream: TcpStream, boot: Instant, seq: &mut u32) -> std::io::Result<()> {
    stream.set_nodelay(true)?;
    let mut next = Instant::now();
    loop {
        let t = boot.elapsed();
        let ts = t.as_secs_f64();
        let sm = (t.as_secs() / MOTION_EVERY.as_secs()) as u32;
        // Slow tilt around x plus a little shake, gravity mostly on z.
        let roll = 0.6 * (ts * 0.5).sin();
        let a = [
            (60.0 * (ts * 7.0).sin()) as i32,
            (1000.0 * roll.sin()) as i32,
            (1000.0 * roll.cos()) as i32,
        ];
        let g = [
            (0.6 * 0.5 * (ts * 0.5).cos() * 57_295.8) as i32, // d(roll)/dt in mdps
            (8_000.0 * (ts * 3.0).sin()) as i32,
            (3_000.0 * (ts * 1.3).cos()) as i32,
        ];
        let line = format!(
            "{{\"seq\":{},\"t\":{},\"a\":[{},{},{}],\"g\":[{},{},{}],\"temp\":{},\"sm\":{}}}\n",
            seq,
            t.as_millis(),
            a[0],
            a[1],
            a[2],
            g[0],
            g[1],
            g[2],
            2700 + (50.0 * (ts * 0.05).sin()) as i32,
            sm
        );
        stream.write_all(line.as_bytes())?;
        *seq = seq.wrapping_add(1);
        next += PERIOD;
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
}
