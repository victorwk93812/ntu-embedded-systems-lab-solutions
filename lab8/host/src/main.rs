//! Lab 8 host client: connects to the board's TCP server and plots each axis
//! and its spectrum, before and after the board's low-pass filter.
//!
//! ```text
//! lab8-host <board-ip>[:port]            GUI
//! lab8-host <board-ip>[:port] --print    no GUI, print samples (connectivity check)
//! ```

mod app;
mod net;
mod protocol;

use std::process::ExitCode;

use eframe::egui;

use crate::net::{Event, Status};
use crate::protocol::DEFAULT_PORT;

const USAGE: &str = "usage: lab8-host <board-ip>[:port] [--print]";

fn main() -> ExitCode {
    let mut addr: Option<String> = None;
    let mut print = false;
    for arg in std::env::args().skip(1) {
        match arg.as_str() {
            "--print" => print = true,
            "-h" | "--help" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            other if addr.is_none() && !other.starts_with('-') => addr = Some(other.to_owned()),
            _ => {
                eprintln!("{USAGE}");
                return ExitCode::FAILURE;
            }
        }
    }
    let Some(addr) = addr else {
        eprintln!("{USAGE}");
        return ExitCode::FAILURE;
    };
    let addr = if addr.contains(':') {
        addr
    } else {
        format!("{addr}:{DEFAULT_PORT}")
    };

    if print {
        print_mode(addr);
        return ExitCode::SUCCESS;
    }

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Lab 8 — accelerometer, low-pass filter and FFT")
            .with_inner_size([1200.0, 780.0]),
        ..Default::default()
    };
    let result = eframe::run_native(
        "lab8-host",
        options,
        Box::new(move |cc| Ok(Box::new(app::App::new(cc, addr)))),
    );
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("GUI failed: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Headless: print every event. Runs until Ctrl-C.
fn print_mode(addr: String) {
    let handle = net::spawn(addr, move |event| {
        match event {
            Event::Status(Status::Connecting) => eprintln!("connecting …"),
            Event::Status(Status::Connected(peer)) => eprintln!("connected to {peer}"),
            Event::Status(Status::Disconnected(why)) => eprintln!("disconnected: {why}"),
            Event::BadLine(line) => eprintln!("bad line: {line}"),
            Event::Sample(s) => {
                let [rx, ry, rz] = s.raw_g();
                let [fx, fy, fz] = s.flt_g();
                println!(
                    "seq {:>6}  t {:>8.2}s  raw[g] {rx:+.3} {ry:+.3} {rz:+.3}  filtered[g] {fx:+.3} {fy:+.3} {fz:+.3}",
                    s.seq,
                    s.time_s()
                );
            }
            Event::Spectrum(s) => {
                if let Some([hz, mg]) = s.peak() {
                    println!(
                        ">>> spectrum #{} {} {}: peak {hz:.2} Hz, {mg:.1} mg",
                        s.seq, s.axis, s.kind
                    );
                }
            }
        }
        true
    });
    let _ = handle.join();
}
