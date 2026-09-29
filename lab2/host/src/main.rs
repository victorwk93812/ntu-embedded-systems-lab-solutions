//! Lab 2 host client: connects to the board's TCP server and visualizes the
//! IMU stream.
//!
//! ```text
//! lab2-host <board-ip>[:port]            GUI
//! lab2-host <board-ip>[:port] --print    no GUI, print samples (connectivity check)
//! ```

mod app;
mod net;
mod protocol;

use std::process::ExitCode;

use eframe::egui;

use crate::net::{Event, Status};
use crate::protocol::DEFAULT_PORT;

const USAGE: &str = "usage: lab2-host <board-ip>[:port] [--print]";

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
            .with_title("Lab 2 — LSM6DSL over Wi-Fi")
            .with_inner_size([1200.0, 780.0]),
        ..Default::default()
    };
    let result = eframe::run_native(
        "lab2-host",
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
    let mut last_sm: Option<u32> = None;
    let handle = net::spawn(addr, move |event| {
        match event {
            Event::Status(Status::Connecting) => eprintln!("connecting …"),
            Event::Status(Status::Connected(peer)) => eprintln!("connected to {peer}"),
            Event::Status(Status::Disconnected(why)) => eprintln!("disconnected: {why}"),
            Event::BadLine(line) => eprintln!("bad line: {line}"),
            Event::Sample(s) => {
                let [ax, ay, az] = s.accel_g();
                let [gx, gy, gz] = s.gyro_dps();
                println!(
                    "seq {:>6}  t {:>8.2}s  a[g] {ax:+.3} {ay:+.3} {az:+.3}  g[dps] {gx:+7.1} {gy:+7.1} {gz:+7.1}  {:.2}°C  sm {}",
                    s.seq,
                    s.time_s(),
                    s.temp_c(),
                    s.sm
                );
                if last_sm.is_some_and(|prev| s.sm > prev) {
                    println!(">>> SIGNIFICANT MOTION #{} <<<", s.sm);
                }
                last_sm = Some(s.sm);
            }
        }
        true
    });
    let _ = handle.join();
}
