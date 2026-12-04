//! TCP client for the board: connect, read JSON lines, reconnect on failure.
//!
//! Runs on a plain OS thread with blocking `std::net`; the GUI thread only
//! ever sees finished `Event`s, so it never blocks on the network.

use std::io::{BufRead, BufReader};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
use std::thread;
use std::time::Duration;

use crate::protocol::{Line, Sample, Spectrum};

const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
/// The board streams at 100 Hz; this much silence means the link is dead.
const READ_TIMEOUT: Duration = Duration::from_secs(5);
const RETRY_DELAY: Duration = Duration::from_secs(2);

#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    Connecting,
    Connected(SocketAddr),
    Disconnected(String),
}

#[derive(Debug, Clone)]
pub enum Event {
    Status(Status),
    Sample(Sample),
    Spectrum(Spectrum),
    BadLine(String),
}

/// Spawn the client thread. `sink` receives every event and returns `false`
/// to stop the thread (e.g. when the GUI has closed).
pub fn spawn(
    addr: String,
    sink: impl FnMut(Event) -> bool + Send + 'static,
) -> thread::JoinHandle<()> {
    thread::Builder::new()
        .name("board-client".into())
        .spawn(move || run(&addr, sink))
        .expect("spawning a thread only fails if the OS is out of resources")
}

fn run(addr: &str, mut sink: impl FnMut(Event) -> bool) {
    loop {
        if !sink(Event::Status(Status::Connecting)) {
            return;
        }
        let reason = match session(addr, &mut sink) {
            Ok(Flow::Stop) => return,
            Ok(Flow::Closed) => "board closed the connection".to_owned(),
            Err(e) => e.to_string(),
        };
        if !sink(Event::Status(Status::Disconnected(reason))) {
            return;
        }
        thread::sleep(RETRY_DELAY);
    }
}

enum Flow {
    Closed,
    Stop,
}

/// One connection, from connect to EOF or error.
fn session(addr: &str, sink: &mut impl FnMut(Event) -> bool) -> std::io::Result<Flow> {
    let target = addr
        .to_socket_addrs()?
        .next()
        .ok_or_else(|| std::io::Error::other(format!("{addr} did not resolve")))?;
    let stream = TcpStream::connect_timeout(&target, CONNECT_TIMEOUT)?;
    stream.set_read_timeout(Some(READ_TIMEOUT))?;
    if !sink(Event::Status(Status::Connected(target))) {
        return Ok(Flow::Stop);
    }

    for line in BufReader::new(stream).lines() {
        let line = line?;
        let line = line.trim();
        if line.is_empty() {
            continue; // the board pads odd-length packets with an extra newline
        }
        let event = match Line::parse(line) {
            Ok(Line::Sample(sample)) => Event::Sample(sample),
            Ok(Line::Spectrum(spectrum)) => Event::Spectrum(spectrum),
            Err(_) => Event::BadLine(line.to_owned()),
        };
        if !sink(event) {
            return Ok(Flow::Stop);
        }
    }
    Ok(Flow::Closed)
}
