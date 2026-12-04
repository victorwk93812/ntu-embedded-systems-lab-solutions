//! Task 3, lowest priority: owns the ISM43362 and LED2.
//!
//! Joins Wi-Fi, runs a single-client TCP server and streams newline-delimited
//! JSON. Two kinds of line:
//!
//! ```text
//! {"seq":812,"t":8120,"raw":[-12,8,1003],"flt":[-10,7,1001]}
//! {"fft":"x","kind":"raw","seq":6,"fs":100,"n":256,"amp":[0,31,...]}
//! ```
//! Samples are in mg at 100 Hz. A spectrum line holds the 128 one-sided bins
//! (0 to 50 Hz in 100/256 Hz steps) of one axis, raw or filtered, in 0.1 mg.
//! Each line goes out in one send: the driver pads odd-length sends with
//! `\n`, which would break a line split across two sends.
//!
//! Runs on the thread-mode executor, so the sensor and filter tasks preempt
//! it, even during its long blocking SPI exchanges with the module.

use core::convert::Infallible;
use core::fmt::Write as _;

use defmt::{debug, info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::spi::Spi;
use embassy_stm32::spi::mode::Master;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use heapless::String;
use lab8_dsp::{BINS, FS_HZ, N, bin_hz};

use crate::eswifi::{self, Error, EsWifi};
use crate::filter::{Frame, SAMPLES, SPECTRA, Sample};

pub type Wifi = EsWifi<
    Spi<'static, Blocking, Master>,
    Output<'static>,
    Output<'static>,
    ExtiInput<'static, Async>,
>;

// ------------------------------------------------ build-time configuration

const SSID: Option<&str> = option_env!("WIFI_SSID");
const PASSWORD: &str = match option_env!("WIFI_PASSWORD") {
    Some(p) => p,
    None => "",
};
const SECURITY: u8 = match option_env!("WIFI_SECURITY") {
    Some(s) => parse_u16(s) as u8,
    None => 3, // WPA2
};
pub const PORT: u16 = match option_env!("LAB8_PORT") {
    Some(s) => parse_u16(s),
    None => 5000,
};

// Reject credentials that can never work at build time instead of letting the
// module answer ERROR in a reset loop. The classic cause is a shell `read`
// that failed and exported empty variables.
const _: () = if let Some(ssid) = SSID {
    assert!(
        !ssid.is_empty(),
        "WIFI_SSID is set but empty; re-enter it (`echo $WIFI_SSID` should print your network name)"
    );
    assert!(
        ssid.len() <= 32,
        "WIFI_SSID is longer than the 32 bytes Wi-Fi allows"
    );
    assert!(
        SECURITY <= 5,
        "WIFI_SECURITY must be 0 (open), 1 WEP, 2 WPA, 3 WPA2, 4 WPA/WPA2, 5 WPA2-TKIP"
    );
    if SECURITY >= 2 {
        assert!(
            PASSWORD.len() >= 8 && PASSWORD.len() <= 63,
            "WIFI_PASSWORD must be 8..=63 characters for WPA/WPA2 (is it empty? `echo ${{#WIFI_PASSWORD}}` prints its length)"
        );
    }
};

/// Compile-time decimal parser for the env values above (a bad value fails the build).
const fn parse_u16(s: &str) -> u16 {
    let b = s.as_bytes();
    assert!(!b.is_empty(), "empty numeric env var");
    let mut i = 0;
    let mut v: u32 = 0;
    while i < b.len() {
        assert!(
            b[i].is_ascii_digit(),
            "numeric env var must be decimal digits"
        );
        v = v * 10 + (b[i] - b'0') as u32;
        assert!(v <= u16::MAX as u32, "numeric env var out of range");
        i += 1;
    }
    v as u16
}

// ------------------------------------------------ task

/// Longest sample line `fmt_sample` can produce, with margin.
const MAX_RECORD: usize = 100;
const AXIS_NAMES: [&str; 3] = ["x", "y", "z"];
/// Re-check that the client is still there at least this often.
const LIVENESS_PERIOD: Duration = Duration::from_secs(2);

#[embassy_executor::task]
pub async fn net_task(
    mut wifi: Wifi,
    mut status_led: Output<'static>,
    // Pins that must keep their level for the whole run (BOOT0/WAKEUP low,
    // the other SPI3 devices' chip selects high). Owning them here keeps them
    // from being dropped, which would float them.
    _held: [Output<'static>; 4],
) {
    loop {
        let Err(e) = run(&mut wifi, &mut status_led).await;
        warn!("Wi-Fi: {} — resetting the module in 3 s", e);
        status_led.set_low();
        Timer::after_secs(3).await;
    }
}

/// Only returns on an error that needs a module reset.
async fn run(wifi: &mut Wifi, led: &mut Output<'static>) -> Result<Infallible, Error> {
    wifi.reset().await?;
    info!("eS-WiFi module: {}", wifi.firmware_info().await?);

    let Some(ssid) = SSID else {
        return diagnostic_mode(wifi).await;
    };

    info!("joining \"{}\" (security {}) ...", ssid, SECURITY);
    wifi.join(ssid, PASSWORD, SECURITY).await?;
    let ip = wifi.ip_address().await?;
    wifi.start_server(PORT).await?;
    info!(
        "listening on {}.{}.{}.{}:{}",
        ip[0], ip[1], ip[2], ip[3], PORT
    );
    info!(
        "on the PC:  cargo run --release -- {}.{}.{}.{}:{}",
        ip[0], ip[1], ip[2], ip[3], PORT
    );

    loop {
        let (peer, peer_port) = wait_for_client(wifi, led).await?;
        info!(
            "client {}.{}.{}.{}:{} connected",
            peer[0], peer[1], peer[2], peer[3], peer_port
        );
        led.set_high();
        // Start the client on fresh data, not the stale backlog.
        SAMPLES.clear();
        SPECTRA.clear();

        match stream(wifi).await {
            Ok(()) => info!("client disconnected"),
            Err(e) => info!("client dropped ({})", e),
        }
        led.set_low();
        wifi.close_client().await?;
    }
}

/// No credentials were compiled in: prove the SPI link works by scanning, and
/// report the spectra's strongest peaks so the DSP can be checked without Wi-Fi.
async fn diagnostic_mode(wifi: &mut Wifi) -> Result<Infallible, Error> {
    warn!("WIFI_SSID was not set at build time: diagnostic mode (scan + spectrum peaks)");
    const SCAN_EVERY: Duration = Duration::from_secs(20);
    let mut next_scan = Instant::now();
    loop {
        if Instant::now() >= next_scan {
            // A long blocking SPI exchange: the sensor task must keep its timing.
            match wifi.scan().await {
                Ok(list) => {
                    let lines = list.lines().filter(|l| !l.is_empty());
                    info!(
                        "Wi-Fi scan: {} access points (DEFMT_LOG=debug lists them)",
                        lines.clone().count()
                    );
                    for line in lines {
                        debug!("  {}", line);
                    }
                }
                Err(e) => warn!("scan failed: {}", e),
            }
            next_scan = Instant::now() + SCAN_EVERY;
        }
        SAMPLES.clear(); // nobody to send them to
        if let Ok(frame) = with_timeout(Duration::from_secs(1), SPECTRA.receive()).await {
            log_peaks(&frame);
        }
    }
}

/// Strongest bin above 0.5 Hz (below that is slow tilt) per axis, raw and filtered.
fn log_peaks(frame: &Frame) {
    let first = (0.5 / bin_hz()) as usize + 1;
    for (axis, name) in AXIS_NAMES.iter().enumerate() {
        let peak = |amp: &[u16; BINS]| {
            let k = (first..BINS).max_by_key(|&k| amp[k]).unwrap_or(first);
            (k as f32 * bin_hz(), f32::from(amp[k]) / 10.0)
        };
        let (raw_hz, raw_mg) = peak(&frame.amp[axis]);
        let (flt_hz, flt_mg) = peak(&frame.amp[3 + axis]);
        info!(
            "spectrum #{} {}: raw peak {} Hz {} mg | filtered peak {} Hz {} mg",
            frame.seq, name, raw_hz, raw_mg, flt_hz, flt_mg
        );
    }
}

async fn wait_for_client(
    wifi: &mut Wifi,
    led: &mut Output<'static>,
) -> Result<([u8; 4], u16), Error> {
    loop {
        if let Some(client) = wifi.connected_client().await? {
            return Ok(client);
        }
        led.toggle(); // blinking LED2 = waiting for a client
        Timer::after_millis(500).await;
    }
}

/// Stream until the client goes away. `Ok` = clean detection of a missing
/// client, `Err` = a send failed (also usually "peer closed").
async fn stream(wifi: &mut Wifi) -> Result<(), Error> {
    let mut line: String<{ eswifi::MAX_PAYLOAD }> = String::new();
    let mut last_check = Instant::now();

    loop {
        // Wait for data, but wake up regardless so liveness is still checked
        // if the board ever stops producing.
        let next = with_timeout(
            LIVENESS_PERIOD,
            select(SAMPLES.receive(), SPECTRA.receive()),
        );
        match next.await {
            Ok(Either::First(first)) => {
                line.clear();
                fmt_sample(&mut line, &first)?;
                // Drain whatever else is queued while it still fits in one send.
                while line.len() + MAX_RECORD <= line.capacity() {
                    match SAMPLES.try_receive() {
                        Ok(s) => fmt_sample(&mut line, &s)?,
                        Err(_) => break,
                    }
                }
                wifi.send(line.as_bytes()).await?;
            }
            Ok(Either::Second(frame)) => {
                for (i, amp) in frame.amp.iter().enumerate() {
                    line.clear();
                    fmt_spectrum(&mut line, frame.seq, i, amp)?;
                    wifi.send(line.as_bytes()).await?;
                }
            }
            Err(_) => {} // timeout: fall through to the liveness check
        }

        if last_check.elapsed() >= LIVENESS_PERIOD {
            if wifi.connected_client().await?.is_none() {
                return Ok(());
            }
            last_check = Instant::now();
        }
    }
}

fn fmt_sample(out: &mut String<{ eswifi::MAX_PAYLOAD }>, s: &Sample) -> Result<(), Error> {
    writeln!(
        out,
        r#"{{"seq":{},"t":{},"raw":[{},{},{}],"flt":[{},{},{}]}}"#,
        s.seq, s.t_ms, s.raw[0], s.raw[1], s.raw[2], s.flt[0], s.flt[1], s.flt[2],
    )
    .map_err(|_| Error::TooLong)
}

/// `signal` indexes `Frame::amp`: 0..3 raw x, y, z, then 3..6 filtered.
fn fmt_spectrum(
    out: &mut String<{ eswifi::MAX_PAYLOAD }>,
    seq: u32,
    signal: usize,
    amp: &[u16; BINS],
) -> Result<(), Error> {
    let kind = if signal < 3 { "raw" } else { "flt" };
    write!(
        out,
        r#"{{"fft":"{}","kind":"{}","seq":{},"fs":{},"n":{},"amp":["#,
        AXIS_NAMES[signal % 3],
        kind,
        seq,
        FS_HZ as u32,
        N
    )
    .map_err(|_| Error::TooLong)?;
    for (k, a) in amp.iter().enumerate() {
        let sep = if k == 0 { "" } else { "," };
        write!(out, "{sep}{a}").map_err(|_| Error::TooLong)?;
    }
    out.push_str("]}\n").map_err(|_| Error::TooLong)
}
