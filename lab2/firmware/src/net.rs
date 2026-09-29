//! Network task: owns the ISM43362 and LED2.
//!
//! Joins Wi-Fi, runs a single-client TCP server, and streams samples as
//! newline-delimited JSON (one object per line):
//!
//! ```text
//! {"seq":812,"t":16240,"a":[-12,8,1003],"g":[140,-70,0],"temp":2731,"sm":2}
//! ```
//! a = acceleration in mg, g = angular rate in mdps, temp in 1/100 °C,
//! t = ms since boot, sm = significant-motion events since boot.

use core::convert::Infallible;
use core::fmt::Write as _;

use defmt::{info, warn};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::spi::Spi;
use embassy_stm32::spi::mode::Master;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use heapless::String;

use crate::eswifi::{self, Error, EsWifi};
use crate::sensor::{SAMPLES, Sample};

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
pub const PORT: u16 = match option_env!("LAB2_PORT") {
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

/// Longest JSON line `fmt_sample` can produce, with margin.
const MAX_RECORD: usize = 160;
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
        SAMPLES.clear(); // start the client on fresh data, not the stale backlog

        match stream(wifi).await {
            Ok(()) => info!("client disconnected"),
            Err(e) => info!("client dropped ({})", e),
        }
        led.set_low();
        wifi.close_client().await?;
    }
}

/// No credentials were compiled in: prove the SPI link works by scanning.
async fn diagnostic_mode(wifi: &mut Wifi) -> Result<Infallible, Error> {
    warn!("WIFI_SSID was not set at build time: diagnostic mode (scan only)");
    loop {
        match wifi.scan().await {
            Ok(list) => {
                info!("visible access points (2.4 GHz only):");
                for line in list.lines().filter(|l| !l.is_empty()) {
                    info!("  {}", line);
                }
            }
            Err(e) => warn!("scan failed: {}", e),
        }
        Timer::after_secs(20).await;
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
    let mut batch: String<{ eswifi::MAX_PAYLOAD }> = String::new();
    let mut last_check = Instant::now();

    loop {
        // Wait for data, but wake up regardless so liveness is still checked
        // if the sensor ever stalls.
        if let Ok(first) = with_timeout(LIVENESS_PERIOD, SAMPLES.receive()).await {
            batch.clear();
            fmt_sample(&mut batch, &first)?;
            // Drain whatever else is queued while it still fits in one S3.
            while batch.len() + MAX_RECORD <= batch.capacity() {
                match SAMPLES.try_receive() {
                    Ok(s) => fmt_sample(&mut batch, &s)?,
                    Err(_) => break,
                }
            }
            wifi.send(batch.as_bytes()).await?;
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
    let r = &s.reading;
    writeln!(
        out,
        r#"{{"seq":{},"t":{},"a":[{},{},{}],"g":[{},{},{}],"temp":{},"sm":{}}}"#,
        s.seq,
        s.t_ms,
        r.accel_mg[0],
        r.accel_mg[1],
        r.accel_mg[2],
        r.gyro_mdps[0],
        r.gyro_mdps[1],
        r.gyro_mdps[2],
        r.temp_centi_c,
        s.motion_count,
    )
    .map_err(|_| Error::TooLong)
}
