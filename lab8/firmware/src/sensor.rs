//! Task 1, highest priority: read the accelerometer every 10 ms.
//!
//! Runs on the high-priority interrupt executor, so it preempts the filter
//! and network tasks even in the middle of their work. The timer that
//! triggers it is embassy's time driver (a hardware timer compare interrupt)
//! behind `Ticker`.

use defmt::{error, info, warn};
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::Blocking;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker, Timer};

use crate::lsm6dsl::{Lsm6dsl, Odr};

pub type SensorI2c = I2c<'static, Blocking, Master>;

/// 100 Hz, matching `lab8_dsp::FS_HZ`.
pub const SAMPLE_PERIOD: Duration = Duration::from_millis(10);
/// The LSM6DSL converts at twice the read rate, so every read is a fresh sample.
const ODR: Odr = Odr::Hz208;
/// Report timing statistics this often (in samples): every 10 s.
const REPORT_EVERY: u32 = 1000;

#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct RawSample {
    /// Sample counter since boot; gaps mean samples were dropped.
    pub seq: u32,
    pub t_ms: u32,
    pub mg: [i16; 3],
}

/// Sensor → filter. The two ends run on different executors (different
/// interrupt priorities), so this needs the critical-section mutex.
pub static RAW: Channel<CriticalSectionRawMutex, RawSample, 16> = Channel::new();

#[embassy_executor::task]
pub async fn sensor_task(mut imu: Lsm6dsl<SensorI2c>) {
    while let Err(e) = imu.init(ODR) {
        error!("LSM6DSL init failed: {} (retrying in 1 s)", e);
        Timer::after_secs(1).await;
    }
    info!("LSM6DSL ready: sampling at 100 Hz (ODR 208 Hz, ±2 g)");

    let mut ticker = Ticker::every(SAMPLE_PERIOD);
    // When each tick should have happened, to measure how late it really ran.
    let mut due = Instant::now() + SAMPLE_PERIOD;
    let mut seq: u32 = 0;
    let mut worst_late = Duration::from_ticks(0);
    let mut dropped: u32 = 0;

    loop {
        ticker.next().await;
        let late = Instant::now().saturating_duration_since(due);
        worst_late = worst_late.max(late);
        due += SAMPLE_PERIOD;

        match imu.read_accel_mg() {
            Ok(mg) => {
                let sample = RawSample {
                    seq,
                    t_ms: Instant::now().as_millis() as u32,
                    mg,
                };
                if RAW.try_send(sample).is_err() {
                    dropped += 1; // the filter task fell more than 16 samples behind
                }
            }
            Err(e) => warn!("IMU read failed: {}", e),
        }
        seq = seq.wrapping_add(1);

        if seq.is_multiple_of(REPORT_EVERY) {
            info!(
                "sensor: {} samples, worst tick lateness {} us, {} dropped before the filter",
                seq,
                worst_late.as_micros(),
                dropped
            );
            worst_late = Duration::from_ticks(0);
        }
    }
}
