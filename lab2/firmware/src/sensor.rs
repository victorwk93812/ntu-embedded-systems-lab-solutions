//! Sensor task: owns the LSM6DSL, its INT1 line and LED1.
//!
//! Samples at 50 Hz and pushes them into `SAMPLES` for the network task.
//! Significant-motion events arrive on INT1 (PD11 → EXTI11) and bump a
//! cumulative counter that rides along in every sample, so an event is never
//! lost even when samples are dropped because no client is connected.

use core::pin::pin;

use defmt::{debug, error, info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::{Async, Blocking};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker, Timer};

use crate::lsm6dsl::{self, Lsm6dsl, Reading};

pub type SensorI2c = I2c<'static, Blocking, Master>;

pub const SAMPLE_PERIOD: Duration = Duration::from_millis(20);
const MOTION_LED_ON: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct Sample {
    pub seq: u32,
    pub t_ms: u64,
    pub reading: Reading,
    /// Significant-motion events since boot.
    pub motion_count: u32,
}

/// Sensor → network. Both ends are tasks on the same thread-mode executor,
/// so the cheap thread-mode mutex is sufficient (no ISR touches it).
pub static SAMPLES: Channel<ThreadModeRawMutex, Sample, 32> = Channel::new();

#[embassy_executor::task]
pub async fn sensor_task(
    mut imu: Lsm6dsl<SensorI2c>,
    mut int1: ExtiInput<'static, Async>,
    mut motion_led: Output<'static>,
) {
    // Blocking I2C inside an async task: one burst is ~0.4 ms at 400 kHz,
    // short enough not to disturb the network task. Async I2C would need DMA.
    loop {
        let setup = imu
            .init()
            .and_then(|()| imu.enable_significant_motion(lsm6dsl::SIGNIFICANT_MOTION_STEPS));
        match setup {
            Ok(()) => break,
            Err(e) => {
                error!("LSM6DSL init failed: {} (retrying in 1 s)", e);
                Timer::after_secs(1).await;
            }
        }
    }
    info!(
        "LSM6DSL ready: 104 Hz, ±2 g, ±2000 dps, significant motion after {} steps",
        lsm6dsl::SIGNIFICANT_MOTION_STEPS
    );

    let mut ticker = Ticker::every(SAMPLE_PERIOD);
    let mut seq: u32 = 0;
    let mut motion_count: u32 = 0;
    let mut led_off_at: Option<Instant> = None;

    loop {
        // Keep ONE edge future alive across many ticks. Re-creating it inside
        // `select` every tick would disarm EXTI11 between iterations and could
        // miss a short INT1 pulse that lands in that gap.
        let mut edge = pin!(int1.wait_for_rising_edge());
        // Sample on every tick; leave the loop when INT1 rises instead.
        while let Either::First(()) = select(ticker.next(), edge.as_mut()).await {
            match imu.read() {
                Ok(reading) => {
                    let sample = Sample {
                        seq,
                        t_ms: Instant::now().as_millis(),
                        reading,
                        motion_count,
                    };
                    // Full channel = nobody is draining it (no client). Dropping is intended.
                    let _ = SAMPLES.try_send(sample);
                    seq = seq.wrapping_add(1);
                }
                Err(e) => warn!("IMU read failed: {}", e),
            }
            if led_off_at.is_some_and(|t| Instant::now() >= t) {
                motion_led.set_low();
                led_off_at = None;
            }
        }

        match imu.ack_significant_motion() {
            Ok(true) => {
                motion_count = motion_count.wrapping_add(1);
                info!("significant motion #{}", motion_count);
                motion_led.set_high();
                led_off_at = Some(Instant::now() + MOTION_LED_ON);
            }
            Ok(false) => debug!("INT1 edge without SIGN_MOTION_IA"),
            Err(e) => warn!("FUNC_SRC1 read failed: {}", e),
        }
    }
}
