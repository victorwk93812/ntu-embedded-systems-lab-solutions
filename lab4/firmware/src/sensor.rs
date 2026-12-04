//! Sensor task: owns the LSM6DSL and samples it at the frequency the BLE
//! client asked for.

use defmt::{error, info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::i2c::{I2c, Master};
use embassy_stm32::mode::Blocking;
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Ticker, Timer};

use crate::lsm6dsl::{Lsm6dsl, Odr};

pub type SensorI2c = I2c<'static, Blocking, Master>;

/// Sampling frequency at boot, and the range a client may choose from.
pub const DEFAULT_HZ: u16 = 10;
pub const MIN_HZ: u16 = 1;
pub const MAX_HZ: u16 = 50;

/// Acceleration in mg, sensor → BLE task. Small on purpose: a notification
/// should carry the newest sample, not a backlog.
pub static SAMPLES: Channel<ThreadModeRawMutex, [i16; 3], 4> = Channel::new();

/// New sampling frequency, BLE task → sensor task. A `Signal` keeps only the
/// latest value, which is exactly right for a setting.
pub static FREQ_HZ: Signal<ThreadModeRawMutex, u16> = Signal::new();

#[embassy_executor::task]
pub async fn sensor_task(mut imu: Lsm6dsl<SensorI2c>) {
    let mut hz = DEFAULT_HZ;
    while let Err(e) = imu.init(Odr::for_sampling_hz(hz)) {
        error!("LSM6DSL init failed: {} (retrying in 1 s)", e);
        Timer::after_secs(1).await;
    }
    info!("LSM6DSL ready, sampling at {} Hz", hz);

    let mut ticker = Ticker::every(period(hz));
    loop {
        match select(ticker.next(), FREQ_HZ.wait()).await {
            Either::First(()) => match imu.read_accel_mg() {
                // Full channel = no client draining it. Dropping is intended.
                Ok(mg) => {
                    let _ = SAMPLES.try_send(mg);
                }
                Err(e) => warn!("accel read failed: {}", e),
            },
            Either::Second(new_hz) => {
                hz = new_hz.clamp(MIN_HZ, MAX_HZ);
                let odr = Odr::for_sampling_hz(hz);
                if let Err(e) = imu.set_odr(odr) {
                    warn!("setting ODR failed: {}", e);
                }
                ticker = Ticker::every(period(hz));
                info!("sampling frequency now {} Hz (sensor ODR {})", hz, odr);
            }
        }
    }
}

fn period(hz: u16) -> Duration {
    Duration::from_hz(u64::from(hz.max(1)))
}
