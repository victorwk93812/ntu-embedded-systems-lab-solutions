//! BLE task: owns the BlueNRG-MS module and LD2.
//!
//! GATT layout (all attributes live inside the module):
//!
//! ```text
//! Service  Accelerometer       5c3a0001-6c2b-4c19-9a43-3e4a5a6f1d10
//!   (a)    Acceleration        5c3a0002-…  READ | NOTIFY        x, y, z: i16 LE, mg (6 bytes)
//!   (b)    Sampling frequency  5c3a0003-…  READ | WRITE | WRITE_NO_RESP   u16 LE, Hz (1..=50)
//! ```

use core::convert::Infallible;

use defmt::{debug, info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::{Async, Blocking};
use embassy_stm32::spi::Spi;
use embassy_stm32::spi::mode::Master;
use embassy_time::Timer;

use crate::bluenrg::{self, BlueNrg, Error, Event, evt_mask, prop};
use crate::sensor::{DEFAULT_HZ, FREQ_HZ, MAX_HZ, MIN_HZ, SAMPLES};

pub type Radio = BlueNrg<
    Spi<'static, Blocking, Master>,
    Output<'static>,
    Output<'static>,
    ExtiInput<'static, Async>,
>;

pub const DEVICE_NAME: &str = "STM32-ACC";
const SERVICE_UUID: u128 = 0x5c3a0001_6c2b_4c19_9a43_3e4a5a6f1d10;
const ACCEL_UUID: u128 = 0x5c3a0002_6c2b_4c19_9a43_3e4a5a6f1d10;
const FREQ_UUID: u128 = 0x5c3a0003_6c2b_4c19_9a43_3e4a5a6f1d10;

/// Advertising interval 50–100 ms (units of 0.625 ms): quick to discover.
const ADV_INTERVAL: (u16, u16) = (0x0050, 0x00A0);

/// Handles returned by the module when the service was built.
struct Gatt {
    service: u16,
    accel: u16,
    freq: u16,
}

impl Gatt {
    fn accel_cccd(&self) -> u16 {
        self.accel + 2
    }
    fn freq_value(&self) -> u16 {
        self.freq + 1
    }
}

#[embassy_executor::task]
pub async fn ble_task(
    mut radio: Radio,
    mut led: Output<'static>,
    address: [u8; 6],
    // Other SPI3 devices' chip selects, kept high (deselected) for the whole run.
    _held: [Output<'static>; 2],
) {
    loop {
        let Err(e) = run(&mut radio, &mut led, address).await;
        warn!("BLE: {} — resetting the module in 2 s", e);
        led.set_low();
        Timer::after_secs(2).await;
    }
}

/// Only returns on an error that needs a module reset.
async fn run(
    radio: &mut Radio,
    led: &mut Output<'static>,
    address: [u8; 6],
) -> Result<Infallible, Error> {
    let gatt = setup(radio, address).await?;
    let mut connection: Option<u16> = None;
    let mut notify = false;
    let mut sent: u32 = 0;
    let mut dropped: u32 = 0;

    loop {
        match select(SAMPLES.receive(), radio.next_event()).await {
            Either::First(mg) => {
                if connection.is_none() || !notify {
                    continue; // nobody listening; the value stays the last one sent
                }
                // x, y, z as little-endian i16: the characteristic's 6-byte format.
                let [x, y, z] = mg.map(i16::to_le_bytes);
                let value = [x[0], x[1], y[0], y[1], z[0], z[1]];
                match radio
                    .update_char_value(gatt.service, gatt.accel, &value)
                    .await
                {
                    Ok(()) => sent += 1,
                    // TX pool full: the link is slower than the sampling rate.
                    Err(Error::Status { status, .. })
                        if status == bluenrg::STATUS_INSUFFICIENT_RESOURCES =>
                    {
                        dropped += 1;
                    }
                    Err(e) => return Err(e),
                }
            }
            Either::Second(event) => match event? {
                Event::Connected { handle, status: 0 } => {
                    info!("connected (handle {:#06x})", handle);
                    connection = Some(handle);
                    led.set_high();
                }
                Event::Connected { status, .. } => {
                    warn!("connection attempt failed, status {:#04x}", status)
                }
                Event::Disconnected { reason, .. } => {
                    info!(
                        "disconnected (reason {:#04x}); {} notifications sent, {} dropped",
                        reason, sent, dropped
                    );
                    connection = None;
                    notify = false;
                    sent = 0;
                    dropped = 0;
                    led.set_low();
                    radio
                        .start_advertising(DEVICE_NAME, ADV_INTERVAL.0, ADV_INTERVAL.1)
                        .await?;
                    info!("advertising as \"{}\"", DEVICE_NAME);
                }
                Event::AttributeModified { attr, data, .. } if attr == gatt.accel_cccd() => {
                    notify = data.first().is_some_and(|b| b & 0x01 != 0);
                    info!(
                        "client {} notifications",
                        if notify { "enabled" } else { "disabled" }
                    );
                }
                Event::AttributeModified { attr, data, .. } if attr == gatt.freq_value() => {
                    // Accept 1 or 2 bytes, little-endian; clamp to what we support.
                    let requested = match data.as_slice() {
                        [lo] => u16::from(*lo),
                        [lo, hi, ..] => u16::from_le_bytes([*lo, *hi]),
                        [] => DEFAULT_HZ,
                    };
                    let hz = requested.clamp(MIN_HZ, MAX_HZ);
                    info!(
                        "client set sampling frequency {} Hz (applied {} Hz)",
                        requested, hz
                    );
                    FREQ_HZ.signal(hz);
                    // Store the applied value so a read-back shows what is in effect.
                    radio
                        .update_char_value(gatt.service, gatt.freq, &hz.to_le_bytes())
                        .await?;
                }
                Event::AttributeModified { attr, .. } => {
                    // e.g. BlueZ enabling the GAP "Service Changed" indication on connect
                    debug!("client wrote attribute {:#06x} outside our service", attr);
                }
                Event::TxPoolAvailable | Event::HalInitialized { .. } | Event::Other { .. } => {}
            },
        }
    }
}

/// Bring-up in ST's order: public address first (must be the first command
/// after reset), then GATT/GAP, our service, and advertising.
async fn setup(radio: &mut Radio, address: [u8; 6]) -> Result<Gatt, Error> {
    let reason = radio.reset().await?;
    info!("BlueNRG-MS booted (reason {})", reason);

    radio.set_public_address(address).await?;
    let v = radio.read_version().await?;
    info!(
        "BlueNRG-MS hw {:#04x}, stack {}.{}.{} (char length field: {} bytes)",
        v.hw,
        v.major,
        v.minor,
        v.patch,
        if v.has_u16_char_len() { 2 } else { 1 }
    );
    info!(
        "address {:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        address[0], address[1], address[2], address[3], address[4], address[5]
    );

    radio.gatt_init().await?;
    let name = DEVICE_NAME.as_bytes();
    let (gap_service, name_char) = radio.gap_init_peripheral(name.len() as u8).await?;
    radio
        .update_char_value(gap_service, name_char, name)
        .await?;

    // 7 attribute records: (a) declaration + value + CCCD, (b) declaration + value, + slack.
    let service = radio.add_service_128(SERVICE_UUID, 7).await?;
    let accel = radio
        .add_char_128(
            service,
            ACCEL_UUID,
            6,
            prop::READ | prop::NOTIFY,
            evt_mask::NONE,
        )
        .await?;
    let freq = radio
        .add_char_128(
            service,
            FREQ_UUID,
            2,
            prop::READ | prop::WRITE | prop::WRITE_WITHOUT_RESP,
            evt_mask::ATTRIBUTE_WRITE,
        )
        .await?;
    let gatt = Gatt {
        service,
        accel,
        freq,
    };
    info!(
        "GATT: service {:#06x}, acceleration {:#06x} (value {:#06x}, CCCD {:#06x}), frequency {:#06x} (value {:#06x})",
        service,
        accel,
        accel + 1,
        gatt.accel_cccd(),
        freq,
        gatt.freq_value()
    );

    radio.update_char_value(service, accel, &[0; 6]).await?;
    radio
        .update_char_value(service, freq, &DEFAULT_HZ.to_le_bytes())
        .await?;
    FREQ_HZ.signal(DEFAULT_HZ); // the sensor restarts at the default after a module reset

    radio.set_tx_power(true, 4).await?;
    radio
        .start_advertising(DEVICE_NAME, ADV_INTERVAL.0, ADV_INTERVAL.1)
        .await?;
    info!("advertising as \"{}\"", DEVICE_NAME);
    Ok(gatt)
}
