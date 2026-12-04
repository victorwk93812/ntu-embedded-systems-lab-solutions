#![no_std]
#![no_main]

//! Lab 4 firmware — B-L475E-IOT01A as a BLE GATT server.
//!
//! LSM6DSL (I2C2) → sensor task → channel → BLE task → SPBTLE-RF (SPI3) →
//! notifications to the client. The client writes the sampling frequency,
//! which flows back BLE task → signal → sensor task.
//!
//! Pin map (ST's STM32CubeL4 B-L475E-IOT01A BLE examples, Zephyr DTS):
//!   I2C2    SCL PB10, SDA PB11              LSM6DSL @ 0x6A
//!   SPI3    SCK PC10, MISO PC11, MOSI PC12
//!   SPBTLE-RF  CS PD13, IRQ PE6 (EXTI6 → EXTI9_5), RESET PA8
//!   other SPI3 devices: Wi-Fi CS PE0, sub-GHz CS PB5 (held high = deselected)
//!   LD2 PB14: on while a client is connected

mod ble;
mod bluenrg;
mod lsm6dsl;
mod sensor;

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, i2c, interrupt, rcc, spi};
use {defmt_rtt as _, panic_probe as _};

use crate::bluenrg::BlueNrg;
use crate::lsm6dsl::Lsm6dsl;

// EXTI9_5: SPBTLE-RF IRQ on PE6 (line 6 shares the vector with lines 5..9).
bind_interrupts!(struct Irqs {
    EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
});

/// 80 MHz SYSCLK: HSI16 / 1 × 10 / 2 (same as lab 2).
fn clocks() -> embassy_stm32::Config {
    let mut config = embassy_stm32::Config::default();
    config.rcc.hsi = true;
    config.rcc.pll = Some(rcc::Pll {
        source: rcc::PllSource::HSI,
        prediv: rcc::PllPreDiv::DIV1,
        mul: rcc::PllMul::MUL10,
        divp: None,
        divq: None,
        divr: Some(rcc::PllRDiv::DIV2),
    });
    config.rcc.sys = rcc::Sysclk::PLL1_R;
    config
}

/// A per-board BLE address under ST's `02:80:E1` prefix (the one ST's examples
/// use), with the low 3 bytes folded from the STM32's 96-bit unique ID so that
/// several boards in one lab do not collide.
fn board_address() -> [u8; 6] {
    let uid = embassy_stm32::uid::uid();
    let mut low = [0u8; 3];
    for (i, b) in uid.iter().enumerate() {
        low[i % 3] ^= b;
    }
    [0x02, 0x80, 0xE1, low[0], low[1], low[2]]
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(clocks());
    info!("lab4 firmware up, SYSCLK 80 MHz");

    // ---- sensor ------------------------------------------------------------
    let mut i2c_cfg = i2c::Config::default();
    i2c_cfg.frequency = Hertz::khz(400);
    i2c_cfg.scl_pullup = true;
    i2c_cfg.sda_pullup = true;
    let imu = Lsm6dsl::new(i2c::I2c::new_blocking(p.I2C2, p.PB10, p.PB11, i2c_cfg));

    // ---- BLE module --------------------------------------------------------
    let mut spi_cfg = spi::Config::default();
    spi_cfg.mode = spi::MODE_0;
    spi_cfg.frequency = Hertz::mhz(8); // ST's limit; the divider lands at 5 MHz from 80 MHz
    let spi = spi::Spi::new_blocking(p.SPI3, p.PC10, p.PC12, p.PC11, spi_cfg);
    let cs = Output::new(p.PD13, Level::High, Speed::VeryHigh);
    let rst = Output::new(p.PA8, Level::High, Speed::Low);
    let irq = ExtiInput::new(p.PE6, p.EXTI6, Pull::Down, Irqs);
    let held = [
        Output::new(p.PE0, Level::High, Speed::Low), // ISM43362 Wi-Fi chip select
        Output::new(p.PB5, Level::High, Speed::Low), // SPSGRF-915 sub-GHz chip select
    ];
    let radio = BlueNrg::new(spi, cs, rst, irq);
    let led2 = Output::new(p.PB14, Level::Low, Speed::Low);

    spawner.spawn(sensor::sensor_task(imu).expect("sensor_task is spawned once"));
    spawner.spawn(
        ble::ble_task(radio, led2, board_address(), held).expect("ble_task is spawned once"),
    );
}
