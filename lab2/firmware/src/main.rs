#![no_std]
#![no_main]

//! Lab 2 firmware — B-L475E-IOT01A.
//!
//! LSM6DSL (I2C2) → sensor task → channel → network task → ISM43362 (SPI3) →
//! Wi-Fi → TCP client on the PC. Optional part: LSM6DSL significant-motion
//! interrupt on INT1 (PD11 / EXTI11) → counter carried in every sample.
//!
//! Pin map (UM2153 Table 11, cross-checked with ST's es_wifi_io.c and Zephyr's DTS):
//!   I2C2   SCL PB10, SDA PB11           LSM6DSL @ 0x6A, INT1 → PD11
//!   SPI3   SCK PC10, MISO PC11, MOSI PC12
//!   eS-WiFi CS PE0, DRDY PE1 (EXTI1), RST PE8, BOOT0 PB12, WAKEUP PB13
//!   other SPI3 devices: BLE CS PD13, sub-GHz CS PB5 (held high = deselected)
//!   LD1 PA5 (significant motion), LD2 PB14 (client connected / blinking = waiting)

mod eswifi;
mod lsm6dsl;
mod net;
mod sensor;

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, i2c, interrupt, rcc, spi};
use {defmt_rtt as _, panic_probe as _};

use crate::eswifi::EsWifi;
use crate::lsm6dsl::Lsm6dsl;

// EXTI1: eS-WiFi CMD/DATA READY on PE1.
// EXTI15_10: LSM6DSL INT1 on PD11 (line 11 shares the vector with lines 10..15).
bind_interrupts!(struct Irqs {
    EXTI1 => exti::InterruptHandler<interrupt::typelevel::EXTI1>;
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
});

/// 80 MHz SYSCLK: HSI16 / 1 × 10 / 2. The default 4 MHz MSI would cap SPI at 2 MHz.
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

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(clocks());
    info!("lab2 firmware up, SYSCLK 80 MHz");

    // ---- sensor side -------------------------------------------------------
    let mut i2c_cfg = i2c::Config::default();
    i2c_cfg.frequency = Hertz::khz(400);
    i2c_cfg.scl_pullup = true;
    i2c_cfg.sda_pullup = true;
    let i2c = i2c::I2c::new_blocking(p.I2C2, p.PB10, p.PB11, i2c_cfg);
    let imu = Lsm6dsl::new(i2c);
    // INT1 is push-pull, active high: no pull needed.
    let int1 = ExtiInput::new(p.PD11, p.EXTI11, Pull::None, Irqs);
    let led1 = Output::new(p.PA5, Level::Low, Speed::Low);

    // ---- Wi-Fi side --------------------------------------------------------
    let mut spi_cfg = spi::Config::default();
    spi_cfg.mode = spi::MODE_0;
    spi_cfg.frequency = Hertz::mhz(5);
    let spi = spi::Spi::new_blocking(p.SPI3, p.PC10, p.PC12, p.PC11, spi_cfg);
    let cs = Output::new(p.PE0, Level::High, Speed::VeryHigh);
    let rst = Output::new(p.PE8, Level::High, Speed::Low);
    let drdy = ExtiInput::new(p.PE1, p.EXTI1, Pull::None, Irqs);
    let held = [
        Output::new(p.PB12, Level::Low, Speed::Low), // ISM43362 BOOT0: boot from flash
        Output::new(p.PB13, Level::Low, Speed::Low), // ISM43362 WAKEUP (ST drives it low)
        Output::new(p.PD13, Level::High, Speed::Low), // SPBTLE-RF chip select: off the bus
        Output::new(p.PB5, Level::High, Speed::Low), // SPSGRF-915 chip select: off the bus
    ];
    let wifi = EsWifi::new(spi, cs, rst, drdy);
    let led2 = Output::new(p.PB14, Level::Low, Speed::Low);

    spawner.spawn(sensor::sensor_task(imu, int1, led1).expect("sensor_task is spawned once"));
    spawner.spawn(net::net_task(wifi, led2, held).expect("net_task is spawned once"));
    // main returns; the executor keeps running the two tasks.
}
