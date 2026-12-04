#![no_std]
#![no_main]

//! Lab 8 firmware — B-L475E-IOT01A: three tasks at three priorities.
//!
//! ```text
//! task 1  sensor_task   high-priority interrupt executor (UART4 vector)  every 10 ms: read LSM6DSL
//!   │ RAW
//! task 2  filter_task   mid-priority interrupt executor (UART5 vector)   low-pass; FFT every 128 samples
//!   │ SAMPLES, SPECTRA
//! task 3  net_task      thread-mode executor (lowest)                    Wi-Fi TCP server to the PC
//! ```
//!
//! Tasks on one embassy executor take turns and have no priorities, so the
//! two time-critical tasks each get an `InterruptExecutor`: their executor runs
//! inside an interrupt handler, and the NVIC lets it preempt anything of lower
//! priority, including the network task's long blocking SPI transfers. UART4
//! and UART5 are unused on this board; their vectors only host the executors.
//!
//! Pin map (as lab 2):
//!   I2C2   SCL PB10, SDA PB11           LSM6DSL @ 0x6A
//!   SPI3   SCK PC10, MISO PC11, MOSI PC12
//!   eS-WiFi CS PE0, DRDY PE1 (EXTI1), RST PE8, BOOT0 PB12, WAKEUP PB13
//!   other SPI3 devices: BLE CS PD13, sub-GHz CS PB5 (held high = deselected)
//!   LD2 PB14 (client connected / blinking = waiting)

mod eswifi;
mod filter;
mod lsm6dsl;
mod net;
mod sensor;

use defmt::{info, unwrap};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, i2c, interrupt, rcc, spi};
use {defmt_rtt as _, panic_probe as _};

use crate::eswifi::EsWifi;
use crate::lsm6dsl::Lsm6dsl;

// EXTI1: eS-WiFi CMD/DATA READY on PE1.
bind_interrupts!(struct Irqs {
    EXTI1 => exti::InterruptHandler<interrupt::typelevel::EXTI1>;
});

// On the NVIC a lower number is more urgent. The time driver's interrupt stays
// at the reset value, 0, above both, so a long FFT never delays a sensor tick.
const SENSOR_PRIORITY: Priority = Priority::P6;
const FILTER_PRIORITY: Priority = Priority::P7;

static EXECUTOR_SENSOR: InterruptExecutor = InterruptExecutor::new();
static EXECUTOR_FILTER: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn UART4() {
    // SAFETY: this vector is used for nothing else.
    unsafe { EXECUTOR_SENSOR.on_interrupt() }
}

#[interrupt]
unsafe fn UART5() {
    // SAFETY: this vector is used for nothing else.
    unsafe { EXECUTOR_FILTER.on_interrupt() }
}

/// 80 MHz SYSCLK: HSI16 / 1 × 10 / 2 (as in labs 2 and 4).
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
    info!("lab8 firmware up, SYSCLK 80 MHz");

    // ---- task 1: sensor, highest priority -----------------------------------
    let mut i2c_cfg = i2c::Config::default();
    i2c_cfg.frequency = Hertz::khz(400);
    i2c_cfg.scl_pullup = true;
    i2c_cfg.sda_pullup = true;
    let imu = Lsm6dsl::new(i2c::I2c::new_blocking(p.I2C2, p.PB10, p.PB11, i2c_cfg));
    interrupt::UART4.set_priority(SENSOR_PRIORITY);
    let sensor_spawner = EXECUTOR_SENSOR.start(interrupt::UART4);
    sensor_spawner.spawn(unwrap!(sensor::sensor_task(imu)));

    // ---- task 2: filter + FFT, middle priority ------------------------------
    interrupt::UART5.set_priority(FILTER_PRIORITY);
    let filter_spawner = EXECUTOR_FILTER.start(interrupt::UART5);
    filter_spawner.spawn(unwrap!(filter::filter_task()));

    // ---- task 3: Wi-Fi, lowest priority (this thread-mode executor) ---------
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
    spawner.spawn(unwrap!(net::net_task(wifi, led2, held)));
}
