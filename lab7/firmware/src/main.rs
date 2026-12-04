#![no_std]
#![no_main]

//! Lab 7 firmware — B-L475E-IOT01A microphone sampling, observed on two GPIOs.
//!
//! MP34DT01 → DFSDM1 (channel 2, filter 0) → DMA1 channel 4 → 32-word circular
//! buffer. When a half of it is ready, the half is converted into the matching half
//! of `pcm` (the Mbed demo's PCM_Buffer) and a pin toggles:
//!
//!   top half    PD14 (Arduino D2)
//!   bottom half PB0  (Arduino D3)
//!
//! Each pin's frequency × 64 is the audio sampling frequency, about 15,997 Hz.
//! Runs forever from boot; the audio itself is discarded.

mod dfsdm;

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_stm32::dma::{self, Channel, Priority, ReadableRingBuffer, TransferOptions};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::rcc::mux::Sai1sel;
use embassy_stm32::rcc::{self, LsConfig};
use embassy_stm32::{bind_interrupts, pac, peripherals};
use embassy_time::Instant;
use {defmt_rtt as _, panic_probe as _};

use crate::dfsdm::{FLT0RDATAR, Microphone};

bind_interrupts!(struct Irqs {
    DMA1_CHANNEL4 => dma::InterruptHandler<peripherals::DMA1_CH4>;
});

/// PCM_BUFFER_LEN in the demo is 64 bytes: 32 samples of mono 16-bit audio.
const PCM_SAMPLES: usize = 32;
const HALF: usize = PCM_SAMPLES / 2;
/// DFSDM1_FLT0 on DMA1 channel 4 is request 0 (CSELR).
const DMA_REQUEST_DFSDM1_FLT0: u8 = 0;
/// The register block counts channels from 0, so channel 4 is index 3.
const DMA1_CH4_INDEX: usize = 3;

/// Same clock tree as the Mbed demo, with MSI locked to the 32.768 kHz crystal
/// (embassy enables MSI PLL mode when LSE is on):
///   SYSCLK = 48 MHz / 6 × 20 / 2 = 80 MHz
///   SAI1   = 48 MHz / 6 × 43 / 7 = 49.142857 MHz, the DFSDM audio clock
/// On this chip PLLSAI1 shares the main PLL's source and M divider.
fn clocks() -> embassy_stm32::Config {
    let mut config = embassy_stm32::Config::default();
    config.rcc.ls = LsConfig::default_lse();
    config.rcc.msi = Some(rcc::MSIRange::RANGE48M);
    config.rcc.pll = Some(rcc::Pll {
        source: rcc::PllSource::MSI,
        prediv: rcc::PllPreDiv::DIV6,
        mul: rcc::PllMul::MUL20,
        divp: None,
        divq: None,
        divr: Some(rcc::PllRDiv::DIV2),
    });
    config.rcc.pllsai1 = Some(rcc::Pll {
        source: rcc::PllSource::MSI,
        prediv: rcc::PllPreDiv::DIV6,
        mul: rcc::PllMul::MUL43,
        divp: Some(rcc::PllPDiv::DIV7),
        divq: None,
        divr: None,
    });
    config.rcc.mux.sai1sel = Sai1sel::PLLSAI1_P;
    config.rcc.sys = rcc::Sysclk::PLL1_R;
    config
}

/// The BSP's conversion: drop RDATAR's 8 status bits, saturate to 16 bits.
fn to_pcm(raw: &[u32; HALF], pcm: &mut [i16]) {
    for (out, &word) in pcm.iter_mut().zip(raw) {
        *out = ((word as i32) / 256).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // embassy raises the running MSI to 48 MHz before it programs the flash wait
    // states. At the reset value of 0 wait states the core then fetches garbage and
    // locks up, so start from the maximum; init() lowers it to the right value.
    pac::FLASH.acr().modify(|w| w.set_latency(4));
    while pac::FLASH.acr().read().latency() != 4 {}

    let p = embassy_stm32::init(clocks());
    info!("lab7 firmware up");

    let mut top_half_pin = Output::new(p.PD14, Level::Low, Speed::Medium);
    let mut bottom_half_pin = Output::new(p.PB0, Level::Low, Speed::Medium);

    let mut mic = Microphone::new(p.PE9, p.PE7);

    let mut dma_buf = [0u32; PCM_SAMPLES];
    let mut options = TransferOptions::default();
    options.priority = Priority::High;
    // SAFETY: FLT0RDATAR is a valid 32-bit peripheral register and DFSDM1_FLT0 is
    // this channel's request; `ring` borrows `dma_buf` for as long as it runs.
    let mut ring = unsafe {
        ReadableRingBuffer::new(
            Channel::new(p.DMA1_CH4, Irqs),
            DMA_REQUEST_DFSDM1_FLT0,
            FLT0RDATAR,
            &mut dma_buf,
            options,
        )
    };
    ring.set_alignment(HALF); // every read starts at the start of a half, even after an overrun
    ring.start();
    mic.start();
    info!("sampling; top half toggles PD14 (D2), bottom half toggles PB0 (D3)");

    let mut raw = [0u32; HALF];
    let mut pcm = [0i16; PCM_SAMPLES];
    let mut events: u32 = 0;
    let mut since = Instant::now();

    loop {
        // Returns once per half: the DMA's half-transfer or transfer-complete interrupt
        // wakes this task. If something stopped the CPU for over 2 ms (a debugger does),
        // the DMA has lapped us; the ring buffer has resynchronized itself by then.
        if ring.read_exact(&mut raw).await.is_err() {
            warn!("DMA overrun: samples lost, continuing");
            continue;
        }

        // CNDTR counts down from 32 as the DMA fills the buffer. If it is now writing
        // the bottom half (CNDTR 16..=1), the top half is the one that just completed.
        if pac::DMA1.ch(DMA1_CH4_INDEX).ndtr().read().ndt() as usize <= HALF {
            to_pcm(&raw, &mut pcm[..HALF]);
            top_half_pin.toggle();
        } else {
            to_pcm(&raw, &mut pcm[HALF..]);
            bottom_half_pin.toggle();
        }

        // Sanity check over RTT only: are events arriving, is the microphone alive?
        events += 1;
        if since.elapsed().as_secs() >= 1 {
            let now = Instant::now();
            let peak = pcm.iter().map(|s| s.unsigned_abs()).max().unwrap_or(0);
            let samples = u64::from(events) * HALF as u64;
            let hz = samples * 1_000_000 / (now - since).as_micros();
            info!(
                "{} half-buffer events, about {} samples/s, last peak {}",
                events, hz, peak
            );
            events = 0;
            since = now;
        }
    }
}
