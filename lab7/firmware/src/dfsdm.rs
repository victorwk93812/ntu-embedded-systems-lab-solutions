//! MP34DT01 microphone input: DFSDM1 channel 2 into filter 0.
//!
//! embassy-stm32 0.6 has no DFSDM driver and stm32-metapac has no DFSDM register
//! block for this chip, so this driver writes the registers directly. Values and
//! order come from the Mbed demo's BSP (`MX_DFSDM1_Init`, 16 kHz settings) and ST's
//! `stm32l4xx_hal_dfsdm.c`; bit positions from ST's `stm32l475xx.h`.
//!
//! The microphone clock is the audio clock (SAI1 kernel clock, 49.142857 MHz from
//! PLLSAI1, see `clocks()` in main.rs) divided by 24 = 2.047619 MHz. In fast
//! continuous mode the filter outputs one sample every FOSR clocks:
//! 2.047619 MHz / 128 = 15,997 Hz.

use core::ptr::{read_volatile, write_volatile};

use embassy_stm32::Peri;
use embassy_stm32::gpio::{AfType, Flex, OutputType, Pin, Speed};
use embassy_stm32::pac;

const DFSDM1: usize = 0x4001_6000;

// Channel y registers sit at DFSDM1 + 0x20 * y.
const CH0CFGR1: *mut u32 = DFSDM1 as *mut u32;
const CH2CFGR1: *mut u32 = (DFSDM1 + 0x40) as *mut u32;
const CH2CFGR2: *mut u32 = (DFSDM1 + 0x44) as *mut u32;
// Filter x registers sit at DFSDM1 + 0x100 + 0x80 * x.
const FLT0CR1: *mut u32 = (DFSDM1 + 0x100) as *mut u32;
const FLT0FCR: *mut u32 = (DFSDM1 + 0x114) as *mut u32;

/// Filter 0 regular data register: the DMA source. Bits 31:8 hold the signed sample.
pub const FLT0RDATAR: *mut u32 = (DFSDM1 + 0x11C) as *mut u32;

// CHyCFGR1. DFSDMEN, CKOUTSRC and CKOUTDIV exist only in CH0CFGR1 and are global.
const DFSDMEN: u32 = 1 << 31;
const CKOUTSRC_AUDIO: u32 = 1 << 30;
const CKOUTDIV_POS: u32 = 16;
const CHEN: u32 = 1 << 7;
const SPICKSEL_INTERNAL: u32 = 0b01 << 2;
const SITP_SPI_FALLING: u32 = 0b01;
// CHyCFGR2
const DTRBS_POS: u32 = 3;
// FLTxCR1
const FAST: u32 = 1 << 29;
const RCH_POS: u32 = 24;
const RDMAEN: u32 = 1 << 21;
const RCONT: u32 = 1 << 18;
const RSWSTART: u32 = 1 << 17;
const DFEN: u32 = 1;
// FLTxFCR
const FORD_POS: u32 = 29;
const FOSR_POS: u32 = 16;

// The BSP's settings for AUDIO_FREQUENCY_16K.
const CLOCK_DIVIDER: u32 = 24;
const RIGHT_SHIFT: u32 = 3;
const SINC_ORDER: u32 = 3;
const OVERSAMPLING: u32 = 128;
const MIC_CHANNEL: u32 = 2;

/// AF6 on PE7 and PE9 selects DFSDM1 (no DFSDM pin traits exist in embassy-stm32).
const AF_DFSDM1: u8 = 6;

pub struct Microphone<'d> {
    // Dropping a Flex returns its pin to the default state, so these stay alive.
    _ckout: Flex<'d>,
    _datin2: Flex<'d>,
}

impl<'d> Microphone<'d> {
    /// Configures everything and starts clocking the microphone, but not the conversions.
    pub fn new(ckout_pe9: Peri<'d, impl Pin>, datin2_pe7: Peri<'d, impl Pin>) -> Self {
        let af = AfType::output(OutputType::PushPull, Speed::VeryHigh);
        let mut ckout = Flex::new(ckout_pe9);
        ckout.set_as_af_unchecked(AF_DFSDM1, af);
        let mut datin2 = Flex::new(datin2_pe7);
        datin2.set_as_af_unchecked(AF_DFSDM1, af);

        pac::RCC.apb2enr().modify(|w| w.set_dfsdmen(true));

        // SAFETY: valid DFSDM1 register addresses on this chip, this driver is their
        // only user, and its clock has just been enabled.
        unsafe {
            // Global: serial clock output from the audio clock. Starts the mic's clock.
            write_volatile(
                CH0CFGR1,
                CKOUTSRC_AUDIO | ((CLOCK_DIVIDER - 1) << CKOUTDIV_POS),
            );
            write_volatile(CH0CFGR1, read_volatile(CH0CFGR1) | DFSDMEN);

            // Channel 2: data from its own pin (DATIN2), latched on the falling edge
            // of the internal clock. Standard packing and external input are 0.
            write_volatile(CH2CFGR1, SPICKSEL_INTERNAL | SITP_SPI_FALLING);
            write_volatile(CH2CFGR2, RIGHT_SHIFT << DTRBS_POS);
            write_volatile(CH2CFGR1, read_volatile(CH2CFGR1) | CHEN);

            // Filter 0: Sinc3, FOSR 128, IOSR 1 (the fields hold ratio - 1).
            write_volatile(
                FLT0FCR,
                (SINC_ORDER << FORD_POS) | ((OVERSAMPLING - 1) << FOSR_POS),
            );
            // Fast continuous conversion of channel 2, each result requesting DMA.
            write_volatile(FLT0CR1, FAST | RDMAEN | RCONT | (MIC_CHANNEL << RCH_POS));
            write_volatile(FLT0CR1, read_volatile(FLT0CR1) | DFEN);
        }

        Self {
            _ckout: ckout,
            _datin2: datin2,
        }
    }

    /// Starts converting. The DMA channel must already be running.
    pub fn start(&mut self) {
        // SAFETY: as in `new`; RSWSTART may be written while DFEN is set.
        unsafe { write_volatile(FLT0CR1, read_volatile(FLT0CR1) | RSWSTART) };
    }
}
