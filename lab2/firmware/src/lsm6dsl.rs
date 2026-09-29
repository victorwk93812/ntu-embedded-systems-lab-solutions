//! Minimal LSM6DSL accelerometer + gyroscope driver.
//!
//! Generic over the `embedded_hal::i2c::I2c` trait, so nothing in this file
//! knows it runs on an STM32: the same code works on any MCU whose HAL
//! implements embedded-hal 1.0. Register addresses and bit positions follow
//! ST's reference driver `lsm6dsl_reg.h` (STMems_Standard_C_drivers).

use embedded_hal::i2c::I2c;

/// 7-bit I2C address with SA0 tied low, as on the B-L475E-IOT01A (0xD4 in 8-bit form).
pub const ADDRESS: u8 = 0x6A;

/// Steps the embedded pedometer must count before "significant motion" fires.
/// Lower is more sensitive. Shake the board up and down in a walking rhythm to trigger.
pub const SIGNIFICANT_MOTION_STEPS: u8 = 3;

mod reg {
    pub const FUNC_CFG_ACCESS: u8 = 0x01;
    pub const INT1_CTRL: u8 = 0x0D;
    pub const WHO_AM_I: u8 = 0x0F;
    pub const CTRL1_XL: u8 = 0x10;
    pub const CTRL2_G: u8 = 0x11;
    pub const CTRL3_C: u8 = 0x12;
    pub const CTRL10_C: u8 = 0x19;
    pub const OUT_TEMP_L: u8 = 0x20;
    pub const FUNC_SRC1: u8 = 0x53;
    /// Embedded-function register bank A (reached through FUNC_CFG_ACCESS).
    pub const BANK_A_SM_THS: u8 = 0x13;
}

mod bits {
    pub const WHO_AM_I_VALUE: u8 = 0x6A;
    // FUNC_CFG_ACCESS
    pub const BANK_USER: u8 = 0x00;
    pub const BANK_A: u8 = 0x80;
    // CTRL1_XL: ODR 104 Hz (0100 << 4), full scale ±2 g (00 << 2)
    pub const XL_104HZ_2G: u8 = 0x40;
    // CTRL2_G: ODR 104 Hz (0100 << 4), full scale ±2000 dps (11 << 2)
    pub const G_104HZ_2000DPS: u8 = 0x4C;
    // CTRL3_C: block data update + register address auto-increment
    pub const BDU_IF_INC: u8 = 0x44;
    // CTRL10_C
    pub const SIGN_MOTION_EN: u8 = 1 << 0;
    pub const PEDO_RST_STEP: u8 = 1 << 1;
    pub const FUNC_EN: u8 = 1 << 2;
    // INT1_CTRL
    pub const INT1_SIGN_MOT: u8 = 1 << 6;
    // FUNC_SRC1
    pub const SIGN_MOTION_IA: u8 = 1 << 6;
}

/// Sensitivities for the ranges configured above (datasheet / `lsm6dsl_reg.c`).
/// Kept as integer ratios so no float code is linked in.
const ACCEL_UG_PER_LSB: i32 = 61; // 0.061 mg/LSB at ±2 g
const GYRO_MDPS_PER_LSB: i32 = 70; // 70 mdps/LSB at ±2000 dps

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    /// The I2C transaction failed (NACK, arbitration, timeout).
    Bus,
    /// Something answered at 0x6A but it is not an LSM6DSL.
    WrongId(u8),
}

/// One converted sample. Integer engineering units keep the MCU side float-free
/// and make the wire format exact.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct Reading {
    pub accel_mg: [i32; 3],
    pub gyro_mdps: [i32; 3],
    pub temp_centi_c: i32,
}

pub struct Lsm6dsl<I> {
    i2c: I,
}

impl<I: I2c> Lsm6dsl<I> {
    pub const fn new(i2c: I) -> Self {
        Self { i2c }
    }

    /// Verify the chip identity and start both sensors at 104 Hz.
    pub fn init(&mut self) -> Result<(), Error> {
        let id = self.read_reg(reg::WHO_AM_I)?;
        if id != bits::WHO_AM_I_VALUE {
            return Err(Error::WrongId(id));
        }
        self.write_reg(reg::CTRL3_C, bits::BDU_IF_INC)?;
        self.write_reg(reg::CTRL1_XL, bits::XL_104HZ_2G)?;
        self.write_reg(reg::CTRL2_G, bits::G_104HZ_2000DPS)?;
        Ok(())
    }

    /// Temperature, gyro and accel in one 14-byte burst starting at OUT_TEMP_L.
    /// With BDU set, all bytes belong to the same conversion.
    pub fn read(&mut self) -> Result<Reading, Error> {
        let mut raw = [0u8; 14];
        self.i2c
            .write_read(ADDRESS, &[reg::OUT_TEMP_L], &mut raw)
            .map_err(|_| Error::Bus)?;
        let word = |i: usize| i32::from(i16::from_le_bytes([raw[i], raw[i + 1]]));
        Ok(Reading {
            // 25 °C + raw / 256, in hundredths of a degree
            temp_centi_c: 2500 + word(0) * 100 / 256,
            gyro_mdps: [2, 4, 6].map(|i| word(i) * GYRO_MDPS_PER_LSB),
            accel_mg: [8, 10, 12].map(|i| word(i) * ACCEL_UG_PER_LSB / 1000),
        })
    }

    /// Route the embedded significant-motion detector to the INT1 pin.
    ///
    /// Mirrors the three STdC driver calls a C solution would make:
    /// `lsm6dsl_motion_threshold_set`, `lsm6dsl_motion_sens_set`,
    /// `lsm6dsl_pin_int1_route_set(.int1_sign_mot = 1)`.
    /// The detector runs on the accelerometer only and needs ODR ≥ 26 Hz.
    pub fn enable_significant_motion(&mut self, threshold_steps: u8) -> Result<(), Error> {
        // SM_THS lives in embedded bank A; always switch back even if the write fails,
        // otherwise every later register access would hit the wrong bank.
        self.write_reg(reg::FUNC_CFG_ACCESS, bits::BANK_A)?;
        let threshold = self.write_reg(reg::BANK_A_SM_THS, threshold_steps);
        self.write_reg(reg::FUNC_CFG_ACCESS, bits::BANK_USER)?;
        threshold?;

        self.modify_reg(reg::CTRL10_C, |v| v | bits::FUNC_EN | bits::SIGN_MOTION_EN)?;
        self.modify_reg(reg::INT1_CTRL, |v| v | bits::INT1_SIGN_MOT)?;
        Ok(())
    }

    /// Called after an INT1 edge. Returns whether it really was significant
    /// motion, and if so resets the step counter so the next event needs fresh steps.
    pub fn ack_significant_motion(&mut self) -> Result<bool, Error> {
        let src = self.read_reg(reg::FUNC_SRC1)?;
        let hit = src & bits::SIGN_MOTION_IA != 0;
        if hit {
            self.modify_reg(reg::CTRL10_C, |v| v | bits::PEDO_RST_STEP)?;
            self.modify_reg(reg::CTRL10_C, |v| v & !bits::PEDO_RST_STEP)?;
        }
        Ok(hit)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, Error> {
        let mut v = [0u8];
        self.i2c
            .write_read(ADDRESS, &[reg], &mut v)
            .map_err(|_| Error::Bus)?;
        Ok(v[0])
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Error> {
        self.i2c
            .write(ADDRESS, &[reg, value])
            .map_err(|_| Error::Bus)
    }

    fn modify_reg(&mut self, reg: u8, f: impl FnOnce(u8) -> u8) -> Result<(), Error> {
        let v = self.read_reg(reg)?;
        self.write_reg(reg, f(v))
    }
}
