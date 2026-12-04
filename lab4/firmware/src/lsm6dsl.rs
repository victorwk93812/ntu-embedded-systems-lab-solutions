//! Minimal LSM6DSL accelerometer driver (the gyroscope stays powered down).
//!
//! Generic over the `embedded_hal::i2c::I2c` trait, so nothing in this file
//! knows it runs on an STM32. Register addresses and bit positions follow
//! ST's reference driver `lsm6dsl_reg.h` (STMems_Standard_C_drivers).
//! Adapted from lab2's driver.

use embedded_hal::i2c::I2c;

/// 7-bit I2C address with SA0 tied low, as on the B-L475E-IOT01A (0xD4 in 8-bit form).
pub const ADDRESS: u8 = 0x6A;

mod reg {
    pub const WHO_AM_I: u8 = 0x0F;
    pub const CTRL1_XL: u8 = 0x10;
    pub const CTRL3_C: u8 = 0x12;
    pub const OUTX_L_XL: u8 = 0x28;
}

mod bits {
    pub const WHO_AM_I_VALUE: u8 = 0x6A;
    // CTRL3_C: block data update + register address auto-increment
    pub const BDU_IF_INC: u8 = 0x44;
    // CTRL1_XL full scale ±2 g is FS_XL = 00 (bits 3:2), so only the ODR nibble is set.
}

/// 0.061 mg/LSB at ±2 g, kept as an integer ratio so no float code is linked in.
const ACCEL_UG_PER_LSB: i32 = 61;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    /// The I2C transaction failed (NACK, arbitration, timeout).
    Bus,
    /// Something answered at 0x6A but it is not an LSM6DSL.
    WrongId(u8),
}

/// Accelerometer output data rates (CTRL1_XL bits 7:4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Odr {
    Hz12_5 = 0b0001,
    Hz26 = 0b0010,
    Hz52 = 0b0011,
    Hz104 = 0b0100,
}

impl Odr {
    /// The slowest internal rate that is still at least twice the rate we
    /// sample at, so every read sees a fresh conversion.
    pub const fn for_sampling_hz(hz: u16) -> Self {
        match hz {
            0..=6 => Self::Hz12_5,
            7..=13 => Self::Hz26,
            14..=26 => Self::Hz52,
            _ => Self::Hz104,
        }
    }
}

pub struct Lsm6dsl<I> {
    i2c: I,
}

impl<I: I2c> Lsm6dsl<I> {
    pub const fn new(i2c: I) -> Self {
        Self { i2c }
    }

    /// Verify the chip identity, enable BDU + auto-increment, start the accelerometer.
    pub fn init(&mut self, odr: Odr) -> Result<(), Error> {
        let id = self.read_reg(reg::WHO_AM_I)?;
        if id != bits::WHO_AM_I_VALUE {
            return Err(Error::WrongId(id));
        }
        self.write_reg(reg::CTRL3_C, bits::BDU_IF_INC)?;
        self.set_odr(odr)
    }

    /// Change the accelerometer output data rate, keeping ±2 g.
    pub fn set_odr(&mut self, odr: Odr) -> Result<(), Error> {
        self.write_reg(reg::CTRL1_XL, (odr as u8) << 4)
    }

    /// X, Y, Z acceleration in mg, from one 6-byte burst (BDU keeps it coherent).
    pub fn read_accel_mg(&mut self) -> Result<[i16; 3], Error> {
        let mut raw = [0u8; 6];
        self.i2c
            .write_read(ADDRESS, &[reg::OUTX_L_XL], &mut raw)
            .map_err(|_| Error::Bus)?;
        // ±2 g × 1000 fits comfortably in i16.
        Ok([0, 2, 4].map(|i| {
            let lsb = i32::from(i16::from_le_bytes([raw[i], raw[i + 1]]));
            (lsb * ACCEL_UG_PER_LSB / 1000) as i16
        }))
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
}
