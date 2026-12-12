// Original source: https://github.com/rubberduck203/stm32f3-discovery/blob/45c7f1b4375d6c4b7ab4f70d5699323d6feb98cc/src/compass.rs
// SPDX-License-Identifier: MIT or Apache-2.0

use embedded_hal::i2c::{ErrorKind, ErrorType, NoAcknowledgeSource, Operation};
use lsm303dlhc_ng::{I16x3, MagOdr};
use lsm303dlhc_registers::accel::AccelOdr;
use lsm303dlhc_registers::mag::StatusRegisterM;
use stm32f3xx_hal::gpio;
use stm32f3xx_hal::gpio::{gpiob, OpenDrain};
use stm32f3xx_hal::hal::blocking::i2c::{Read, Write, WriteRead};
use stm32f3xx_hal::i2c;
use stm32f3xx_hal::pac;
use stm32f3xx_hal::prelude::*;
use stm32f3xx_hal::rcc;

type I2cType = i2c::I2c<
    pac::I2C1,
    (
        gpiob::PB6<gpio::AF4<OpenDrain>>,
        gpiob::PB7<gpio::AF4<OpenDrain>>,
    ),
>;

type Lsm303 = lsm303dlhc_ng::LSM303DLHC<CompassI2c>;

/// A compass error.
pub type CompassError = lsm303dlhc_ng::Error<I2cError>;

/// An I2C error of the `stm32f3xx-hal` bus.
#[derive(Debug)]
pub struct I2cError(pub i2c::Error);

impl defmt::Format for I2cError {
    fn format(&self, fmt: defmt::Formatter) {
        match self.0 {
            i2c::Error::Arbitration => defmt::write!(fmt, "I2C arbitration error"),
            i2c::Error::Bus => defmt::write!(fmt, "I2C bus error"),
            i2c::Error::Busy => defmt::write!(fmt, "I2C bus busy"),
            i2c::Error::Nack => defmt::write!(fmt, "I2C NACK"),
            _ => defmt::write!(fmt, "Unknown I2C error"),
        }
    }
}

impl embedded_hal::i2c::Error for I2cError {
    fn kind(&self) -> ErrorKind {
        match self.0 {
            i2c::Error::Arbitration => ErrorKind::ArbitrationLoss,
            i2c::Error::Bus => ErrorKind::Bus,
            i2c::Error::Nack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown),
            _ => ErrorKind::Other,
        }
    }
}

/// The I2C bus as an embedded-hal 1.0 [`embedded_hal::i2c::I2c`].
///
/// `stm32f3xx-hal` 0.10 only implements the embedded-hal 0.2 traits.
pub struct CompassI2c(I2cType);

impl ErrorType for CompassI2c {
    type Error = I2cError;
}

impl embedded_hal::i2c::I2c for CompassI2c {
    fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), I2cError> {
        self.0.read(address, read).map_err(I2cError)
    }

    fn write(&mut self, address: u8, write: &[u8]) -> Result<(), I2cError> {
        self.0.write(address, write).map_err(I2cError)
    }

    fn write_read(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), I2cError> {
        self.0.write_read(address, write, read).map_err(I2cError)
    }

    // shortcut: a write followed by a read becomes one repeated-start transfer, any other
    // sequence runs as separate transfers; the LSM303DLHC driver only issues those two shapes.
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), I2cError> {
        let mut ops = operations.iter_mut().peekable();
        while let Some(op) = ops.next() {
            match op {
                Operation::Write(write) => {
                    if let Some(Operation::Read(read)) = ops.peek_mut() {
                        self.write_read(address, write, read)?;
                        ops.next();
                    } else {
                        self.write(address, write)?;
                    }
                }
                Operation::Read(read) => self.read(address, read)?,
            }
        }
        Ok(())
    }
}

pub struct Compass {
    lsm303dlhc: Lsm303,
}

impl Compass {
    /// Initialize the onboard Lsm303dhlc e-Compass
    #[allow(clippy::too_many_arguments)]
    pub fn new<Pb6Mode, Pb7Mode>(
        pb6: gpiob::PB6<Pb6Mode>,
        pb7: gpiob::PB7<Pb7Mode>,
        mode: &mut gpiob::MODER,
        otype: &mut gpiob::OTYPER,
        alternate_function_low: &mut gpiob::AFRL,
        i2c1: pac::I2C1,
        clocks: rcc::Clocks,
        advanced_periph_bus: &mut rcc::APB1,
    ) -> Result<Self, CompassError> {
        /*
         * Pinout:
         * PB6 -> SCL (clock)
         * PB7 -> SDA (data)
         * PE2 -> DRDY (magnetometer data ready)
         * PE4 -> INT1 (configurable interrupt 1)
         * PE5 -> INT2 (configurable interrupt 2)
         * lsm303hdlc driver uses continuous mode, so no need to wait for interrupts on DRDY
         */
        let scl = pb6.into_af_open_drain(mode, otype, alternate_function_low);
        let sda = pb7.into_af_open_drain(mode, otype, alternate_function_low);
        let i2c = i2c::I2c::new(i2c1, (scl, sda), 400_000.Hz(), clocks, advanced_periph_bus);

        // NOTE: When changing the sensor values here, make sure to also change the sensor identification
        //       in SensorOutBuffer.
        let mut lsm303dhlc = Lsm303::new(CompassI2c(i2c))?;

        // Enable accelerometer data ready on PE4.
        lsm303dhlc.accel_drdy(true)?;

        Ok(Compass {
            lsm303dlhc: lsm303dhlc,
        })
    }

    /// Read the raw magnetometer data
    pub fn mag_raw(&mut self) -> Result<I16x3, CompassError> {
        self.lsm303dlhc.mag_raw()
    }

    /// Read the raw accelerometer data
    pub fn accel_raw(&mut self) -> Result<I16x3, CompassError> {
        self.lsm303dlhc.accel_raw()
    }

    /// Read the raw magnetometer data
    #[allow(unused)]
    pub fn mag_status(&mut self) -> Result<StatusRegisterM, CompassError> {
        let reg: StatusRegisterM = self.lsm303dlhc.read_register()?;
        Ok(reg)
    }

    /// Make the sensor absurdly slow.
    pub fn slowpoke(&mut self) -> Result<(), CompassError> {
        self.lsm303dlhc.accel_odr(AccelOdr::Hz1)?;
        self.lsm303dlhc.mag_odr(MagOdr::Hz1_5)
    }

    pub fn identify(&mut self) -> Result<bool, CompassError> {
        self.lsm303dlhc.identify()
    }

    /// To obtain float readings, divide by 8 LSB/°C and add an offset, presumably 20°C or 25°C.
    pub fn temp_raw(&mut self) -> Result<i16, CompassError> {
        self.lsm303dlhc.temp_raw()
    }

    /// Consume the Compass and return the underlying Lsm303dhlc
    #[allow(unused)]
    pub fn into_lsm303dlhc(self) -> Lsm303 {
        self.lsm303dlhc
    }
}
