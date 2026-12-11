//! Probe, configure, read.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

use crate::regs;

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// Bus error: nothing answered (address, pull-ups, a loose wire).
    Bus(E),
    /// Something answered, but its WHO_AM_I is not one this driver accepts (the value read).
    UnknownChip(u8),
    /// The range or filter asked for is not one the chip has.
    BadConfig,
}

/// Register codes for the ranges and the filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Config {
    accel_fs: u8,
    gyro_fs: u8,
    dlpf: u8,
    /// Accelerometer counts per g.
    pub accel_lsb_per_g: f32,
    /// Gyro counts per degree per second.
    pub gyro_lsb_per_dps: f32,
}

impl Config {
    /// From the ranges in engineering units. `None` for a value the chip does not have.
    #[must_use]
    pub const fn new(accel_range_g: u8, gyro_range_dps: u16, dlpf_hz: u8) -> Option<Self> {
        let (accel_fs, accel_lsb_per_g) = match accel_range_g {
            2 => (0, 16384.0),
            4 => (1, 8192.0),
            8 => (2, 4096.0),
            16 => (3, 2048.0),
            _ => return None,
        };
        let (gyro_fs, gyro_lsb_per_dps) = match gyro_range_dps {
            250 => (0, 131.0),
            500 => (1, 65.5),
            1000 => (2, 32.8),
            2000 => (3, 16.4),
            _ => return None,
        };
        let dlpf = match dlpf_hz {
            184 => 1,
            92 => 2,
            41 => 3,
            20 => 4,
            10 => 5,
            5 => 6,
            _ => return None,
        };
        Some(Self {
            accel_fs,
            gyro_fs,
            dlpf,
            accel_lsb_per_g,
            gyro_lsb_per_dps,
        })
    }

    /// What `hardware/params.toml` asks for, which is what the simulator's IMU model assumes.
    #[must_use]
    pub const fn robot() -> Option<Self> {
        Self::new(
            pendulo_params::IMU_ACCEL_RANGE_G,
            pendulo_params::IMU_GYRO_RANGE_DPS,
            pendulo_params::IMU_DLPF_HZ,
        )
    }
}

/// One reading, raw counts, chip axes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sample {
    /// Accelerometer x, y, z.
    pub accel: [i16; 3],
    /// Gyro x, y, z.
    pub gyro: [i16; 3],
    /// Die temperature, raw.
    pub temp: i16,
}

/// The driver.
pub struct Mpu6500<I> {
    i2c: I,
    addr: u8,
    who_am_i: u8,
}

impl<I: I2c> Mpu6500<I> {
    /// Read WHO_AM_I at `addr` and accept the chip if its id is in `accepted`.
    ///
    /// # Errors
    ///
    /// The bus is handed back with [`Error::Bus`] if nothing answers or [`Error::UnknownChip`].
    pub async fn probe(mut i2c: I, addr: u8, accepted: &[u8]) -> Result<Self, (I, Error<I::Error>)> {
        let mut who = [0u8];
        if let Err(e) = i2c.write_read(addr, &[regs::WHO_AM_I], &mut who).await {
            return Err((i2c, Error::Bus(e)));
        }
        if accepted.contains(&who[0]) {
            Ok(Self {
                i2c,
                addr,
                who_am_i: who[0],
            })
        } else {
            Err((i2c, Error::UnknownChip(who[0])))
        }
    }

    /// The id the chip answered with (0x70 for an MPU-6500).
    #[must_use]
    pub const fn who_am_i(&self) -> u8 {
        self.who_am_i
    }

    async fn write(&mut self, reg: u8, v: u8) -> Result<(), Error<I::Error>> {
        self.i2c.write(self.addr, &[reg, v]).await.map_err(Error::Bus)
    }

    /// Reset, wake on the PLL clock, 1 kHz output, ranges and low-pass filters.
    ///
    /// # Errors
    ///
    /// [`Error::Bus`] on any failed write.
    pub async fn init(&mut self, cfg: Config, delay: &mut impl DelayNs) -> Result<(), Error<I::Error>> {
        self.write(regs::PWR_MGMT_1, regs::RESET).await?;
        delay.delay_ms(100).await;
        self.write(regs::PWR_MGMT_1, regs::CLK_PLL).await?;
        self.write(regs::PWR_MGMT_2, 0).await?;
        self.write(regs::SMPLRT_DIV, 0).await?;
        self.write(regs::CONFIG, cfg.dlpf).await?;
        self.write(regs::GYRO_CONFIG, cfg.gyro_fs << 3).await?;
        self.write(regs::ACCEL_CONFIG, cfg.accel_fs << 3).await?;
        self.write(regs::ACCEL_CONFIG2, cfg.dlpf).await?;
        delay.delay_ms(20).await;
        Ok(())
    }

    /// Burst-read accelerometer, temperature and gyro: 14 bytes from ACCEL_XOUT_H.
    ///
    /// # Errors
    ///
    /// [`Error::Bus`] if the transfer fails.
    pub async fn read(&mut self) -> Result<Sample, Error<I::Error>> {
        let mut b = [0u8; 14];
        self.i2c
            .write_read(self.addr, &[regs::ACCEL_XOUT_H], &mut b)
            .await
            .map_err(Error::Bus)?;
        Ok(decode(&b))
    }
}

/// The 14 big-endian bytes of a burst read as a sample.
#[must_use]
pub fn decode(b: &[u8; 14]) -> Sample {
    let w = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
    Sample {
        accel: [w(0), w(2), w(4)],
        temp: w(6),
        gyro: [w(8), w(10), w(12)],
    }
}
