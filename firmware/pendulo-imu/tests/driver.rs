//! The driver against a mocked bus, and the mounting against the frame it claims.
#![allow(clippy::unwrap_used, clippy::panic, missing_docs)]

use embassy_futures::block_on;
use embedded_hal_mock::eh1::delay::NoopDelay;
use embedded_hal_mock::eh1::i2c::{Mock, Transaction};
use pendulo_imu::{Config, Error, Mounting, Mpu6500, Sample, regs};
use pendulo_params as params;

const ADDR: u8 = 0x68;

#[test]
fn probes_configures_and_reads() {
    let cfg = Config::robot().unwrap();
    let mut burst = [0u8; 14];
    burst[4..6].copy_from_slice(&(-8192i16).to_be_bytes()); // accel z = -1 g: the chip is upside down
    burst[10..12].copy_from_slice(&(-655i16).to_be_bytes()); // gyro y
    let bus = Mock::new(&[
        Transaction::write_read(ADDR, vec![regs::WHO_AM_I], vec![0x70]),
        Transaction::write(ADDR, vec![regs::PWR_MGMT_1, 0x80]),
        Transaction::write(ADDR, vec![regs::PWR_MGMT_1, 0x01]),
        Transaction::write(ADDR, vec![regs::PWR_MGMT_2, 0x00]),
        Transaction::write(ADDR, vec![regs::SMPLRT_DIV, 0x00]),
        Transaction::write(ADDR, vec![regs::CONFIG, 0x03]),
        Transaction::write(ADDR, vec![regs::GYRO_CONFIG, 0x08]),
        Transaction::write(ADDR, vec![regs::ACCEL_CONFIG, 0x08]),
        Transaction::write(ADDR, vec![regs::ACCEL_CONFIG2, 0x03]),
        Transaction::write_read(ADDR, vec![regs::ACCEL_XOUT_H], burst.to_vec()),
    ]);
    let mut check = bus.clone();
    let Ok(mut imu) = block_on(Mpu6500::probe(bus, ADDR, &params::IMU_WHO_AM_I)) else {
        panic!("probe failed")
    };
    assert_eq!(imu.who_am_i(), 0x70);
    block_on(imu.init(cfg, &mut NoopDelay)).unwrap();
    let sample = block_on(imu.read()).unwrap();
    let r = Mounting::robot(cfg).apply(&sample);
    // Upright and still, rotating forward at 10 deg/s.
    assert!((r.az_m_s2 - 9.806_65).abs() < 1e-3, "{r:?}");
    assert!(r.ax_m_s2.abs() < 1e-6);
    assert!((r.gyro_rad_s - 10.0_f32.to_radians()).abs() < 1e-3, "{r:?}");
    check.done();
}

#[test]
fn a_foreign_chip_is_refused() {
    let bus = Mock::new(&[Transaction::write_read(ADDR, vec![regs::WHO_AM_I], vec![0x12])]);
    let mut check = bus.clone();
    assert!(matches!(
        block_on(Mpu6500::probe(bus, ADDR, &params::IMU_WHO_AM_I)),
        Err((_, Error::UnknownChip(0x12)))
    ));
    check.done();
}

#[test]
fn ranges_the_chip_does_not_have_are_refused() {
    assert!(Config::new(3, 500, 41).is_none());
    assert!(Config::new(4, 600, 41).is_none());
    assert!(Config::new(4, 500, 40).is_none());
}

/// The pitch axis must be the cross product of up and forward, with the mounting signs: if
/// `params.toml` is edited so the three no longer describe one rigid chip, this fails.
#[test]
fn the_three_axes_describe_one_right_handed_frame() {
    let unit = |(axis, sign): (usize, f32)| {
        let mut v = [0.0f32; 3];
        v[axis] = sign;
        v
    };
    let (x, z, y) = (
        unit(params::IMU_FORWARD),
        unit(params::IMU_UP),
        unit(params::IMU_PITCH),
    );
    let cross = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    assert_eq!(cross, y);
}

#[test]
fn leaning_forward_reads_as_positive_tilt() {
    let m = Mounting::robot(Config::robot().unwrap());
    // Leaning forward by 0.1 rad at rest: specific force (up, world) seen in the body frame is
    // ax = -g sin, az = g cos. Build the chip-frame counts for that and convert back.
    let (ax, az) = (-9.806_65 * 0.1_f32.sin(), 9.806_65 * 0.1_f32.cos());
    let mut accel = [0i16; 3];
    accel[m.forward.0] = (m.forward.1 * ax / m.accel_scale) as i16;
    accel[m.up.0] = (m.up.1 * az / m.accel_scale) as i16;
    let r = m.apply(&Sample {
        accel,
        ..Sample::default()
    });
    assert!(((-r.ax_m_s2).atan2(r.az_m_s2) - 0.1).abs() < 1e-3);
}
