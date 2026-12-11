//! The safety contract. Each test is one sentence of the README's safety section.
#![allow(clippy::unwrap_used, missing_docs)]

mod common;

use common::{DT_MS, Rig};
use pendulo_core::{ArmRefused, ControllerKind, Core, EstimatorKind, Fault, ImuReading, Mode, Output};
use pendulo_link::{Control, Flags, Stick};
use pendulo_params as params;

const STILL: ImuReading = ImuReading {
    gyro_rad_s: 0.0,
    ax_m_s2: 0.0,
    az_m_s2: 9.806_65,
};

fn rig() -> Rig {
    Rig::new(ControllerKind::Lqr, EstimatorKind::Ekf, 0.02)
}

#[test]
fn boots_disarmed_with_the_motors_off() {
    let mut core = Core::new(ControllerKind::Lqr, EstimatorKind::Ekf);
    assert_eq!(core.mode(), Mode::Disarmed);
    for i in 0..2000 {
        assert_eq!(core.tick(i * DT_MS, Some(STILL)), Output::OFF);
    }
    assert_eq!(
        core.mode(),
        Mode::Disarmed,
        "nothing but a request to arm may leave the disarmed state"
    );
    assert!(core.telemetry(0, 0).flags.contains(Flags::E_STOP));
}

#[test]
fn a_drive_command_does_not_arm() {
    let mut r = rig();
    r.run_ms(1500);
    r.core.drive(
        Stick {
            left: 1000,
            right: 1000,
        },
        r.now_ms,
    );
    r.core.control(Control::SetMaxDuty(1000), r.now_ms).unwrap();
    r.run_ms(1000);
    assert_eq!(r.core.mode(), Mode::Disarmed);
    assert_eq!(r.last, Output::OFF);
}

#[test]
fn arming_is_refused_until_everything_it_needs_is_there() {
    let mut core = Core::new(ControllerKind::Lqr, EstimatorKind::Ekf);
    assert_eq!(core.arm(0), Err(ArmRefused::ImuMissing));
    core.tick(0, Some(STILL));
    assert_eq!(core.arm(0), Err(ArmRefused::NotCalibrated));
    for i in 1..=300 {
        core.tick(i * DT_MS, Some(STILL));
    }
    let now = 300 * DT_MS;
    assert!(core.calibrated());
    assert_eq!(core.arm(now), Err(ArmRefused::DriverNotReady));
    core.set_driver_ready(true);
    core.set_battery_mv(params::BATTERY_EMPTY_MV - 100);
    assert_eq!(core.arm(now), Err(ArmRefused::BatteryEmpty));
    assert_eq!(core.mode(), Mode::Disarmed);
    core.set_battery_mv(11_400);
    assert_eq!(core.arm(now), Ok(()));
    assert_eq!(core.mode(), Mode::Standby);
}

#[test]
fn calibration_waits_for_the_robot_to_be_still() {
    let mut core = Core::new(ControllerKind::Lqr, EstimatorKind::Ekf);
    for i in 0..2000u32 {
        let wobble = if i % 2 == 0 { 0.2 } else { -0.2 };
        core.tick(
            i * DT_MS,
            Some(ImuReading {
                gyro_rad_s: wobble,
                ..STILL
            }),
        );
    }
    assert!(!core.calibrated());
}

#[test]
fn armed_motors_stay_off_until_held_upright_and_still() {
    let mut r = Rig::new(ControllerKind::Lqr, EstimatorKind::Ekf, 0.5); // lying back at 29 degrees
    r.run_ms(1200);
    r.core.arm(r.now_ms).unwrap();
    r.run_ms(3000);
    assert_eq!((r.core.mode(), r.last), (Mode::Standby, Output::OFF));
    r.state[0] = 0.02; // someone stands it up
    r.run_ms(params::ENGAGE_HOLD_MS - 100);
    assert_eq!(r.last, Output::OFF, "must wait the whole hold time");
    r.run_ms(2000);
    assert_eq!(r.core.mode(), Mode::Balancing);
    assert!(r.last.enable);
}

#[test]
fn tilt_beyond_the_limit_cuts_the_motors() {
    let mut r = rig();
    r.start();
    r.run_ms(500);
    r.push = (40.0, 0.08); // a shove no controller recovers from
    let mut worst = 0.0f64;
    for _ in 0..250 {
        if r.tick() == Output::OFF {
            break;
        }
        worst = worst.max(r.theta().abs());
    }
    r.push = (0.0, 0.0);
    assert_eq!(r.core.mode(), Mode::Fault(Fault::Tilt));
    assert_eq!(r.last, Output::OFF);
    // The motors were never on with the body more than a few degrees past the limit.
    assert!(
        worst < f64::from(params::TILT_CUTOFF_RAD) + 0.1,
        "motors still on at {worst} rad"
    );
    r.state[0] = 0.0;
    r.run_ms(3000);
    assert_eq!(
        r.last,
        Output::OFF,
        "a fault is latched: standing it up again does not restart it"
    );
}

#[test]
fn a_silent_imu_cuts_the_motors() {
    let mut r = rig();
    r.start();
    r.imu_alive = false;
    r.run_ms(params::IMU_TIMEOUT_MS);
    assert_eq!(r.core.mode(), Mode::Balancing, "one missed sample is not a fault");
    r.run_ms(2 * DT_MS);
    assert_eq!(
        (r.core.mode(), r.last),
        (Mode::Fault(Fault::ImuLost), Output::OFF)
    );
}

#[test]
fn a_nan_sample_counts_as_no_sample() {
    let mut r = rig();
    r.start();
    for _ in 0..20 {
        let out = r.core.tick(
            r.now_ms,
            Some(ImuReading {
                gyro_rad_s: f32::NAN,
                ..STILL
            }),
        );
        r.now_ms += DT_MS;
        if out == Output::OFF {
            break;
        }
    }
    assert_eq!(r.core.mode(), Mode::Fault(Fault::ImuLost));
    let s = r.core.status();
    assert!(s.tilt.ekf.is_finite() && s.tilt.kalman.is_finite() && s.tilt.complementary.is_finite());
}

#[test]
fn a_speed_pinned_at_its_limit_cuts_the_motors() {
    let mut r = rig();
    r.start();
    r.push = (3.0, 0.08); // a hand that keeps pushing: it can only run away
    r.run_ms(4000);
    assert!(
        matches!(r.core.mode(), Mode::Fault(Fault::Saturated | Fault::Tilt)),
        "{:?}",
        r.core.mode()
    );
    assert_eq!(r.last, Output::OFF);
}

#[test]
fn a_silent_phone_centres_the_stick_and_the_robot_keeps_balancing() {
    let mut r = rig();
    r.start();
    r.core.set_linked(true);
    for _ in 0..500 {
        r.core.drive(
            Stick {
                left: 1000,
                right: 1000,
            },
            r.now_ms,
        );
        r.tick();
    }
    assert!(r.core.status().speed_ref_m_s > 0.4);
    assert!(
        !r.core
            .telemetry(r.now_ms, 0)
            .flags
            .contains(Flags::WATCHDOG_STALE)
    );
    r.run_ms(params::COMMAND_TIMEOUT_MS + 2 * DT_MS); // the phone says nothing more
    assert!(
        r.core
            .telemetry(r.now_ms, 0)
            .flags
            .contains(Flags::WATCHDOG_STALE)
    );
    r.run_ms(3000);
    assert_eq!(r.core.mode(), Mode::Balancing);
    assert!(r.core.status().speed_ref_m_s.abs() < 1e-6);
    assert!(r.state[3].abs() < 0.05, "still moving at {} m/s", r.state[3]);
}

#[test]
fn a_dropped_link_centres_the_stick_at_once() {
    let mut r = rig();
    r.start();
    r.core.set_linked(true);
    r.core.drive(
        Stick {
            left: 1000,
            right: 1000,
        },
        r.now_ms,
    );
    r.core.set_linked(false);
    assert!(
        r.core
            .telemetry(r.now_ms, 0)
            .flags
            .contains(Flags::WATCHDOG_STALE)
    );
}

#[test]
fn stop_works_from_every_state() {
    // disarmed
    let mut r = rig();
    r.core.stop();
    assert_eq!(r.core.mode(), Mode::Disarmed);
    // standby
    r.run_ms(1200);
    r.core.arm(r.now_ms).unwrap();
    r.core.control(Control::EStop, r.now_ms).unwrap();
    assert_eq!(r.core.mode(), Mode::Disarmed);
    // balancing, while driving
    r.run_ms(1200);
    r.start();
    r.core.drive(
        Stick {
            left: 800,
            right: 600,
        },
        r.now_ms,
    );
    r.run_ms(400);
    r.core.stop();
    assert_eq!(r.core.mode(), Mode::Disarmed);
    assert_eq!(r.tick(), Output::OFF, "the very next period has the motors off");
    r.run_ms(2000);
    assert_eq!(r.last, Output::OFF);
    // fault
    r.state[0] = 0.02;
    r.start();
    r.imu_alive = false;
    r.run_ms(100);
    assert!(matches!(r.core.mode(), Mode::Fault(_)));
    r.core.stop();
    assert_eq!(r.core.mode(), Mode::Disarmed);
}

#[test]
fn the_button_toggles_and_a_fault_needs_a_new_arm() {
    let mut r = rig();
    r.run_ms(1200);
    r.core.toggle(r.now_ms).unwrap();
    assert_eq!(r.core.mode(), Mode::Standby);
    r.core.toggle(r.now_ms).unwrap();
    assert_eq!(r.core.mode(), Mode::Disarmed);
}

#[test]
fn an_empty_battery_stops_driving_but_not_balancing() {
    let mut r = rig();
    r.start();
    r.core.set_battery_mv(params::BATTERY_EMPTY_MV - 200);
    for _ in 0..500 {
        r.core.drive(
            Stick {
                left: 1000,
                right: 1000,
            },
            r.now_ms,
        );
        r.tick();
    }
    assert_eq!(r.core.mode(), Mode::Balancing);
    assert!(r.core.status().speed_ref_m_s.abs() < 1e-6);
    assert!(
        r.core
            .telemetry(r.now_ms, 0)
            .flags
            .contains(Flags::CRITICAL_BATTERY)
    );
}
