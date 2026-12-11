//! The firmware's own loop around a nonlinear plant: the same questions the simulator's tests ask,
//! answered by the Rust code that will run on the robot. Predictions, not measurements.
#![allow(clippy::unwrap_used, missing_docs)]

mod common;

use common::Rig;
use pendulo_core::{ControllerKind, EstimatorKind, Mode};
use pendulo_link::Stick;
use pendulo_params as params;

const CONTROLLERS: [ControllerKind; 2] = [ControllerKind::Pid, ControllerKind::Lqr];
const ESTIMATORS: [EstimatorKind; 3] = [
    EstimatorKind::Complementary,
    EstimatorKind::Kalman,
    EstimatorKind::Ekf,
];

#[test]
fn balances_from_the_edge_of_the_engage_window() {
    for c in CONTROLLERS {
        for e in ESTIMATORS {
            let mut r = Rig::new(c, e, 0.07);
            r.start();
            r.run_ms(6000);
            assert_eq!(r.core.mode(), Mode::Balancing, "{c:?} {e:?}");
            assert!(r.theta().abs() < 0.03, "{c:?} {e:?}: tilt {}", r.theta());
            assert!(
                r.state[2].abs() < 0.15,
                "{c:?} {e:?}: wandered to {} m",
                r.state[2]
            );
        }
    }
}

#[test]
fn recovers_from_a_push() {
    for c in CONTROLLERS {
        let mut r = Rig::new(c, EstimatorKind::Ekf, 0.0);
        r.start();
        r.run_ms(1000);
        r.push = (10.0, 0.08); // 10 N for 20 ms: 0.2 N s
        r.run_ms(20);
        r.push = (0.0, 0.0);
        r.run_ms(6000);
        assert_eq!(r.core.mode(), Mode::Balancing, "{c:?}");
        assert!(r.theta().abs() < 0.03, "{c:?}: tilt {}", r.theta());
    }
}

#[test]
fn drives_forward_turns_and_stops() {
    for c in CONTROLLERS {
        let mut r = Rig::new(c, EstimatorKind::Ekf, 0.0);
        r.start();
        for _ in 0..1000 {
            r.core.drive(
                Stick {
                    left: 1000,
                    right: 600,
                },
                r.now_ms,
            );
            r.tick();
        }
        assert!((r.state[3] - 0.4).abs() < 0.1, "{c:?}: {} m/s", r.state[3]);
        let (left, right) = r.core.steps();
        let (left, right) = (
            left * i64::from(params::LEFT_DIRECTION),
            right * i64::from(params::RIGHT_DIRECTION),
        );
        assert!(
            left > right && right > 0,
            "{c:?}: full left stick must turn the left wheel further: {left} {right}"
        );
        r.core.drive(Stick::default(), r.now_ms);
        r.run_ms(400);
        for _ in 0..1000 {
            r.core.drive(Stick::default(), r.now_ms);
            r.tick();
        }
        assert_eq!(r.core.mode(), Mode::Balancing);
        assert!(r.state[3].abs() < 0.05, "{c:?}: still at {} m/s", r.state[3]);
    }
}

#[test]
fn the_step_count_is_the_integral_of_the_speed() {
    let mut r = Rig::new(ControllerKind::Lqr, EstimatorKind::Ekf, 0.06);
    r.start();
    r.run_ms(3000);
    let travel = f64::from(r.core.status().wheel_travel_m) * f64::from(params::USTEPS_PER_M);
    let (left, right) = r.core.steps();
    for (steps, dir) in [(left, params::LEFT_DIRECTION), (right, params::RIGHT_DIRECTION)] {
        let got = (steps * i64::from(dir)) as f64;
        assert!((got - travel).abs() < 3.0, "{got} steps for {travel} of travel");
    }
}

#[test]
fn changing_controller_and_filter_while_balancing_does_not_drop_it() {
    let mut r = Rig::new(ControllerKind::Pid, EstimatorKind::Complementary, 0.03);
    r.start();
    for (c, e) in [
        (ControllerKind::Lqr, EstimatorKind::Kalman),
        (ControllerKind::Pid, EstimatorKind::Ekf),
        (ControllerKind::Lqr, EstimatorKind::Ekf),
    ] {
        r.run_ms(1500);
        r.core.set_controller(c);
        r.core.set_estimator(e);
    }
    r.run_ms(3000);
    assert_eq!(r.core.mode(), Mode::Balancing);
    assert!(r.theta().abs() < 0.03);
}

#[test]
fn survives_a_body_heavier_and_taller_than_the_model() {
    for c in CONTROLLERS {
        let mut r = Rig::new(c, EstimatorKind::Ekf, 0.05);
        let (m, h) = (1.2, 1.5);
        r.plant.m_b *= m;
        r.plant.l *= h;
        r.plant.j *= m * h * h;
        r.start();
        r.run_ms(6000);
        assert_eq!(r.core.mode(), Mode::Balancing, "{c:?}");
        assert!(r.theta().abs() < 0.03, "{c:?}");
    }
}
