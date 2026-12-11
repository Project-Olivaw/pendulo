//! The worked numbers of docs/derivations/02-pid.md, and the simulator's recordings.
#![allow(clippy::unwrap_used, missing_docs)]

use olivaw_control::{Cascade, CascadeGains, Pid, Reference, SpeedRamp, StateFeedback, clamp};

fn close(got: f32, want: f32, tol: f32) {
    assert!((got - want).abs() <= tol, "got {got}, want {want}");
}

fn rows(v: &serde_json::Value, key: &str) -> Vec<Vec<f32>> {
    let to = |r: &serde_json::Value| {
        r.as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap() as f32)
            .collect()
    };
    v[key].as_array().unwrap().iter().map(to).collect()
}

#[test]
fn page_pid_algorithm() {
    let mut c = Pid::new(2.0, 0.5, 0.1, 10.0);
    close(c.update(0.3, -0.2, 0.01), 0.5815, 1e-6);
    close(c.update(0.3, -0.2, 0.01), 0.583, 1e-6);
}

#[test]
fn integrator_does_not_wind_up_while_saturated() {
    let mut c = Pid::new(2.0, 0.5, 0.0, 1.0);
    for _ in 0..1000 {
        assert_eq!(c.update(5.0, 0.0, 0.01), 1.0);
    }
    assert_eq!(c.integral(), 0.0);
}

#[test]
fn nan_never_leaves_a_controller() {
    assert_eq!(clamp(f32::NAN, 1.0), 0.0);
    assert_eq!(Pid::new(1.0, 1.0, 1.0, 1.0).update(f32::NAN, 0.0, 0.01), 0.0);
    let fb = StateFeedback {
        k: [1.0; 4],
        out_max: 5.0,
    };
    assert_eq!(fb.update(f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);
}

#[test]
fn matches_the_simulator() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../fixtures/controllers.json"
    ))
    .unwrap();
    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
    let f = |x: &serde_json::Value| x.as_f64().unwrap() as f32;
    let (dt, accel_max) = (f(&v["dt"]), f(&v["accel_max"]));

    let k: Vec<f32> = v["k"].as_array().unwrap().iter().map(f).collect();
    let fb = StateFeedback {
        k: [k[0], k[1], k[2], k[3]],
        out_max: accel_max,
    };
    for r in rows(&v, "lqr") {
        close(fb.update(r[0], r[1], r[2], r[3], r[4], r[5]), r[6], 2e-4);
    }

    let g = &v["pid"];
    let gains = CascadeGains {
        kp: f(&g["kp"]),
        kd: f(&g["kd"]),
        kp_v: f(&g["kp_v"]),
        ki_v: f(&g["ki_v"]),
        theta_ref_max: f(&g["theta_ref_max"]),
    };
    let mut cas = Cascade::new(gains, accel_max);
    for r in rows(&v, "cascade") {
        close(cas.update(r[0], r[1], r[2], r[3], dt), r[4], 2e-4);
    }

    let mut reference = Reference::new(f(&v["drive_accel"]));
    for r in rows(&v, "reference") {
        reference.update(r[0], dt);
        close(reference.v, r[1], 1e-5);
        close(reference.x, r[2], 1e-5);
    }

    let mut ramp = SpeedRamp::new(accel_max, f(&v["speed_max"]));
    for r in rows(&v, "ramp") {
        close(ramp.update(r[0], dt), r[1], 2e-3);
        close(ramp.v, r[2], 1e-5);
        close(ramp.x, r[3], 1e-5);
        assert_eq!(ramp.saturated, r[4] > 0.5);
    }
}
