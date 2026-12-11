//! The worked numbers of docs/derivations/04-tilt-filters.md, and the simulator's recording.
#![allow(clippy::unwrap_used, missing_docs)]

use olivaw_estimation::{Complementary, Covariance, Ekf, Kalman, Noise, accel_angle_rad};

const DT: f32 = 0.004;
const START: Covariance = Covariance {
    p00: 0.04,
    p01: 0.0,
    p10: 0.0,
    p11: 0.0025,
};

fn close(got: f32, want: f32, tol: f32) {
    assert!((got - want).abs() <= tol, "got {got}, want {want}");
}

#[test]
fn page_accel_angle() {
    close(accel_angle_rad(-0.6, 9.79), 0.061_210_5, 1e-6);
    close(accel_angle_rad(0.41, 9.85), -0.041_600_4, 1e-6);
}

#[test]
fn page_complementary() {
    let mut f = Complementary::new(0.5, 0.05);
    close(f.update(0.2, -0.6, 9.79, DT), 0.050_882_6, 1e-6);
}

#[test]
fn page_kalman() {
    let mut f = Kalman::new(
        Noise {
            q_theta: 1e-6,
            q_bias: 1e-7,
            r: 0.004,
        },
        0.05,
        0.01,
        START,
    );
    close(f.update(0.2, -0.6, 9.79, DT), 0.060_260_4, 1e-6);
    close(f.bias_rad_s(), 0.009_997_62, 1e-7);
    close(f.covariance().p00, 0.003_636_36, 1e-7);
}

#[test]
fn page_acceleration_fools_the_kalman_filter_and_not_the_ekf() {
    let mut k = Kalman::new(
        Noise {
            q_theta: 1e-6,
            q_bias: 1e-7,
            r: 0.004,
        },
        0.05,
        0.01,
        START,
    );
    close(k.update(0.2, 0.41, 9.85, DT), -0.033_204_0, 2e-6);
    let mut e = Ekf::new(
        Noise {
            q_theta: 1e-6,
            q_bias: 1e-7,
            r: 0.36,
        },
        0.05,
        0.01,
        START,
    );
    close(e.update(0.2, 0.41, 9.85, 1.0, DT), 0.059_235_8, 2e-6);
    close(e.bias_rad_s(), 0.009_997_88, 1e-7);
}

#[test]
fn complementary_keeps_an_error_of_tau_times_the_bias() {
    let mut f = Complementary::new(0.5, 0.0);
    for _ in 0..5000 {
        f.update(0.03, 0.0, olivaw_estimation::G_M_S2, DT);
    }
    close(f.theta_rad(), 0.015, 1e-4);
}

#[test]
fn bad_input_does_not_poison_the_ekf() {
    let mut e = Ekf::new(
        Noise {
            q_theta: 1e-6,
            q_bias: 1e-7,
            r: 0.36,
        },
        0.05,
        0.01,
        START,
    );
    e.update(0.0, f32::NAN, 9.8, 0.0, DT);
    e.update(0.0, 0.0, 9.8, 0.0, DT);
    // A NaN sample is the caller's job to reject (pendulo-core does); the filter must not panic.
}

/// The same IMU samples the Python filters saw, and their answers.
#[test]
fn matches_the_simulator_sample_by_sample() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../fixtures/filters.json"
    ))
    .unwrap();
    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
    let f = |k: &str| v[k].as_f64().unwrap() as f32;
    let (dt, p0) = (f("dt"), Covariance::diagonal(f("p0_theta"), f("p0_bias")));
    let mut comp = Complementary::new(f("tau"), 0.0);
    let mut kal = Kalman::new(
        Noise {
            q_theta: f("q_theta"),
            q_bias: f("q_bias"),
            r: f("r_angle"),
        },
        0.0,
        0.0,
        p0,
    );
    let mut ekf = Ekf::new(
        Noise {
            q_theta: f("q_theta"),
            q_bias: f("q_bias"),
            r: f("r_accel"),
        },
        0.0,
        0.0,
        p0,
    );
    let rows = v["rows"].as_array().unwrap();
    assert!(rows.len() > 500);
    for row in rows {
        let r: Vec<f32> = row
            .as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap() as f32)
            .collect();
        close(comp.update(r[0], r[1], r[2], dt), r[4], 2e-4);
        close(kal.update(r[0], r[1], r[2], dt), r[5], 2e-4);
        close(kal.bias_rad_s(), r[6], 2e-4);
        close(ekf.update(r[0], r[1], r[2], r[3], dt), r[7], 2e-4);
        close(ekf.bias_rad_s(), r[8], 2e-4);
    }
}
