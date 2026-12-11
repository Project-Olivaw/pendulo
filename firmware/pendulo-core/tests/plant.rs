//! The test plant against the simulator's trajectory, so the closed-loop tests stand on the same
//! equations as the Python ones.
#![allow(clippy::unwrap_used, missing_docs)]

mod common;

#[test]
fn rust_plant_matches_the_simulator() {
    let v = common::fixture("plant");
    let plant = common::Plant::from_json(&v["plant"]);
    let mut s = [0.05, 0.0, 0.0, 0.0];
    let mut rows = v["rows"].as_array().unwrap().iter();
    for i in 0..400 {
        let u = if (100..200).contains(&i) {
            1.5
        } else if i >= 300 {
            -1.0
        } else {
            0.0
        };
        let push = if (220..240).contains(&i) { 4.0 } else { 0.0 };
        s = plant.rk4(s, u, 0.001, push, 0.08);
        if (i + 1) % 50 == 0 {
            let row = rows.next().unwrap();
            for (got, want) in s.iter().zip(row["state"].as_array().unwrap()) {
                assert!(
                    (got - want.as_f64().unwrap()).abs() < 1e-9,
                    "step {}: {s:?} against {row}",
                    i + 1
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn page_nonlinear_point() {
    let example = common::Plant {
        m_b: 1.0,
        l: 0.03,
        j: 2.0e-3,
        m_w: 0.1,
        i_w: 1.5e-4,
        r: 0.045,
        g: 9.81,
    };
    assert!((example.theta_ddot(0.2, 0.5, 1.0, 0.0, 0.0) + 3.374_285).abs() < 1e-6);
    assert!((example.theta_ddot(0.0, 0.0, 0.0, 10.0, 0.08) - 176.616).abs() < 1e-3);
}
