//! The worked numbers of docs/derivations/05-steps.md, and the simulator's planner.
#![allow(clippy::unwrap_used, missing_docs)]

use pendulo_stepper::{Burst, STEP, StepPlanner, rate_mhz};

const TICK: u32 = 4_000_000;

#[test]
fn page_bursts() {
    let mut sp = StepPlanner::new(8_000_000);
    let got: Vec<Burst> = (0..5).map(|_| sp.plan(2_600_000, TICK)).collect();
    assert_eq!(
        got.iter().map(|b| b.count).collect::<Vec<_>>(),
        [10, 10, 11, 10, 11]
    );
    assert_eq!(
        got.iter().map(|b| b.first_ns).collect::<Vec<_>>(),
        [384_615, 230_769, 76_923, 307_692, 153_846]
    );
    assert!(got.iter().all(|b| b.period_ns == 384_615 && b.forward));
    assert_eq!((sp.position(), sp.phase()), (52, 0));
}

#[test]
fn page_rate() {
    assert_eq!(rate_mhz(1.2, 5658.8424), 6_790_611);
    assert_eq!(rate_mhz(f32::NAN, 5658.8424), 0);
}

/// A small generator so the test needs no dependency.
fn next(seed: &mut u64) -> i32 {
    *seed = seed
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    ((*seed >> 33) % 16_000_001) as i32 - 8_000_000
}

#[test]
fn no_step_is_lost_and_every_pulse_fits_in_its_period() {
    let (mut sp, mut seed, mut total) = (StepPlanner::new(8_000_000), 7u64, 0i64);
    for _ in 0..20_000 {
        let rate = next(&mut seed);
        let b = sp.plan(rate, TICK);
        total += i64::from(rate) * i64::from(TICK);
        assert_eq!(sp.position(), total.div_euclid(STEP));
        assert!((0..STEP).contains(&sp.phase()));
        if b.count > 0 {
            let last = u64::from(b.first_ns) + u64::from(b.count - 1) * u64::from(b.period_ns);
            assert!(last <= u64::from(TICK), "{b:?}");
            assert_eq!(b.forward, rate > 0);
        }
    }
}

#[test]
fn there_and_back_is_zero() {
    let mut sp = StepPlanner::new(8_000_000);
    for rate in [1_234_567; 77].into_iter().chain([-1_234_567; 77]) {
        sp.plan(rate, TICK);
    }
    assert_eq!((sp.position(), sp.phase()), (0, 0));
}

#[test]
fn rate_is_clamped() {
    assert_eq!(StepPlanner::new(1_000_000).plan(9_000_000, TICK).count, 4);
}

#[test]
fn matches_the_simulator() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../fixtures/stepper.json"
    ))
    .unwrap();
    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
    let n = |x: &serde_json::Value| x.as_i64().unwrap();
    let mut sp = StepPlanner::new(n(&v["max_rate_mhz"]) as i32);
    let tick = n(&v["tick_ns"]) as u32;
    for r in v["rows"].as_array().unwrap() {
        let b = sp.plan(
            n(&r[0]).clamp(-i64::from(i32::MAX), i64::from(i32::MAX)) as i32,
            tick,
        );
        assert_eq!(i64::from(b.count), n(&r[2]), "{r}");
        if b.count > 0 {
            assert_eq!(
                (
                    i64::from(b.forward),
                    i64::from(b.first_ns),
                    i64::from(b.period_ns)
                ),
                (n(&r[1]), n(&r[3]), n(&r[4]))
            );
        }
        assert_eq!((sp.position(), sp.phase()), (n(&r[5]), n(&r[6])), "{r}");
    }
    let k = v["usteps_per_m"].as_f64().unwrap() as f32;
    for r in v["rates"].as_array().unwrap() {
        let want = n(&r[1]);
        let got = i64::from(rate_mhz(r[0].as_f64().unwrap() as f32, k));
        assert!((got - want).abs() <= 1 + want.abs() / 1_000_000, "{r}: got {got}"); // f32 against f64
    }
}
