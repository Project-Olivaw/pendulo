//! A plant for the tests: the nonlinear model of docs/derivations/01-model.md (equation 8), written
//! here a second time, in Rust, and checked against the simulator's trajectory in `plant.rs`.
#![allow(dead_code, clippy::unwrap_used, missing_docs)]

use pendulo_core::{ControllerKind, Core, EstimatorKind, ImuReading, Mode, Output};
use pendulo_params as params;

pub const DT_MS: u32 = 1000 / params::CONTROL_HZ;
const SUBSTEPS: usize = 4;

#[derive(Debug, Clone, Copy)]
pub struct Plant {
    pub m_b: f64,
    pub l: f64,
    pub j: f64,
    pub m_w: f64,
    pub i_w: f64,
    pub r: f64,
    pub g: f64,
}

pub fn fixture(name: &str) -> serde_json::Value {
    let path = format!("{}/../../fixtures/{name}.json", env!("CARGO_MANIFEST_DIR"));
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

impl Plant {
    pub fn from_json(v: &serde_json::Value) -> Self {
        let f = |k: &str| v[k].as_f64().unwrap();
        Self {
            m_b: f("m_b"),
            l: f("l"),
            j: f("J"),
            m_w: f("m_w"),
            i_w: f("I_w"),
            r: f("r"),
            g: f("g"),
        }
    }

    /// The robot of `hardware/params.toml`, as the simulator sees it.
    pub fn robot() -> Self {
        Self::from_json(&fixture("model")["plant"])
    }

    pub fn theta_ddot(&self, theta: f64, theta_dot: f64, u: f64, push: f64, push_h: f64) -> f64 {
        let m = self.m_b + self.m_w + self.i_w / (self.r * self.r);
        let (s, c) = theta.sin_cos();
        let d = self.j + 2.0 * self.m_b * self.l * self.r * c + m * self.r * self.r;
        (self.m_b * self.g * self.l * s + self.m_b * self.l * self.r * theta_dot * theta_dot * s
            - (m * self.r + self.m_b * self.l * c) * u
            + push * (self.r + push_h * c))
            / d
    }

    fn deriv(&self, s: [f64; 4], u: f64, push: f64, push_h: f64) -> [f64; 4] {
        let a = self.theta_ddot(s[0], s[1], u, push, push_h);
        [s[1], a, s[3], u + self.r * a]
    }

    pub fn rk4(&self, s: [f64; 4], u: f64, dt: f64, push: f64, push_h: f64) -> [f64; 4] {
        let add = |a: [f64; 4], b: [f64; 4], k: f64| {
            [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2], a[3] + k * b[3]]
        };
        let k1 = self.deriv(s, u, push, push_h);
        let k2 = self.deriv(add(s, k1, dt / 2.0), u, push, push_h);
        let k3 = self.deriv(add(s, k2, dt / 2.0), u, push, push_h);
        let k4 = self.deriv(add(s, k3, dt), u, push, push_h);
        let mut out = s;
        for i in 0..4 {
            out[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        out
    }
}

/// The core with a plant around it.
pub struct Rig {
    pub core: Core,
    pub plant: Plant,
    /// theta, theta_dot, x, v
    pub state: [f64; 4],
    pub now_ms: u32,
    pub gyro_bias: f64,
    pub last: Output,
    /// Force on the body, N, and its height above the axle, m, for the coming ticks.
    pub push: (f64, f64),
    pub imu_alive: bool,
}

impl Rig {
    pub fn new(controller: ControllerKind, estimator: EstimatorKind, theta0: f64) -> Self {
        let mut core = Core::new(controller, estimator);
        core.set_driver_ready(true);
        core.set_battery_mv(11_400);
        Self {
            core,
            plant: Plant::robot(),
            state: [theta0, 0.0, 0.0, 0.0],
            now_ms: 0,
            gyro_bias: 0.01,
            last: Output::OFF,
            push: (0.0, 0.0),
            imu_alive: true,
        }
    }

    /// What an ideal IMU on the axle reads now.
    pub fn imu(&self) -> ImuReading {
        let u = if self.last.enable {
            f64::from(self.core.status().accel_m_s2)
        } else {
            0.0
        };
        let [theta, rate, ..] = self.state;
        let held = !self.last.enable; // a hand holds it: no motion, no acceleration
        let x_ddot = if held {
            0.0
        } else {
            u + self.plant.r * self.plant.theta_ddot(theta, rate, u, 0.0, 0.0)
        };
        ImuReading {
            gyro_rad_s: (rate + self.gyro_bias) as f32,
            ax_m_s2: (-self.plant.g * theta.sin() + x_ddot * theta.cos()) as f32,
            az_m_s2: (self.plant.g * theta.cos() + x_ddot * theta.sin()) as f32,
        }
    }

    /// One control period: sample, decide, and let the plant move if the motors are on. With the
    /// motors off the body stays where the hand holds it.
    pub fn tick(&mut self) -> Output {
        let imu = self.imu_alive.then(|| self.imu());
        self.last = self.core.tick(self.now_ms, imu);
        if self.last.enable {
            let u = f64::from(self.core.status().accel_m_s2);
            let h = f64::from(params::CONTROL_DT_S) / SUBSTEPS as f64;
            for _ in 0..SUBSTEPS {
                self.state = self.plant.rk4(self.state, u, h, self.push.0, self.push.1);
            }
        }
        if !self.last.enable {
            (self.state[1], self.state[3]) = (0.0, 0.0); // motors off: a hand holds it still
        }
        self.now_ms += DT_MS;
        self.last
    }

    pub fn run_ms(&mut self, ms: u32) {
        for _ in 0..ms / DT_MS {
            self.tick();
        }
    }

    /// Still for the calibration, armed, held upright until the loop takes over.
    pub fn start(&mut self) {
        self.run_ms(params::GYRO_CALIBRATION_MS + 100);
        self.core.arm(self.now_ms).unwrap();
        self.run_ms(params::ENGAGE_HOLD_MS + 50);
        assert_eq!(
            self.core.mode(),
            Mode::Balancing,
            "did not engage: {:?}",
            self.core.status()
        );
    }

    pub fn theta(&self) -> f64 {
        self.state[0]
    }
}
