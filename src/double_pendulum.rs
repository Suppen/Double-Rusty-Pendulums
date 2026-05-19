use std::f64::consts::PI;

use rand::RngExt;

pub const G: f64 = 9.81;
pub const L1: f64 = 1.0;
pub const L2: f64 = 1.0;
pub const M1: f64 = 1.0;
pub const M2: f64 = 1.0;

// θ measured from the downward vertical; positive = counter-clockwise.
#[derive(Clone, Copy)]
pub struct DoublePendulumState {
    pub theta1: f64,
    pub theta2: f64,
    pub omega1: f64,
    pub omega2: f64,
}

impl DoublePendulumState {
    pub fn new(theta1: f64, theta2: f64) -> Self {
        Self {
            theta1,
            theta2,
            omega1: 0.0,
            omega2: 0.0,
        }
    }

    pub fn random() -> Self {
        let mut rng = rand::rng();
        Self::new(rng.random_range(-PI..PI), rng.random_range(-PI..PI))
    }

    pub fn as_array(self) -> [f64; 4] {
        [self.theta1, self.theta2, self.omega1, self.omega2]
    }

    pub fn from_array(a: [f64; 4]) -> Self {
        Self {
            theta1: a[0],
            theta2: a[1],
            omega1: a[2],
            omega2: a[3],
        }
    }

    pub fn add_scaled(self, d: [f64; 4], h: f64) -> Self {
        let s = self.as_array();
        Self::from_array(std::array::from_fn(|i| s[i] + d[i] * h))
    }

    // Returns (x1, y1, x2, y2) in metres; anchor at origin.
    pub fn positions(&self) -> (f64, f64, f64, f64) {
        let x1 = L1 * self.theta1.sin();
        let y1 = -L1 * self.theta1.cos();
        let x2 = x1 + L2 * self.theta2.sin();
        let y2 = y1 - L2 * self.theta2.cos();
        (x1, y1, x2, y2)
    }

    // Equations of motion from the Lagrangian.
    //
    // Coupled ODEs for α1, α2:
    //   (M1+M2)·L1·α1 + M2·L2·α2·cosΔ + M2·L2·ω2²·sinΔ + (M1+M2)·g·sinθ1 = 0
    //   L1·α1·cosΔ   + L2·α2           − L1·ω1²·sinΔ    + g·sinθ2          = 0
    // where Δ = θ1 − θ2.
    pub fn derivs(&self) -> [f64; 4] {
        let delta = self.theta1 - self.theta2;
        let (sin_d, cos_d) = (delta.sin(), delta.cos());
        let denom = (M1 + M2) - M2 * cos_d * cos_d;

        let alpha1 = (-M2 * L1 * self.omega1 * self.omega1 * sin_d * cos_d
            + M2 * G * self.theta2.sin() * cos_d
            - M2 * L2 * self.omega2 * self.omega2 * sin_d
            - (M1 + M2) * G * self.theta1.sin())
            / (L1 * denom);

        let alpha2 = (M2 * L2 * self.omega2 * self.omega2 * sin_d * cos_d
            + (M1 + M2) * G * self.theta1.sin() * cos_d
            + (M1 + M2) * L1 * self.omega1 * self.omega1 * sin_d
            - (M1 + M2) * G * self.theta2.sin())
            / (L2 * denom);

        [self.omega1, self.omega2, alpha1, alpha2]
    }
}

pub fn rk4_step(s: DoublePendulumState, dt: f64) -> DoublePendulumState {
    let k1 = s.derivs();
    let k2 = s.add_scaled(k1, dt / 2.0).derivs();
    let k3 = s.add_scaled(k2, dt / 2.0).derivs();
    let k4 = s.add_scaled(k3, dt).derivs();
    let sa = s.as_array();
    DoublePendulumState::from_array(std::array::from_fn(|i| {
        sa[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])
    }))
}
