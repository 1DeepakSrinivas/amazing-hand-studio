//! Small filters for the replay.

use std::f32::consts::PI;

use serde::{Deserialize, Serialize};

/// One Euro filter settings (Casiez, Roussel and Vogel, CHI 2012): a low-pass
/// whose cutoff rises with speed, so slow motion is smooth and fast motion
/// lags little.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OneEuroParams {
    /// Cutoff at rest, Hz. Lower is smoother.
    pub min_cutoff: f32,
    /// How fast the cutoff rises with speed. Higher lags less.
    pub beta: f32,
    /// Cutoff of the speed estimate, Hz.
    pub d_cutoff: f32,
}

impl Default for OneEuroParams {
    /// Starting values to tune on a real recording.
    fn default() -> Self {
        Self {
            min_cutoff: 1.0,
            beta: 0.02,
            d_cutoff: 1.0,
        }
    }
}

fn alpha(cutoff: f32, dt: f32) -> f32 {
    let tau = 1.0 / (2.0 * PI * cutoff.max(1e-3));
    dt / (dt + tau)
}

/// One Euro filter state for one value.
#[derive(Clone, Copy, Debug, Default)]
pub struct OneEuro {
    x: Option<f32>,
    dx: f32,
}

impl OneEuro {
    /// Filter `x`, `dt` seconds after the previous call.
    pub fn step(&mut self, p: &OneEuroParams, x: f32, dt: f32) -> f32 {
        let Some(prev) = self.x else {
            self.x = Some(x);
            return x;
        };
        if dt <= 0.0 {
            return prev;
        }
        let dx = (x - prev) / dt;
        self.dx += alpha(p.d_cutoff, dt) * (dx - self.dx);
        let cutoff = p.min_cutoff + p.beta * self.dx.abs();
        let y = prev + alpha(cutoff, dt) * (x - prev);
        self.x = Some(y);
        y
    }

    /// Start over at `x`.
    pub fn reset(&mut self, x: f32) {
        self.x = Some(x);
        self.dx = 0.0;
    }
}

/// First-order high-pass: passes motion, lets a steady offset decay to 0
/// with time constant `tau` seconds. Used on sideways angles, which drift
/// with the heading of a sensor that has no magnetometer.
#[derive(Clone, Copy, Debug, Default)]
pub struct HighPass {
    low: Option<f32>,
}

impl HighPass {
    /// Filter `x`, `dt` seconds after the previous call.
    pub fn step(&mut self, x: f32, dt: f32, tau: f32) -> f32 {
        let low = self.low.get_or_insert(x);
        if tau > 0.0 && dt > 0.0 {
            *low += (x - *low) * dt / (tau + dt);
        }
        x - *low
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_euro_settles_on_a_step() {
        let p = OneEuroParams::default();
        let mut f = OneEuro::default();
        f.step(&p, 0.0, 0.02);
        let mut y = 0.0;
        for _ in 0..200 {
            y = f.step(&p, 10.0, 0.02);
        }
        assert!((y - 10.0).abs() < 0.05);
    }

    #[test]
    fn one_euro_smooths_jitter() {
        let p = OneEuroParams::default();
        let mut f = OneEuro::default();
        let mut worst: f32 = 0.0;
        for i in 0..500 {
            let x = if i % 2 == 0 { 1.0 } else { -1.0 };
            let y = f.step(&p, x, 0.02);
            if i > 50 {
                worst = worst.max(y.abs());
            }
        }
        assert!(worst < 0.2, "jitter left: {worst}");
    }

    #[test]
    fn high_pass_drops_a_steady_offset() {
        let mut h = HighPass::default();
        let mut y = 0.0;
        for _ in 0..1000 {
            y = h.step(15.0, 0.02, 3.0);
        }
        assert!(y.abs() < 0.1);
        // A quick move still passes.
        let mut h = HighPass::default();
        h.step(0.0, 0.02, 3.0);
        assert!(h.step(20.0, 0.02, 3.0) > 19.0);
    }
}
