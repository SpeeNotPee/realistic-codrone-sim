//! gaussian draws and a first order (ornstein-uhlenbeck) wander, both from the
//! run's one `Rng`. only Realistic mode calls these.

use crate::rng::Rng;
use std::f64::consts::TAU;

/// standard normal draws by box-muller, keeping the second value of each pair
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Normal {
    spare: Option<f64>,
}

impl Normal {
    pub fn draw(&mut self, rng: &mut Rng) -> f64 {
        if let Some(z) = self.spare.take() {
            return z;
        }
        // 1 - u keeps the log finite (next_f64 is in [0, 1))
        let u1 = 1.0 - rng.next_f64();
        let u2 = rng.next_f64();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (TAU * u2).sin_cos();
        self.spare = Some(r * s);
        r * c
    }

    pub fn vec3(&mut self, rng: &mut Rng) -> crate::math::Vec3 {
        crate::math::Vec3::new(self.draw(rng), self.draw(rng), self.draw(rng))
    }
}

/// a wander with unit spread and correlation time `tau`, sampled every `dt`
/// with the exact discretisation (so the spread doesn't depend on dt)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wander {
    pub value: f64,
    keep: f64,
    kick: f64,
}

impl Wander {
    pub fn new(tau: f64, dt: f64) -> Wander {
        let keep = (-dt / tau.max(1e-9)).exp();
        Wander {
            value: 0.0,
            keep,
            kick: (1.0 - keep * keep).sqrt(),
        }
    }

    /// start somewhere in the stationary spread
    pub fn start(&mut self, normal: &mut Normal, rng: &mut Rng) {
        self.value = normal.draw(rng);
    }

    pub fn step(&mut self, normal: &mut Normal, rng: &mut Rng) -> f64 {
        self.value = self.keep * self.value + self.kick * normal.draw(rng);
        self.value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normal_draws_have_unit_spread() {
        let mut rng = Rng::new(5);
        let mut n = Normal::default();
        let xs: Vec<f64> = (0..20_000).map(|_| n.draw(&mut rng)).collect();
        let mean = xs.iter().sum::<f64>() / xs.len() as f64;
        let var = xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / xs.len() as f64;
        assert!(mean.abs() < 0.03, "mean {mean}");
        assert!((var - 1.0).abs() < 0.04, "var {var}");
    }

    #[test]
    fn a_wander_keeps_its_spread_and_correlation() {
        let mut rng = Rng::new(9);
        let mut n = Normal::default();
        let dt = 0.01;
        let mut w = Wander::new(1.0, dt);
        w.start(&mut n, &mut rng);
        let xs: Vec<f64> = (0..200_000).map(|_| w.step(&mut n, &mut rng)).collect();
        let var = xs.iter().map(|x| x * x).sum::<f64>() / xs.len() as f64;
        assert!((var - 1.0).abs() < 0.1, "var {var}");
        // correlation after 1 s (100 samples) is about e^-1
        let lag = 100;
        let c = xs.windows(lag + 1).map(|w| w[0] * w[lag]).sum::<f64>() / (xs.len() - lag) as f64;
        assert!((c / var - (-1.0f64).exp()).abs() < 0.08, "corr {}", c / var);
    }
}
