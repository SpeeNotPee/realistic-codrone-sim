//! the controller panel's centre-and-extent check. hands off first: the
//! check records each axis at rest (its centre and any jitter). then the
//! pilot moves both sticks through their full travel and it records the
//! min and max. an axis passes when it rests exactly at the expected centre
//! and reaches both ends, which is what the real controller did
//! (docs/hardware-notes.md, 2026-12-08: -100..+100, centre exactly 0, no jitter).

use serde::Deserialize;

pub const AXIS_NAMES: [&str; 4] = ["left x", "left y", "right x", "right y"];

/// what a healthy controller reads, from assets/ui/controller.toml
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub struct Expectation {
    pub centre: i8,
    /// allowed difference from the centre while at rest
    pub centre_tolerance: i8,
    pub min: i8,
    pub max: i8,
    /// samples at rest before the travel phase starts
    pub centre_samples: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Idle,
    Centring,
    Travel,
}

/// one axis's record
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Axis {
    pub rest_min: i8,
    pub rest_max: i8,
    pub rest_sum: i64,
    pub rest_n: u32,
    pub min: i8,
    pub max: i8,
}

impl Default for Axis {
    fn default() -> Axis {
        Axis {
            rest_min: i8::MAX,
            rest_max: i8::MIN,
            rest_sum: 0,
            rest_n: 0,
            min: i8::MAX,
            max: i8::MIN,
        }
    }
}

impl Axis {
    /// mean value at rest, None before any sample
    pub fn centre(&self) -> Option<f64> {
        (self.rest_n > 0).then(|| self.rest_sum as f64 / self.rest_n as f64)
    }

    pub fn jitter(&self) -> Option<i16> {
        (self.rest_n > 0).then(|| self.rest_max as i16 - self.rest_min as i16)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Verdict {
    pub centre_ok: bool,
    pub reaches_min: bool,
    pub reaches_max: bool,
}

impl Verdict {
    pub fn pass(&self) -> bool {
        self.centre_ok && self.reaches_min && self.reaches_max
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ExtentCheck {
    pub expect: Expectation,
    pub phase: Phase,
    pub axes: [Axis; 4],
}

impl ExtentCheck {
    pub fn new(expect: Expectation) -> ExtentCheck {
        ExtentCheck {
            expect,
            phase: Phase::Idle,
            axes: [Axis::default(); 4],
        }
    }

    /// start over: hands off the sticks now
    pub fn start(&mut self) {
        self.axes = [Axis::default(); 4];
        self.phase = Phase::Centring;
    }

    pub fn stop(&mut self) {
        self.phase = Phase::Idle;
    }

    /// one new stick sample, axes in AXIS_NAMES order
    pub fn feed(&mut self, sticks: [i8; 4]) {
        match self.phase {
            Phase::Idle => {}
            Phase::Centring => {
                for (a, &v) in self.axes.iter_mut().zip(&sticks) {
                    a.rest_min = a.rest_min.min(v);
                    a.rest_max = a.rest_max.max(v);
                    a.rest_sum += i64::from(v);
                    a.rest_n += 1;
                    a.min = a.min.min(v);
                    a.max = a.max.max(v);
                }
                if self.axes[0].rest_n >= self.expect.centre_samples {
                    self.phase = Phase::Travel;
                }
            }
            Phase::Travel => {
                for (a, &v) in self.axes.iter_mut().zip(&sticks) {
                    a.min = a.min.min(v);
                    a.max = a.max.max(v);
                }
            }
        }
    }

    pub fn verdict(&self, axis: usize) -> Verdict {
        let a = &self.axes[axis];
        let e = &self.expect;
        let tol = i16::from(e.centre_tolerance);
        let off = |v: i8| (i16::from(v) - i16::from(e.centre)).abs() <= tol;
        Verdict {
            centre_ok: a.rest_n > 0 && off(a.rest_min) && off(a.rest_max),
            reaches_min: a.rest_n > 0 && a.min <= e.min,
            reaches_max: a.rest_n > 0 && a.max >= e.max,
        }
    }

    /// every axis passed
    pub fn passed(&self) -> bool {
        (0..4).all(|i| self.verdict(i).pass())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const REAL: Expectation = Expectation {
        centre: 0,
        centre_tolerance: 0,
        min: -100,
        max: 100,
        centre_samples: 5,
    };

    #[test]
    fn idle_ignores_samples() {
        let mut c = ExtentCheck::new(REAL);
        c.feed([100, 100, 100, 100]);
        assert_eq!(c.axes[0], Axis::default());
        assert!(!c.verdict(0).pass());
    }

    #[test]
    fn a_controller_like_the_measured_one_passes() {
        let mut c = ExtentCheck::new(REAL);
        c.start();
        for _ in 0..5 {
            c.feed([0; 4]);
        }
        assert_eq!(c.phase, Phase::Travel);
        assert!(!c.passed(), "travel not done yet");
        for v in [-100i8, -50, 0, 50, 100] {
            c.feed([v, v, v, v]);
        }
        assert!(c.passed());
        assert_eq!(c.axes[2].centre(), Some(0.0));
        assert_eq!(c.axes[2].jitter(), Some(0));
    }

    #[test]
    fn an_off_centre_or_jittery_axis_fails_its_centre() {
        let mut c = ExtentCheck::new(REAL);
        c.start();
        for i in 0..5 {
            c.feed([1, if i % 2 == 0 { 1 } else { -1 }, 0, 0]);
        }
        for v in [-100i8, 100] {
            c.feed([v; 4]);
        }
        assert!(!c.verdict(0).centre_ok, "rests at +1");
        assert!(!c.verdict(1).centre_ok, "jitters");
        assert!(c.verdict(2).pass() && c.verdict(3).pass());
        assert!(c.verdict(0).reaches_min && c.verdict(0).reaches_max);
    }

    #[test]
    fn short_travel_fails_the_extent() {
        let mut c = ExtentCheck::new(REAL);
        c.start();
        for _ in 0..5 {
            c.feed([0; 4]);
        }
        c.feed([-99, -100, -100, -100]);
        c.feed([100, 97, 100, 100]);
        let v0 = c.verdict(0);
        assert!(v0.centre_ok && !v0.reaches_min && v0.reaches_max);
        let v1 = c.verdict(1);
        assert!(v1.reaches_min && !v1.reaches_max);
        assert!(!c.passed());
    }

    #[test]
    fn restarting_clears_the_record() {
        let mut c = ExtentCheck::new(REAL);
        c.start();
        c.feed([100; 4]);
        c.start();
        assert_eq!(c.axes[0], Axis::default());
        assert_eq!(c.phase, Phase::Centring);
    }
}
