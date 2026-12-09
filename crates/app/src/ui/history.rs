//! the last few seconds of stick samples for the controller panel's plot.

use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub struct StickHistory {
    /// (time s, sticks lx ly rx ry)
    samples: VecDeque<(f64, [i8; 4])>,
    window: f64,
}

impl StickHistory {
    pub fn new(window_s: f64) -> StickHistory {
        StickHistory {
            samples: VecDeque::new(),
            window: window_s,
        }
    }

    /// add a sample at `t` (s, any monotonic clock) and forget old ones
    pub fn push(&mut self, t: f64, sticks: [i8; 4]) {
        self.samples.push_back((t, sticks));
        self.prune(t);
    }

    /// forget samples older than the window before `now`
    pub fn prune(&mut self, now: f64) {
        while self
            .samples
            .front()
            .is_some_and(|(t, _)| now - t > self.window)
        {
            self.samples.pop_front();
        }
    }

    pub fn clear(&mut self) {
        self.samples.clear();
    }

    /// s
    pub fn window(&self) -> f64 {
        self.window
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// one axis as plot points, x = seconds before `now` (negative)
    pub fn axis_points(&self, axis: usize, now: f64) -> Vec<[f64; 2]> {
        self.samples
            .iter()
            .map(|(t, s)| [t - now, f64::from(s[axis])])
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_only_the_window() {
        let mut h = StickHistory::new(2.0);
        for i in 0..100 {
            h.push(f64::from(i) / 16.0, [i as i8, 0, 0, 0]);
        }
        // samples at 67/16 .. 99/16 are within 2 s of the last one
        assert_eq!(h.len(), 33);
        let now = 99.0 / 16.0;
        let pts = h.axis_points(0, now);
        assert_eq!(pts[0][0], -2.0);
        assert_eq!(pts.last().unwrap(), &[0.0, 99.0]);
        h.prune(10.0);
        assert!(h.is_empty());
    }
}
