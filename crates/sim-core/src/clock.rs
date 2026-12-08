//! the fixed simulation clock. physics and firmware advance in whole ticks of
//! 1 ms (SPEC: fixed 1 kHz step); time is always ticks * DT, never a float that
//! keeps adding up, so long runs don't drift and replays stay exact.

/// physics steps per second
pub const STEP_HZ: u64 = 1000;
/// seconds per step
pub const DT: f64 = 1.0 / STEP_HZ as f64;

/// a duration in whole ticks (rounded to the nearest)
pub fn ticks(seconds: f64) -> u64 {
    (seconds.max(0.0) * STEP_HZ as f64).round() as u64
}

/// a tick count in seconds
pub fn seconds(ticks: u64) -> f64 {
    ticks as f64 * DT
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ticks_and_seconds_agree() {
        assert_eq!(ticks(2.2), 2200);
        assert_eq!(ticks(0.0004), 0);
        assert_eq!(ticks(-1.0), 0);
        assert_eq!(seconds(4100), 4.1);
        assert_eq!(seconds(ticks(0.5)), 0.5);
    }
}
