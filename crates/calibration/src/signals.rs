//! signals compared between real and simulated telemetry (velocity from
//! Position, height, yaw, battery, ...), resampled onto common times.
//!
//! owner: fitting engine (M6 agent F).
//!
//! a replay samples the sim at the real rows' times, so a real and a sim
//! trace of the same phase have the same time stamps and go through the
//! same filters; `pair` lines them up by time.
//!
//! - vx, vy: Position x, y differentiated by a local straight line fit
//!   (signals.velocity_window in engine.toml), takeoff frame, m/s
//! - height: Position z (the drone's own height estimate), m
//! - yaw, roll, pitch: Attitude, deg; yaw unwrapped
//! - battery: State.battery, %
//! - flight_state: State.mode_flight (raw ModeFlight byte)
//! - flow_x, flow_y: RawFlow, m/s; pressure: Altitude.pressure, Pa

use crate::session::Table;
use crate::settings::settings;
use std::collections::BTreeMap;

/// (t, value) pairs in time order
pub type Series = Vec<[f64; 2]>;

/// every compared signal of one phase (real or sim)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Signals {
    pub vx: Series,
    pub vy: Series,
    pub height: Series,
    pub yaw: Series,
    pub roll: Series,
    pub pitch: Series,
    pub battery: Series,
    pub flight_state: Series,
    pub flow_x: Series,
    pub flow_y: Series,
    pub pressure: Series,
}

/// one column of a kind's table as a series (NaN values dropped)
pub fn column(tables: &BTreeMap<String, Table>, kind: &str, col: &str) -> Series {
    let Some(t) = tables.get(kind) else {
        return Vec::new();
    };
    let Some(i) = t.col(col) else {
        return Vec::new();
    };
    let mut s: Series = t
        .rows
        .iter()
        .filter(|r| r[0].is_finite() && r[i].is_finite())
        .map(|r| [r[0], r[i]])
        .collect();
    s.sort_by(|a, b| a[0].total_cmp(&b[0]));
    s
}

/// the signals of one phase from its tables (by kind name)
pub fn extract(tables: &BTreeMap<String, Table>) -> Signals {
    let s = settings();
    let w = s.get("signals.velocity_window");
    let gap = s.get("signals.max_gap");
    let x = column(tables, "Position", "x");
    let y = column(tables, "Position", "y");
    Signals {
        vx: velocity(&x, w, gap),
        vy: velocity(&y, w, gap),
        height: column(tables, "Position", "z"),
        yaw: unwrap_deg(&column(tables, "Attitude", "yaw")),
        roll: column(tables, "Attitude", "roll"),
        pitch: column(tables, "Attitude", "pitch"),
        battery: column(tables, "State", "battery"),
        flight_state: column(tables, "State", "mode_flight"),
        flow_x: column(tables, "RawFlow", "x"),
        flow_y: column(tables, "RawFlow", "y"),
        pressure: column(tables, "Altitude", "pressure"),
    }
}

/// derivative by a least squares line through the samples within +-window
/// of each sample. a sample gets a value only with neighbours on both sides
/// no further than `max_gap` apart, and at least 3 points in the window
pub fn velocity(pos: &Series, window: f64, max_gap: f64) -> Series {
    let mut out = Vec::new();
    for (i, p) in pos.iter().enumerate() {
        let t = p[0];
        let before = i.checked_sub(1).map(|j| t - pos[j][0]);
        let after = pos.get(i + 1).map(|q| q[0] - t);
        if !(before.is_some_and(|g| g <= max_gap) && after.is_some_and(|g| g <= max_gap)) {
            continue;
        }
        let lo = pos.partition_point(|q| q[0] < t - window);
        let hi = pos.partition_point(|q| q[0] <= t + window);
        let win = &pos[lo..hi];
        if win.len() < 3 {
            continue;
        }
        // least squares slope about the window mean
        let n = win.len() as f64;
        let mt = win.iter().map(|q| q[0]).sum::<f64>() / n;
        let mv = win.iter().map(|q| q[1]).sum::<f64>() / n;
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for q in win {
            sxy += (q[0] - mt) * (q[1] - mv);
            sxx += (q[0] - mt) * (q[0] - mt);
        }
        if sxx > 0.0 {
            out.push([t, sxy / sxx]);
        }
    }
    out
}

/// angles in deg with the +-180 jumps taken out
pub fn unwrap_deg(s: &Series) -> Series {
    let mut out: Series = Vec::with_capacity(s.len());
    let mut offset = 0.0;
    for (i, p) in s.iter().enumerate() {
        if i > 0 {
            let d = p[1] - s[i - 1][1];
            if d > 180.0 {
                offset -= 360.0;
            } else if d < -180.0 {
                offset += 360.0;
            }
        }
        out.push([p[0], p[1] + offset]);
    }
    out
}

/// the part of a series with a <= t <= b
pub fn between(s: &Series, a: f64, b: f64) -> &[[f64; 2]] {
    let lo = s.partition_point(|p| p[0] < a);
    let hi = s.partition_point(|p| p[0] <= b);
    &s[lo..hi.max(lo)]
}

/// (t, real, sim) for the times both series have
pub fn pair(real: &[[f64; 2]], sim: &[[f64; 2]]) -> Vec<[f64; 3]> {
    let mut out = Vec::new();
    let (mut i, mut j) = (0, 0);
    while i < real.len() && j < sim.len() {
        let (a, b) = (real[i][0], sim[j][0]);
        if a == b {
            out.push([a, real[i][1], sim[j][1]]);
            i += 1;
            j += 1;
        } else if a < b {
            i += 1;
        } else {
            j += 1;
        }
    }
    out
}

/// the per sample noise of a series: the rms of consecutive differences
/// (samples at most `max_gap` apart) divided by sqrt 2, so slow changes
/// drop out. None with fewer than 2 such differences
pub fn successive_noise(series: &[&[[f64; 2]]], max_gap: f64) -> Option<f64> {
    let (mut sum, mut n) = (0.0, 0usize);
    for s in series {
        for w in s.windows(2) {
            if w[1][0] - w[0][0] <= max_gap {
                let d = w[1][1] - w[0][1];
                sum += d * d;
                n += 1;
            }
        }
    }
    (n >= 2).then(|| (sum / n as f64 / 2.0).sqrt())
}

/// the reported % read back through the ocv curve: the voltage the drone's
/// % stands for (battery.rs reports soc_at(curve, loaded voltage))
pub fn implied_voltage(percent: f64, curve: &[f64]) -> f64 {
    sim_core::battery::ocv_at(curve, percent / 100.0)
}

/// times where the flight state changes: (t, from, to) raw ModeFlight bytes
pub fn transitions(state: &Series) -> Vec<(f64, u8, u8)> {
    state
        .windows(2)
        .filter(|w| w[0][1] != w[1][1])
        .map(|w| (w[1][0], w[0][1] as u8, w[1][1] as u8))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(t0: f64, dt: f64, n: usize, f: impl Fn(f64) -> f64) -> Series {
        (0..n)
            .map(|i| {
                let t = t0 + dt * i as f64;
                [t, f(t)]
            })
            .collect()
    }

    #[test]
    fn velocity_of_a_straight_line_is_its_slope() {
        let pos = line(0.0, 0.05, 40, |t| 0.3 * t + 1.0);
        let v = velocity(&pos, 0.15, 0.25);
        assert!(v.len() >= 34, "{}", v.len());
        for p in &v {
            assert!((p[1] - 0.3).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn velocity_needs_neighbours_on_both_sides() {
        let mut pos = line(0.0, 0.05, 20, |t| t);
        // a 1 s hole: samples next to it have no neighbour on that side
        pos.extend(line(2.0, 0.05, 20, |t| t));
        let v = velocity(&pos, 0.15, 0.25);
        assert!(v.iter().all(|p| !(0.95..=2.0).contains(&p[0])), "{v:?}");
        assert!(v.iter().any(|p| p[0] < 0.9) && v.iter().any(|p| p[0] > 2.1));
    }

    #[test]
    fn yaw_unwraps_across_180() {
        let s = vec![
            [0.0, 170.0],
            [0.1, 179.0],
            [0.2, -175.0],
            [0.3, -160.0],
            [0.4, 175.0],
        ];
        let u = unwrap_deg(&s);
        let v: Vec<f64> = u.iter().map(|p| p[1]).collect();
        assert_eq!(v, vec![170.0, 179.0, 185.0, 200.0, 175.0]);
    }

    #[test]
    fn pair_joins_on_equal_times() {
        let a = vec![[0.0, 1.0], [0.1, 2.0], [0.2, 3.0], [0.3, 4.0]];
        let b = vec![[0.1, 20.0], [0.3, 40.0], [0.4, 50.0]];
        assert_eq!(pair(&a, &b), vec![[0.1, 2.0, 20.0], [0.3, 4.0, 40.0]]);
    }

    #[test]
    fn successive_noise_sees_white_noise_not_a_ramp() {
        // alternating +-1 on a ramp: differences are +-2 plus the ramp step
        let s = line(0.0, 0.05, 101, |t| t * 0.01);
        let noisy: Series = s
            .iter()
            .enumerate()
            .map(|(i, p)| [p[0], p[1] + if i % 2 == 0 { 1.0 } else { -1.0 }])
            .collect();
        let n = successive_noise(&[&noisy], 0.2).unwrap();
        assert!((n - 2.0f64.sqrt()).abs() < 0.01, "{n}");
        // gaps over the limit don't count
        let sparse = line(0.0, 1.0, 10, |t| t);
        assert_eq!(successive_noise(&[&sparse], 0.2), None);
    }

    #[test]
    fn implied_voltage_reads_the_curve() {
        let curve = sim_core::Profile::cde_default().battery.ocv_curve;
        assert!((implied_voltage(100.0, &curve) - 4.20).abs() < 1e-12);
        assert!((implied_voltage(0.0, &curve) - 3.27).abs() < 1e-12);
        assert!((implied_voltage(52.5, &curve) - (3.84 + 3.85) / 2.0).abs() < 1e-12);
    }

    #[test]
    fn transitions_list_state_changes() {
        let s = vec![
            [0.0, 16.0],
            [0.1, 16.0],
            [0.2, 18.0],
            [0.3, 18.0],
            [0.4, 19.0],
        ];
        assert_eq!(transitions(&s), vec![(0.2, 16, 18), (0.4, 18, 19)]);
    }
}
