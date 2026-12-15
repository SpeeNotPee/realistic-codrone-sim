//! fidelity metrics against the spec's targets (Testing and validation,
//! layer 4), computed on held-out segments.
//!
//! owner: fitting engine (M6 agent F). Metric is pinned by the groundwork.

/// one fidelity number against its target
#[derive(Clone, Debug, PartialEq)]
pub struct Metric {
    /// e.g. "step_velocity_rmse"
    pub id: String,
    /// e.g. "Velocity RMSE on step responses"
    pub name: String,
    /// None = no holdout data for it
    pub value: Option<f64>,
    pub unit: String,
    /// pass when value <= target
    pub target: f64,
    /// None = not measured (no data)
    pub pass: Option<bool>,
    /// how many segments it came from
    pub segments: usize,
    pub note: String,
}

impl Metric {
    /// a metric with no data yet
    pub fn missing(id: &str, name: &str, unit: &str, target: f64, note: &str) -> Metric {
        Metric {
            id: id.into(),
            name: name.into(),
            value: None,
            unit: unit.into(),
            target,
            pass: None,
            segments: 0,
            note: note.into(),
        }
    }

    /// fills in a value and the pass/fail
    pub fn with_value(mut self, value: f64, segments: usize) -> Metric {
        self.value = Some(value);
        self.pass = Some(value <= self.target);
        self.segments = segments;
        self
    }
}

use crate::settings::settings;

/// the five spec targets, in report order
pub const METRIC_IDS: [&str; 5] = [
    "step_velocity_rmse",
    "hover_height_rmse",
    "turn_yaw_error",
    "battery_voltage_rmse",
    "move_landing_median",
];

const CM_PER_M: f64 = 100.0;

/// root mean square of sim - real over (t, real, sim) pairs
pub fn rmse(pairs: &[[f64; 3]]) -> Option<f64> {
    if pairs.is_empty() {
        return None;
    }
    let sum: f64 = pairs.iter().map(|p| (p[2] - p[1]) * (p[2] - p[1])).sum();
    Some((sum / pairs.len() as f64).sqrt())
}

/// an empty metric from its engine.toml entry
fn blank(id: &str, name: &str) -> Metric {
    let s = &settings().values[&format!("metrics.{id}")];
    Metric::missing(id, name, &s.unit, s.value, &s.note)
}

fn rmse_metric(id: &str, name: &str, pairs: &[[f64; 3]], segments: usize, scale: f64) -> Metric {
    let m = blank(id, name);
    match rmse(pairs) {
        Some(r) => m.with_value(r * scale, segments),
        None => m,
    }
}

/// velocity RMSE on step responses (pitch and roll steps), m/s
pub fn step_velocity(pairs: &[[f64; 3]], segments: usize) -> Metric {
    rmse_metric(
        METRIC_IDS[0],
        "Velocity RMSE on step responses",
        pairs,
        segments,
        1.0,
    )
}

/// hover height RMSE, pairs in m, reported in cm
pub fn hover_height(pairs: &[[f64; 3]], segments: usize) -> Metric {
    rmse_metric(
        METRIC_IDS[1],
        "Hover height RMSE",
        pairs,
        segments,
        CM_PER_M,
    )
}

/// yaw error over 360 deg turns: RMSE of the heading change since the turn
/// began, deg
pub fn turn_yaw(pairs: &[[f64; 3]], segments: usize) -> Metric {
    rmse_metric(
        METRIC_IDS[2],
        "Yaw error over a 360 deg turn",
        pairs,
        segments,
        1.0,
    )
}

/// battery voltage RMSE of the implied voltages, V
pub fn battery_voltage(pairs: &[[f64; 3]], segments: usize) -> Metric {
    rmse_metric(
        METRIC_IDS[3],
        "Battery voltage RMSE (implied from %)",
        pairs,
        segments,
        1.0,
    )
}

/// one 100 cm move: where it landed and where the sim put it, m in the
/// takeoff frame (x forward, y left)
#[derive(Clone, Debug, PartialEq)]
pub struct LandingSample {
    pub segment: String,
    /// forward, backward, left, right
    pub direction: String,
    pub measured: [f64; 2],
    pub simulated: [f64; 2],
}

/// median of a non-empty list
fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        (v[n / 2 - 1] + v[n / 2]) / 2.0
    }
}

/// 100 cm moves: per direction, the distance between the median simulated
/// and the median measured landing point (component medians); the worst
/// direction is the value, cm
pub fn move_landing(samples: &[LandingSample]) -> Metric {
    let mut m = blank(METRIC_IDS[4], "Landing point of 100 cm moves (median)");
    let mut by_dir: std::collections::BTreeMap<&str, Vec<&LandingSample>> = Default::default();
    for s in samples {
        by_dir.entry(s.direction.as_str()).or_default().push(s);
    }
    let mut worst: Option<(f64, &str)> = None;
    let mut parts = Vec::new();
    for (dir, list) in &by_dir {
        let med = |f: &dyn Fn(&LandingSample) -> f64| median(list.iter().map(|s| f(s)).collect());
        let dx = med(&|s| s.simulated[0]) - med(&|s| s.measured[0]);
        let dy = med(&|s| s.simulated[1]) - med(&|s| s.measured[1]);
        let d = (dx * dx + dy * dy).sqrt() * CM_PER_M;
        parts.push(format!("{dir} {d:.1} cm ({} moves)", list.len()));
        if worst.is_none_or(|(w, _)| d > w) {
            worst = Some((d, dir));
        }
    }
    if let Some((d, dir)) = worst {
        m.note = format!("{}; worst {dir}: {}", m.note, parts.join(", "));
        m = m.with_value(d, samples.len());
    }
    m
}
