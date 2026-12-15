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
