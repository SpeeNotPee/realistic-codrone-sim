//! effect sizes for the physics panel (spec: every factor shows its size, e.g.
//! "+0.6% thrust"). each number comes from the same model the sim runs, never
//! a separate guess. the sensor side and the physics side live in their own
//! files so they can grow independently.

mod physics;
mod sensors;

use crate::environment::Environment;
use crate::profile::Profile;

/// which panel control an effect belongs to
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Factor {
    AirTemperature,
    Humidity,
    Pressure,
    Drafts,
    Lighting,
    Floor,
    Radio,
    BatteryStart,
    BatteryTemperature,
    BatteryHealth,
    Condition,
}

/// one line next to a control, e.g. "+0.6% thrust" or "flow quality 62 %"
#[derive(Clone, Debug, PartialEq)]
pub struct FactorEffect {
    pub factor: Factor,
    /// short text for the panel
    pub summary: String,
    /// the main number behind the summary, if there is one
    pub value: Option<f64>,
    pub unit: &'static str,
}

/// every effect the current environment has against neutral conditions.
/// Ideal mode returns nothing (no environment effects there)
pub fn all(profile: &Profile, env: &Environment) -> Vec<FactorEffect> {
    if env.realism == crate::environment::Realism::Ideal {
        return Vec::new();
    }
    let mut out = physics::effects(profile, env);
    out.extend(sensors::effects(profile, env));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ideal_mode_has_no_effects() {
        let p = Profile::cde_default();
        assert!(all(&p, &Environment::ideal()).is_empty());
    }
}
