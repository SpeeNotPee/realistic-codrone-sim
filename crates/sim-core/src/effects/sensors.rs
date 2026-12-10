//! effect sizes of the sensor factors: lighting, floor surface, sensor biases
//! (owner: M4 sensors agent)

use super::FactorEffect;
use crate::environment::Environment;
use crate::profile::Profile;

pub fn effects(_profile: &Profile, _env: &Environment) -> Vec<FactorEffect> {
    Vec::new()
}
