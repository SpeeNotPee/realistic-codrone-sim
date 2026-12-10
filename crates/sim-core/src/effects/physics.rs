//! effect sizes of the physical factors: drafts, radio, battery health, drone
//! condition (owner: M4 environment agent)

use super::FactorEffect;
use crate::environment::Environment;
use crate::profile::Profile;

pub fn effects(_profile: &Profile, _env: &Environment) -> Vec<FactorEffect> {
    Vec::new()
}
