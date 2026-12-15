//! writing fitted profiles: the base profile's toml text with the fitted
//! values swapped in (comments and order kept, so profiles diff cleanly),
//! each marked `calibrated` with what it came from; the team average of
//! several drones' profiles; firmware version checks.
//!
//! owner: profiles and reports (M6 agent P). signatures pinned by the
//! groundwork (the app saves through them).

use crate::fit::FittedParam;
use crate::session::SessionMeta;
use sim_core::Profile;

/// what goes into the written profile's [meta]
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CalibrationMeta {
    /// profile name, e.g. "team-drone-a"
    pub name: String,
    /// human description of the drone
    pub drone: String,
    /// firmware the logs were recorded with
    pub firmware: Option<[u16; 3]>,
    /// Session::name of each session used
    pub sessions: Vec<String>,
    /// one line, e.g. "4 of 4 targets met on 23 holdout segments"
    pub fit_quality: String,
    /// rfc 3339 date of the fit
    pub date: String,
    /// the base profile's name
    pub base: String,
}

/// the base profile text with `fitted` written in. Err names the key that
/// couldn't be written (unknown key, wrong length)
pub fn write_profile(
    base_text: &str,
    fitted: &[FittedParam],
    meta: &CalibrationMeta,
) -> Result<String, String> {
    let _ = (base_text, fitted, meta);
    Err("the profile writer is not implemented yet (M6 agent P)".into())
}

/// the average of several drones' profiles (names and toml texts): every
/// calibrated value averaged, the rest taken from the first
pub fn team_average(profiles: &[(String, String)], name: &str) -> Result<String, String> {
    let _ = (profiles, name);
    Err("team average is not implemented yet (M6 agent P)".into())
}

/// Some(warning) when the profile was fitted on a different firmware than
/// the session was flown with (spec: re-calibrate after firmware updates)
pub fn firmware_mismatch(profile: &Profile, session: &SessionMeta) -> Option<String> {
    let _ = (profile, session);
    None
}
