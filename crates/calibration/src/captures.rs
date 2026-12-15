//! no-fly captures: colour sensor readings on each official surface under
//! the team's lighting, range readings at measured distances from walls,
//! gate posts, the net and the floor, and raw controller values.
//!
//! owner: captures (M6 agent C). CaptureResult and `analyze` are pinned by
//! the groundwork (report and app read them).

use crate::fit::FittedParam;
use crate::metrics::Metric;
use crate::session::Session;
use sim_core::Profile;

/// what the captures say
#[derive(Clone, Debug, Default)]
pub struct CaptureResult {
    /// profile parameters the captures measure (range sensor noise and
    /// bias, ...), written into the profile like the fit's
    pub params: Vec<FittedParam>,
    /// a surface-colors.toml for this drone and lighting (same format as
    /// profiles/surface-colors.toml), None without colour captures
    pub colors_toml: Option<String>,
    /// checks against the profile (controller centre and travel, colour
    /// classes the firmware picked, ...)
    pub checks: Vec<Metric>,
    pub warnings: Vec<String>,
}

/// reads every capture window of the sessions
pub fn analyze(sessions: &[Session], base: &Profile) -> CaptureResult {
    let _ = (sessions, base);
    CaptureResult {
        warnings: vec!["captures are not implemented yet (M6 agent C)".into()],
        ..CaptureResult::default()
    }
}
