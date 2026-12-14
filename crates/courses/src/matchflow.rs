//! a match: setup, countdown, the match timer and the end of match summary,
//! driven by sim time. owner S. groundwork: the phases only

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MatchPhase {
    /// drones placed at their starts, waiting for start
    #[default]
    Setup,
    Countdown,
    Running,
    Ended,
}
