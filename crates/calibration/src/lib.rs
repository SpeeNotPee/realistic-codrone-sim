//! calibration (M6): flight logs from the real drone and from the sim in one
//! format, replaying them through sim-core, fitting the drone profile to
//! them, captures without flying, and the profiles and reports that come out.
//!
//! ```text
//!   codrone-sim record ──► session folder ◄── synth (sim-made sessions)
//!   (python, real drone)   session.json + csv
//!                                │
//!               replay ◄─────────┘──► captures (colour, range, controller)
//!                 │                          │
//!          fit (groups, holdout) ──► FitResult + CaptureResult
//!                 │                          │
//!          profile_out (profiles/<drone>.toml)   report (html + json)
//! ```
//!
//! module owners (M6 groundwork, see docs/calibration.md once written):
//! session, routine, synth = log format and sim-made sessions; replay,
//! signals, groups, fit, holdout, metrics = the fitting engine; profile_out,
//! report = profiles, reports and the cli; captures = no-fly captures.

pub mod captures;
pub mod cost;
pub mod env;
pub mod fit;
pub mod groups;
pub mod hand;
pub mod holdout;
pub mod metrics;
pub mod optim;
pub mod profile_out;
pub mod replay;
pub mod report;
pub mod routine;
pub mod session;
pub mod settings;
pub mod signals;
pub mod synth;
pub mod uncertainty;

pub use captures::CaptureResult;
pub use fit::{FitJob, FitResult, FittedParam, GroupResult, Overlay, Progress};
pub use groups::GroupId;
pub use metrics::Metric;
pub use routine::Routine;
pub use session::{Session, SessionMeta};
