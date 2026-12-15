//! the fit report: real and simulated traces overlaid per axis, error
//! metrics, parameter values with uncertainty, pass or fail against the
//! targets. one self-contained html file (inline svg, no scripts) plus a
//! json twin for tools.
//!
//! owner: profiles and reports (M6 agent P). signatures pinned by the
//! groundwork (the app writes reports through them).

use crate::captures::CaptureResult;
use crate::fit::FitResult;
use crate::session::SessionMeta;

/// a self-contained html report
pub fn to_html(
    result: &FitResult,
    captures: Option<&CaptureResult>,
    sessions: &[SessionMeta],
) -> String {
    let _ = (result, captures, sessions);
    String::from("<!doctype html><p>report not implemented yet (M6 agent P)</p>\n")
}

/// the same content as json (metrics, params, groups, warnings; overlays
/// included)
pub fn to_json(
    result: &FitResult,
    captures: Option<&CaptureResult>,
    sessions: &[SessionMeta],
) -> String {
    let _ = (result, captures, sessions);
    String::from("{}\n")
}
