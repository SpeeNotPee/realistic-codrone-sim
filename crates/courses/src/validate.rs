//! checks beyond the format: unknown types and params, duplicate ids,
//! overlapping elements, missing citations in official courses, rules that
//! name triggers nobody offers. owner C. groundwork: finds nothing

use crate::course::LoadedCourse;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    Error,
    Warning,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Problem {
    pub severity: Severity,
    /// where: "elements[3] (arch_red).params.color", "start[0]", ...
    pub at: String,
    pub message: String,
}

pub fn validate(_course: &LoadedCourse) -> Vec<Problem> {
    Vec::new()
}
