//! course files: json schema, loader and validator, the element library,
//! scoring rules, the scoring engine and match timers (SPEC: courses,
//! missions and scoring). field numbers only come from the official docs or
//! are marked as assumed. docs/courses.md describes the formats.
//!
//! ownership in M5 (see the contract): course, units, library, elements,
//! visual, validate, world, watch = C; pieces = G; triggers, scoring,
//! matchflow = S

pub mod course;
pub mod elements;
pub mod library;
pub mod matchflow;
pub mod pieces;
pub mod scoring;
pub mod triggers;
pub mod units;
pub mod validate;
pub mod visual;
pub mod watch;
pub mod world;

pub use course::{
    Cite, Course, CourseError, CourseKind, Element, Field, LoadedCourse, Meta, Pose, RulesRef,
    Source, SourceDoc, Start, Station, StationKind,
};
pub use library::{ElementLibrary, ParamValue, Params};
pub use triggers::{Trigger, TriggerKind};
pub use units::{AngleUnit, LengthUnit, Units};
pub use validate::{Problem, Severity};
pub use visual::{VisualPart, VisualShape};
pub use watch::CourseWatcher;
