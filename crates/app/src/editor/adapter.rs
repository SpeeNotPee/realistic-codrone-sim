//! the one place the editor calls other M5 owners' apis (the courses
//! loader, writer, validator, geometry and file watcher, the rules types,
//! the app's course scene and active course), so a change there is one
//! edit here

use courses::scoring::Rules;
use courses::validate::Problem;
use courses::{ElementLibrary, LoadedCourse, VisualPart};
use std::path::{Path, PathBuf};

pub const LIBRARY_FILE: &str = "assets/courses/elements.json";
pub const COURSES_DIR: &str = "assets/courses";

/// the element library: the file on disk if there is one (so edits show
/// without a rebuild), else the copy built into the binary
pub fn library() -> (ElementLibrary, Option<PathBuf>) {
    if let Some(path) = crate::scene::find_asset(LIBRARY_FILE) {
        match std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| ElementLibrary::parse(&t))
        {
            Ok(lib) => return (lib, Some(path)),
            Err(e) => bevy::log::warn!(
                "[editor] {}: {e}; using the built-in library",
                path.display()
            ),
        }
    }
    (ElementLibrary::bundled(), None)
}

/// canonical text of a course file
pub fn course_to_json(c: &LoadedCourse) -> String {
    c.to_json()
}

/// canonical text of a rules file
pub fn rules_to_json(r: &Rules) -> String {
    r.to_json()
}

/// a course as the editor opens it: never refused for breaking a rule
/// (the editor is where those get fixed), only for json that doesn't fit
/// the format. a rules path is resolved against `base_dir`
pub fn parse_course(
    text: &str,
    base_dir: Option<&Path>,
    library: &ElementLibrary,
) -> Result<LoadedCourse, String> {
    LoadedCourse::parse_unchecked(text, base_dir, library).map_err(|e| e.to_string())
}

pub fn validate(c: &LoadedCourse) -> Vec<Problem> {
    c.problems()
}

/// the visual parts of one element (world frame, SI)
pub fn element_visuals(c: &LoadedCourse, index: usize) -> Vec<VisualPart> {
    match c.course.elements.get(index) {
        Some(e) => courses::elements::visuals(c, e),
        None => Vec::new(),
    }
}

/// spawn one part under `parent` with the play scene's looks (training
/// view: markers show). None for a part without geometry
pub fn spawn_part(
    commands: &mut bevy::prelude::Commands,
    assets: &mut crate::course::scene::PartAssets,
    part: &VisualPart,
    print: bool,
    parent: bevy::prelude::Entity,
) -> Option<bevy::prelude::Entity> {
    crate::course::scene::spawn_part(
        commands,
        assets,
        part,
        print,
        crate::shared::FlightView::Training,
        parent,
    )
}

/// one part's mesh in its own frame (the placement ghost draws with it)
pub fn part_mesh(part: &VisualPart) -> bevy::prelude::Mesh {
    crate::course::meshes::part_mesh(part)
}

pub fn part_transform(part: &VisualPart) -> bevy::prelude::Transform {
    crate::course::meshes::part_transform(part)
}

/// the course the sim flies now: the app's active course, else whatever
/// the sim was given (a script's course_load)
pub fn live_course(
    active: &crate::course::ActiveCourse,
    link: &crate::sim_link::SimLink,
) -> Option<LoadedCourse> {
    active.course.clone().or_else(|| link.course())
}

/// hand an edited course to the scene and the sim (the sandbox's Apply).
/// the course plugin respawns the scene and calls SimLink::set_course; the
/// drone stays where it is
pub fn apply_course(active: &mut crate::course::ActiveCourse, c: LoadedCourse) {
    active.reload(c);
}

/// hot reload: polls the course file, its rules file and the library
pub type Watcher = courses::CourseWatcher;

pub fn watcher(paths: impl IntoIterator<Item = PathBuf>) -> Watcher {
    courses::CourseWatcher::from_paths(paths)
}
