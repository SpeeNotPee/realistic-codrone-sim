//! course files for the editor: where they live (assets/courses and the
//! user's courses folder), the open / save list, the new-course templates
//! and the recovery copy written when the app closes with unsaved edits

use super::adapter;
use super::json;
use courses::{Course, ElementLibrary};
use std::path::{Path, PathBuf};

/// the free flight enclosure (owner F)
pub const FREE_FLIGHT_FILE: &str = "assets/courses/free-flight.json";

/// the folder of a repo data path, found like the other data files (next
/// to the executable's ancestors or in the working directory)
pub fn find_dir(relative: &str) -> Option<PathBuf> {
    let exe_dirs = std::env::current_exe()
        .ok()
        .map(|exe| {
            exe.ancestors()
                .skip(1)
                .map(Path::to_path_buf)
                .collect::<Vec<_>>()
        })
        .unwrap_or_default();
    exe_dirs
        .into_iter()
        .chain(std::env::current_dir().ok())
        .map(|d| d.join(relative))
        .find(|p| p.is_dir())
}

/// the user's own courses (`~/.local/share/codrone-sim/courses`)
pub fn user_dir() -> Option<PathBuf> {
    crate::settings::data_dir().map(|d| d.join("courses"))
}

/// files that aren't courses: the library, schemas, rules, drill rules
fn is_course_file(path: &Path) -> bool {
    let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
    path.extension().is_some_and(|e| e == "json")
        && name != "elements.json"
        && !name.ends_with(".schema.json")
        && !path
            .components()
            .any(|c| matches!(c.as_os_str().to_str(), Some("schema" | "rules")))
}

/// every course file under `dirs` (recursive), sorted
pub fn course_files(dirs: &[PathBuf]) -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>, depth: u32) {
        let Ok(rd) = std::fs::read_dir(dir) else {
            return;
        };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                let skip = matches!(
                    p.file_name().and_then(|n| n.to_str()),
                    Some("schema" | "rules")
                );
                if depth < 4 && !skip {
                    walk(&p, out, depth + 1);
                }
            } else if is_course_file(&p) {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    for d in dirs {
        walk(d, &mut out, 0);
    }
    out.sort();
    out.dedup();
    out
}

/// a path for display: relative to `base` when inside it
pub fn short(path: &Path, base: Option<&Path>) -> String {
    base.and_then(|b| path.strip_prefix(b).ok())
        .unwrap_or(path)
        .to_string_lossy()
        .replace('\\', "/")
}

/// what a new course starts from
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Template {
    /// the field enclosure, stations and start, no elements
    EmptyField,
    /// the free flight course as it is
    FreeFlight,
}

impl Template {
    pub const ALL: [Template; 2] = [Template::EmptyField, Template::FreeFlight];

    pub fn label(self) -> &'static str {
        match self {
            Template::EmptyField => "Empty field",
            Template::FreeFlight => "Free flight enclosure",
        }
    }
}

/// a new custom course from a template: the free flight file when there is
/// one, else a minimal built-in enclosure
pub fn new_course(t: Template, library: &ElementLibrary) -> Course {
    let base = find_free_flight(library).unwrap_or_else(builtin_enclosure);
    let mut c = base;
    c.meta.kind = courses::CourseKind::Custom;
    c.meta.mission = None;
    c.meta.version = "1.0.0".into();
    match t {
        Template::EmptyField => {
            c.meta.name = "New course".into();
            c.elements.clear();
            c.rules = None;
        }
        Template::FreeFlight => {
            c.meta.name = format!("{} (copy)", c.meta.name);
        }
    }
    // a rules file path is relative to the free flight file's folder, which
    // an unsaved course doesn't have
    if matches!(c.rules, Some(courses::RulesRef::Path(_))) {
        c.rules = None;
    }
    c
}

fn find_free_flight(library: &ElementLibrary) -> Option<Course> {
    let path = crate::scene::find_asset(FREE_FLIGHT_FILE)?;
    let text = std::fs::read_to_string(&path).ok()?;
    adapter::parse_course(&text, path.parent(), library)
        .map(|l| l.course)
        .ok()
}

/// the enclosure used when assets/courses/free-flight.json is missing.
/// sizes follow the free flight scene (assets/scenes/free-flight.toml,
/// which cites them); everything here is marked assumed
pub fn builtin_enclosure() -> Course {
    json::from_str(BUILTIN_ENCLOSURE).expect("the built-in enclosure parses (tested)")
}

const BUILTIN_ENCLOSURE: &str = r#"{
  "format": 1,
  "meta": {
    "name": "Field enclosure",
    "kind": "custom",
    "version": "1.0.0",
    "units": { "length": "in", "angle": "deg" },
    "description": "the course editor's fallback enclosure (assets/courses/free-flight.json was missing)",
    "frame": "origin at the middle of the field on the floor; x points away from the pilot station"
  },
  "field": {
    "perimeter": { "size": [240, 240], "source": "assumed", "note": "20' x 20' like the free flight scene (assets/scenes/free-flight.toml cites the setup document); the editor's fallback only" },
    "net": { "height": 120, "ir_hit_probability": 0.1, "source": "assumed", "note": "flight zone height limit and the scene's net value; the editor's fallback only" },
    "flight_zone_height": 120,
    "stations": [
      { "id": "pilot", "kind": "pilot", "center": [-138, 0], "size": [36, 96], "eye_height": 63, "source": "assumed", "note": "3' deep station outside the -x side, 1.6 m eye height like the free flight scene; the editor's fallback only" }
    ]
  },
  "start": [
    { "drone": 1, "pose": { "x": -108, "y": 0, "yaw": 0 }, "source": "assumed", "note": "on the floor next to the pilot station, 1' inside the perimeter; the editor's fallback only" }
  ]
}"#;

/// where unsaved edits go when the app closes: the user's courses folder,
/// `recovered/<name>.json`
pub fn recovery_path(doc_path: Option<&Path>, name: &str) -> Option<PathBuf> {
    let stem = doc_path
        .and_then(|p| p.file_stem())
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| slug(name));
    Some(user_dir()?.join("recovered").join(format!("{stem}.json")))
}

/// a file name from a course name: "My Course 2!" -> "my-course-2"
pub fn slug(name: &str) -> String {
    let mut s = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            s.push(c.to_ascii_lowercase());
        } else if !s.ends_with('-') && !s.is_empty() {
            s.push('-');
        }
    }
    let s = s.trim_end_matches('-').to_string();
    if s.is_empty() { "course".into() } else { s }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_builtin_enclosure_parses_and_templates_are_custom() {
        let c = builtin_enclosure();
        assert_eq!(c.field.stations.len(), 1);
        let lib =
            ElementLibrary::parse(r#"{"format":1,"units":{"length":"in","angle":"deg"}}"#).unwrap();
        for t in Template::ALL {
            let c = new_course(t, &lib);
            assert_eq!(c.meta.kind, courses::CourseKind::Custom);
            assert!(!matches!(c.rules, Some(courses::RulesRef::Path(_))));
        }
        assert!(new_course(Template::EmptyField, &lib).elements.is_empty());
    }

    #[test]
    fn course_files_skip_the_library_schemas_and_rules() {
        let dir = std::env::temp_dir().join(format!("editor-files-{}", std::process::id()));
        for d in ["fast-track", "rules", "schema"] {
            std::fs::create_dir_all(dir.join(d)).unwrap();
        }
        for f in [
            "elements.json",
            "free-flight.json",
            "fast-track/alliance.json",
            "rules/r.json",
            "schema/course.schema.json",
            "notes.txt",
        ] {
            std::fs::write(dir.join(f), "{}").unwrap();
        }
        let found: Vec<String> = course_files(std::slice::from_ref(&dir))
            .iter()
            .map(|p| short(p, Some(&dir)))
            .collect();
        assert_eq!(found, ["fast-track/alliance.json", "free-flight.json"]);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn slugs() {
        assert_eq!(slug("My Course 2!"), "my-course-2");
        assert_eq!(slug("  "), "course");
        assert_eq!(slug("Fast Track: Alliance"), "fast-track-alliance");
    }
}
