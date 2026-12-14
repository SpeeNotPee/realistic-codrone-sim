//! hot reload: polls the modification time and size of a course file, its
//! rules file and the element library. no file system events (no new
//! dependency): call `changed` a few times a second. owner C

use crate::course::LoadedCourse;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

/// what a file looked like at the last poll (None: missing)
type Stamp = Option<(SystemTime, u64)>;

fn stamp(p: &Path) -> Stamp {
    let m = std::fs::metadata(p).ok()?;
    Some((m.modified().ok()?, m.len()))
}

#[derive(Clone, Debug, Default)]
pub struct CourseWatcher {
    files: Vec<(PathBuf, Stamp)>,
}

impl CourseWatcher {
    /// watch a loaded course's file and rules file (when they're files) and
    /// the library file, if it came from one
    pub fn new(course: &LoadedCourse, library: Option<&Path>) -> CourseWatcher {
        let paths = course
            .path
            .clone()
            .into_iter()
            .chain(course.rules_path())
            .chain(library.map(Path::to_path_buf));
        CourseWatcher::from_paths(paths)
    }

    /// watch these files
    pub fn from_paths(paths: impl IntoIterator<Item = PathBuf>) -> CourseWatcher {
        let mut files: Vec<(PathBuf, Stamp)> = Vec::new();
        for p in paths {
            if !files.iter().any(|(q, _)| *q == p) {
                let s = stamp(&p);
                files.push((p, s));
            }
        }
        CourseWatcher { files }
    }

    pub fn paths(&self) -> impl Iterator<Item = &Path> {
        self.files.iter().map(|(p, _)| p.as_path())
    }

    /// true once after any watched file changed, appeared or disappeared
    /// since the last call (or `new`)
    pub fn changed(&mut self) -> bool {
        !self.changed_files().is_empty()
    }

    /// the files that changed since the last poll
    pub fn changed_files(&mut self) -> Vec<PathBuf> {
        let mut out = Vec::new();
        for (p, s) in &mut self.files {
            let now = stamp(p);
            if now != *s {
                *s = now;
                out.push(p.clone());
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("courses-watch-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn a_change_is_reported_once() {
        let dir = scratch("once");
        let (a, b) = (dir.join("course.json"), dir.join("rules.json"));
        std::fs::write(&a, "{}").unwrap();
        std::fs::write(&b, "{}").unwrap();
        let mut w = CourseWatcher::from_paths([a.clone(), b.clone(), a.clone()]);
        assert_eq!(w.paths().count(), 2);
        assert!(!w.changed());
        std::fs::write(&b, "{ \"x\": 1 }").unwrap();
        assert_eq!(w.changed_files(), vec![b.clone()]);
        assert!(!w.changed(), "only once");
        std::fs::remove_file(&a).unwrap();
        assert!(w.changed(), "a deleted file counts");
        std::fs::write(&a, "{}").unwrap();
        assert!(w.changed(), "and so does one coming back");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_loaded_course_watches_its_file_its_rules_and_the_library() {
        let dir = scratch("loaded");
        let lib = crate::library::ElementLibrary::bundled();
        let text = r#"{ "format": 1,
          "meta": { "name": "t", "kind": "custom", "version": "1", "units": { "length": "in", "angle": "deg" } },
          "field": {}, "rules": "rules.json" }"#;
        let mut c = LoadedCourse::new(serde_json::from_str(text).unwrap(), &lib);
        c.path = Some(dir.join("c.json"));
        let w = CourseWatcher::new(&c, Some(&dir.join("elements.json")));
        let paths: Vec<&Path> = w.paths().collect();
        assert_eq!(
            paths,
            [
                dir.join("c.json"),
                dir.join("rules.json"),
                dir.join("elements.json")
            ]
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
