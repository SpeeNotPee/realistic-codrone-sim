//! the JSON Schemas of course and element library files: generated from the
//! Rust types, committed under assets/courses/schema/, and every bundled
//! file under assets/courses checked against them.
//!
//! after changing a course or library type, regenerate the files with
//!   COURSES_WRITE_SCHEMA=1 cargo test -p courses --test schema
//! and commit them with the change

use courses::course::LoadedCourse;
use courses::library::ElementLibrary;
use serde_json::Value;
use std::path::{Path, PathBuf};

fn assets() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/courses")
}

/// compare a committed schema with the generated one (or write it)
fn committed_matches(name: &str, generated: &str) {
    let path = assets().join("schema").join(name);
    if std::env::var_os("COURSES_WRITE_SCHEMA").is_some() {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, generated).unwrap();
        eprintln!("wrote {}", path.display());
        return;
    }
    let committed = std::fs::read_to_string(&path).unwrap_or_else(|e| {
        panic!(
            "{}: {e}; run COURSES_WRITE_SCHEMA=1 cargo test -p courses --test schema",
            path.display()
        )
    });
    assert!(
        committed == generated,
        "{} is out of date: run COURSES_WRITE_SCHEMA=1 cargo test -p courses --test schema",
        path.display()
    );
}

#[test]
fn the_committed_course_schema_is_the_generated_one() {
    committed_matches("course.schema.json", &courses::course::schema_json());
}

#[test]
fn the_committed_library_schema_is_the_generated_one() {
    committed_matches("elements.schema.json", &courses::library::schema_json());
}

#[test]
fn generating_twice_gives_the_same_text() {
    assert_eq!(
        courses::course::schema_json(),
        courses::course::schema_json()
    );
    let text = courses::library::schema_json();
    assert!(text.ends_with("}\n"));
    let v: Value = serde_json::from_str(&text).unwrap();
    assert!(v["$schema"].as_str().unwrap().contains("json-schema.org"));
}

fn validator(schema: Value) -> jsonschema::Validator {
    jsonschema::validator_for(&schema).expect("the generated schema is a valid schema")
}

fn messages(v: &jsonschema::Validator, instance: &Value) -> Vec<String> {
    v.iter_errors(instance)
        .map(|e| format!("{}: {e}", e.instance_path()))
        .collect()
}

const COURSE: &str = r#"{
  "format": 1,
  "meta": { "name": "t", "kind": "competition", "version": "1", "units": { "length": "in", "angle": "deg" },
            "sources": { "manual": { "title": "Manual", "version": "1.2" } } },
  "field": { "perimeter": { "size": [240, 240], "source": "official", "cite": [{ "doc": "manual", "page": 40 }] },
             "stations": [ { "id": "pilot", "kind": "pilot", "center": [-150, 0], "size": [36, 96], "eye_height": 62 } ] },
  "elements": [ { "id": "arch_red", "type": "arch_gate", "pose": { "x": 0, "y": 0, "yaw": 0 }, "params": { "color": "red" } } ],
  "start": [ { "drone": 1, "pose": { "x": -100, "y": 0 }, "battery": 100 } ],
  "rules": "../rules/x.json"
}"#;

#[test]
fn the_course_schema_accepts_a_course_and_rejects_what_the_loader_rejects() {
    let v = validator(courses::course::schema());
    let good: Value = serde_json::from_str(COURSE).unwrap();
    assert_eq!(messages(&v, &good), Vec::<String>::new());
    let mut bad = good.clone();
    bad["meta"]["colour"] = Value::from("red");
    assert!(!v.is_valid(&bad));
    let mut bad = good.clone();
    bad["field"]["stations"][0]["kind"] = Value::from("referee");
    assert!(!v.is_valid(&bad));
    let mut bad = good;
    bad["elements"][0]["pose"]["x"] = Value::from("far");
    assert!(!v.is_valid(&bad));
}

/// every json file under assets/courses that is a course or a library
fn bundled_files() -> (Vec<PathBuf>, Vec<PathBuf>) {
    let (mut courses, mut libraries) = (Vec::new(), Vec::new());
    let mut stack = vec![assets()];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&dir) else {
            continue;
        };
        for e in entries.flatten() {
            let p = e.path();
            if p.is_dir() {
                if !p.ends_with("schema") {
                    stack.push(p);
                }
                continue;
            }
            if p.extension().is_none_or(|x| x != "json") {
                continue;
            }
            let text = std::fs::read_to_string(&p).unwrap();
            let v: Value = serde_json::from_str(&text)
                .unwrap_or_else(|e| panic!("{}: not json: {e}", p.display()));
            if v.get("meta").is_some() && v.get("field").is_some() {
                courses.push(p);
            } else if v.get("types").is_some() && v.get("units").is_some() {
                libraries.push(p);
            }
        }
    }
    courses.sort();
    libraries.sort();
    (courses, libraries)
}

#[test]
fn every_bundled_file_fits_its_schema() {
    let course_v = validator(courses::course::schema());
    let library_v = validator(courses::library::schema());
    let (courses, libraries) = bundled_files();
    if courses.is_empty() && libraries.is_empty() {
        eprintln!("no course or library files under assets/courses yet");
    }
    for (files, v) in [(&courses, &course_v), (&libraries, &library_v)] {
        for p in files {
            let inst: Value = serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap();
            let errs = messages(v, &inst);
            assert!(errs.is_empty(), "{}:\n{}", p.display(), errs.join("\n"));
        }
    }
}

#[test]
fn every_bundled_course_loads_against_the_bundled_library() {
    let lib_path = assets().join("elements.json");
    if !lib_path.exists() {
        eprintln!("assets/courses/elements.json isn't there yet");
        return;
    }
    let lib = ElementLibrary::load(&lib_path).unwrap_or_else(|e| panic!("{e}"));
    for p in bundled_files().0 {
        let c = LoadedCourse::load(&p, &lib).unwrap_or_else(|e| panic!("{}:\n{e}", p.display()));
        for w in c.problems() {
            eprintln!("{}: {w}", p.display());
        }
    }
}
