//! element parameters in the editor: the library's defaults in the course's
//! units, overrides, and checking a typed value against the library's spec
//! (kind, choices, min and max) before it goes into the course

use super::json::{self, Value};
use courses::library::{ElementType, ParamKind, ParamSpec};
use courses::{AngleUnit, Course, Element, ElementLibrary, Units};

/// library unit -> course unit factors
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scale {
    pub length: f64,
    pub angle: f64,
}

impl Scale {
    pub fn new(course: &Units, library: &Units) -> Scale {
        Scale {
            length: library.length.metres() / course.length.metres(),
            angle: library.angle.radians() / course.angle.radians(),
        }
    }

    pub fn of(course: &Course, lib: &ElementLibrary) -> Scale {
        Scale::new(&course.meta.units, &lib.units)
    }

    fn factor(&self, kind: ParamKind) -> Option<f64> {
        match kind {
            ParamKind::Length => Some(self.length),
            ParamKind::Angle => Some(self.angle),
            _ => None,
        }
    }
}

/// one full turn in a unit
pub fn full_turn(u: AngleUnit) -> f64 {
    match u {
        AngleUnit::Deg => 360.0,
        AngleUnit::Rad => std::f64::consts::TAU,
    }
}

/// the unit a parameter's value is in, inside a course with these units
pub fn unit_label(spec: &ParamSpec, units: &Units) -> String {
    match spec.kind {
        ParamKind::Length => units.length.name().to_string(),
        ParamKind::Angle => units.angle.name().to_string(),
        _ => spec.unit.clone().unwrap_or_default(),
    }
}

/// drop float noise from a unit conversion (102 in -> 259.08 cm, not
/// 259.08000000000004)
fn tidy(v: f64) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    let digits = 12 - v.abs().log10().ceil() as i32;
    let k = 10f64.powi(digits.clamp(0, 15));
    (v * k).round() / k
}

fn convert(kind: ParamKind, v: &Value, scale: Scale) -> Value {
    match (scale.factor(kind), v.as_f64()) {
        (Some(f), Some(x)) if f != 1.0 => json::num(tidy(x * f)),
        _ => v.clone(),
    }
}

/// a library value (library units) in the course's units. lists convert
/// the length and angle fields of their objects (`library::list_fields`)
pub fn to_course(type_name: &str, name: &str, spec: &ParamSpec, v: &Value, scale: Scale) -> Value {
    if spec.kind != ParamKind::List {
        return convert(spec.kind, v, scale);
    }
    let (Some(fields), Some(items)) =
        (courses::library::list_fields(type_name, name), v.as_array())
    else {
        return v.clone();
    };
    Value::Array(
        items
            .iter()
            .map(|item| {
                let mut item = item.clone();
                if let Some(o) = item.as_object_mut() {
                    for (field, kind, _, _) in fields {
                        if let Some(x) = o.get_mut(*field) {
                            *x = convert(*kind, x, scale);
                        }
                    }
                }
                item
            })
            .collect(),
    )
}

pub fn spec<'a>(lib: &'a ElementLibrary, kind: &str, name: &str) -> Option<&'a ParamSpec> {
    lib.types.get(kind)?.params.get(name)
}

/// the library's default for a param of this element (library units): a
/// param that `follows` a choice takes that choice's default
pub fn library_default<'a>(lib: &'a ElementLibrary, el: &Element, name: &str) -> Option<&'a Value> {
    let s = spec(lib, &el.kind, name)?;
    if let Some(f) = &s.follows {
        let choice = el
            .params
            .get(f)
            .or_else(|| spec(lib, &el.kind, f).map(|fs| &fs.default))
            .and_then(Value::as_str);
        if let Some(v) = choice.and_then(|c| s.defaults.get(c)) {
            return Some(v);
        }
    }
    Some(&s.default)
}

/// the default in the course's units
pub fn default_in_course(
    course: &Course,
    lib: &ElementLibrary,
    el: &Element,
    name: &str,
) -> Option<Value> {
    let s = spec(lib, &el.kind, name)?;
    let d = library_default(lib, el, name)?;
    Some(to_course(&el.kind, name, s, d, Scale::of(course, lib)))
}

/// the value in effect: the element's override, else the library's default
/// converted to the course's units
pub fn resolved(course: &Course, lib: &ElementLibrary, el: &Element, name: &str) -> Option<Value> {
    match el.params.get(name) {
        Some(v) => Some(v.clone()),
        None => default_in_course(course, lib, el, name),
    }
}

pub fn resolved_f64(
    course: &Course,
    lib: &ElementLibrary,
    el: &Element,
    name: &str,
) -> Option<f64> {
    resolved(course, lib, el, name).and_then(|v| v.as_f64())
}

/// the parameter that sets an element's colour: the first choice named
/// `color` or `*_color`
pub fn color_param(t: &ElementType) -> Option<&str> {
    t.params
        .iter()
        .filter(|(_, s)| s.kind == ParamKind::Choice)
        .map(|(n, _)| n.as_str())
        .find(|n| *n == "color" || n.ends_with("_color"))
}

/// a value for a parameter, checked against its spec. numbers are given in
/// the course's units and compared with min / max in the library's
pub fn check(name: &str, spec: &ParamSpec, v: &Value, scale: Scale) -> Result<Value, String> {
    let range = |x: f64| -> Result<(), String> {
        let f = scale.factor(spec.kind).unwrap_or(1.0);
        let lib = x / f;
        let eps = 1e-9 * lib.abs().max(1.0);
        if let Some(min) = spec.min
            && lib < min - eps
        {
            return Err(format!(
                "{name}: {} is below the minimum {}",
                tidy(x),
                tidy(min * f)
            ));
        }
        if let Some(max) = spec.max
            && lib > max + eps
        {
            return Err(format!(
                "{name}: {} is above the maximum {}",
                tidy(x),
                tidy(max * f)
            ));
        }
        Ok(())
    };
    match spec.kind {
        ParamKind::Length | ParamKind::Angle | ParamKind::Number => {
            let x = v
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| format!("{name}: wants a number, not {}", json::brief(v)))?;
            range(x)?;
            Ok(json::num(x))
        }
        ParamKind::Count => {
            let x = v
                .as_f64()
                .filter(|x| x.is_finite() && x.fract() == 0.0 && *x >= 0.0)
                .ok_or_else(|| format!("{name}: wants a whole number, not {}", json::brief(v)))?;
            range(x)?;
            Ok(json::num(x))
        }
        ParamKind::Text => v
            .as_str()
            .map(json::string)
            .ok_or_else(|| format!("{name}: wants text, not {}", json::brief(v))),
        ParamKind::Choice => {
            let s = v.as_str().ok_or_else(|| {
                format!("{name}: wants one of the choices, not {}", json::brief(v))
            })?;
            if !spec.choices.is_empty() && !spec.choices.iter().any(|c| c == s) {
                return Err(format!(
                    "{name}: {s:?} isn't one of {}",
                    spec.choices.join(", ")
                ));
            }
            Ok(json::string(s))
        }
        ParamKind::Bool => v
            .as_bool()
            .map(json::boolean)
            .ok_or_else(|| format!("{name}: wants true or false, not {}", json::brief(v))),
        ParamKind::List => {
            if v.is_array() {
                Ok(v.clone())
            } else {
                Err(format!("{name}: wants a list, not {}", json::brief(v)))
            }
        }
        // kinds added later by the library owner: taken as they are
        #[allow(unreachable_patterns)]
        _ => Ok(v.clone()),
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use courses::LengthUnit;
    use courses::library::Kit;

    pub fn spec_of(kind: ParamKind, default: Value) -> ParamSpec {
        ParamSpec {
            kind,
            default,
            ..ParamSpec::default()
        }
    }

    const IN_DEG: Units = Units {
        length: LengthUnit::In,
        angle: AngleUnit::Deg,
    };
    const CM_RAD: Units = Units {
        length: LengthUnit::Cm,
        angle: AngleUnit::Rad,
    };

    #[test]
    fn lengths_convert_between_library_and_course_units() {
        let s = Scale::new(&CM_RAD, &IN_DEG);
        let len = spec_of(ParamKind::Length, json::num(102.0));
        assert_eq!(
            to_course("arch_gate", "outer_width", &len, &len.default, s),
            json::num(259.08)
        );
        let ang = spec_of(ParamKind::Angle, json::num(180.0));
        let r = to_course("x", "y", &ang, &ang.default, s).as_f64().unwrap();
        assert!((r - std::f64::consts::PI).abs() < 1e-9);
        // same units: untouched
        let same = Scale::new(&IN_DEG, &IN_DEG);
        assert_eq!(
            to_course("arch_gate", "outer_width", &len, &len.default, same),
            json::num(102.0)
        );
        assert_eq!(unit_label(&len, &CM_RAD), "cm");
        let mut mass = spec_of(ParamKind::Number, json::num(1.0));
        mass.unit = Some("g".into());
        assert_eq!(unit_label(&mass, &IN_DEG), "g");
        // list fields convert too (spiral rings)
        let rings = spec_of(
            ParamKind::List,
            json::from_str(r#"[{"outer_diameter": 10, "yaw": 90}]"#).unwrap(),
        );
        let r = to_course("spiral", "rings", &rings, &rings.default, s);
        assert_eq!(r[0]["outer_diameter"], json::num(25.4));
        assert!((r[0]["yaw"].as_f64().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn values_are_checked_against_kind_choices_and_range() {
        let same = Scale::new(&IN_DEG, &IN_DEG);
        let mut len = spec_of(ParamKind::Length, json::num(10.0));
        len.min = Some(1.0);
        len.max = Some(20.0);
        assert_eq!(
            check("w", &len, &json::num(12.0), same),
            Ok(json::num(12.0))
        );
        assert!(
            check("w", &len, &json::num(0.5), same)
                .unwrap_err()
                .contains("minimum")
        );
        assert!(
            check("w", &len, &json::num(25.0), same)
                .unwrap_err()
                .contains("maximum")
        );
        assert!(check("w", &len, &json::string("x"), same).is_err());
        // limits are in library units: 20 in = 50.8 cm
        let cm = Scale::new(
            &Units {
                length: LengthUnit::Cm,
                angle: AngleUnit::Deg,
            },
            &IN_DEG,
        );
        assert!(check("w", &len, &json::num(50.8), cm).is_ok());
        assert!(check("w", &len, &json::num(51.0), cm).is_err());

        let mut color = spec_of(ParamKind::Choice, json::string("red"));
        color.choices = vec!["red".into(), "blue".into()];
        assert_eq!(
            check("color", &color, &json::string("blue"), same),
            Ok(json::string("blue"))
        );
        assert!(check("color", &color, &json::string("green"), same).is_err());
        let count = spec_of(ParamKind::Count, json::num(1.0));
        assert!(check("n", &count, &json::num(2.5), same).is_err());
        assert!(check("n", &count, &json::num(-1.0), same).is_err());
        assert_eq!(
            check("n", &count, &json::num(3.0), same),
            Ok(json::num(3.0))
        );
        let b = spec_of(ParamKind::Bool, json::boolean(true));
        assert!(check("open", &b, &json::num(1.0), same).is_err());
        let list = spec_of(ParamKind::List, Value::Array(vec![]));
        assert!(check("segments", &list, &json::num(1.0), same).is_err());
        let text = spec_of(ParamKind::Text, json::string(""));
        assert_eq!(
            check("on", &text, &json::string("track_1"), same),
            Ok(json::string("track_1"))
        );
        assert!(check("on", &text, &json::num(1.0), same).is_err());
        // a choice without choices takes any string
        let free = spec_of(ParamKind::Choice, json::string(""));
        assert!(check("wire_to", &free, &json::string("anything"), same).is_ok());
    }

    #[test]
    fn defaults_follow_their_choice() {
        let lib = ElementLibrary::parse(
            r#"{ "format": 1, "units": { "length": "in", "angle": "deg" }, "types": { "cube": {
                 "label": "Cube", "kit": "field", "params": {
                   "size": { "kind": "choice", "choices": ["large", "small"], "default": "large" },
                   "width": { "kind": "length", "default": 17, "follows": "size", "defaults": { "large": 17, "small": 12 } } } } } }"#,
        )
        .unwrap();
        let course: Course = json::from_str(crate::editor::model::tests::COURSE).unwrap();
        let mut el: Element =
            json::from_str(r#"{ "id": "c", "type": "cube", "pose": { "x": 0, "y": 0 } }"#).unwrap();
        assert_eq!(resolved_f64(&course, &lib, &el, "width"), Some(17.0));
        el.params.insert("size".into(), json::string("small"));
        assert_eq!(resolved_f64(&course, &lib, &el, "width"), Some(12.0));
        el.params.insert("width".into(), json::num(13.0));
        assert_eq!(resolved_f64(&course, &lib, &el, "width"), Some(13.0));
    }

    #[test]
    fn the_colour_param_is_found_by_name() {
        let mut t = ElementType {
            label: "x".into(),
            kit: Kit::Game,
            description: String::new(),
            params: Default::default(),
            cite: Vec::new(),
        };
        assert_eq!(color_param(&t), None);
        let mut c = spec_of(ParamKind::Choice, json::string("red_white"));
        c.choices = vec!["red_white".into()];
        t.params.insert("plate_color".into(), c);
        t.params.insert(
            "plate_length".into(),
            spec_of(ParamKind::Length, json::num(1.0)),
        );
        assert_eq!(color_param(&t), Some("plate_color"));
    }
}
