//! json helpers for the editor (element params, the rules form): numbers
//! written the way course files write them, short labels

pub use serde_json::{Value, from_str, from_value, to_value};

/// largest integer an f64 holds exactly
const EXACT_INT: f64 = 9_007_199_254_740_992.0;

/// a number the way the course files write them: whole numbers without a
/// fraction (102, not 102.0), so an edited value looks like a typed one
pub fn num(x: f64) -> Value {
    if x.is_finite() && x.fract() == 0.0 && x.abs() < EXACT_INT {
        Value::from(x as i64)
    } else {
        Value::from(x)
    }
}

pub fn string(s: &str) -> Value {
    Value::from(s)
}

pub fn boolean(b: bool) -> Value {
    Value::from(b)
}

/// a short one line rendering for labels
pub fn brief(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Array(a) => format!("[{} items]", a.len()),
        Value::Object(o) => format!("{{{} fields}}", o.len()),
        other => other.to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_numbers_stay_integers() {
        assert_eq!(num(102.0).to_string(), "102");
        assert_eq!(num(-3.0).to_string(), "-3");
        assert_eq!(num(2.5).to_string(), "2.5");
        assert_eq!(num(f64::NAN), Value::Null);
        assert_eq!(string("red"), Value::from("red"));
        assert_eq!(brief(&from_str::<Value>("[1,2]").unwrap()), "[2 items]");
    }
}
