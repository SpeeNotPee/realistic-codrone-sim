//! calibrating by hand: the numbers a team can measure on its own drone
//! with a tape, a stopwatch and the controller (hover height, speeds, turn
//! and climb rates, auto-land height, battery capacity), shown in the units
//! people measure in, checked against sane ranges and turned into profile
//! values. `profile_out::write_by_hand` writes them.
//!
//! any other profile value can be set by its key too (`parse_values` reads
//! the text the screen's advanced list takes); those are only checked by
//! the profile loader.

use sim_core::Profile;

/// one value people can measure, as the screen shows it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HandParam {
    /// short id for hooks and tests, e.g. "hover_height"
    pub id: &'static str,
    /// the profile key ("section.name")
    pub key: &'static str,
    /// the element of a list value (speed_levels), None for one number
    pub index: Option<usize>,
    pub label: &'static str,
    /// the unit the screen shows
    pub unit: &'static str,
    /// screen value = profile value x scale (m -> cm is 100)
    pub scale: f64,
    /// accepted range, in screen units
    pub min: f64,
    pub max: f64,
    /// decimals the screen shows
    pub decimals: usize,
    /// how to measure it, and what it changes
    pub help: &'static str,
}

/// the values the "Set by hand" page lists, in that order
pub const HAND_PARAMS: &[HandParam] = &[
    HandParam {
        id: "hover_height",
        key: "firmware.takeoff_height",
        index: None,
        label: "Hover height after takeoff",
        unit: "cm",
        scale: 100.0,
        min: 30.0,
        max: 150.0,
        decimals: 0,
        help: "take off and let it settle for a few seconds, then measure from the floor to the bottom of the drone. the drone overshoots a bit first; use where it settles",
    },
    HandParam {
        id: "top_speed",
        key: "firmware.top_speed",
        index: None,
        label: "Top speed at speed level 3",
        unit: "m/s",
        scale: 1.0,
        min: 0.5,
        max: 4.0,
        decimals: 2,
        help: "at speed level 3, hold the right stick fully forward over a measured stretch (3 m or more after it has sped up) and time it: distance / time",
    },
    HandParam {
        id: "speed_level_1",
        key: "firmware.speed_levels",
        index: Some(0),
        label: "Speed level 1",
        unit: "% of level 3",
        scale: 100.0,
        min: 5.0,
        max: 100.0,
        decimals: 0,
        help: "top speed at speed level 1 as a share of level 3 (time the same stretch at both levels). the firmware scales speed, tilt, climb rate and turn rate by this share",
    },
    HandParam {
        id: "speed_level_2",
        key: "firmware.speed_levels",
        index: Some(1),
        label: "Speed level 2",
        unit: "% of level 3",
        scale: 100.0,
        min: 5.0,
        max: 100.0,
        decimals: 0,
        help: "top speed at speed level 2 as a share of level 3. scales speed, tilt, climb rate and turn rate like level 1",
    },
    HandParam {
        id: "yaw_rate",
        key: "firmware.top_yaw_rate",
        index: None,
        label: "Turn rate at full stick, level 3",
        unit: "deg/s",
        scale: 1.0,
        min: 30.0,
        max: 400.0,
        decimals: 0,
        help: "hovering at speed level 3, hold the left stick fully to one side and time several full turns: 360 x turns / seconds",
    },
    HandParam {
        id: "climb_rate",
        key: "firmware.top_climb_speed",
        index: None,
        label: "Climb rate at full throttle, level 3",
        unit: "m/s",
        scale: 1.0,
        min: 0.2,
        max: 3.0,
        decimals: 2,
        help: "from a low hover at speed level 3, push the left stick fully up and time the climb past a measured height (a 1 m mark on the wall): height / time. the simulator uses the same rate down",
    },
    HandParam {
        id: "auto_land_height",
        key: "firmware.auto_land_height",
        index: None,
        label: "Auto-land height",
        unit: "cm",
        scale: 100.0,
        min: 5.0,
        max: 60.0,
        decimals: 0,
        help: "pull the left stick down slowly from a hover: the height where the drone stops descending on the stick and lands by itself",
    },
    HandParam {
        id: "battery_capacity",
        key: "battery.capacity",
        index: None,
        label: "Battery capacity",
        unit: "mAh",
        scale: 1.0,
        min: 100.0,
        max: 2000.0,
        decimals: 0,
        help: "printed on the battery (the stock battery is 530 mAh). an old battery holds less: lower it when flights end early",
    },
];

/// a hand-measured value by its id
pub fn param(id: &str) -> Option<&'static HandParam> {
    HAND_PARAMS.iter().find(|p| p.id == id)
}

/// the value a profile has for `p`, in screen units (None = the profile
/// lacks the key or the element)
pub fn read(profile: &Profile, p: &HandParam) -> Option<f64> {
    let v = profile.params.get(p.key)?;
    v.value.get(p.index.unwrap_or(0)).map(|x| x * p.scale)
}

/// the profile values that hold `values` (screen units, by id), with the
/// rest of each list kept from `base`. Err says which value is out of its
/// range or why two don't fit together. values equal to the base's (to
/// the shown decimals) give no edit
pub fn edits(base: &Profile, values: &[(&str, f64)]) -> Result<Vec<(String, Vec<f64>)>, String> {
    let mut out: Vec<(String, Vec<f64>)> = Vec::new();
    let mut seen: Vec<&str> = Vec::new();
    for &(id, x) in values {
        let p = param(id).ok_or_else(|| format!("{id}: not a hand-measured value"))?;
        if seen.contains(&id) {
            return Err(format!("{}: given twice", p.label));
        }
        seen.push(id);
        if !x.is_finite() || x < p.min || x > p.max {
            return Err(format!(
                "{}: {} {} is outside {} to {} {}",
                p.label,
                shown(x, p.decimals),
                p.unit,
                shown(p.min, p.decimals),
                shown(p.max, p.decimals),
                p.unit
            ));
        }
        let old =
            read(base, p).ok_or_else(|| format!("{}: the profile has no {}", p.label, p.key))?;
        if shown(old, p.decimals) == shown(x, p.decimals) {
            continue;
        }
        let i = p.index.unwrap_or(0);
        let value = x / p.scale;
        match out.iter_mut().find(|(k, _)| k == p.key) {
            Some((_, list)) => list[i] = value,
            None => {
                let mut list = base.params[p.key].value.clone();
                list[i] = value;
                out.push((p.key.to_string(), list));
            }
        }
    }
    check_together(base, &out)?;
    Ok(out)
}

/// values that only make sense together: the speed levels rise and the
/// auto-land height is below the hover height
fn check_together(base: &Profile, edits: &[(String, Vec<f64>)]) -> Result<(), String> {
    let get = |key: &str| -> Vec<f64> {
        edits
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.clone())
            .or_else(|| base.params.get(key).map(|p| p.value.clone()))
            .unwrap_or_default()
    };
    let levels = get("firmware.speed_levels");
    if levels.len() == 3 && !(levels[0] <= levels[1] && levels[1] <= levels[2]) {
        return Err(format!(
            "speed level 1 ({} %) must not be above speed level 2 ({} %), nor level 2 above level 3",
            shown(levels[0] * 100.0, 0),
            shown(levels[1] * 100.0, 0)
        ));
    }
    let (land, hover) = (
        get("firmware.auto_land_height"),
        get("firmware.takeoff_height"),
    );
    if let (Some(land), Some(hover)) = (land.first(), hover.first())
        && land >= hover
    {
        return Err(format!(
            "the auto-land height ({} cm) must be below the hover height ({} cm)",
            shown(land * 100.0, 0),
            shown(hover * 100.0, 0)
        ));
    }
    Ok(())
}

/// numbers as the advanced list takes them: "0.75", "0.3, 0.7, 1.0" or
/// "[0.3 0.7 1]"
pub fn parse_values(text: &str) -> Result<Vec<f64>, String> {
    let inner = text.trim().trim_start_matches('[').trim_end_matches(']');
    let parts: Vec<&str> = inner
        .split(|c: char| c == ',' || c.is_whitespace())
        .filter(|s| !s.is_empty())
        .collect();
    if parts.is_empty() {
        return Err("no number".into());
    }
    parts
        .iter()
        .map(|s| {
            s.parse::<f64>()
                .ok()
                .filter(|x| x.is_finite())
                .ok_or_else(|| format!("{s:?} is not a number"))
        })
        .collect()
}

/// a value list as the advanced list shows it
pub fn format_values(values: &[f64]) -> String {
    let items: Vec<String> = values.iter().map(|x| format!("{x}")).collect();
    match items.len() {
        1 => items[0].clone(),
        _ => items.join(", "),
    }
}

/// `x` rounded to `decimals`, as text
pub fn shown(x: f64, decimals: usize) -> String {
    format!("{x:.decimals$}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default() -> Profile {
        Profile::cde_default()
    }

    #[test]
    fn every_hand_value_is_in_the_default_profile_in_its_range() {
        let p = default();
        for h in HAND_PARAMS {
            let v = read(&p, h).unwrap_or_else(|| panic!("{} missing", h.key));
            assert!(
                (h.min..=h.max).contains(&v),
                "{}: default {v} outside {}..{}",
                h.id,
                h.min,
                h.max
            );
            assert!(!h.help.is_empty() && !h.label.is_empty());
        }
        let ids: Vec<&str> = HAND_PARAMS.iter().map(|h| h.id).collect();
        let mut unique = ids.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(ids.len(), unique.len(), "ids are unique");
        // the screen units: cm for heights, % for the levels
        let near = |id: &str, want: f64| {
            let got = read(&p, param(id).unwrap()).unwrap();
            assert!((got - want).abs() < 1e-9, "{id}: {got} vs {want}");
        };
        near("hover_height", 75.0);
        near("speed_level_1", 30.0);
        near("auto_land_height", 25.0);
        near("battery_capacity", 530.0);
    }

    #[test]
    fn screen_values_become_profile_values() {
        let p = default();
        let e = edits(
            &p,
            &[
                ("hover_height", 80.0),
                ("top_speed", 1.45),
                ("speed_level_1", 43.0),
                ("speed_level_2", 73.0),
                ("yaw_rate", 180.0), // unchanged: no edit
            ],
        )
        .unwrap();
        assert_eq!(
            e,
            vec![
                ("firmware.takeoff_height".to_string(), vec![0.8]),
                ("firmware.top_speed".to_string(), vec![1.45]),
                // both levels in one edit, level 3 kept
                ("firmware.speed_levels".to_string(), vec![0.43, 0.73, 1.0]),
            ]
        );
        // a value equal to the base at the shown decimals is no change
        assert!(edits(&p, &[("hover_height", 75.2)]).unwrap().is_empty());
    }

    #[test]
    fn values_out_of_range_or_out_of_order_are_refused() {
        let p = default();
        let e = edits(&p, &[("hover_height", 300.0)]).unwrap_err();
        assert!(
            e.contains("Hover height") && e.contains("30 to 150 cm"),
            "{e}"
        );
        assert!(edits(&p, &[("top_speed", f64::NAN)]).is_err());
        let e = edits(&p, &[("speed_level_1", 80.0)]).unwrap_err();
        assert!(e.contains("speed level 1"), "{e}");
        let e = edits(&p, &[("hover_height", 40.0), ("auto_land_height", 45.0)]).unwrap_err();
        assert!(e.contains("auto-land"), "{e}");
        assert!(edits(&p, &[("nope", 1.0)]).is_err());
        let e = edits(&p, &[("top_speed", 1.0), ("top_speed", 2.0)]).unwrap_err();
        assert!(e.contains("twice"), "{e}");
    }

    #[test]
    fn value_text_reads_one_number_or_a_list() {
        assert_eq!(parse_values("0.75").unwrap(), vec![0.75]);
        assert_eq!(parse_values(" 0.3, 0.7,1.0 ").unwrap(), vec![0.3, 0.7, 1.0]);
        assert_eq!(parse_values("[0.3 0.7 1]").unwrap(), vec![0.3, 0.7, 1.0]);
        assert_eq!(parse_values("7.3e-5").unwrap(), vec![7.3e-5]);
        for bad in ["", "[]", "abc", "1, x", "inf", "NaN"] {
            assert!(parse_values(bad).is_err(), "{bad:?}");
        }
        assert_eq!(format_values(&[0.75]), "0.75");
        assert_eq!(format_values(&[0.3, 0.7, 1.0]), "0.3, 0.7, 1");
    }
}
