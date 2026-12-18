//! CODRONE_SIM_CALIBRATION: opens the calibration screen at startup and
//! drives it for screenshots and tests. a comma list:
//!
//! - `open` (any entry opens the screen), `open:<path>` adds a session
//!   folder or a folder of sessions and selects what's in it
//! - `tab:sessions|results|profiles`
//! - `base:<profile name or path>`, `groups:<id>+<id>`, `seed:<n>`
//! - `fit` starts the fit at once, `results` shows the results when it ends,
//!   `overlay:<text>` picks the first overlay whose label has the text,
//!   `save:<name>` saves the profile under that name and the report
//! - `pick:<profile name>` selects a profile in the picker, `fly` flies it
//!   (rebuilds the simulator), `tick:<name>` ticks one for the team
//!   average (repeatable), `average:<name>` writes the average
//! - `start:<profile name or path>` starts the "Set by hand" page from that
//!   profile, `set:<id>=<value>` sets a measured value (screen units, ids
//!   as in calibration::hand) or any profile value by key (profile units,
//!   list items joined by '+'), `handsave:<name>` saves it under that name
//!   (overwriting), `advanced` or `advanced:<search>` opens the list of
//!   every other value (with that search text)
//! - `import:<file>` copies a profile file into the user's profiles,
//!   `export:<path>` writes the picked profile there (overwriting)

use super::Tab;
use calibration::groups::GroupId;

#[derive(Debug, Default, Clone, PartialEq)]
pub struct Hooks {
    pub open: bool,
    pub paths: Vec<String>,
    pub tab: Option<Tab>,
    pub base: Option<String>,
    pub groups: Option<Vec<GroupId>>,
    pub seed: Option<u64>,
    pub fit: bool,
    pub results: bool,
    pub overlay: Option<String>,
    pub save: Option<String>,
    pub pick: Option<String>,
    pub fly: bool,
    pub ticks: Vec<String>,
    pub average: Option<String>,
    pub start: Option<String>,
    /// (id or key, value text)
    pub sets: Vec<(String, String)>,
    pub hand_save: Option<String>,
    /// Some(search text) opens the advanced list
    pub advanced: Option<String>,
    pub import: Option<String>,
    pub export: Option<String>,
    pub unknown: Vec<String>,
}

pub fn parse(text: &str) -> Hooks {
    let mut h = Hooks::default();
    for word in text.split(',').map(str::trim).filter(|w| !w.is_empty()) {
        h.open = true;
        let (name, arg) = word.split_once(':').unwrap_or((word, ""));
        let arg = arg.trim();
        let mut ok = true;
        match name.trim().to_ascii_lowercase().as_str() {
            "open" if arg.is_empty() => {}
            "open" => h.paths.push(arg.to_string()),
            "tab" => match arg.to_ascii_lowercase().as_str() {
                "sessions" | "fit" => h.tab = Some(Tab::Sessions),
                "results" => h.tab = Some(Tab::Results),
                "profiles" | "profile" => h.tab = Some(Tab::Profiles),
                "hand" => h.tab = Some(Tab::Hand),
                _ => ok = false,
            },
            "base" if !arg.is_empty() => h.base = Some(arg.to_string()),
            "groups" => {
                let mut groups = Vec::new();
                let mut all_known = true;
                for id in arg.split('+').map(str::trim).filter(|g| !g.is_empty()) {
                    match GroupId::from_id(id) {
                        Some(g) => groups.push(g),
                        None => all_known = false,
                    }
                }
                ok = all_known;
                h.groups = Some(groups);
            }
            "seed" => match arg.parse() {
                Ok(n) => h.seed = Some(n),
                Err(_) => ok = false,
            },
            "fit" => h.fit = true,
            "results" => h.results = true,
            "overlay" if !arg.is_empty() => h.overlay = Some(arg.to_string()),
            "save" if !arg.is_empty() => h.save = Some(arg.to_string()),
            "pick" if !arg.is_empty() => h.pick = Some(arg.to_string()),
            "fly" => h.fly = true,
            "tick" if !arg.is_empty() => h.ticks.push(arg.to_string()),
            "average" if !arg.is_empty() => h.average = Some(arg.to_string()),
            "start" if !arg.is_empty() => h.start = Some(arg.to_string()),
            "set" => match arg.split_once('=') {
                Some((k, v)) if !k.trim().is_empty() && !v.trim().is_empty() => {
                    h.sets.push((k.trim().to_string(), v.trim().to_string()));
                }
                _ => ok = false,
            },
            "handsave" if !arg.is_empty() => h.hand_save = Some(arg.to_string()),
            "advanced" => h.advanced = Some(arg.to_string()),
            "import" if !arg.is_empty() => h.import = Some(arg.to_string()),
            "export" if !arg.is_empty() => h.export = Some(arg.to_string()),
            _ => ok = false,
        }
        if !ok {
            h.unknown.push(word.to_string());
        }
    }
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_hook_parses() {
        let h = parse(
            "open:/tmp/s1, open:C:\\data\\s2,tab:results,base:team-drone-a,groups:velocity+yaw,\
             seed:7,fit,results,overlay:HOLDOUT,save:team-drone-b",
        );
        assert!(h.open && h.fit && h.results);
        assert_eq!(h.paths, ["/tmp/s1", "C:\\data\\s2"]);
        assert_eq!(h.tab, Some(Tab::Results));
        assert_eq!(h.base.as_deref(), Some("team-drone-a"));
        assert_eq!(h.groups, Some(vec![GroupId::Velocity, GroupId::Yaw]));
        assert_eq!(h.seed, Some(7));
        assert_eq!(h.overlay.as_deref(), Some("HOLDOUT"));
        assert_eq!(h.save.as_deref(), Some("team-drone-b"));
        assert!(h.unknown.is_empty(), "{:?}", h.unknown);
        let p = parse("tab:profiles,pick:team-drone-a,fly,tick:a,tick:b,average:team-avg");
        assert_eq!(p.tab, Some(Tab::Profiles));
        assert_eq!(p.pick.as_deref(), Some("team-drone-a"));
        assert!(p.fly && p.open && !p.fit);
        assert_eq!(p.ticks, ["a", "b"]);
        assert_eq!(p.average.as_deref(), Some("team-avg"));
        let m = parse(
            "tab:hand,start:team-drone-a,set:hover_height=80,set:firmware.speed_levels=0.4+0.7+1,\
             handsave:team-drone-b,import:/tmp/x.toml,export:/media/usb",
        );
        assert_eq!(m.tab, Some(Tab::Hand));
        assert_eq!(m.start.as_deref(), Some("team-drone-a"));
        assert_eq!(
            m.sets,
            [
                ("hover_height".to_string(), "80".to_string()),
                ("firmware.speed_levels".to_string(), "0.4+0.7+1".to_string())
            ]
        );
        assert_eq!(m.hand_save.as_deref(), Some("team-drone-b"));
        assert_eq!(m.import.as_deref(), Some("/tmp/x.toml"));
        assert_eq!(m.export.as_deref(), Some("/media/usb"));
        assert_eq!(parse("advanced").advanced.as_deref(), Some(""));
        assert_eq!(parse("advanced:brake").advanced.as_deref(), Some("brake"));
        assert!(m.unknown.is_empty(), "{:?}", m.unknown);
        let bad = parse("set:hover_height,set:=3,set:x=");
        assert_eq!(bad.unknown.len(), 3, "{:?}", bad.unknown);
    }

    #[test]
    fn bad_entries_are_reported_and_nothing_opens_without_entries() {
        assert_eq!(parse(""), Hooks::default());
        assert_eq!(parse(" , "), Hooks::default());
        assert!(parse("open").open);
        let h = parse("tab:nope,groups:velocity+wobble,seed:x,frobnicate");
        assert_eq!(h.unknown.len(), 4, "{:?}", h.unknown);
        assert_eq!(h.tab, None);
        assert_eq!(h.seed, None);
        // the valid groups stay
        assert_eq!(h.groups, Some(vec![GroupId::Velocity]));
        assert!(h.open);
    }
}
