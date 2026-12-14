//! command line of codrone-sim-headless and the resolved run settings.
//! std only: a tiny hand written parser, the profile found next to the repo
//! or in the working directory (the bundled copy as a fallback), and the
//! per user discovery file path.

use sim_core::{Profile, Realism};
use std::path::{Path, PathBuf};

pub const USAGE: &str = "\
usage: codrone-sim-headless [options]
  --drones N               simulated drones, 1 or 2 (default 1)
  --port-base P            first drone tcp port, the next drone gets P+1 (default 0 = any free port)
  --control-port P         json control port (default 0 = any free port)
  --realism ideal|realistic  (default ideal)
  --seed S                 per run random seed (default 1)
  --profile PATH           drone profile toml (default profiles/cde-default.toml)
  --discovery-file PATH    where to write the ready json (default: per user data dir)
  --no-discovery           don't write the discovery file
  --edition standard|jrotc (default standard)
  --color-data DIR         codrone_edu style colour samples (default: $CODRONE_SIM_COLOR_DATA,
                           else an installed codrone_edu's data folder, else the bundled table)
  --course FILE            load this course file (assets/courses/...) with the bundled element
                           library; its match is started from the control port (match_start)
  --help";

pub const MAX_DRONES: usize = 2;
const PROFILE_RELATIVE: &str = "profiles/cde-default.toml";
const DISCOVERY_FILE_NAME: &str = "running.json";

/// which CoDrone EDU the emulator pretends to be (Information, Address)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edition {
    Standard,
    Jrotc,
}

/// the command line as given
#[derive(Clone, Debug, PartialEq)]
pub struct CliOptions {
    pub drones: usize,
    pub port_base: u16,
    pub control_port: u16,
    pub realism: Realism,
    pub seed: u64,
    pub profile: Option<PathBuf>,
    pub discovery_file: Option<PathBuf>,
    pub no_discovery: bool,
    pub edition: Edition,
    /// a folder of colour samples (codrone_edu data layout)
    pub color_data: Option<PathBuf>,
    /// a course file to load at start (M5)
    pub course: Option<PathBuf>,
    pub help: bool,
}

impl Default for CliOptions {
    fn default() -> CliOptions {
        CliOptions {
            drones: 1,
            port_base: 0,
            control_port: 0,
            realism: Realism::Ideal,
            seed: 1,
            profile: None,
            discovery_file: None,
            no_discovery: false,
            edition: Edition::Standard,
            color_data: None,
            course: None,
            help: false,
        }
    }
}

/// everything an emulator run needs, resolved
#[derive(Clone, Debug)]
pub struct Config {
    pub drones: usize,
    pub port_base: u16,
    pub control_port: u16,
    pub realism: Realism,
    pub seed: u64,
    pub profile: Profile,
    /// where the profile came from, for the log
    pub profile_source: String,
    pub discovery_file: Option<PathBuf>,
    pub edition: Edition,
    /// colour samples to load at start (None = the bundled table)
    pub color_data: Option<PathBuf>,
    /// a course to load at start (M5)
    pub course: Option<PathBuf>,
}

impl Config {
    /// one drone, ideal, seed 1, any free ports, bundled profile, no discovery
    /// file (what the tests start)
    pub fn local() -> Config {
        Config {
            drones: 1,
            port_base: 0,
            control_port: 0,
            realism: Realism::Ideal,
            seed: 1,
            profile: Profile::cde_default(),
            profile_source: "bundled".into(),
            discovery_file: None,
            edition: Edition::Standard,
            color_data: None,
            course: None,
        }
    }

    /// resolve the profile and discovery file of a command line
    pub fn from_cli(o: &CliOptions) -> Result<Config, String> {
        let (profile, profile_source) = match &o.profile {
            Some(path) => (load_profile(path)?, path.display().to_string()),
            None => find_default_profile()?,
        };
        let discovery_file = if o.no_discovery {
            None
        } else {
            o.discovery_file.clone().or_else(default_discovery_file)
        };
        Ok(Config {
            drones: o.drones,
            port_base: o.port_base,
            control_port: o.control_port,
            realism: o.realism,
            seed: o.seed,
            profile,
            profile_source,
            discovery_file,
            edition: o.edition,
            color_data: crate::colors::resolve_color_data(o.color_data.as_deref()),
            course: o.course.clone(),
        })
    }

    pub fn realism_name(&self) -> &'static str {
        realism_name(self.realism)
    }
}

pub fn realism_name(r: Realism) -> &'static str {
    match r {
        Realism::Ideal => "ideal",
        Realism::Realistic => "realistic",
    }
}

fn load_profile(path: &Path) -> Result<Profile, String> {
    Profile::load(path).map_err(|e| format!("profile {}: {e}", path.display()))
}

/// profiles/cde-default.toml above the executable (a repo checkout), then in
/// the working directory, then the copy built into the binary
fn find_default_profile() -> Result<(Profile, String), String> {
    let exe_dirs = std::env::current_exe()
        .ok()
        .map(|exe| {
            exe.ancestors()
                .skip(1)
                .map(Path::to_path_buf)
                .collect::<Vec<_>>()
        })
        .unwrap_or_default();
    let cwd = std::env::current_dir().ok().into_iter();
    for dir in exe_dirs.into_iter().chain(cwd) {
        let candidate = dir.join(PROFILE_RELATIVE);
        if candidate.is_file() {
            let p = load_profile(&candidate)?;
            return Ok((p, candidate.display().to_string()));
        }
    }
    Ok((Profile::cde_default(), "bundled".into()))
}

/// the user data folder: %APPDATA%\CoDroneSim on windows, $XDG_DATA_HOME/codrone-sim
/// (default ~/.local/share/codrone-sim) elsewhere. python/codrone_sim/discovery.py
/// resolves the same folder, keep the two in step
pub fn data_dir() -> Option<PathBuf> {
    let os = if cfg!(windows) {
        "windows"
    } else if cfg!(target_os = "macos") {
        "macos"
    } else {
        "linux"
    };
    data_dir_from(|k| std::env::var_os(k), os)
}

fn data_dir_from(var: impl Fn(&str) -> Option<std::ffi::OsString>, os: &str) -> Option<PathBuf> {
    match os {
        "windows" => return Some(PathBuf::from(var("APPDATA")?).join("CoDroneSim")),
        "macos" => {
            return Some(
                PathBuf::from(var("HOME")?).join("Library/Application Support/codrone-sim"),
            );
        }
        _ => {}
    }
    let base = match var("XDG_DATA_HOME").filter(|v| !v.is_empty()) {
        Some(x) => PathBuf::from(x),
        None => PathBuf::from(var("HOME")?).join(".local/share"),
    };
    Some(base.join("codrone-sim"))
}

/// $CODRONE_SIM_DISCOVERY, else running.json in the user data folder (where the
/// python hook looks)
pub fn default_discovery_file() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("CODRONE_SIM_DISCOVERY").filter(|v| !v.is_empty()) {
        return Some(PathBuf::from(p));
    }
    Some(data_dir()?.join(DISCOVERY_FILE_NAME))
}

/// parse the arguments after the program name
pub fn parse(args: &[String]) -> Result<CliOptions, String> {
    let mut o = CliOptions::default();
    let mut it = args.iter();
    while let Some(flag) = it.next() {
        let mut value = || {
            it.next()
                .cloned()
                .ok_or_else(|| format!("{flag} needs a value"))
        };
        match flag.as_str() {
            "--drones" => o.drones = number(flag, &value()?)?,
            "--port-base" => o.port_base = number(flag, &value()?)?,
            "--control-port" => o.control_port = number(flag, &value()?)?,
            "--seed" => o.seed = number(flag, &value()?)?,
            "--realism" => o.realism = parse_realism(&value()?)?,
            "--profile" => o.profile = Some(PathBuf::from(value()?)),
            "--discovery-file" => o.discovery_file = Some(PathBuf::from(value()?)),
            "--no-discovery" => o.no_discovery = true,
            "--edition" => o.edition = parse_edition(&value()?)?,
            "--color-data" => o.color_data = Some(PathBuf::from(value()?)),
            "--course" => o.course = Some(PathBuf::from(value()?)),
            "--help" | "-h" => o.help = true,
            other => return Err(format!("unknown option {other}")),
        }
    }
    if !(1..=MAX_DRONES).contains(&o.drones) {
        return Err(format!("--drones must be 1 to {MAX_DRONES}"));
    }
    if o.port_base != 0 && usize::from(o.port_base) + o.drones - 1 > usize::from(u16::MAX) {
        return Err("--port-base leaves no room for every drone".into());
    }
    Ok(o)
}

fn number<T: std::str::FromStr>(flag: &str, v: &str) -> Result<T, String> {
    v.parse()
        .map_err(|_| format!("{flag}: '{v}' is not a valid number"))
}

fn parse_realism(v: &str) -> Result<Realism, String> {
    match v {
        "ideal" => Ok(Realism::Ideal),
        "realistic" => Ok(Realism::Realistic),
        _ => Err(format!("--realism must be ideal or realistic, not '{v}'")),
    }
}

fn parse_edition(v: &str) -> Result<Edition, String> {
    match v {
        "standard" => Ok(Edition::Standard),
        "jrotc" => Ok(Edition::Jrotc),
        _ => Err(format!("--edition must be standard or jrotc, not '{v}'")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(String::from).collect()
    }

    #[test]
    fn defaults_match_the_contract() {
        let o = parse(&[]).unwrap();
        assert_eq!(o, CliOptions::default());
        assert_eq!(
            (o.drones, o.port_base, o.control_port, o.seed),
            (1, 0, 0, 1)
        );
        assert_eq!(o.realism, Realism::Ideal);
        assert_eq!(o.edition, Edition::Standard);
    }

    #[test]
    fn every_option_parses() {
        let o = parse(&args(
            "--drones 2 --port-base 40100 --control-port 40000 --realism realistic --seed 9 \
             --profile p.toml --discovery-file d.json --no-discovery --edition jrotc \
             --color-data cd --course c.json",
        ))
        .unwrap();
        assert_eq!(o.course, Some(PathBuf::from("c.json")));
        assert_eq!(o.drones, 2);
        assert_eq!((o.port_base, o.control_port, o.seed), (40100, 40000, 9));
        assert_eq!(o.realism, Realism::Realistic);
        assert_eq!(o.profile, Some(PathBuf::from("p.toml")));
        assert_eq!(o.discovery_file, Some(PathBuf::from("d.json")));
        assert!(o.no_discovery);
        assert_eq!(o.edition, Edition::Jrotc);
        assert_eq!(o.color_data, Some(PathBuf::from("cd")));
        let o = parse(&args("--color-data cd")).unwrap();
        let c = Config::from_cli(&o).unwrap();
        assert_eq!(
            c.color_data,
            Some(PathBuf::from("cd")),
            "an explicit folder wins"
        );
    }

    #[test]
    fn bad_options_are_errors() {
        for bad in [
            "--drones 3",
            "--drones 0",
            "--realism wobbly",
            "--edition plus",
            "--seed x",
            "--port-base",
            "--frobnicate",
            "--port-base 65535 --drones 2",
        ] {
            assert!(parse(&args(bad)).is_err(), "{bad}");
        }
    }

    #[test]
    fn no_discovery_wins_over_a_path() {
        let o = parse(&args("--discovery-file x.json --no-discovery")).unwrap();
        let c = Config::from_cli(&o).unwrap();
        assert_eq!(c.discovery_file, None);
        let o = parse(&args("--discovery-file x.json")).unwrap();
        let c = Config::from_cli(&o).unwrap();
        assert_eq!(c.discovery_file, Some(PathBuf::from("x.json")));
    }

    #[test]
    fn the_default_profile_is_found_or_bundled() {
        let c = Config::from_cli(&CliOptions::default()).unwrap();
        assert_eq!(c.profile, Profile::cde_default());
        let missing = parse(&args("--profile /nonexistent/x.toml")).unwrap();
        assert!(Config::from_cli(&missing).is_err());
    }

    #[test]
    fn the_data_dir_matches_the_python_hook() {
        use std::ffi::OsString;
        let env = |pairs: &'static [(&'static str, &'static str)]| {
            move |k: &str| {
                pairs
                    .iter()
                    .find(|(n, _)| *n == k)
                    .map(|(_, v)| OsString::from(v))
            }
        };
        let home = env(&[("HOME", "/h")]);
        assert_eq!(
            data_dir_from(home, "linux"),
            Some(PathBuf::from("/h/.local/share/codrone-sim"))
        );
        let xdg = env(&[("HOME", "/h"), ("XDG_DATA_HOME", "/x")]);
        assert_eq!(
            data_dir_from(xdg, "linux"),
            Some(PathBuf::from("/x/codrone-sim"))
        );
        let empty_xdg = env(&[("HOME", "/h"), ("XDG_DATA_HOME", "")]);
        assert_eq!(
            data_dir_from(empty_xdg, "linux"),
            Some(PathBuf::from("/h/.local/share/codrone-sim"))
        );
        let win = env(&[("APPDATA", "C:/a")]);
        assert_eq!(
            data_dir_from(win, "windows"),
            Some(PathBuf::from("C:/a/CoDroneSim"))
        );
        let mac = env(&[("HOME", "/h")]);
        assert_eq!(
            data_dir_from(mac, "macos"),
            Some(PathBuf::from("/h/Library/Application Support/codrone-sim"))
        );
    }

    #[test]
    fn the_discovery_file_lives_in_the_user_data_dir() {
        let p = default_discovery_file().expect("HOME or APPDATA is set");
        assert!(p.ends_with("running.json"));
        let dir = p.parent().unwrap();
        assert!(dir.ends_with("codrone-sim") || dir.ends_with("CoDroneSim"));
    }
}
