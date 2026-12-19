//! command line of the desktop app. owner: core (B1)

use crate::camera::CameraKind;
use crate::perf::Quality;
use crate::shared::FlightView;
use crate::sim_link::RealismPref;
use bevy::prelude::*;

pub const USAGE: &str = "\
usage: realistic-codrone-sim [options]
  --realism ideal|realistic  emulator realism (default: settings, ideal)
  --seed S                 per run random seed (default: settings, 1)
  --no-discovery           don't write the discovery file (codrone-sim run won't find the app)
  --no-devices             don't open the controller or gamepads (keyboard only)
  --quality low|medium|high  graphics preset for this run (default: settings)
  --fly                    skip the main menu, straight to free flight
  --course FILE            fly this course file (path, or relative to assets/courses; implies --fly)
  --mission ID             fly the course of this mission or drill id, e.g. solo_piloting (implies --fly)
  --camera pilot|chase|onboard|top-down|orbit  start camera (implies --fly)
  --view match|training    flight view (implies --fly)
  --fly-demo               take off and hover on the pilot path (implies --fly)
  --focus-drone            orbit camera close up on the drone, following it (implies --fly)
  --perf-overlay           open the performance overlay (F4) at start
  --screenshot PATH        save the window after --frames frames, then exit
  --frames N               frames before the screenshot (default 30)
  --benchmark OUT.csv      fly the fixed benchmark circuit, write per-frame times and a summary, exit
  --seconds N              benchmark length in seconds (default 40)
  --window WxH             window size in physical pixels, e.g. 1920x1080 (default 1280x720)
  --fullscreen             borderless fullscreen on the current monitor
  --setup-python           install codrone-sim for codrone_edu scripts (no window), then exit:
    --python PATH          the python to use (default: the first python3 >= 3.9 found)
    --venv DIR             install into a virtual environment there, made or reused
                           (default: <data>/venv on linux, none on windows)
    --no-venv              install into the python itself (windows default)
    --no-codrone-edu       don't install codrone-edu from PyPI
    --enable               also run codrone-sim enable for that python
  --help";

#[derive(Resource, Debug, Clone, Default, PartialEq)]
pub struct AppArgs {
    /// save a screenshot of the primary window here after `frames` frames, then exit
    pub screenshot: Option<String>,
    pub frames: u32,
    pub realism: Option<RealismPref>,
    pub seed: Option<u64>,
    pub no_discovery: bool,
    pub no_devices: bool,
    pub quality: Option<Quality>,
    pub fly: bool,
    /// a course file to fly
    pub course: Option<String>,
    /// the mission (or drill id) to fly, or to check the course against
    pub mission: Option<String>,
    pub camera: Option<CameraKind>,
    pub view: Option<FlightView>,
    pub fly_demo: bool,
    pub focus_drone: bool,
    pub perf_overlay: bool,
    pub benchmark: Option<String>,
    pub seconds: f64,
    /// physical pixels
    pub window: Option<(u32, u32)>,
    pub fullscreen: bool,
    pub help: bool,
    /// run the python setup instead of the app
    pub setup_python: bool,
    /// --setup-python's options
    pub setup: crate::setup::SetupArgs,
}

const DEFAULT_FRAMES: u32 = 30;
const DEFAULT_BENCHMARK_SECONDS: f64 = 40.0;

/// "1920x1080" -> (1920, 1080)
fn window_size(v: &str) -> Result<(u32, u32), String> {
    let bad = || format!("--window wants WIDTHxHEIGHT like 1920x1080, not '{v}'");
    let (w, h) = v.split_once(['x', 'X']).ok_or_else(bad)?;
    let w: u32 = w.trim().parse().map_err(|_| bad())?;
    let h: u32 = h.trim().parse().map_err(|_| bad())?;
    if !(320..=16384).contains(&w) || !(240..=16384).contains(&h) {
        return Err(bad());
    }
    Ok((w, h))
}

impl AppArgs {
    pub fn parse(mut it: impl Iterator<Item = String>) -> Result<AppArgs, String> {
        let mut a = AppArgs {
            frames: DEFAULT_FRAMES,
            seconds: DEFAULT_BENCHMARK_SECONDS,
            ..AppArgs::default()
        };
        while let Some(arg) = it.next() {
            let mut value = || it.next().ok_or_else(|| format!("{arg} needs a value"));
            match arg.as_str() {
                "--screenshot" => a.screenshot = Some(value()?),
                "--frames" => a.frames = number(&arg, &value()?)?,
                "--realism" => {
                    a.realism = Some(match value()?.as_str() {
                        "ideal" => RealismPref::Ideal,
                        "realistic" => RealismPref::Realistic,
                        v => {
                            return Err(format!("--realism must be ideal or realistic, not '{v}'"));
                        }
                    })
                }
                "--seed" => a.seed = Some(number(&arg, &value()?)?),
                "--no-discovery" => a.no_discovery = true,
                "--no-devices" => a.no_devices = true,
                "--quality" => {
                    let v = value()?;
                    a.quality = Some(
                        Quality::from_name(&v)
                            .ok_or(format!("--quality must be low, medium or high, not '{v}'"))?,
                    )
                }
                "--fly" => a.fly = true,
                "--course" => {
                    a.course = Some(value()?);
                    a.fly = true;
                }
                "--mission" => {
                    a.mission = Some(value()?);
                    a.fly = true;
                }
                "--camera" => {
                    let v = value()?;
                    a.camera = Some(CameraKind::from_name(&v).ok_or(format!(
                        "--camera must be pilot, chase, onboard, top-down or orbit, not '{v}'"
                    ))?);
                    a.fly = true;
                }
                "--view" => {
                    a.view = Some(match value()?.as_str() {
                        "match" => FlightView::Match,
                        "training" => FlightView::Training,
                        v => return Err(format!("--view must be match or training, not '{v}'")),
                    });
                    a.fly = true;
                }
                "--fly-demo" => {
                    a.fly_demo = true;
                    a.fly = true;
                }
                "--perf-overlay" => a.perf_overlay = true,
                "--focus-drone" => {
                    a.focus_drone = true;
                    a.fly = true;
                }
                "--benchmark" => {
                    a.benchmark = Some(value()?);
                    a.fly = true;
                }
                "--seconds" => {
                    a.seconds = number(&arg, &value()?)?;
                    if !(a.seconds.is_finite() && a.seconds > 0.0) {
                        return Err("--seconds must be positive".into());
                    }
                }
                "--window" => a.window = Some(window_size(&value()?)?),
                "--fullscreen" => a.fullscreen = true,
                "--help" | "-h" => a.help = true,
                "--setup-python" => a.setup_python = true,
                "--python" => a.setup.python = Some(value()?),
                "--venv" => a.setup.venv = Some(value()?),
                "--no-venv" => a.setup.no_venv = true,
                "--no-codrone-edu" => a.setup.no_codrone_edu = true,
                "--enable" => a.setup.enable = true,
                other => return Err(format!("unknown option {other}\n{USAGE}")),
            }
        }
        if !a.setup_python && a.setup != crate::setup::SetupArgs::default() {
            return Err(
                "--python, --venv, --no-venv, --no-codrone-edu and --enable go with --setup-python"
                    .into(),
            );
        }
        if a.setup.venv.is_some() && a.setup.no_venv {
            return Err("--venv and --no-venv don't go together".into());
        }
        Ok(a)
    }
}

fn number<T: std::str::FromStr>(flag: &str, v: &str) -> Result<T, String> {
    v.parse()
        .map_err(|_| format!("{flag}: '{v}' is not a valid number"))
}

#[cfg(test)]
mod tests {

    #[test]
    fn window_size_and_fullscreen_parse() {
        let a = AppArgs::parse(
            ["--window", "1920x1080", "--fullscreen"]
                .map(String::from)
                .into_iter(),
        )
        .unwrap();
        assert_eq!(a.window, Some((1920, 1080)));
        assert!(a.fullscreen);
        for bad in ["1920", "axb", "10x10", "1920x"] {
            assert!(
                AppArgs::parse(["--window", bad].map(String::from).into_iter()).is_err(),
                "{bad}"
            );
        }
    }

    use super::*;

    fn parse(s: &str) -> Result<AppArgs, String> {
        AppArgs::parse(s.split_whitespace().map(String::from))
    }

    #[test]
    fn defaults_start_in_the_menu() {
        let a = parse("").unwrap();
        assert!(!a.fly && !a.fly_demo && !a.no_devices && !a.no_discovery);
        assert_eq!(a.frames, DEFAULT_FRAMES);
        assert_eq!(a.screenshot, None);
    }

    #[test]
    fn every_option_parses() {
        let a = parse(
            "--screenshot /tmp/x.png --frames 90 --realism realistic --seed 7 --no-discovery \
             --no-devices --quality high --camera top-down --view match --fly-demo \
             --focus-drone --perf-overlay --benchmark b.csv --seconds 12.5",
        )
        .unwrap();
        assert_eq!(a.screenshot.as_deref(), Some("/tmp/x.png"));
        assert_eq!(a.frames, 90);
        assert_eq!(a.realism, Some(RealismPref::Realistic));
        assert_eq!(a.seed, Some(7));
        assert!(a.no_discovery && a.no_devices && a.fly_demo && a.fly && a.focus_drone);
        assert!(a.perf_overlay);
        assert_eq!(a.quality, Some(Quality::High));
        assert_eq!(a.camera, Some(CameraKind::TopDown));
        assert_eq!(a.view, Some(FlightView::Match));
        assert_eq!(a.benchmark.as_deref(), Some("b.csv"));
        assert_eq!(a.seconds, 12.5);
    }

    #[test]
    fn course_and_mission_parse_and_skip_the_menu() {
        let a = parse("--course assets/courses/drills/hover-box.json --mission hover_box").unwrap();
        assert_eq!(
            a.course.as_deref(),
            Some("assets/courses/drills/hover-box.json")
        );
        assert_eq!(a.mission.as_deref(), Some("hover_box"));
        assert!(a.fly);
        assert!(parse("--mission solo_piloting").unwrap().fly);
        assert!(parse("--course").is_err());
    }

    #[test]
    fn camera_view_and_demo_skip_the_menu() {
        assert!(parse("--camera chase").unwrap().fly);
        assert!(parse("--view training").unwrap().fly);
        assert!(parse("--fly-demo").unwrap().fly);
        assert!(parse("--benchmark x.csv").unwrap().fly);
    }

    #[test]
    fn setup_python_and_its_options_parse() {
        let a = parse("--setup-python").unwrap();
        assert!(a.setup_python && !a.fly);
        assert_eq!(a.setup, crate::setup::SetupArgs::default());
        let a = parse(
            "--setup-python --python /usr/bin/python3.12 --venv /tmp/v --no-codrone-edu --enable",
        )
        .unwrap();
        assert_eq!(a.setup.python.as_deref(), Some("/usr/bin/python3.12"));
        assert_eq!(a.setup.venv.as_deref(), Some("/tmp/v"));
        assert!(a.setup.no_codrone_edu && a.setup.enable && !a.setup.no_venv);
        // the options may come first
        let b = parse("--no-venv --setup-python").unwrap();
        assert!(b.setup_python && b.setup.no_venv);
        for bad in [
            "--python /usr/bin/python3",
            "--enable",
            "--no-venv",
            "--setup-python --venv /a --no-venv",
            "--setup-python --python",
            "--setup-python --venv",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
        assert!(USAGE.contains("--setup-python") && USAGE.contains("--no-codrone-edu"));
    }

    #[test]
    fn bad_options_are_errors() {
        for bad in [
            "--frames",
            "--frames x",
            "--realism wobbly",
            "--quality ultra",
            "--camera fpv",
            "--view arcade",
            "--seconds 0",
            "--seconds -3",
            "--frobnicate",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }
}
