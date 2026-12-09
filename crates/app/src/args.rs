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
  --camera pilot|chase|onboard|top-down|orbit  start camera (implies --fly)
  --view match|training    flight view (implies --fly)
  --fly-demo               take off and hover on the pilot path (implies --fly)
  --focus-drone            orbit camera close up on the drone, following it (implies --fly)
  --perf-overlay           open the performance overlay (F4) at start
  --screenshot PATH        save the window after --frames frames, then exit
  --frames N               frames before the screenshot (default 30)
  --benchmark OUT.csv      fly the fixed benchmark circuit, write per-frame times and a summary, exit
  --seconds N              benchmark length in seconds (default 40)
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
    pub camera: Option<CameraKind>,
    pub view: Option<FlightView>,
    pub fly_demo: bool,
    pub focus_drone: bool,
    pub perf_overlay: bool,
    pub benchmark: Option<String>,
    pub seconds: f64,
    pub help: bool,
}

const DEFAULT_FRAMES: u32 = 30;
const DEFAULT_BENCHMARK_SECONDS: f64 = 40.0;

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
                "--help" | "-h" => a.help = true,
                other => return Err(format!("unknown option {other}\n{USAGE}")),
            }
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
    fn camera_view_and_demo_skip_the_menu() {
        assert!(parse("--camera chase").unwrap().fly);
        assert!(parse("--view training").unwrap().fly);
        assert!(parse("--fly-demo").unwrap().fly);
        assert!(parse("--benchmark x.csv").unwrap().fly);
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
