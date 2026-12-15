//! headless automation and start options: `--screenshot PATH [--frames N]`
//! saves the window after N frames and exits (used to check the views under
//! xvfb), `--fly` / `--camera` / `--view` skip the menu, `--fly-demo` takes off
//! on the pilot path and hovers. the course hooks (CODRONE_SIM_COURSE,
//! CODRONE_SIM_MATCH) load a course and start a match. owner: core (B1)

use crate::args::AppArgs;
use crate::pilot_input::{PilotDevicePref, ScriptedPilot};
use crate::settings::Settings;
use crate::shared::{AppState, FlightView};
use crate::sim_link::{RawSticks, SimLink, buttons};
use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use sim_core::FlightState;
use std::time::Instant;

pub struct AutomationPlugin;

impl Plugin for AutomationPlugin {
    fn build(&self, app: &mut App) {
        let args = app.world().resource::<AppArgs>().clone();
        if args.fly_demo || args.benchmark.is_some() {
            // the scripted pilot sends on the keyboard path. for this run only
            app.world_mut()
                .resource_mut::<Settings>()
                .input
                .pilot_device = PilotDevicePref::Keyboard;
        }
        if let Some(v) = args.view {
            app.insert_resource(v);
        }
        if args.perf_overlay {
            app.world_mut()
                .resource_mut::<crate::shared::OpenPanels>()
                .perf = true;
        }
        app.insert_resource(Demo::default())
            .add_systems(Startup, start_state)
            .add_systems(Update, (fly_demo, take_screenshot).chain())
            .add_systems(Last, report_startup);
    }
}

/// when main() started
#[derive(Resource)]
pub struct Launched(pub Instant);

/// launch to the first finished frame of the main menu, logged once (spec: at
/// most 3 s). frame 1 is the first frame whose ui was drawn and submitted
fn report_startup(launched: Res<Launched>, state: Res<State<AppState>>, mut frames: Local<u32>) {
    *frames += 1;
    if *frames == 2 {
        info!(
            "[app] first frame ({:?}) {:.2} s after launch",
            state.get(),
            launched.0.elapsed().as_secs_f64()
        );
    }
}

/// what the course hooks ask for at startup (screenshots and tests)
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CourseHooks {
    /// CODRONE_SIM_COURSE: a course file (absolute, relative to the working
    /// directory or to assets/courses) or a mission / drill id
    pub course: Option<String>,
    /// CODRONE_SIM_MATCH=start (or stop:<s>): start a match at once
    pub start_match: bool,
    /// CODRONE_SIM_MATCH=stop:<s>: stop the match after this much match
    /// time, so the end of match summary shows
    pub stop_after_s: Option<f64>,
    /// CODRONE_SIM_MENU: a menu page to open (drills, competition,
    /// setup:<course file or mission>)
    pub menu: Option<String>,
}

/// CODRONE_SIM_COURSE and CODRONE_SIM_MATCH, parsed
pub fn parse_course_hooks(course: Option<&str>, match_hook: Option<&str>) -> CourseHooks {
    let mut h = CourseHooks {
        course: course
            .map(str::trim)
            .filter(|c| !c.is_empty())
            .map(String::from),
        ..CourseHooks::default()
    };
    if let Some(m) = match_hook.map(str::trim) {
        let (word, arg) = m.split_once(':').unwrap_or((m, ""));
        match word {
            "start" => h.start_match = true,
            "stop" => {
                h.start_match = true;
                h.stop_after_s = arg
                    .parse::<f64>()
                    .ok()
                    .filter(|s| s.is_finite() && *s >= 0.0);
                if h.stop_after_s.is_none() {
                    warn!("[app] CODRONE_SIM_MATCH=stop:<seconds>, not {m:?}");
                }
            }
            "" => {}
            other => warn!("[app] CODRONE_SIM_MATCH: unknown value {other:?}"),
        }
    }
    h
}

pub fn course_hooks() -> CourseHooks {
    let mut h = parse_course_hooks(
        std::env::var("CODRONE_SIM_COURSE").ok().as_deref(),
        std::env::var("CODRONE_SIM_MATCH").ok().as_deref(),
    );
    h.menu = std::env::var("CODRONE_SIM_MENU")
        .ok()
        .filter(|m| !m.trim().is_empty());
    h
}

fn start_state(args: Res<AppArgs>, mut next: ResMut<NextState<AppState>>, view: Res<FlightView>) {
    if args.fly || course_hooks().course.is_some() {
        next.set(AppState::Flying);
        info!("[app] flying, {:?} view", *view);
    }
}

/// what the fly demo is doing
#[derive(Resource, Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Demo {
    #[default]
    Waiting,
    /// L1 held for the takeoff gesture
    Holding,
    /// released, the firmware takes off
    Climbing,
    Hovering,
}

/// the fly demo as a pure step: next phase and the pilot input for it
pub fn demo_step(
    phase: Demo,
    held_s: f64,
    state: FlightState,
    height: f64,
) -> (Demo, Option<(RawSticks, u16)>) {
    // the controller's takeoff is an L1 hold of 3 s (SPEC mapping table);
    // hold a little longer so the gesture surely completes
    const HOLD_S: f64 = 3.5;
    const HOVER_HEIGHT: f64 = 0.5;
    let neutral = RawSticks::default();
    match phase {
        Demo::Waiting => (Demo::Holding, Some((neutral, buttons::L1))),
        Demo::Holding if held_s < HOLD_S && state == FlightState::Ready => {
            (Demo::Holding, Some((neutral, buttons::L1)))
        }
        Demo::Holding => (Demo::Climbing, Some((neutral, 0))),
        Demo::Climbing if state == FlightState::Flight && height > HOVER_HEIGHT => {
            (Demo::Hovering, Some((neutral, 0)))
        }
        other => (other, Some((neutral, 0))),
    }
}

fn fly_demo(
    args: Res<AppArgs>,
    link: Res<SimLink>,
    state: Res<State<AppState>>,
    mut demo: ResMut<Demo>,
    mut scripted: ResMut<ScriptedPilot>,
    mut since: Local<Option<Instant>>,
) {
    if !args.fly_demo || *state.get() != AppState::Flying {
        return;
    }
    let Some(s) = &link.latest else {
        return;
    };
    let held = since.map_or(0.0, |t| t.elapsed().as_secs_f64());
    let (next, input) = demo_step(*demo, held, s.flight_state, s.height);
    if next == Demo::Holding && since.is_none() {
        *since = Some(Instant::now());
    }
    if next != *demo {
        info!(
            "[demo] {:?} -> {next:?} ({:?}, {:.2} m)",
            *demo, s.flight_state, s.height
        );
        *demo = next;
    }
    scripted.0 = input;
}

/// longest a fly-demo screenshot waits for the hover, s of wall time
const DEMO_TIMEOUT_S: f64 = 60.0;
/// longest a screenshot waits for a fit the calibration hook started, s of
/// wall time (a debug build fits a short sim session in under a minute; a
/// whole routine takes much longer)
const FIT_TIMEOUT_S: f64 = 1200.0;
/// frames after the fit ends before the shot, so egui's grids settle
const FIT_SETTLE_FRAMES: u32 = 10;

#[allow(clippy::too_many_arguments)]
fn take_screenshot(
    mut commands: Commands,
    args: Res<AppArgs>,
    demo: Res<Demo>,
    clock: Res<Launched>,
    calib: Option<Res<crate::calib::Calib>>,
    mut frames: Local<u32>,
    mut since_fit: Local<u32>,
    mut shot_at: Local<Option<u32>>,
    mut exit: MessageWriter<AppExit>,
) {
    let Some(path) = &args.screenshot else {
        return;
    };
    *frames += 1;
    let elapsed = clock.0.elapsed().as_secs_f64();
    if calib.is_some_and(|c| c.waits_for_fit()) && elapsed < FIT_TIMEOUT_S {
        *since_fit = 0;
    } else {
        *since_fit += 1;
    }
    let ready = (!args.fly_demo || *demo == Demo::Hovering || elapsed > DEMO_TIMEOUT_S)
        && *since_fit >= FIT_SETTLE_FRAMES.min(args.frames);
    if shot_at.is_none() && *frames >= args.frames && ready {
        if args.fly_demo && *demo != Demo::Hovering {
            warn!("[screenshot] the demo didn't reach the hover in time");
        }
        *shot_at = Some(*frames);
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(path.clone()));
    }
    // saving is async, give it a few frames
    if shot_at.is_some_and(|f| *frames == f + 30) {
        exit.write(AppExit::Success);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn course_hooks_parse() {
        let h = parse_course_hooks(Some(" drills/hover-box.json "), Some("start"));
        assert_eq!(h.course.as_deref(), Some("drills/hover-box.json"));
        assert!(h.start_match && h.stop_after_s.is_none());
        let s = parse_course_hooks(None, Some("stop:12.5"));
        assert!(s.start_match && s.course.is_none());
        assert_eq!(s.stop_after_s, Some(12.5));
        assert_eq!(parse_course_hooks(Some(""), None), CourseHooks::default());
        assert!(!parse_course_hooks(None, Some("later")).start_match);
        assert_eq!(parse_course_hooks(None, Some("stop:x")).stop_after_s, None);
    }

    #[test]
    fn the_demo_holds_l1_then_releases_and_waits_for_the_hover() {
        let (p, i) = demo_step(Demo::Waiting, 0.0, FlightState::Ready, 0.0);
        assert_eq!(p, Demo::Holding);
        assert_eq!(i.unwrap().1, buttons::L1);
        let (p, i) = demo_step(Demo::Holding, 1.0, FlightState::Ready, 0.0);
        assert_eq!((p, i.unwrap().1), (Demo::Holding, buttons::L1));
        // the firmware started the takeoff before the hold ran out: release
        let (p, i) = demo_step(Demo::Holding, 3.1, FlightState::TakeOff, 0.1);
        assert_eq!((p, i.unwrap().1), (Demo::Climbing, 0));
        let (p, _) = demo_step(Demo::Climbing, 0.0, FlightState::TakeOff, 0.4);
        assert_eq!(p, Demo::Climbing);
        let (p, i) = demo_step(Demo::Climbing, 0.0, FlightState::Flight, 0.7);
        assert_eq!(p, Demo::Hovering);
        assert!(i.unwrap().0.is_centred());
    }
}
