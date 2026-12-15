//! owns the running device-emulator (physics thread + script ports + the
//! discovery file, so `codrone-sim run` flies this app) and the controller-io
//! hub. every other plugin talks to the sim through `SimLink`. owner: core
//! (B1); the course and match passthroughs (M5) are U1's and go through the
//! one adapter `course::emu`
//!
//! latency: the hub calls its sink on the device thread for every sample, and
//! the sink hands the sample straight to the emulator's pilot path (the
//! emulated controller firmware runs on that same thread). the render loop is
//! never in between, so a controller packet reaches the radio link without
//! waiting for a frame. the keyboard is read once per frame in PreUpdate (it
//! only exists per frame anyway) and sent the same way.

pub use controller_io::{
    DeviceStatus, InputSource, KeyboardFlight, KeyboardParams, KeyboardState, PilotInput,
    RawSticks, buttons,
};
pub use device_emulator::{LinkStats, PilotStatus};

use crate::args::AppArgs;
use crate::course::emu::{self, MatchStart, MatchView};
use crate::pilot_input::PilotDevicePref;
use crate::settings::Settings;
use crate::shared::{Banners, Severity};
use bevy::prelude::*;
use controller_io::{HubConfig, InputHub};
use courses::LoadedCourse;
use device_emulator::args::CliOptions;
use device_emulator::discovery::DiscoveryFile;
use device_emulator::physics::PhysicsMsg;
use device_emulator::{Config, Emulator, PilotSender};
use serde::{Deserialize, Serialize};
use sim_core::{Command, FlightState, PiecesSnapshot, Profile, Realism, Snapshot, World};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub struct SimLinkPlugin;

impl Plugin for SimLinkPlugin {
    fn build(&self, app: &mut App) {
        // started here, not in a startup system, so SimLink exists for every
        // other plugin's systems from the first frame
        let args = app.world().resource::<AppArgs>().clone();
        let settings = app.world().resource::<Settings>().clone();
        let link = SimLink::start(&args, &settings);
        app.insert_resource(link)
            .add_systems(PreUpdate, (refresh_snapshot, route_pilot_devices).chain())
            .add_systems(Update, raise_banners)
            .add_systems(Last, shutdown_on_exit);
    }
}

/// emulator section of the settings file (the cli overrides it)
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SimSettings {
    pub realism: RealismPref,
    pub seed: u64,
    /// write the discovery file so `codrone-sim run` finds this app
    pub discovery: bool,
    /// the drone profile file the sim flies (Calibration > Drone profile);
    /// empty = profiles/cde-default.toml found the usual way
    pub profile: String,
}

impl Default for SimSettings {
    fn default() -> SimSettings {
        SimSettings {
            realism: RealismPref::Ideal,
            seed: 1,
            discovery: true,
            profile: String::new(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RealismPref {
    #[default]
    Ideal,
    Realistic,
}

impl RealismPref {
    pub fn realism(self) -> Realism {
        match self {
            RealismPref::Ideal => Realism::Ideal,
            RealismPref::Realistic => Realism::Realistic,
        }
    }
}

/// the emulator's command line from the app's arguments and settings
pub fn options_for(args: &AppArgs, settings: &Settings) -> CliOptions {
    let profile = settings.sim.profile.trim();
    CliOptions {
        realism: args.realism.unwrap_or(settings.sim.realism).realism(),
        seed: args.seed.unwrap_or(settings.sim.seed),
        no_discovery: args.no_discovery || !settings.sim.discovery,
        profile: (!profile.is_empty()).then(|| std::path::PathBuf::from(profile)),
        ..CliOptions::default()
    }
}

/// resolves the emulator config. a chosen profile that doesn't load (moved,
/// deleted, broken) falls back to the default profile with a warning, so a
/// bad choice never keeps the simulator from starting
pub fn resolve_config(options: &CliOptions) -> (Result<Config, String>, Option<String>) {
    match Config::from_cli(options) {
        Err(e) if options.profile.is_some() => {
            let fallback = CliOptions {
                profile: None,
                ..options.clone()
            };
            let warning = format!(
                "The chosen drone profile didn't load ({e}); the simulator flies the default \
                 profile. Pick another one in Calibration > Drone profile."
            );
            (Config::from_cli(&fallback), Some(warning))
        }
        other => (other, None),
    }
}

/// the hub sink's target
#[derive(Debug, Default)]
struct Route {
    source: Option<InputSource>,
    pilot: Option<PilotSender>,
}

/// the running sim, the input hub and the latest snapshot of the drone the
/// app shows
#[derive(Resource)]
pub struct SimLink {
    emulator: Option<Emulator>,
    hub: Option<InputHub>,
    discovery: Option<DiscoveryFile>,
    pilot: Option<PilotSender>,
    /// where the hub's sink sends samples: the device (written by
    /// `route_pilot_devices`) and the emulator's pilot path (a rebuild
    /// points it at the new emulator)
    route: Arc<Mutex<Route>>,
    assignment: PilotAssignment,
    /// the latest physics snapshot of `drone`, refreshed every frame in PreUpdate.
    /// physics runs at 1 khz, so it is at most about 1 ms old when read
    pub latest: Option<Snapshot>,
    /// 0-based index of the drone this app shows and the pilot flies
    pub drone: usize,
    /// the drone profile the emulator runs (the model's size comes from it)
    pub profile: Profile,
    pub profile_source: String,
    /// why the emulator couldn't start, if it didn't
    pub start_error: Option<String>,
    /// why the chosen profile (settings `sim.profile`) isn't the one flown
    pub profile_warning: Option<String>,
    /// the ready json (the same text as the discovery file)
    pub ready_line: Option<String>,
    pub discovery_path: Option<std::path::PathBuf>,
    /// resets so far; each starts a new run (Randomize draws then)
    resets: std::sync::atomic::AtomicU64,
    /// the scene file the gym comes from (the scene plugin sets it)
    room_scene: Option<crate::scene::Scene>,
    /// what the course adapter remembers (course::emu)
    course_api: Mutex<emu::Local>,
}

impl SimLink {
    /// start the emulator (and the hub unless `--no-devices`) the way the
    /// headless binary does: same profile search, same discovery file
    pub fn start(args: &AppArgs, settings: &Settings) -> SimLink {
        let mut link = SimLink {
            emulator: None,
            hub: None,
            discovery: None,
            pilot: None,
            route: Arc::new(Mutex::new(Route::default())),
            assignment: PilotAssignment::default(),
            latest: None,
            drone: 0,
            profile: Profile::cde_default(),
            profile_source: "bundled".into(),
            start_error: None,
            profile_warning: None,
            ready_line: None,
            discovery_path: None,
            resets: std::sync::atomic::AtomicU64::new(0),
            room_scene: None,
            course_api: Mutex::new(emu::Local::default()),
        };
        let (config, warning) = resolve_config(&options_for(args, settings));
        if let Some(w) = &warning {
            warn!("[sim] {w}");
        }
        link.profile_warning = warning;
        match config {
            Ok(c) => {
                if link.run_emulator(c) {
                    link.start_hub(args);
                }
            }
            Err(e) => link.start_error = Some(e),
        }
        link
    }

    /// starts an emulator with this config; false (and `start_error`) when
    /// it couldn't
    fn run_emulator(&mut self, config: Config) -> bool {
        self.profile = config.profile.clone();
        self.profile_source = config.profile_source.clone();
        let discovery_path = config.discovery_file.clone();
        info!(
            "[sim] profile {}, realism {}, seed {}",
            config.profile_source,
            config.realism_name(),
            config.seed
        );
        let emulator = match Emulator::start(config) {
            Ok(e) => e,
            Err(e) => {
                self.start_error = Some(format!("the simulator couldn't start: {e}"));
                return false;
            }
        };
        let line = emulator.ready_line();
        // the same file, written the same way, as the headless binary
        match emulator.discovery() {
            Ok(f) => self.discovery = f,
            Err(e) => warn!(
                "couldn't write the discovery file {:?}: {e}",
                discovery_path.as_deref()
            ),
        }
        info!("[sim] {line}");
        self.ready_line = Some(line);
        self.discovery_path = discovery_path;
        self.latest = emulator.snapshot(self.drone);
        self.pilot = emulator.pilot_sender(self.drone);
        if let Ok(mut r) = self.route.lock() {
            r.pilot = self.pilot.clone();
        }
        self.emulator = Some(emulator);
        true
    }

    /// the controller-io hub (unless `--no-devices`); its sink forwards a
    /// sample on the device thread when that device flies the drone
    fn start_hub(&mut self, args: &AppArgs) {
        if args.no_devices || self.hub.is_some() {
            return;
        }
        let route = self.route.clone();
        let sink = move |input: PilotInput| {
            let pilot = route.lock().ok().and_then(|r| {
                if r.source.as_ref() == Some(&input.source) {
                    r.pilot.clone()
                } else {
                    None
                }
            });
            if let Some(p) = pilot {
                p.send(input);
            }
        };
        let hub = InputHub::start(HubConfig::default(), Box::new(sink));
        for e in hub.errors() {
            warn!("[input] {e}");
        }
        self.hub = Some(hub);
    }

    /// the emulator down and its discovery file gone (the hub stays)
    fn stop_emulator(&mut self) {
        self.pilot = None;
        if let Ok(mut r) = self.route.lock() {
            r.pilot = None;
        }
        if let Some(e) = self.emulator.take() {
            e.shutdown();
        }
        if let Some(d) = self.discovery.take() {
            d.remove();
        }
        *self.course_api() = emu::Local::default();
    }

    /// a new emulator with the profile the settings name now (the profile
    /// picker). Err (and the old one keeps running) when that profile doesn't
    /// load
    ///
    /// the environment, the course (or the world) and the time scale carry
    /// over; the drone starts landed on its start spot with a full battery,
    /// and a connected script loses its connection (the new discovery file
    /// lets it reconnect)
    pub fn rebuild(&mut self, args: &AppArgs, settings: &Settings) -> Result<(), String> {
        let config = Config::from_cli(&options_for(args, settings))?;
        let env = self.emulator.as_ref().map(Emulator::environment);
        let world = self.emulator.as_ref().map(Emulator::world);
        let course = self.course();
        let scale = self.time_scale();
        // the old one first: its discovery file names this process too
        self.stop_emulator();
        self.start_error = None;
        self.profile_warning = None;
        if !self.run_emulator(config) {
            return Err(self.start_error.clone().unwrap_or_default());
        }
        self.start_hub(args);
        if let Some(e) = &self.emulator {
            if let Some(env) = env {
                e.set_environment(env);
            }
            e.set_time_scale(scale);
        }
        match (course, world) {
            (Some(c), _) => self.set_course(c),
            (None, Some(w)) => {
                if let Some(e) = &self.emulator {
                    e.set_world(w);
                }
            }
            (None, None) => self.clear_course(),
        }
        info!("[sim] rebuilt with profile {}", self.profile_source);
        Ok(())
    }

    pub fn emulator(&self) -> Option<&Emulator> {
        self.emulator.as_ref()
    }

    /// every input device the hub knows (empty with `--no-devices`)
    pub fn devices(&self) -> Vec<DeviceStatus> {
        self.hub.as_ref().map(InputHub::devices).unwrap_or_default()
    }

    /// the device whose samples fly the drone right now
    pub fn active_pilot(&self) -> Option<InputSource> {
        self.assignment.current.clone()
    }

    /// keyboard flight sample; dropped unless the keyboard is the active device
    pub fn send_keyboard(&self, sticks: RawSticks, buttons: u16) {
        if self.assignment.current != Some(InputSource::Keyboard) {
            return;
        }
        if let Some(p) = &self.pilot {
            p.send(PilotInput {
                at: Instant::now(),
                source: InputSource::Keyboard,
                sticks,
                buttons,
                connected: true,
            });
        }
    }

    /// back to the start: a landed drone on the course's start spot (the
    /// origin without a course) with a full battery
    pub fn reset(&self) {
        if let Some(e) = &self.emulator {
            let mut local = self.course_api();
            if emu::course(e, &local).is_some() {
                if let Err(why) = emu::reset_to_start(e, &mut local, self.drone) {
                    warn!("[sim] no reset: {why}");
                }
            } else {
                e.reset(self.drone);
            }
        }
        self.resets
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }

    fn course_api(&self) -> std::sync::MutexGuard<'_, emu::Local> {
        self.course_api
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// the scene file the gym's sim world is built from
    pub fn set_room_scene(&mut self, scene: crate::scene::Scene) {
        self.room_scene = Some(scene);
    }

    /// the gym's walls and bleachers around a course's field
    pub fn room_for(&self, course: &LoadedCourse) -> World {
        match &self.room_scene {
            Some(s) => {
                let field = crate::scene::ActiveField::for_course(s, course);
                crate::scene::world::room_world(s, field.room_offset)
            }
            None => World::default(),
        }
    }

    /// load a course into the sim: its solids, nets, floor patches and game
    /// pieces, with the gym around its field. kept over resets; the drone
    /// stays where it is (`reset_to_start` puts it on the start spot)
    pub fn set_course(&self, course: LoadedCourse) {
        let room = self.room_for(&course);
        if let Some(e) = &self.emulator {
            emu::set_course(e, &mut self.course_api(), course, room);
        }
    }

    /// no course: the scene file's field and net
    pub fn clear_course(&self) {
        if let (Some(e), Some(s)) = (&self.emulator, &self.room_scene) {
            emu::clear_course(e, &mut self.course_api(), crate::scene::world::sim_world(s));
        }
    }

    /// the course the sim runs, if any
    pub fn course(&self) -> Option<LoadedCourse> {
        let e = self.emulator.as_ref()?;
        emu::course(e, &self.course_api())
    }

    /// the drone this app shows back on its start spot, landed. during a
    /// match the match is told; Err when its rules allow no resets
    pub fn reset_to_start(&self) -> Result<(), String> {
        match &self.emulator {
            Some(e) => emu::reset_to_start(e, &mut self.course_api(), self.drone),
            None => Err("the simulator isn't running".into()),
        }
    }

    /// start a match on the loaded course (countdown first)
    pub fn match_start(&self, start: MatchStart) {
        if let Some(e) = &self.emulator {
            emu::match_start(e, &mut self.course_api(), self.drone, start);
        }
    }

    /// end the running match now (its score stands)
    pub fn match_stop(&self) {
        if let Some(e) = &self.emulator {
            emu::match_stop(e, &mut self.course_api(), self.drone);
        }
    }

    /// the match as the scorer sees it, None before any match
    pub fn match_state(&self) -> Option<MatchView> {
        let e = self.emulator.as_ref()?;
        emu::match_state(e, &mut self.course_api(), self.drone)
    }

    /// a referee's call the sim can't measure (a manual-entry button)
    pub fn manual_entry(&self, id: &str) {
        if let Some(e) = &self.emulator {
            emu::manual_entry(e, &mut self.course_api(), self.drone, id);
        }
    }

    /// a visual observer loads a ball at a loading station (0-based); false
    /// when its supply is empty or there's no such station
    pub fn load_ball(&self, station: u8) -> bool {
        self.emulator
            .as_ref()
            .is_some_and(|e| emu::load_ball(e, &mut self.course_api(), station))
    }

    /// where the game pieces are
    pub fn pieces(&self) -> Option<PiecesSnapshot> {
        let e = self.emulator.as_ref()?;
        emu::pieces(e, &self.course_api())
    }

    /// how many times `reset` ran: each one starts a new run
    pub fn resets(&self) -> u64 {
        self.resets.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// 0 = paused, 0.25, 0.5, 1
    pub fn set_time_scale(&self, scale: f64) {
        if let Some(e) = &self.emulator {
            e.set_time_scale(scale);
        }
    }

    pub fn time_scale(&self) -> f64 {
        self.emulator.as_ref().map_or(1.0, Emulator::time_scale)
    }

    pub fn pilot_status(&self) -> Option<PilotStatus> {
        self.emulator
            .as_ref()
            .and_then(|e| e.pilot_status(self.drone))
    }

    pub fn link_stats(&self) -> Option<LinkStats> {
        self.emulator
            .as_ref()
            .and_then(|e| e.link_stats(self.drone))
    }

    pub fn physics_step_time(&self) -> Option<Duration> {
        self.emulator.as_ref().and_then(Emulator::physics_step_time)
    }

    pub fn script_connected(&self) -> bool {
        self.emulator
            .as_ref()
            .is_some_and(|e| e.script_connected(self.drone))
    }

    /// keyboard emergency (sim only, never a controller input): motors off at
    /// once, whatever device flies. same as the library's emergency_stop
    pub fn emergency_stop(&self) {
        if let Some(d) = self
            .emulator
            .as_ref()
            .and_then(|e| e.drones().get(self.drone))
        {
            d.send_physics(PhysicsMsg::Command {
                drone: self.drone,
                command: Command::EmergencyStop,
            });
        }
    }

    pub fn set_battery(&self, percent: f64) {
        if let Some(e) = &self.emulator {
            e.set_battery(self.drone, percent);
        }
    }

    /// is the drone off the ground as far as the firmware is concerned
    pub fn airborne(&self) -> bool {
        self.latest.as_ref().is_some_and(airborne)
    }

    /// stop the hub (restores the controller's mode), the emulator, and remove
    /// the discovery file. safe to call twice
    pub fn shutdown(&mut self) {
        if let Ok(mut r) = self.route.lock() {
            *r = Route::default();
        }
        if let Some(hub) = self.hub.take() {
            hub.stop();
        }
        self.stop_emulator();
    }
}

impl Drop for SimLink {
    fn drop(&mut self) {
        self.shutdown();
    }
}

pub fn airborne(s: &Snapshot) -> bool {
    !matches!(s.flight_state, FlightState::Ready)
}

/// which device flies the drone. pure, so the rules are testable:
/// - Auto picks a connected controller, else a gamepad, else the keyboard
/// - a forced preference only picks that kind of device (None if absent)
/// - while airborne the choice sticks, even if the device goes away: an
///   unplug in flight is a lost signal for the firmware, not a silent switch
///   to the keyboard. it changes again once landed or when the preference does
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PilotAssignment {
    pub current: Option<InputSource>,
    pref: Option<PilotDevicePref>,
}

impl PilotAssignment {
    pub fn update(
        &mut self,
        pref: PilotDevicePref,
        devices: &[DeviceStatus],
        airborne: bool,
    ) -> Option<InputSource> {
        let pref_changed = self.pref != Some(pref);
        self.pref = Some(pref);
        if airborne && !pref_changed && self.current.is_some() {
            return self.current.clone();
        }
        self.current = best_device(pref, devices);
        self.current.clone()
    }

    /// the assigned device went away (it's known and not connected)
    pub fn lost(&self, devices: &[DeviceStatus]) -> bool {
        match &self.current {
            None | Some(InputSource::Keyboard) => false,
            Some(src) => !devices.iter().any(|d| &d.source == src && d.connected),
        }
    }
}

pub fn best_device(pref: PilotDevicePref, devices: &[DeviceStatus]) -> Option<InputSource> {
    let first = |want: fn(&InputSource) -> bool| {
        devices
            .iter()
            .filter(|d| d.connected && want(&d.source))
            .map(|d| d.source.clone())
            .min_by(|a, b| format!("{a:?}").cmp(&format!("{b:?}")))
    };
    let controller = || first(|s| matches!(s, InputSource::Controller { .. }));
    let gamepad = || first(|s| matches!(s, InputSource::Gamepad { .. }));
    match pref {
        PilotDevicePref::Auto => controller()
            .or_else(gamepad)
            .or(Some(InputSource::Keyboard)),
        PilotDevicePref::Controller => controller(),
        PilotDevicePref::Gamepad => gamepad(),
        PilotDevicePref::Keyboard => Some(InputSource::Keyboard),
    }
}

pub const BANNER_REAL_DRONE: &str = "real-drone";
pub const BANNER_PILOT_LOST: &str = "pilot-lost";
pub const BANNER_NO_LINK: &str = "controller-no-link";
pub const BANNER_NO_DEVICE: &str = "no-pilot-device";
pub const BANNER_SIM_START: &str = "sim-start";
pub const BANNER_SCRIPT_LINK: &str = "script-link";
pub const BANNER_PROFILE: &str = "drone-profile";

const BANNER_KEYS: [&str; 6] = [
    BANNER_REAL_DRONE,
    BANNER_PILOT_LOST,
    BANNER_NO_LINK,
    BANNER_NO_DEVICE,
    BANNER_SIM_START,
    BANNER_SCRIPT_LINK,
];

/// the banners the device and pilot state call for right now
/// a controller that hasn't acked LINK this long after it showed up gets the
/// warning (the hub retries the mode switch meanwhile)
pub const LINK_GRACE: Duration = Duration::from_secs(3);

/// `connected_for` says how long a device has been connected
pub fn device_banners(
    devices: &[DeviceStatus],
    assignment: &PilotAssignment,
    pref: PilotDevicePref,
    airborne: bool,
    pilot: Option<&PilotStatus>,
    connected_for: &dyn Fn(&InputSource) -> Duration,
) -> Vec<(&'static str, Severity, String)> {
    let lost_signal = pilot.is_some_and(|p| p.lost_signal);
    let mut out = Vec::new();
    if pilot.is_some_and(|p| p.link_mode) {
        out.push((
            BANNER_SCRIPT_LINK,
            Severity::Info,
            "A script put the emulated controller in LINK mode: the script flies the drone, \
             the pilot device doesn't."
                .to_string(),
        ));
    }
    if devices.iter().any(|d| d.drone_detected) {
        out.push((
            BANNER_REAL_DRONE,
            Severity::Danger,
            "A real CoDrone answered the controller. Switch the real drone off now: \
             the simulator must never be flown with a real drone powered on."
                .to_string(),
        ));
    }
    if airborne && (lost_signal || assignment.lost(devices)) {
        out.push((
            BANNER_PILOT_LOST,
            Severity::Warning,
            "Pilot device lost in flight: the drone behaves as on a lost radio signal.".to_string(),
        ));
    }
    let no_link: Vec<String> = devices
        .iter()
        .filter(|d| {
            d.connected
                && matches!(d.source, InputSource::Controller { .. })
                && match d.link_mode {
                    Some(on) => !on,
                    // never acked: give the hub its retries first
                    None => connected_for(&d.source) >= LINK_GRACE,
                }
        })
        .map(|d| match &d.source {
            InputSource::Controller { port } => port.clone(),
            _ => String::new(),
        })
        .collect();
    if !no_link.is_empty() {
        out.push((
            BANNER_NO_LINK,
            Severity::Warning,
            format!(
                "Controller found on {} but it didn't switch to LINK mode, so its sticks can't be \
                 read. Replug it or press its Mode button.",
                no_link.join(", ")
            ),
        ));
    }
    if assignment.current.is_none() {
        let what = match pref {
            PilotDevicePref::Controller => "controller",
            PilotDevicePref::Gamepad => "gamepad",
            _ => "pilot device",
        };
        out.push((
            BANNER_NO_DEVICE,
            Severity::Warning,
            format!("No {what} connected (Settings > Input picks the pilot device)."),
        ));
    }
    out
}

fn refresh_snapshot(mut link: ResMut<SimLink>) {
    let drone = link.drone;
    let snap = link.emulator.as_ref().and_then(|e| e.snapshot(drone));
    if snap.is_some() {
        link.latest = snap;
    }
}

fn route_pilot_devices(mut link: ResMut<SimLink>, settings: Res<Settings>) {
    let devices = link.devices();
    let airborne = link.airborne();
    let pref = settings.input.pilot_device;
    let link = &mut *link;
    let chosen = link.assignment.update(pref, &devices, airborne);
    if let Ok(mut r) = link.route.lock()
        && r.source != chosen
    {
        info!("[input] pilot device: {chosen:?}");
        r.source = chosen;
    }
}

fn raise_banners(
    link: Res<SimLink>,
    settings: Res<Settings>,
    mut banners: ResMut<Banners>,
    mut seen: Local<Vec<(InputSource, Instant)>>,
) {
    let devices = link.devices();
    // when each connected device was first seen (for the LINK grace time)
    seen.retain(|(src, _)| devices.iter().any(|d| &d.source == src && d.connected));
    for d in devices.iter().filter(|d| d.connected) {
        if !seen.iter().any(|(src, _)| *src == d.source) {
            seen.push((d.source.clone(), Instant::now()));
        }
    }
    let connected_for = |src: &InputSource| {
        seen.iter()
            .find(|(s, _)| s == src)
            .map_or(Duration::ZERO, |(_, t)| t.elapsed())
    };
    let pilot = link.pilot_status();
    let wanted = device_banners(
        &devices,
        &link.assignment,
        settings.input.pilot_device,
        link.airborne(),
        pilot.as_ref(),
        &connected_for,
    );
    for key in BANNER_KEYS {
        match wanted.iter().find(|(k, _, _)| *k == key) {
            Some((k, sev, text)) => {
                let same = banners
                    .active
                    .iter()
                    .any(|b| b.key == *k && b.severity == *sev && &b.text == text);
                if !same {
                    banners.set(k, *sev, text.clone());
                }
            }
            None if key == BANNER_SIM_START => {}
            None => {
                if banners.active.iter().any(|b| b.key == key) {
                    banners.clear(key);
                }
            }
        }
    }
    match &link.start_error {
        Some(e) if !banners.active.iter().any(|b| b.key == BANNER_SIM_START) => {
            banners.set(BANNER_SIM_START, Severity::Danger, e.clone());
        }
        // a rebuild (profile picker) that worked clears it
        None if banners.active.iter().any(|b| b.key == BANNER_SIM_START) => {
            banners.clear(BANNER_SIM_START);
        }
        _ => {}
    }
    match &link.profile_warning {
        Some(w)
            if !banners
                .active
                .iter()
                .any(|b| b.key == BANNER_PROFILE && &b.text == w) =>
        {
            banners.set(BANNER_PROFILE, Severity::Warning, w.clone());
        }
        None if banners.active.iter().any(|b| b.key == BANNER_PROFILE) => {
            banners.clear(BANNER_PROFILE);
        }
        _ => {}
    }
}

fn shutdown_on_exit(mut exits: MessageReader<AppExit>, mut link: ResMut<SimLink>) {
    if exits.read().next().is_some() {
        link.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dev(source: InputSource, connected: bool) -> DeviceStatus {
        DeviceStatus {
            connected,
            link_mode: Some(true),
            ..DeviceStatus::new(source)
        }
    }

    fn controller() -> InputSource {
        InputSource::Controller {
            port: "/dev/ttyACM0".into(),
        }
    }

    fn gamepad() -> InputSource {
        InputSource::Gamepad {
            id: 0,
            name: "pad".into(),
        }
    }

    fn quiet_args() -> AppArgs {
        AppArgs {
            no_devices: true,
            no_discovery: true,
            ..AppArgs::default()
        }
    }

    /// the default profile renamed, in a scratch file
    fn renamed_profile(name: &str) -> std::path::PathBuf {
        let text = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../profiles/cde-default.toml"),
        )
        .unwrap()
        .replacen("name = \"cde-default\"", &format!("name = \"{name}\""), 1);
        let dir = std::env::temp_dir().join(format!("codrone-app-simlink-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(format!("{name}.toml"));
        std::fs::write(&path, text).unwrap();
        path
    }

    #[test]
    fn the_settings_profile_goes_to_the_emulator() {
        let mut settings = Settings::default();
        assert_eq!(options_for(&quiet_args(), &settings).profile, None);
        settings.sim.profile = "/p/team-drone-a.toml".into();
        settings.sim.seed = 4;
        let o = options_for(&quiet_args(), &settings);
        assert_eq!(o.profile, Some("/p/team-drone-a.toml".into()));
        assert_eq!(o.seed, 4);
        assert!(o.no_discovery);
    }

    #[test]
    fn a_profile_that_does_not_load_falls_back_to_the_default_with_a_warning() {
        let mut o = CliOptions {
            no_discovery: true,
            ..CliOptions::default()
        };
        o.profile = Some("/nonexistent/team-drone-a.toml".into());
        let (config, warning) = resolve_config(&o);
        assert_eq!(config.unwrap().profile.meta.name, "cde-default");
        let w = warning.unwrap();
        assert!(w.contains("/nonexistent/team-drone-a.toml"), "{w}");
        o.profile = Some(renamed_profile("fallback-ok"));
        let (config, warning) = resolve_config(&o);
        assert_eq!(config.unwrap().profile.meta.name, "fallback-ok");
        assert_eq!(warning, None);
    }

    #[test]
    fn rebuilding_flies_the_new_profile_and_keeps_environment_and_time_scale() {
        let mut settings = Settings::default();
        let args = quiet_args();
        let mut link = SimLink::start(&args, &settings);
        assert!(link.start_error.is_none(), "{:?}", link.start_error);
        assert_eq!(link.profile.meta.name, "cde-default");
        let mut env = link.emulator().unwrap().environment();
        env.realism = sim_core::Realism::Realistic;
        link.emulator().unwrap().set_environment(env);
        link.set_time_scale(0.5);
        let path = renamed_profile("team-drone-r");
        settings.sim.profile = path.display().to_string();
        link.rebuild(&args, &settings).unwrap();
        assert_eq!(link.profile.meta.name, "team-drone-r");
        assert_eq!(link.profile_source, path.display().to_string());
        let e = link.emulator().expect("a new emulator");
        assert_eq!(e.config().profile.meta.name, "team-drone-r");
        assert_eq!(e.environment().realism, sim_core::Realism::Realistic);
        assert_eq!(link.time_scale(), 0.5);
        assert!(
            link.pilot.is_some(),
            "the pilot path goes to the new emulator"
        );
        // a profile that doesn't load leaves the running sim alone
        settings.sim.profile = "/nonexistent/x.toml".into();
        assert!(link.rebuild(&args, &settings).is_err());
        assert_eq!(link.profile.meta.name, "team-drone-r");
        assert!(link.emulator().is_some());
        link.shutdown();
    }

    #[test]
    fn auto_prefers_controller_then_gamepad_then_keyboard() {
        let both = [dev(gamepad(), true), dev(controller(), true)];
        assert_eq!(
            best_device(PilotDevicePref::Auto, &both),
            Some(controller())
        );
        let pad = [dev(gamepad(), true), dev(controller(), false)];
        assert_eq!(best_device(PilotDevicePref::Auto, &pad), Some(gamepad()));
        assert_eq!(
            best_device(PilotDevicePref::Auto, &[]),
            Some(InputSource::Keyboard)
        );
    }

    #[test]
    fn a_forced_preference_only_picks_that_kind() {
        let pad = [dev(gamepad(), true)];
        assert_eq!(best_device(PilotDevicePref::Controller, &pad), None);
        assert_eq!(best_device(PilotDevicePref::Gamepad, &pad), Some(gamepad()));
        assert_eq!(
            best_device(PilotDevicePref::Keyboard, &pad),
            Some(InputSource::Keyboard)
        );
    }

    #[test]
    fn an_unplug_in_flight_keeps_the_assignment_and_reports_it_lost() {
        let mut a = PilotAssignment::default();
        let plugged = [dev(controller(), true)];
        assert_eq!(
            a.update(PilotDevicePref::Auto, &plugged, false),
            Some(controller())
        );
        let unplugged = [dev(controller(), false)];
        assert_eq!(
            a.update(PilotDevicePref::Auto, &unplugged, true),
            Some(controller()),
            "no silent switch to the keyboard mid flight"
        );
        assert!(a.lost(&unplugged));
        let banners = device_banners(&unplugged, &a, PilotDevicePref::Auto, true, None, &|_| {
            Duration::ZERO
        });
        assert!(banners.iter().any(|b| b.0 == BANNER_PILOT_LOST));
        // landed: falls back to the keyboard
        assert_eq!(
            a.update(PilotDevicePref::Auto, &unplugged, false),
            Some(InputSource::Keyboard)
        );
        assert!(!a.lost(&unplugged));
    }

    #[test]
    fn a_device_plugged_in_mid_flight_waits_for_the_landing() {
        let mut a = PilotAssignment::default();
        a.update(PilotDevicePref::Auto, &[], false);
        let plugged = [dev(controller(), true)];
        assert_eq!(
            a.update(PilotDevicePref::Auto, &plugged, true),
            Some(InputSource::Keyboard)
        );
        assert_eq!(
            a.update(PilotDevicePref::Auto, &plugged, false),
            Some(controller())
        );
    }

    #[test]
    fn changing_the_preference_switches_at_once() {
        let mut a = PilotAssignment::default();
        let plugged = [dev(controller(), true)];
        a.update(PilotDevicePref::Auto, &plugged, true);
        assert_eq!(
            a.update(PilotDevicePref::Keyboard, &plugged, true),
            Some(InputSource::Keyboard)
        );
    }

    #[test]
    fn a_real_drone_is_a_danger_banner_and_no_link_a_warning() {
        let mut d = dev(controller(), true);
        d.drone_detected = true;
        d.link_mode = Some(false);
        let a = PilotAssignment {
            current: Some(controller()),
            pref: Some(PilotDevicePref::Auto),
        };
        let b = device_banners(&[d], &a, PilotDevicePref::Auto, false, None, &|_| {
            Duration::ZERO
        });
        let real = b.iter().find(|b| b.0 == BANNER_REAL_DRONE).unwrap();
        assert_eq!(real.1, Severity::Danger);
        let link = b.iter().find(|b| b.0 == BANNER_NO_LINK).unwrap();
        assert_eq!(link.1, Severity::Warning);
        assert!(link.2.contains("/dev/ttyACM0"));
    }

    #[test]
    fn a_controller_that_never_acks_link_warns_after_the_grace_time() {
        let mut d = dev(controller(), true);
        d.link_mode = None;
        let a = PilotAssignment {
            current: Some(controller()),
            pref: Some(PilotDevicePref::Auto),
        };
        let early = device_banners(
            std::slice::from_ref(&d),
            &a,
            PilotDevicePref::Auto,
            false,
            None,
            &|_| Duration::from_secs(1),
        );
        assert!(!early.iter().any(|b| b.0 == BANNER_NO_LINK));
        let late = device_banners(&[d], &a, PilotDevicePref::Auto, false, None, &|_| {
            LINK_GRACE
        });
        assert!(late.iter().any(|b| b.0 == BANNER_NO_LINK));
    }

    #[test]
    fn a_script_in_link_mode_is_an_info_banner() {
        let status = PilotStatus {
            speed_level: 2,
            trim: (0, 0),
            gesture: None,
            last_action: None,
            source: None,
            inputs_per_s: 0.0,
            lost_signal: false,
            sticks: RawSticks::default(),
            buttons: 0,
            link_mode: true,
            transmitting: false,
            input_to_radio_ms: None,
        };
        let a = PilotAssignment::default();
        let b = device_banners(
            &[],
            &a,
            PilotDevicePref::Keyboard,
            false,
            Some(&status),
            &|_| Duration::ZERO,
        );
        assert!(
            b.iter()
                .any(|b| b.0 == BANNER_SCRIPT_LINK && b.1 == Severity::Info)
        );
    }

    #[test]
    fn a_missing_forced_device_is_a_warning() {
        let mut a = PilotAssignment::default();
        a.update(PilotDevicePref::Gamepad, &[], false);
        let b = device_banners(&[], &a, PilotDevicePref::Gamepad, false, None, &|_| {
            Duration::ZERO
        });
        assert!(
            b.iter()
                .any(|b| b.0 == BANNER_NO_DEVICE && b.2.contains("gamepad"))
        );
    }
}
