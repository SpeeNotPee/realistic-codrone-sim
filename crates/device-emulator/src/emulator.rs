//! an emulator run: binds the ports (127.0.0.1 only), starts the physics,
//! drone and control threads, and stops them again. the binary, the desktop
//! app and the integration tests all drive it through this.
//!
//! the app's runtime api (all cheap and non blocking, `drone` = 0-based index):
//! snapshot, pilot_sender / pilot_status (the emulated controller firmware
//! for a pilot's device), reset, set_battery, set_environment, time scale
//! (pause, slow motion), controller_screen, drain_sounds, script_connected,
//! link_stats, physics_step_time and discovery (the file `codrone-sim run`
//! looks for).
//!
//! courses and matches (M5, `course::CourseHub`): set_course / clear_course
//! / course, match_start / match_stop / match_state, manual_entry,
//! load_ball, pieces, reset_to_start. the physics thread runs the match.

use crate::args::{Config, realism_name};
use crate::control::{self, ControlTarget};
use crate::course::CourseHub;
use crate::device::{Device, DeviceSetup, SoundEvent, Stream, stream_seed};
use crate::discovery::DiscoveryFile;
use crate::physics::{self, Physics, PhysicsMsg, PhysicsShared};
use crate::pilot::PilotStatus;
use crate::screen::{HEIGHT, WIDTH};
use crate::server::{self, Clock, DroneShared, lock};
use controller_io::PilotInput;
use courses::LoadedCourse;
use courses::matchflow::{MatchOptions, MatchState};
use courses::scoring::ManualEntry;
use serde::Serialize;
use sim_core::{Environment, PiecesSnapshot, Realism, Snapshot, World};
use std::net::{SocketAddr, TcpListener};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

/// the ready line's drone entry
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct ReadyDrone {
    pub id: usize,
    pub port: u16,
}

/// the one json line printed on startup (and written to the discovery file)
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Ready {
    pub event: &'static str,
    pub version: &'static str,
    pub pid: u32,
    pub drones: Vec<ReadyDrone>,
    pub control_port: u16,
    pub realism: &'static str,
    pub capture: bool,
}

/// a one shot "please stop" that can be waited on
#[derive(Default)]
pub struct StopSignal {
    flag: Arc<AtomicBool>,
    asked: Mutex<bool>,
    cv: Condvar,
}

impl StopSignal {
    pub fn trigger(&self) {
        *self
            .asked
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = true;
        self.cv.notify_all();
    }

    pub fn wait(&self) {
        let mut asked = self
            .asked
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        while !*asked {
            asked = self
                .cv
                .wait(asked)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
    }
}

/// feeds one pilot device into one drone's emulated controller. cheap to
/// clone; `send` runs the controller firmware on the calling thread, so a
/// sample reaches the radio link without waiting for a frame
#[derive(Clone)]
pub struct PilotSender {
    drone: Arc<DroneShared>,
}

impl PilotSender {
    pub fn send(&self, input: PilotInput) {
        self.drone.pilot_input(&input);
    }

    /// 0-based drone index
    pub fn drone(&self) -> usize {
        self.drone.index
    }
}

impl std::fmt::Debug for PilotSender {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PilotSender(drone {})", self.drone.index)
    }
}

/// the virtual controller's 128 x 64 lcd for the app to draw
#[derive(Clone, Debug, PartialEq)]
pub struct ScreenView {
    pub width: usize,
    pub height: usize,
    /// row major, 1 = dark pixel, 0 = light
    pub pixels: Vec<u8>,
    /// goes up on every Display packet, so the app redraws only on change
    pub revision: u64,
    /// a script drew on it (otherwise the app shows its own controller screen)
    pub drawn_by_script: bool,
    pub backlight: bool,
    /// strings drawn so far, as text (the glyphs are drawn as boxes)
    pub texts: Vec<String>,
}

/// radio link quality for the HUD
#[derive(Clone, Debug, PartialEq)]
pub struct LinkStats {
    /// drone packets that reached the radio (script and pilot)
    pub packets: u64,
    /// lost for coming too close to the previous one
    pub drops: u64,
    /// drone requests answered and lost (Realistic mode loses some)
    pub answered: u64,
    pub lost_replies: u64,
    /// of `packets`, sent by the controller firmware for the pilot
    pub pilot_packets: u64,
    /// mean of the recent request round trips, ms
    pub recent_round_trip_ms: Option<f64>,
    /// how long a command takes to reach the firmware, ms
    pub command_delay_ms: f64,
    pub realism: Realism,
    /// of `packets`, lost on the air to the radio conditions (loss, bursts)
    pub air_lost: u64,
    /// times the link went quiet long enough for the drone's lost-signal
    /// behaviour (sticks centred), and how many of those made it land
    pub lost_signal: u64,
    pub lost_signal_landings: u64,
    /// the drone is in its lost-signal behaviour right now
    pub link_lost: bool,
}

/// a running emulator
pub struct Emulator {
    config: Config,
    drones: Vec<Arc<DroneShared>>,
    control_port: u16,
    signal: Arc<StopSignal>,
    threads: Vec<JoinHandle<()>>,
    stopped: bool,
    physics: Arc<PhysicsShared>,
    courses: Arc<CourseHub>,
}

fn bind(port: u16) -> std::io::Result<TcpListener> {
    TcpListener::bind(SocketAddr::from(([127, 0, 0, 1], port)))
}

fn environment(config: &Config) -> Environment {
    Environment {
        realism: config.realism,
        ..Environment::ideal()
    }
}

/// the profile with the colour samples of `config.color_data` when they load
/// (the user's codrone_edu data folder), else as it is (bundled table)
fn with_color_data(config: &Config) -> sim_core::Profile {
    let mut profile = config.profile.clone();
    if let Some(dir) = &config.color_data {
        match crate::colors::load_color_data(dir) {
            Ok(model) => {
                eprintln!("[device-emulator] colour samples from {}", model.source());
                profile.colors = model;
            }
            Err(e) => eprintln!(
                "[device-emulator] colour samples not loaded ({e}); using profiles/surface-colors.toml"
            ),
        }
    }
    profile
}

impl Emulator {
    pub fn start(config: Config) -> std::io::Result<Emulator> {
        let listeners = (0..config.drones)
            .map(|i| {
                bind(if config.port_base == 0 {
                    0
                } else {
                    config.port_base + i as u16
                })
            })
            .collect::<std::io::Result<Vec<_>>>()?;
        let control_listener = bind(config.control_port)?;
        let control_port = control_listener.local_addr()?.port();

        let env = environment(&config);
        let profile = with_color_data(&config);
        let ids: Vec<u8> = (1..=config.drones as u8).collect();
        let seeds: Vec<u64> = ids
            .iter()
            .map(|&id| stream_seed(config.seed, id, Stream::Physics))
            .collect();
        let physics = Physics::new(&profile, env, &seeds);
        let shared: Arc<PhysicsShared> = Arc::new(physics.shared());
        let (tx, rx) = mpsc::channel();
        let signal = Arc::new(StopSignal::default());
        let stop = signal.flag.clone();
        let clock = Clock::new();

        let mut threads = vec![physics::spawn(physics, shared.clone(), rx, stop.clone())?];
        let mut drones = Vec::new();
        for (i, listener) in listeners.into_iter().enumerate() {
            let port = listener.local_addr()?.port();
            let device = Device::new(&DeviceSetup {
                drone_id: ids[i],
                profile: profile.clone(),
                env,
                realism: config.realism,
                edition: config.edition,
                seed: config.seed,
            });
            let d = Arc::new(DroneShared::new(
                i,
                clock,
                device,
                shared.clone(),
                tx.clone(),
                stop.clone(),
                port,
            ));
            threads.extend(server::spawn(&d, listener)?);
            drones.push(d);
        }

        for d in &drones {
            d.start_pilot_clock();
        }
        let s = signal.clone();
        let shared_physics = shared.clone();
        let hub = Arc::new(CourseHub::new(
            profile.clone(),
            drones.len(),
            shared.clone(),
            drones[0].clone(),
        ));
        let target = Arc::new(ControlTarget {
            drones: drones.clone(),
            physics: shared,
            shutdown: Box::new(move || s.trigger()),
            courses: hub.clone(),
        });
        threads.push(control::spawn(target, control_listener)?);
        let emulator = Emulator {
            config,
            drones,
            control_port,
            signal,
            threads,
            stopped: false,
            physics: shared_physics,
            courses: hub,
        };
        if let Some(path) = emulator.config.course.clone() {
            let library = crate::course::element_library(Some(&path));
            let course = LoadedCourse::load(&path, &library).map_err(|e| {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!("course {}: {e}", path.display()),
                )
            })?;
            emulator.set_course(course, World::default());
        }
        Ok(emulator)
    }

    /// a course for every drone (M5): its world plus the room (the gym walls
    /// the app adds), its game pieces, the drones on their starts and a new
    /// match in setup. kept over resets
    pub fn set_course(&self, course: LoadedCourse, room: World) {
        self.courses.set_course(course, room);
    }

    /// no course: no match and no pieces (the world stays until set_world)
    pub fn clear_course(&self) {
        self.courses.clear_course();
    }

    pub fn course(&self) -> Option<LoadedCourse> {
        self.courses.course()
    }

    /// drones to their starts (unless `place` is off), then the start
    /// countdown and the match timer, on sim time
    pub fn match_start(&self, options: MatchOptions) {
        self.courses.match_start(options);
    }

    /// a running match ends now (the landing judged), a countdown goes back
    /// to setup
    pub fn match_stop(&self) {
        self.courses.match_stop();
    }

    /// phase, clock, score, events, timeline, progress; an empty state in
    /// setup without a course
    pub fn match_state(&self) -> MatchState {
        self.courses.match_state()
    }

    /// the match, None without a course
    pub fn try_match_state(&self) -> Option<MatchState> {
        self.courses.try_match_state()
    }

    /// a referee's call (a manual-entry button of the course's rules),
    /// stamped with the match clock
    pub fn manual_entry(&self, entry: ManualEntry) -> Result<(), String> {
        self.courses.manual_entry(entry)
    }

    /// a visual observer loads a ball at a loading station (0-based); false
    /// if it has none left
    pub fn load_ball(&self, station: u8) -> bool {
        self.courses.load_ball(station)
    }

    /// where the game pieces are (about 60 Hz)
    pub fn pieces(&self) -> PiecesSnapshot {
        self.courses.pieces()
    }

    /// the drone (0-based) back on its course start, landed, the match timer
    /// running on (solo autonomous resets). Err without a course, or in a
    /// running match whose rules don't allow resets
    pub fn reset_to_start(&self, drone: usize) -> Result<(), String> {
        self.courses.reset_to_start(drone)
    }

    fn drone(&self, drone: usize) -> Option<&Arc<DroneShared>> {
        self.drones.get(drone)
    }

    /// write the discovery file (Config.discovery_file) the way the headless
    /// binary does, so `codrone-sim run` finds this emulator. Ok(None) when no
    /// path is configured. the file is removed when the returned value drops
    /// (only if it still names this process)
    pub fn discovery(&self) -> std::io::Result<Option<DiscoveryFile>> {
        match &self.config.discovery_file {
            Some(path) => {
                DiscoveryFile::write(path, &self.ready_line(), std::process::id()).map(Some)
            }
            None => Ok(None),
        }
    }

    pub fn config(&self) -> &Config {
        &self.config
    }

    /// the latest physics state of a drone
    pub fn snapshot(&self, drone: usize) -> Option<Snapshot> {
        self.drone(drone).map(|d| d.snapshot())
    }

    /// a sender for a pilot's device, flying `drone` through its controller
    pub fn pilot_sender(&self, drone: usize) -> Option<PilotSender> {
        self.drone(drone).map(|d| PilotSender { drone: d.clone() })
    }

    pub fn pilot_status(&self, drone: usize) -> Option<PilotStatus> {
        let d = self.drone(drone)?;
        let snap = d.snapshot();
        let now = d.clock.now();
        Some(lock(&d.device).pilot_status(now, &snap))
    }

    /// a fresh landed drone at the origin with a full battery (walls stay);
    /// the controller firmware's gestures start over too
    pub fn reset(&self, drone: usize) {
        if let Some(d) = self.drone(drone) {
            lock(&d.device).pilot.reset();
            d.send_physics(PhysicsMsg::Reset { drone });
        }
    }

    /// battery state of charge, 0..100 %
    pub fn set_battery(&self, drone: usize, percent: f64) {
        if let Some(d) = self.drone(drone) {
            let percent = if percent.is_finite() {
                percent.clamp(0.0, 100.0)
            } else {
                100.0
            };
            d.send_physics(PhysicsMsg::SetBattery { drone, percent });
        }
    }

    /// realism toggle and factors for every drone, from the next tick; the
    /// flight carries on. the radio link's realism follows
    pub fn set_environment(&self, env: Environment) {
        *lock(&self.physics.environment) = env;
        for d in &self.drones {
            lock(&d.device).set_environment(env);
        }
        if let Some(d) = self.drones.first() {
            d.send_physics(PhysicsMsg::SetEnvironment(Box::new(env)));
        }
    }

    pub fn environment(&self) -> Environment {
        *lock(&self.physics.environment)
    }

    /// replace every drone's world: walls, boxes and net panels the range
    /// sensors see (the app loads the gym walls and the field net). from the
    /// next tick; kept over resets. walls the control port adds go on top
    pub fn set_world(&self, world: World) {
        *lock(&self.physics.world) = world.clone();
        if let Some(d) = self.drones.first() {
            d.send_physics(PhysicsMsg::SetWorld(Box::new(world)));
        }
    }

    /// the first drone's world as the physics thread last published it
    pub fn world(&self) -> World {
        lock(&self.physics.world).clone()
    }

    /// 1.0 wall clock, 0.5 / 0.25 slow motion, 0 paused (clamped to
    /// physics::TIME_SCALE_RANGE). scripts and the radio keep wall time
    pub fn set_time_scale(&self, scale: f64) {
        self.physics.set_time_scale(scale);
    }

    pub fn time_scale(&self) -> f64 {
        self.physics.time_scale()
    }

    pub fn controller_screen(&self, drone: usize) -> Option<ScreenView> {
        let d = self.drone(drone)?;
        let dev = lock(&d.device);
        let c = &dev.controller;
        let pixels = (0..HEIGHT as i32)
            .flat_map(|y| (0..WIDTH as i32).map(move |x| (x, y)))
            .map(|(x, y)| u8::from(c.screen.get(x, y)))
            .collect();
        Some(ScreenView {
            width: WIDTH,
            height: HEIGHT,
            pixels,
            revision: c.screen_revision,
            drawn_by_script: c.drawn_by_script,
            backlight: c.backlight,
            texts: c.screen.texts.iter().map(|t| t.text.clone()).collect(),
        })
    }

    /// buzzer and vibration events since the last call
    pub fn drain_sounds(&self, drone: usize) -> Vec<SoundEvent> {
        self.drone(drone)
            .map(|d| lock(&d.device).drain_app_sounds())
            .unwrap_or_default()
    }

    /// a script is connected to this drone's port
    pub fn script_connected(&self, drone: usize) -> bool {
        self.drone(drone).is_some_and(|d| d.client_connected())
    }

    pub fn link_stats(&self, drone: usize) -> Option<LinkStats> {
        let d = self.drone(drone)?;
        let dev = lock(&d.device);
        let link = dev.link();
        let c = link.counters();
        Some(LinkStats {
            packets: c.offered,
            drops: c.offered - c.accepted,
            answered: c.answered,
            lost_replies: c.lost_replies,
            pilot_packets: dev.stats.pilot_packets,
            recent_round_trip_ms: link.recent_round_trip().map(|d| d.as_secs_f64() * 1000.0),
            command_delay_ms: link.command_delay().as_secs_f64() * 1000.0,
            realism: link.realism(),
            air_lost: c.air_lost,
            lost_signal: c.lost_signal,
            lost_signal_landings: c.lost_signal_landings,
            link_lost: link.lost_signal() != crate::link::LostSignal::Connected,
        })
    }

    /// recent mean cost of one physics tick (all drones), None before the first
    pub fn physics_step_time(&self) -> Option<std::time::Duration> {
        self.physics.step_time()
    }

    pub fn drone_ports(&self) -> Vec<u16> {
        self.drones.iter().map(|d| d.port).collect()
    }

    pub fn control_port(&self) -> u16 {
        self.control_port
    }

    pub fn drones(&self) -> &[Arc<DroneShared>] {
        &self.drones
    }

    pub fn ready(&self) -> Ready {
        Ready {
            event: "ready",
            version: env!("CARGO_PKG_VERSION"),
            pid: std::process::id(),
            drones: self
                .drones
                .iter()
                .map(|d| ReadyDrone {
                    id: d.id(),
                    port: d.port,
                })
                .collect(),
            control_port: self.control_port,
            realism: realism_name(self.config.realism),
            capture: true,
        }
    }

    /// the ready json on one line
    pub fn ready_line(&self) -> String {
        serde_json::to_string(&self.ready()).unwrap_or_default()
    }

    /// ask the run to stop (what the shutdown command does)
    pub fn request_shutdown(&self) {
        self.signal.trigger();
    }

    /// a handle the binary's stdin thread can use to ask for a stop
    pub fn stop_handle(&self) -> Arc<StopSignal> {
        self.signal.clone()
    }

    /// block until something asks the run to stop
    pub fn wait_for_shutdown(&self) {
        self.signal.wait();
    }

    /// stop every thread and wait for them
    pub fn shutdown(mut self) {
        self.stop_threads();
    }

    fn stop_threads(&mut self) {
        if self.stopped {
            return;
        }
        self.stopped = true;
        self.signal.trigger();
        self.signal.flag.store(true, Ordering::Relaxed);
        for d in &self.drones {
            server::wake_listener(d.port);
            server::wake_scheduler(d);
        }
        server::wake_listener(self.control_port);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

impl Drop for Emulator {
    fn drop(&mut self) {
        self.stop_threads();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn the_emulator_and_its_handles_are_send_and_sync() {
        assert_send_sync::<Emulator>();
        assert_send_sync::<PilotSender>();
        assert_send_sync::<ScreenView>();
        assert_send_sync::<LinkStats>();
        assert_send_sync::<PilotStatus>();
    }
}
