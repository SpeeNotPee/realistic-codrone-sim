//! the public face of the flight core. a `Sim` is one drone in one environment:
//!
//! ```text
//! let mut sim = Sim::new(&Profile::cde_default(), Environment::ideal(), seed);
//! sim.apply(Command::TakeOff);   // queued, takes effect on the next tick
//! sim.step();                    // one 1 ms tick
//! let s = sim.snapshot();        // plain copyable state for telemetry/render
//! ```
//!
//! each tick: queued commands -> firmware (reads the estimate only) -> motor
//! duties -> motors (lag, battery voltage) -> forces (thrust with ground
//! effect, rotor and body drag, gravity) -> rigid body + floor -> battery ->
//! new estimate.
//!
//! the world around the drone is the floor plus the flat walls in `world`,
//! which the front range sensor looks at (`Snapshot::front_range`).
//!
//! determinism: everything random draws from the one seeded `Rng`; every
//! command is logged with the tick it took effect, so `replay(log)` rebuilds a
//! run bit for bit (same build and platform).

use crate::aero::{body_drag, ceiling_effect_factor, ground_effect_factor, rotor_drag};
use crate::battery::Battery;
use crate::body::{MassProps, RigidBody};
use crate::clock::{self, DT, ticks};
use crate::command::{Command, ControlMode, Led, Notice, Trim};
use crate::contact::{FloorContact, foot_points, step_body};
use crate::environment::{Environment, STANDARD_GRAVITY, standard_air_density};
use crate::estimator::{Estimate, Estimator};
use crate::firmware::{Counts, Firmware, FlightState, MovementState, TelemetryFrame};
use crate::frames;
use crate::math::Vec3;
use crate::motors::{MotorSet, motor_positions, rotor_wrench};
use crate::profile::{Aero, BatteryParams, Contact, Profile};
use crate::rng::Rng;
use crate::world::{Wall, World};

/// battery as the outside world sees it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BatterySnapshot {
    /// terminal voltage under load, V
    pub voltage: f64,
    /// what the drone reports, 0..100
    pub percent: f64,
    /// A
    pub current: f64,
    /// true state of charge, 0..1
    pub charge: f64,
}

/// everything a renderer, logger or the device emulator needs from one tick
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snapshot {
    pub tick: u64,
    /// s, tick * DT
    pub time: f64,
    /// true rigid body state (centre of mass, world frame)
    pub truth: RigidBody,
    /// true height of the bottom (where the range sensor sits) above the floor, m
    pub height: f64,
    /// what an ideal accelerometer reads, body frame, m/s2 (about +9.8 on z at rest)
    pub specific_force: Vec3,
    /// a foot touched the floor this tick
    pub on_ground: bool,
    /// what the firmware believes
    pub estimate: Estimate,
    pub flight_state: FlightState,
    pub movement_state: MovementState,
    pub speed_level: u8,
    pub battery: BatterySnapshot,
    /// rad/s, order FR RR RL FL
    pub motor_speeds: [f64; 4],
    /// firmware duty per motor, 0..1
    pub motor_duty: [f64; 4],
    /// kg/m3 used for thrust and drag
    pub air_density: f64,
    pub control_mode: ControlMode,
    pub headless: bool,
    pub trim: Trim,
    pub counts: Counts,
    /// Motion_Calibrating (set by ClearBias for a while)
    pub gyro_calibrating: bool,
    /// the body led as the last light packet left it, None if never set
    pub led: Option<Led>,
    /// the frame position and yaw telemetry are reported in
    pub frame: TelemetryFrame,
    /// m from the front range sensor to the nearest wall straight ahead of the
    /// nose, None if there's none. no range limit applied here
    pub front_range: Option<f64>,
}

impl Snapshot {
    /// estimated position in the telemetry frame (x forward, y left at
    /// takeoff) with the estimated height as z, m. what Position reports
    pub fn telemetry_position(&self) -> Vec3 {
        self.frame.position(&self.estimate)
    }

    /// estimated yaw in the telemetry frame, rad, positive left
    pub fn telemetry_yaw(&self) -> f64 {
        self.frame.yaw(self.estimate.heading)
    }
}

/// one command and the tick it took effect
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoggedCommand {
    pub tick: u64,
    pub command: Command,
}

/// enough to replay a run exactly: the seed and every command with its tick
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InputLog {
    pub seed: u64,
    pub entries: Vec<LoggedCommand>,
}

/// one simulated drone
#[derive(Clone, Debug)]
pub struct Sim {
    tick: u64,
    rng: Rng,
    body: RigidBody,
    mass: MassProps,
    motors: MotorSet,
    spin: [f64; 4],
    rotor_positions: [Vec3; 4],
    prop_radius: f64,
    aero: Aero,
    floor: Contact,
    feet: [Vec3; 4],
    /// the bottom range sensor's spot, body frame
    bottom: Vec3,
    battery: Battery,
    battery_params: BatteryParams,
    env: Environment,
    estimator: Estimator,
    estimate: Estimate,
    firmware: Firmware,
    density: f64,
    density_ratio: f64,
    queue: Vec<Command>,
    log: InputLog,
    notices: Vec<(u64, Notice)>,
    contact: FloorContact,
    specific_force: Vec3,
    duty: [f64; 4],
    world: World,
    /// the front range sensor's spot, body frame
    front_sensor: Vec3,
}

impl Sim {
    /// a drone resting level on the floor at the origin, motors off, Ready
    pub fn new(profile: &Profile, env: Environment, seed: u64) -> Sim {
        let p = profile;
        let body = RigidBody::at_rest(Vec3::new(0.0, 0.0, p.airframe.cg_height));
        let battery = Battery::new(&p.battery, &env);
        let mut rng = Rng::new(seed);
        let mut estimator = Estimator::new(p);
        let estimate = estimator.update(&body, battery.voltage(), &mut rng);
        let density = env.effective_air_density();
        Sim {
            tick: 0,
            rng,
            body,
            mass: MassProps {
                mass: p.airframe.mass,
                inertia: p.airframe.inertia,
            },
            motors: MotorSet::new(&p.motors, DT),
            spin: p.motors.spin,
            rotor_positions: motor_positions(&p.motors, p.airframe.cg_height),
            prop_radius: p.motors.prop_diameter / 2.0,
            aero: p.aero.clone(),
            floor: p.contact.clone(),
            feet: foot_points(p),
            bottom: Vec3::new(0.0, 0.0, -p.airframe.cg_height),
            battery,
            battery_params: p.battery.clone(),
            env,
            estimator,
            estimate,
            firmware: Firmware::new(p),
            density,
            density_ratio: density / standard_air_density(),
            queue: Vec::new(),
            log: InputLog {
                seed,
                entries: Vec::new(),
            },
            notices: Vec::new(),
            contact: FloorContact {
                touching: true,
                impact_speed: 0.0,
            },
            specific_force: Vec3::new(0.0, 0.0, STANDARD_GRAVITY),
            duty: [0.0; 4],
            world: World::default(),
            front_sensor: Vec3::new(p.sensors.front_range_offset, 0.0, 0.0),
        }
    }

    /// queue a command for the next tick
    pub fn apply(&mut self, cmd: Command) {
        self.queue.push(cmd);
    }

    /// advance one tick (1 ms)
    pub fn step(&mut self) {
        let tick = self.tick;
        self.handle_commands(tick);
        self.duty = self.firmware.update(&self.estimate, tick);
        self.motors.step(self.duty, self.battery.voltage());
        let (force, torque) = self.forces();
        let v_before = self.body.velocity;
        self.contact = step_body(
            &mut self.body,
            &self.mass,
            force,
            torque,
            &self.feet,
            &self.floor,
            DT,
        );
        let accel = (self.body.velocity - v_before) / DT;
        self.specific_force = self
            .body
            .attitude
            .rotate_inv(accel + Vec3::new(0.0, 0.0, STANDARD_GRAVITY));
        self.battery
            .step(self.motors.electrical_power(self.density_ratio), DT);
        self.estimate = self
            .estimator
            .update(&self.body, self.battery.voltage(), &mut self.rng);
        self.tick += 1;
    }

    /// step for a duration (rounded to whole ticks)
    pub fn run_for(&mut self, seconds: f64) {
        for _ in 0..ticks(seconds) {
            self.step();
        }
    }

    pub fn tick(&self) -> u64 {
        self.tick
    }

    pub fn snapshot(&self) -> Snapshot {
        let b = &self.body;
        Snapshot {
            tick: self.tick,
            time: clock::seconds(self.tick),
            truth: *b,
            height: b.position.z + b.attitude.rotate(self.bottom).z,
            specific_force: self.specific_force,
            on_ground: self.contact.touching,
            estimate: self.estimate,
            flight_state: self.firmware.flight_state(),
            movement_state: self.firmware.movement_state(),
            speed_level: self.firmware.speed_level(),
            battery: BatterySnapshot {
                voltage: self.battery.voltage(),
                percent: self.battery.percent(),
                current: self.battery.current(),
                charge: self.battery.soc(),
            },
            motor_speeds: self.motors.speeds(),
            motor_duty: self.duty,
            air_density: self.density,
            control_mode: self.firmware.control_mode(),
            headless: self.firmware.headless(),
            trim: self.firmware.trim(),
            counts: self.firmware.counts(),
            gyro_calibrating: self.firmware.gyro_calibrating(self.tick),
            led: self.firmware.led(),
            frame: self.firmware.telemetry_frame(),
            front_range: self.front_range(),
        }
    }

    /// add a flat wall to this drone's world
    pub fn add_wall(&mut self, wall: Wall) {
        self.world.add_wall(wall);
    }

    /// a wall square to the drone's heading, `distance` m ahead of the front
    /// range sensor (so a level drone reads exactly that). returns the wall
    pub fn add_wall_ahead(&mut self, distance: f64) -> Wall {
        let heading = frames::heading(self.body.attitude);
        let ahead = frames::heading_to_world(Vec3::X, heading);
        let sensor = self.front_sensor_position();
        let wall = Wall::new(sensor + ahead * distance, -ahead);
        self.world.add_wall(wall);
        wall
    }

    pub fn clear_walls(&mut self) {
        self.world.clear_walls();
    }

    pub fn walls(&self) -> &[Wall] {
        self.world.walls()
    }

    /// the environment this drone flies in now
    pub fn environment(&self) -> Environment {
        self.env
    }

    /// change the environment mid flight (realism toggle, air, battery
    /// temperature). takes effect on the next tick; the drone, its charge
    /// and the firmware state carry on. battery_start_charge is ignored here
    /// (use set_battery_charge). not part of the replay log
    pub fn set_environment(&mut self, env: Environment) {
        self.env = env;
        self.density = env.effective_air_density();
        self.density_ratio = self.density / standard_air_density();
        self.battery.set_environment(&self.battery_params, &env);
    }

    /// set the battery's charge (0..1), at rest. the reported % follows
    pub fn set_battery_charge(&mut self, soc: f64) {
        self.battery.set_charge(soc);
    }

    /// the front range sensor in the world, m
    fn front_sensor_position(&self) -> Vec3 {
        self.body.position + self.body.attitude.rotate(self.front_sensor)
    }

    /// true distance from the front sensor to the nearest wall along the nose
    fn front_range(&self) -> Option<f64> {
        let nose = self.body.attitude.rotate(Vec3::X);
        self.world.ray(self.front_sensor_position(), nose)
    }

    /// the seed and every command so far
    pub fn input_log(&self) -> &InputLog {
        &self.log
    }

    /// notices since the last call, with the tick they happened
    pub fn drain_notices(&mut self) -> Vec<(u64, Notice)> {
        std::mem::take(&mut self.notices)
    }

    /// what the floor did in the last tick
    pub fn last_contact(&self) -> FloorContact {
        self.contact
    }

    /// hand queued commands to the firmware and log them with this tick
    fn handle_commands(&mut self, tick: u64) {
        let mut notices = Vec::new();
        for cmd in std::mem::take(&mut self.queue) {
            self.log.entries.push(LoggedCommand { tick, command: cmd });
            self.firmware
                .handle(cmd, &self.estimate, tick, &mut notices);
        }
        self.notices.extend(notices.into_iter().map(|n| (tick, n)));
    }

    /// total force (world) and torque (body) on the drone right now
    fn forces(&self) -> (Vec3, Vec3) {
        let q = self.body.attitude;
        let free = self.motors.thrusts(self.density_ratio);
        let mut thrusts = [0.0; 4];
        for ((t, f), pos) in thrusts.iter_mut().zip(free).zip(self.rotor_positions) {
            let height = self.body.position.z + q.rotate(pos).z;
            let ground = ground_effect_factor(&self.aero, self.prop_radius, height);
            *t = f * ground * ceiling_effect_factor(None);
        }
        let torques = self.motors.torques(self.density_ratio);
        let (rotor_force, torque) =
            rotor_wrench(&self.rotor_positions, &self.spin, &thrusts, &torques);
        // still air in M1: drafts and downwash would be subtracted here
        let airspeed = q.rotate_inv(self.body.velocity);
        let total: f64 = thrusts.iter().sum();
        let drag =
            body_drag(&self.aero, self.density, airspeed) + rotor_drag(&self.aero, total, airspeed);
        let weight = Vec3::new(0.0, 0.0, -self.mass.mass * STANDARD_GRAVITY);
        (q.rotate(rotor_force + drag) + weight, torque)
    }
}

/// rebuild a run from its log, up to (not including) `until_tick`
pub fn replay(profile: &Profile, env: Environment, log: &InputLog, until_tick: u64) -> Sim {
    let mut sim = Sim::new(profile, env, log.seed);
    let mut entries = log.entries.iter().peekable();
    while sim.tick() < until_tick {
        while let Some(e) = entries.next_if(|e| e.tick <= sim.tick()) {
            sim.apply(e.command);
        }
        sim.step();
    }
    sim
}
