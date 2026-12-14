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
//! duties -> motors (lag, battery voltage, worn props) -> air at the drone
//! (drafts) -> forces (thrust with ground effect, rotor and body drag on the
//! airspeed through that air, gravity, centre of mass moment) -> rigid body
//! + floor -> battery -> new estimate.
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
use crate::condition::{Condition, ConditionBase};
use crate::contact::{
    ContactReport, FloorContact, Hull, Support, WorldContacts, foot_points, step_body,
    step_body_world, support_of,
};
use crate::drafts::Air;
use crate::environment::{Environment, Realism, STANDARD_GRAVITY, standard_air_density};
use crate::estimator::{Estimate, Estimator, Phase};
use crate::firmware::{Counts, Firmware, FlightState, MovementState, TelemetryFrame};
use crate::frames;
use crate::math::Vec3;
use crate::motors::{MotorSet, motor_positions, rotor_wrench};
use crate::pieces::{DroneInfluence, PieceCounts, PieceSetup, Pieces};
use crate::profile::{Aero, AirParams, BatteryParams, Contact, Profile};
use crate::rng::Rng;
use crate::sensors::color::ColorClass;
use crate::sensors::{SensorInput, SensorReadings, Sensors};
use crate::world::{Ground, Wall, World};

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
    /// air velocity at the drone (drafts: wind, gusts, turbulence, vents),
    /// world frame, m/s. zero in still air and in Ideal mode
    pub wind: Vec3,
    /// what every sensor read last (each at its own rate), in SI units:
    /// ranges with the 1.5 m limit and timeouts, flow, imu, barometer, the
    /// drone's temperature, colour sensors while landed. the telemetry
    /// replies are built from these
    pub sensors: SensorReadings,
    /// what the drone touches: floor, elements, nets, what it rests on (M5)
    pub contact: ContactReport,
    /// game piece scoring counts (balls in goals, bean bags cleared), all
    /// zero without pieces (M5). positions: `Sim::pieces`
    pub pieces: PieceCounts,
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
    /// drafts: the moving air around the drone, with its own random stream
    air: Air,
    air_params: AirParams,
    /// air velocity at the drone this tick, world
    wind: Vec3,
    /// payload, worn props, centre of mass, thrust tilt (drone condition)
    condition_base: ConditionBase,
    condition: Condition,
    /// every sensor's model state and last reading
    sensors: Sensors,
    /// alliance field game pieces (M5, owner G); empty everywhere else
    pieces: Pieces,
    /// the motors as at power on (stopped), for `place` (M5, owner P)
    motors_off: MotorSet,
    /// M5 collisions (owner P): the drone's shape against the course, the
    /// contact state between steps, the last report (None: the M1 floor
    /// path ran, the report is built from the feet) and the surface under
    /// the bottom range sensor
    hull: Hull,
    world_contacts: WorldContacts,
    report: Option<ContactReport>,
    ground: Ground,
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
        let condition_base = ConditionBase::from_profile(p);
        let condition = Condition::new(&condition_base, &env);
        let mut motors = MotorSet::new(&p.motors, DT);
        motors.set_thrust_factors(condition.thrust_factors);
        Sim {
            tick: 0,
            rng,
            body,
            mass: condition.mass,
            motors,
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
            air: Air::new(seed),
            air_params: p.air.clone(),
            wind: Vec3::ZERO,
            condition_base,
            condition,
            sensors: Sensors::new(p, &env, &body, &World::default()),
            pieces: Pieces::default(),
            motors_off: MotorSet::new(&p.motors, DT),
            hull: Hull::from_profile(p),
            world_contacts: WorldContacts::default(),
            report: None,
            ground: Ground::FLOOR,
        }
    }

    /// a fresh drone set down level at the floor point (x, y) facing `yaw`
    /// (rad, left positive, world frame), on top of whatever solid or floor
    /// patch is there: at rest, motors off, Ready, the estimator and the
    /// telemetry frame as at power on (position and yaw read 0 here). the
    /// battery, the world, the firmware settings and counters, the queued
    /// commands and the tick stay. like set_world it is not part of the
    /// replay log (M5, owner P)
    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        let rest = self.world.rest_height(x, y);
        let mut body = RigidBody::at_rest(Vec3::new(x, y, rest - self.feet[0].z));
        body.attitude = crate::math::Quat::from_euler(0.0, 0.0, yaw);
        self.body = body;
        self.world_contacts = WorldContacts::default();
        self.ground = self.ground_under();
        self.estimator.set_surface(self.ground.z);
        self.report = self.world.has_course().then(|| self.resting_report());
        self.motors = self.motors_off.clone();
        self.motors
            .set_thrust_factors(self.condition.thrust_factors);
        self.duty = [0.0; 4];
        self.specific_force = Vec3::new(0.0, 0.0, STANDARD_GRAVITY);
        self.contact = FloorContact {
            touching: true,
            impact_speed: 0.0,
        };
        // the ideal update also drops the realistic filter state, so the
        // next fuse starts again from the truth
        let volts = self.battery.voltage();
        self.estimate = self.estimator.update(&self.body, volts, &mut self.rng);
        self.firmware.set_down(&self.estimate, self.tick);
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
        self.wind = self.air.step(
            &self.env,
            &self.air_params,
            self.body.position,
            self.body.velocity,
            DT,
        );
        let (mut force, mut torque) = self.forces();
        if !self.pieces.is_empty() {
            // game pieces (M5, owner G): the wake and the hull move them,
            // their contacts push back (world force and torque)
            let r = self.pieces.step(&self.drone_influence(), DT);
            force += r.force;
            torque += self.body.attitude.rotate_inv(r.torque);
        }
        let v_before = self.body.velocity;
        if self.world.has_course() {
            let s = step_body_world(
                &mut self.body,
                &self.mass,
                force,
                torque,
                &self.hull,
                &self.floor,
                &self.world,
                &mut self.world_contacts,
                DT,
            );
            self.contact = s.floor;
            self.report = Some(s.report);
        } else {
            self.contact = step_body(
                &mut self.body,
                &self.mass,
                force,
                torque,
                &self.feet,
                &self.floor,
                DT,
            );
            self.report = None;
        }
        self.ground = self.ground_under();
        self.estimator.set_surface(self.ground.z);
        let accel = (self.body.velocity - v_before) / DT;
        self.specific_force = self
            .body
            .attitude
            .rotate_inv(accel + Vec3::new(0.0, 0.0, STANDARD_GRAVITY));
        let motor_power = self.motors.electrical_power(self.density_ratio);
        self.battery.step(motor_power, DT);
        self.sense_and_estimate(tick, motor_power);
        self.tick += 1;
    }

    /// sensors take their samples (each at its own rate), then the estimator
    /// turns them into what the firmware believes. Ideal: the truth, no rng
    fn sense_and_estimate(&mut self, tick: u64, motor_power: f64) {
        let landed = self.firmware.flight_state() == FlightState::Ready;
        let readings = self.sensors.update(
            &SensorInput {
                tick,
                body: &self.body,
                specific_force: self.specific_force,
                landed,
                world: &self.world,
                env: &self.env,
                motor_power,
                estimated_height: self.estimate.height,
            },
            &mut self.rng,
        );
        let volts = self.battery.voltage();
        self.estimate = match self.env.realism {
            Realism::Ideal => self.estimator.update(&self.body, volts, &mut self.rng),
            Realism::Realistic => {
                let fresh = self.sensors.fresh();
                let phase = match self.firmware.flight_state() {
                    FlightState::Ready => Phase::Landed,
                    FlightState::Stop => Phase::MotorsOff,
                    _ => Phase::Flying,
                };
                self.estimator
                    .fuse(&self.body, &readings, fresh, phase, volts)
            }
        };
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
            on_ground: self.contact.touching || self.report.is_some_and(|r| r.support.is_some()),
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
            wind: self.wind,
            sensors: self.sensors.readings(),
            contact: self.contact_report(),
            pieces: self.pieces.counts(),
        }
    }

    /// what the drone touches: the world step's report with a course, else
    /// the floor and the feet (the M1 path)
    fn contact_report(&self) -> ContactReport {
        if let Some(r) = self.report {
            return ContactReport {
                surface_height: self.ground.z,
                ..r
            };
        }
        let b = &self.body;
        let mut feet = [Vec3::ZERO; 4];
        let mut down = [false; 4];
        for (i, f) in self.feet.iter().enumerate() {
            feet[i] = b.position + b.attitude.rotate(*f);
            down[i] = self.contact.touching && feet[i].z <= 1e-3;
        }
        ContactReport {
            floor: self.contact.touching,
            support: self.contact.touching.then_some(Support::Floor),
            impact_speed: self.contact.impact_speed,
            feet,
            feet_down: down,
            ..ContactReport::default()
        }
    }

    /// the surface straight under the bottom range sensor (M5: solids and
    /// patches; the bare floor without a course)
    fn ground_under(&self) -> Ground {
        if !self.world.has_course() {
            return Ground::FLOOR;
        }
        let b = &self.body;
        self.world
            .ground_below(b.position + b.attitude.rotate(self.bottom))
    }

    /// a level drone set down on `self.ground`, as `place` leaves it
    fn resting_report(&self) -> ContactReport {
        let b = &self.body;
        let mut feet = [Vec3::ZERO; 4];
        for (i, f) in self.feet.iter().enumerate() {
            feet[i] = b.position + b.attitude.rotate(*f);
        }
        let g = self.ground.kind;
        let mut elements = [None; crate::contact::MAX_TOUCHED];
        elements[0] = self.world.element_of(g);
        ContactReport {
            floor: !matches!(g, crate::world::GroundKind::Solid(_)),
            elements,
            support: support_of(&self.world, g),
            feet,
            feet_down: [true; 4],
            surface_height: self.ground.z,
            ..ContactReport::default()
        }
    }

    /// the game pieces (alliance field); empty unless `set_pieces` gave some
    pub fn pieces(&self) -> &Pieces {
        &self.pieces
    }

    /// new game pieces for this drone's field (M5, owner G). their random
    /// stream comes from the sim's run seed, so a replay that sets the same
    /// pieces first repeats them. like set_world it is not in the input log
    pub fn set_pieces(&mut self, setup: &PieceSetup) {
        self.pieces = Pieces::new(setup, self.log.seed);
    }

    /// a visual observer loads a ball from this loading station (M5, owner
    /// G): queued as `Command::LoadBall`, so it is in the input log and
    /// replays. false if the station has nothing to give (counting loads
    /// already queued)
    pub fn load_ball(&mut self, station: u8) -> bool {
        let pending = self
            .queue
            .iter()
            .filter(|c| **c == Command::LoadBall { station })
            .count() as u32;
        let ok = self.pieces.can_load(usize::from(station), pending);
        if ok {
            self.apply(Command::LoadBall { station });
        }
        ok
    }

    /// what the game pieces need to know about the drone this tick
    fn drone_influence(&self) -> DroneInfluence {
        let b = &self.body;
        let q = b.attitude;
        let free = self.motors.thrusts(self.density_ratio);
        let mut rotors = [Vec3::ZERO; 4];
        let mut thrust = [0.0; 4];
        for i in 0..4 {
            rotors[i] = b.position + q.rotate(self.rotor_positions[i]);
            // over the surface under the drone, same as forces() (0 without a course)
            let ground =
                ground_effect_factor(&self.aero, self.prop_radius, rotors[i].z - self.ground.z);
            thrust[i] = free[i] * ground;
        }
        // the outline: feet to the prop plane, out to the prop tips
        let reach = self
            .rotor_positions
            .iter()
            .map(|r| r.x.abs().max(r.y.abs()))
            .fold(0.0, f64::max)
            + self.prop_radius;
        let bottom = self.feet.iter().map(|f| f.z).fold(f64::MAX, f64::min);
        let top = self
            .rotor_positions
            .iter()
            .map(|r| r.z)
            .fold(f64::MIN, f64::max);
        DroneInfluence {
            position: b.position,
            attitude: q,
            velocity: b.velocity,
            angular_velocity: q.rotate(b.body_rates),
            rotors,
            thrust,
            rotor_radius: self.prop_radius,
            air_density: self.density,
            hull_min: Vec3::new(-reach, -reach, bottom),
            hull_max: Vec3::new(reach, reach, top + 0.005),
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

    /// everything the range sensors can see besides the floor (walls,
    /// boxes, nets) and the colour under the drone
    pub fn world(&self) -> &World {
        &self.world
    }

    /// replace the whole world (the app loads the gym walls and the field
    /// net into it). the sensors see it from their next sample
    pub fn set_world(&mut self, world: World) {
        self.world = world;
        self.world_contacts = WorldContacts::default();
    }

    /// the colour card or pad under the drone (None = the bare floor). the
    /// colour sensors read it while landed
    pub fn set_floor_color(&mut self, color: Option<ColorClass>) {
        self.world.set_floor_color(color);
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
        self.condition = Condition::new(&self.condition_base, &env);
        self.mass = self.condition.mass;
        self.motors
            .set_thrust_factors(self.condition.thrust_factors);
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
            if let Command::LoadBall { station } = cmd {
                self.pieces.load_ball(usize::from(station));
                continue;
            }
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
            // over the surface under the drone (a cube top, a pad; 0 without a course)
            let height = self.body.position.z + q.rotate(pos).z - self.ground.z;
            let ground = ground_effect_factor(&self.aero, self.prop_radius, height);
            *t = f * ground * ceiling_effect_factor(None);
        }
        let torques = self.motors.torques(self.density_ratio);
        let (mut rotor_force, mut torque) =
            rotor_wrench(&self.rotor_positions, &self.spin, &thrusts, &torques);
        if let Some(tilt) = self.condition.thrust_tilt {
            rotor_force = tilt.rotate(rotor_force);
        }
        // drafts: drag acts on the airspeed, the drone's velocity through the air
        let airspeed = q.rotate_inv(self.body.velocity - self.wind);
        let total: f64 = thrusts.iter().sum();
        let drag =
            body_drag(&self.aero, self.density, airspeed) + rotor_drag(&self.aero, total, airspeed);
        let aero_force = rotor_force + drag;
        if self.condition.com_offset != Vec3::ZERO {
            torque += self.condition.moment_of(aero_force);
        }
        let weight = Vec3::new(0.0, 0.0, -self.mass.mass * STANDARD_GRAVITY);
        (q.rotate(aero_force) + weight, torque)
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
