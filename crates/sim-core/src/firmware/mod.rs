//! the firmware model: what the real drone's flight controller does with
//! commands. Position mode (the default, and the mode codrone_edu selects) and
//! Attitude mode are emulated; Rate, Manual and the rest are kept and reported
//! but fly like Position mode (with a NotEmulated notice).
//!
//! flight states (ModeFlight): Ready -> TakeOff -> Flight -> Landing -> Ready,
//! Flight -> Flip -> Flight, plus Stop after a motor cut. timings come from the
//! profile (measured on our drone where we have it, hardware-notes.md):
//! - takeoff: stays Ready for takeoff_arm_delay (motors idling), then TakeOff
//!   for takeoff_time while it climbs to takeoff_height, then Flight
//! - land: Landing at once, descend at land_speed, motors off at touchdown,
//!   Ready land_time after the command
//! - flip: Flip for flip_time (see `flip`), refused below flip_min_height
//! - stop / emergency stop: motors off at once from any state, Stop while it
//!   falls, Ready once it rests on the floor
//! - Start, Reverse, Accident, Error exist but nothing enters them yet
//!   (reverse and return home give a NotEmulated notice)
//!
//! repeated TakeOff / Land commands (the library resends them for up to 4 s)
//! never restart a takeoff or a landing.
//!
//! movement states (ModeMovement): Ready on the ground and during takeoff and
//! landing, Moving during a position move, Hovering otherwise in Flight and
//! Flip (assumed: what the real drone reports while flown on sticks or
//! flipping is unknown).
//!
//! in Flight, Position mode sticks command velocities and the yaw rate;
//! centred sticks brake and then hold position, height and heading. Attitude
//! mode roll/pitch sticks command tilt angles (nothing holds the position),
//! throttle and yaw still command rates. headless flies the sticks in the
//! telemetry frame instead of the drone's own heading. trim tilts the
//! attitude setpoint. the firmware only reads the `Estimate`, never the truth.

mod control;
mod flip;
mod moves;
mod records;

pub use control::{AttitudeCmd, NominalModel};
pub use flip::{FlipPhase, FlipPlan, flip_axis};
pub use moves::{MovePlan, MoveRef, Trapezoid};
pub use records::{Counters, Counts, TelemetryFrame, clamp_trim};

use crate::clock::{self, DT, ticks};
use crate::command::{
    Command, ControlMode, FlipDirection, Led, Notice, PositionMove, STICK_MAX, Sticks, Trim,
};
use crate::environment::STANDARD_GRAVITY;
use crate::estimator::Estimate;
use crate::frames;
use crate::math::{Vec3, wrap_angle};
use crate::profile::{FirmwareParams, Profile};
use control::VelocityLoop;

/// the drone's flight state, named like codrone_edu's ModeFlight
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightState {
    Ready,
    /// never entered: the takeoff on our drone went straight Ready -> TakeOff
    Start,
    TakeOff,
    Flight,
    Landing,
    Flip,
    /// not emulated yet
    Reverse,
    Stop,
    /// not emulated yet (crash detection)
    Accident,
    /// not emulated yet
    Error,
}

/// codrone_edu's ModeMovement
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MovementState {
    Ready,
    Hovering,
    Moving,
    /// not emulated yet
    ReturnHome,
}

/// horizontal guidance in Flight (TakeOff and Landing always hold)
#[derive(Clone, Copy, Debug, PartialEq)]
enum Horizontal {
    /// hold this world (x, y) spot (z unused)
    Hold(Vec3),
    /// roll and pitch sticks command a velocity
    Sticks,
    /// sticks just centred: ramp the velocity down, then hold where it stops
    Brake,
}

/// vertical guidance
#[derive(Clone, Copy, Debug, PartialEq)]
enum Vertical {
    /// takeoff: climb at takeoff_climb_speed until the height is reached, then
    /// hold it. the momentum at the switch gives the overshoot seen on the
    /// real drone (85 cm before settling at 75, hardware-notes.md)
    Climb,
    /// hold this estimated height
    Hold(f64),
    /// throttle stick commands a climb rate
    Throttle,
    /// landing descent
    Descend,
}

/// heading guidance
#[derive(Clone, Copy, Debug, PartialEq)]
enum Yaw {
    Hold(f64),
    /// yaw stick commands a turn rate
    Stick,
}

/// state timers, in ticks
#[derive(Clone, Copy, Debug, PartialEq)]
struct Timers {
    arm: u64,
    takeoff: u64,
    land: u64,
}

/// the flight controller
#[derive(Clone, Debug, PartialEq)]
pub struct Firmware {
    p: FirmwareParams,
    model: NominalModel,
    idle_duty: f64,
    timers: Timers,
    flight: FlightState,
    /// tick the current flight state began
    since: u64,
    /// takeoff accepted at this tick; still Ready while the motors spin up
    arming: Option<u64>,
    /// landing has cut the motors at touchdown
    touched_down: bool,
    speed_level: u8,
    sticks: Sticks,
    horizontal: Horizontal,
    vertical: Vertical,
    yaw: Yaw,
    plan: Option<MovePlan>,
    /// horizontal velocity setpoint from the last tick (world), for the ramps
    v_sp: Vec3,
    /// acceleration feed forward while tracking a move (world)
    accel_ff: Vec3,
    velocity_loop: VelocityLoop,
    control_mode: ControlMode,
    headless: bool,
    trim: Trim,
    counters: Counters,
    /// Motion_Calibrating is set until this tick
    calibrating_until: u64,
    led: Option<Led>,
    frame: TelemetryFrame,
    flip: Option<FlipPlan>,
    /// duties set straight from Motor/MotorSingle packets while landed
    direct: Option<[f64; 4]>,
}

impl Firmware {
    pub fn new(p: &Profile) -> Firmware {
        let f = &p.firmware;
        Firmware {
            p: f.clone(),
            model: NominalModel::from_profile(p),
            idle_duty: p.motors.idle_duty,
            timers: Timers {
                arm: ticks(f.takeoff_arm_delay),
                takeoff: ticks(f.takeoff_time),
                land: ticks(f.land_time),
            },
            flight: FlightState::Ready,
            since: 0,
            arming: None,
            touched_down: false,
            speed_level: f.default_speed_level,
            sticks: Sticks::CENTRE,
            horizontal: Horizontal::Hold(Vec3::ZERO),
            vertical: Vertical::Hold(0.0),
            yaw: Yaw::Hold(0.0),
            plan: None,
            v_sp: Vec3::ZERO,
            accel_ff: Vec3::ZERO,
            velocity_loop: VelocityLoop::default(),
            control_mode: ControlMode::Position,
            headless: false,
            trim: Trim::default(),
            counters: Counters::default(),
            calibrating_until: 0,
            led: None,
            frame: TelemetryFrame::default(),
            flip: None,
            direct: None,
        }
    }

    pub fn flight_state(&self) -> FlightState {
        self.flight
    }

    pub fn movement_state(&self) -> MovementState {
        match (self.flight, self.plan) {
            (FlightState::Flight, Some(_)) => MovementState::Moving,
            (FlightState::Flight | FlightState::Flip, _) => MovementState::Hovering,
            _ => MovementState::Ready,
        }
    }

    pub fn speed_level(&self) -> u8 {
        self.speed_level
    }

    pub fn control_mode(&self) -> ControlMode {
        self.control_mode
    }

    pub fn headless(&self) -> bool {
        self.headless
    }

    pub fn trim(&self) -> Trim {
        self.trim
    }

    pub fn counts(&self) -> Counts {
        self.counters.counts()
    }

    /// the gyro calibration started by ClearBias is still running at `tick`
    pub fn gyro_calibrating(&self, tick: u64) -> bool {
        tick < self.calibrating_until
    }

    pub fn led(&self) -> Option<Led> {
        self.led
    }

    pub fn telemetry_frame(&self) -> TelemetryFrame {
        self.frame
    }

    /// act on a command at `tick`
    pub fn handle(&mut self, cmd: Command, est: &Estimate, tick: u64, notices: &mut Vec<Notice>) {
        match cmd {
            Command::TakeOff => self.on_takeoff(tick, notices),
            Command::Land => self.on_land(est, tick, notices),
            Command::Stop | Command::EmergencyStop => self.cut_motors(tick),
            Command::Control(s) => self.sticks = s.clamped(),
            Command::SetSpeedLevel(level) => self.speed_level = level.clamp(1, 3),
            Command::PositionMove(m) => self.on_move(&m, est, tick, notices),
            Command::Flip(d) => self.on_flip(d, est, tick, notices),
            Command::Reverse => notices.push(Notice::NotEmulated("reverse")),
            Command::ReturnHome => notices.push(Notice::NotEmulated("return home")),
            Command::SetControlMode(m) => self.on_control_mode(m, notices),
            Command::SetHeadless(on) => self.headless = on,
            Command::ResetHeading => self.frame.heading = est.heading,
            Command::ClearBias => self.on_clear_bias(est, tick),
            Command::SetTrim(t) => self.trim = clamp_trim(t, self.p.trim_range),
            Command::ClearTrim => self.trim = Trim::default(),
            Command::SetLed(led) => self.led = Some(led),
            Command::SetMotors(values) => self.on_direct(values.map(Some), notices),
            Command::SetMotorSingle { motor, value } => {
                let mut values = [None; 4];
                if let Some(v) = values.get_mut(motor as usize) {
                    *v = Some(value);
                }
                self.on_direct(values, notices)
            }
            // the sim hands it to the game pieces; nothing for the drone
            Command::LoadBall { .. } => {}
        }
    }

    /// raw motor values from the pc. only while sitting on the ground (assumed),
    /// None keeps that motor's current value
    fn on_direct(&mut self, values: [Option<i16>; 4], notices: &mut Vec<Notice>) {
        if self.flight != FlightState::Ready || self.arming.is_some() {
            notices.push(self.ignored("motor"));
            return;
        }
        let mut duty = self.direct.unwrap_or([0.0; 4]);
        for (d, v) in duty.iter_mut().zip(values) {
            if let Some(v) = v {
                *d = (f64::from(v) / self.p.direct_motor_max).clamp(0.0, 1.0);
            }
        }
        self.direct = if duty.iter().all(|d| *d == 0.0) {
            None
        } else {
            Some(duty)
        };
    }

    /// one control step: advance the state machine, return the motor duties
    pub fn update(&mut self, est: &Estimate, tick: u64) -> [f64; 4] {
        self.advance(est, tick);
        if self.flying() {
            self.counters.flight_ticks += 1;
        }
        match self.flight {
            FlightState::TakeOff | FlightState::Flight => self.fly(est, tick),
            FlightState::Flip => self.fly_flip(est, tick),
            FlightState::Landing if !self.touched_down => self.fly(est, tick),
            FlightState::Ready if self.arming.is_some() => [self.idle_duty; 4],
            FlightState::Ready => self.direct.unwrap_or([0.0; 4]),
            _ => [0.0; 4],
        }
    }

    /// in the air under power (what the flight time counter counts)
    fn flying(&self) -> bool {
        match self.flight {
            FlightState::TakeOff | FlightState::Flight | FlightState::Flip => true,
            FlightState::Landing => !self.touched_down,
            _ => false,
        }
    }

    fn on_takeoff(&mut self, tick: u64, notices: &mut Vec<Notice>) {
        if self.flight != FlightState::Ready {
            notices.push(self.ignored("takeoff"));
        } else if self.arming.is_none() {
            // the library resends TakeOff until it sees TakeOff; repeats change nothing
            self.arming = Some(tick);
            self.direct = None;
        }
    }

    fn on_land(&mut self, est: &Estimate, tick: u64, notices: &mut Vec<Notice>) {
        match self.flight {
            FlightState::TakeOff | FlightState::Flight => self.start_landing(est, tick),
            FlightState::Ready if self.arming.is_some() => self.arming = None,
            _ => notices.push(self.ignored("land")),
        }
    }

    fn on_move(&mut self, m: &PositionMove, est: &Estimate, tick: u64, notices: &mut Vec<Notice>) {
        if self.flight != FlightState::Flight {
            notices.push(self.ignored("position move"));
            return;
        }
        // a new move replaces a running one, from where the drone is now (assumed)
        let here = Vec3::new(est.position.x, est.position.y, est.height);
        self.plan = Some(MovePlan::new(m, &self.p, here, est.heading, tick));
    }

    fn on_flip(
        &mut self,
        direction: FlipDirection,
        est: &Estimate,
        tick: u64,
        notices: &mut Vec<Notice>,
    ) {
        if self.flight != FlightState::Flight || est.height < self.p.flip_min_height {
            notices.push(self.ignored("flip"));
            return;
        }
        self.plan = None;
        self.flip = Some(FlipPlan::new(direction, est, tick));
        self.set_state(FlightState::Flip, tick);
        // the recover phase and the Flight after it hold where the flip began
        self.hold_here(est);
        self.vertical = Vertical::Hold(est.height);
        self.v_sp = Vec3::ZERO;
    }

    fn on_control_mode(&mut self, mode: ControlMode, notices: &mut Vec<Notice>) {
        self.control_mode = mode;
        let name = match mode {
            ControlMode::Position | ControlMode::Attitude => return,
            ControlMode::Manual => "manual control mode",
            ControlMode::Rate => "rate control mode",
            ControlMode::Function => "function control mode",
            ControlMode::BirdWing => "bird wing control mode",
            ControlMode::FixedWing => "fixed wing control mode",
        };
        notices.push(Notice::NotEmulated(name));
    }

    /// ClearBias recalibrates the gyro; the heading reads 0 afterwards (assumed)
    fn on_clear_bias(&mut self, est: &Estimate, tick: u64) {
        self.calibrating_until = tick + ticks(self.p.gyro_calibration_time);
        self.frame.heading = est.heading;
    }

    fn ignored(&self, command: &'static str) -> Notice {
        Notice::Ignored {
            command,
            state: self.flight,
        }
    }

    /// stop and emergency stop: motors off now, whatever the state
    fn cut_motors(&mut self, tick: u64) {
        self.arming = None;
        self.direct = None;
        self.plan = None;
        self.flip = None;
        if self.flight != FlightState::Ready {
            self.set_state(FlightState::Stop, tick);
        }
    }

    fn set_state(&mut self, state: FlightState, tick: u64) {
        self.flight = state;
        self.since = tick;
    }

    fn elapsed(&self, tick: u64) -> u64 {
        tick.saturating_sub(self.since)
    }

    /// timed and sensed state changes
    fn advance(&mut self, est: &Estimate, tick: u64) {
        match self.flight {
            FlightState::Ready if self.armed(tick) => self.start_takeoff(est, tick),
            FlightState::TakeOff if self.elapsed(tick) >= self.timers.takeoff => {
                self.set_state(FlightState::Flight, tick)
            }
            FlightState::Flight if self.sinking_near_floor(est) => self.start_landing(est, tick),
            FlightState::Landing => self.advance_landing(est, tick),
            FlightState::Flip if self.elapsed(tick) >= ticks(self.p.flip_time) => {
                self.flip = None;
                self.set_state(FlightState::Flight, tick);
            }
            FlightState::Stop if self.resting(est) => self.set_state(FlightState::Ready, tick),
            _ => {}
        }
    }

    /// the arm delay after a takeoff command is over
    fn armed(&self, tick: u64) -> bool {
        self.arming
            .is_some_and(|t0| tick.saturating_sub(t0) >= self.timers.arm)
    }

    /// cut the motors at touchdown, Ready once land_time has passed
    fn advance_landing(&mut self, est: &Estimate, tick: u64) {
        if est.height <= self.p.ground_detect_height {
            self.touched_down = true;
        }
        if self.touched_down && self.elapsed(tick) >= self.timers.land {
            self.counters.landings += 1;
            self.set_state(FlightState::Ready, tick);
        }
    }

    /// throttle (stick or script Control packets) sinking through the auto land
    /// height: the real drone lands by itself there. position moves don't count,
    /// nobody has seen what those do down there yet
    fn sinking_near_floor(&self, est: &Estimate) -> bool {
        self.vertical == Vertical::Throttle
            && est.height <= self.p.auto_land_height
            && est.velocity.z <= -self.p.auto_land_descent_speed
    }

    fn resting(&self, est: &Estimate) -> bool {
        est.height <= self.p.ground_detect_height && est.velocity.norm() < self.p.rest_speed
    }

    /// set down landed by hand (Sim::place, M5): Ready on whatever it sits
    /// on, motors off, holding here, the telemetry frame zeroed here as at
    /// power on. the settings (trim, speed level, modes, led) and the
    /// lifetime counters stay
    pub fn set_down(&mut self, est: &Estimate, tick: u64) {
        self.arming = None;
        self.direct = None;
        self.plan = None;
        self.flip = None;
        self.touched_down = false;
        self.sticks = Sticks::CENTRE;
        self.set_state(FlightState::Ready, tick);
        self.hold_here(est);
        self.vertical = Vertical::Hold(0.0);
        self.v_sp = Vec3::ZERO;
        self.accel_ff = Vec3::ZERO;
        self.velocity_loop.reset();
        self.frame = TelemetryFrame::here(est);
    }

    fn start_takeoff(&mut self, est: &Estimate, tick: u64) {
        self.arming = None;
        self.counters.takeoffs += 1;
        self.frame = TelemetryFrame::here(est);
        self.set_state(FlightState::TakeOff, tick);
        self.hold_here(est);
        self.vertical = Vertical::Climb;
        self.v_sp = Vec3::ZERO;
        self.velocity_loop.reset();
    }

    fn start_landing(&mut self, est: &Estimate, tick: u64) {
        self.set_state(FlightState::Landing, tick);
        self.touched_down = false;
        self.plan = None;
        self.hold_here(est);
        self.vertical = Vertical::Descend;
    }

    /// hold the current spot and heading
    fn hold_here(&mut self, est: &Estimate) {
        self.horizontal = Horizontal::Hold(est.position.horizontal());
        self.yaw = Yaw::Hold(est.heading);
    }

    fn level(&self) -> f64 {
        self.p.speed_levels[usize::from(self.speed_level.clamp(1, 3)) - 1]
    }

    /// the whole cascade for one tick while the motors are flying
    fn fly(&mut self, est: &Estimate, tick: u64) -> [f64; 4] {
        if self.flight == FlightState::Flight {
            self.follow_sticks(est);
        }
        let level = self.level();
        let stick_angles = self.attitude_sticks();
        if stick_angles {
            // nothing holds the position in attitude mode; resume from here later
            self.horizontal = Horizontal::Hold(est.position.horizontal());
            self.v_sp = est.velocity.horizontal();
            self.velocity_loop.reset_side();
        }
        self.accel_ff = Vec3::ZERO;
        let (v_side, v_up, yaw_rate) = self.setpoints(est, tick, level);
        let v_sp = Vec3::new(v_side.x, v_side.y, v_up);
        let accel = self.velocity_loop.update(&self.p, v_sp, est, DT) + self.accel_ff;
        let max_tilt = self.p.max_tilt * level;
        let mut cmd = control::accel_to_attitude(&self.model, accel, yaw_rate, max_tilt, est);
        if stick_angles {
            cmd.roll = self.sticks.roll / STICK_MAX * max_tilt;
            cmd.pitch = self.sticks.pitch / STICK_MAX * max_tilt;
        }
        cmd.roll += f64::from(self.trim.roll) * self.p.trim_angle_per_step;
        cmd.pitch += f64::from(self.trim.pitch) * self.p.trim_angle_per_step;
        let rate_sp = control::attitude_to_rates(&self.p, &cmd, est.attitude);
        self.drive(cmd.thrust, rate_sp, est)
    }

    /// Attitude mode with the sticks in charge (not during a position move)
    fn attitude_sticks(&self) -> bool {
        self.control_mode == ControlMode::Attitude
            && self.flight == FlightState::Flight
            && self.plan.is_none()
    }

    /// body rate setpoint and total thrust -> motor duties
    fn drive(&self, thrust: f64, rate_sp: Vec3, est: &Estimate) -> [f64; 4] {
        let torque = control::rates_to_torque(&self.p, &self.model, rate_sp, est.body_rates);
        let max_motor = self.model.max_motor_thrust(est.battery_voltage);
        let thrusts = control::mix(&self.model, thrust, torque, max_motor);
        control::duties(&self.model, thrusts, est.battery_voltage)
    }

    /// one tick of a flip: boost, roll over, then the normal cascade to recover
    fn fly_flip(&mut self, est: &Estimate, tick: u64) -> [f64; 4] {
        let Some(mut plan) = self.flip else {
            return self.fly(est, tick);
        };
        let elapsed = clock::seconds(tick.saturating_sub(plan.start_tick));
        plan.update(&self.p, elapsed, est.body_rates, DT);
        self.flip = Some(plan);
        match plan.phase() {
            FlipPhase::Boost => {
                let level = control::AttitudeCmd {
                    roll: 0.0,
                    pitch: 0.0,
                    yaw_rate: 0.0,
                    thrust: 4.0 * self.model.max_motor_thrust(est.battery_voltage),
                };
                let rate_sp = control::attitude_to_rates(&self.p, &level, est.attitude);
                self.drive(level.thrust, rate_sp, est)
            }
            FlipPhase::RollOver => {
                let hover = self.model.mass * STANDARD_GRAVITY;
                self.drive(
                    hover * self.p.flip_rotate_thrust,
                    plan.roll_rate(&self.p),
                    est,
                )
            }
            FlipPhase::Recover => self.fly(est, tick),
        }
    }

    /// stick changes switch the guidance modes; any stick cancels a move
    fn follow_sticks(&mut self, est: &Estimate) {
        let s = self.sticks;
        if !s.is_centred() && self.plan.is_some() {
            self.plan = None;
            self.horizontal = Horizontal::Brake;
            self.vertical = Vertical::Hold(est.height);
            self.yaw = Yaw::Hold(est.heading);
        }
        if s.roll != 0.0 || s.pitch != 0.0 {
            self.horizontal = Horizontal::Sticks;
        } else if self.horizontal == Horizontal::Sticks {
            self.horizontal = Horizontal::Brake;
        }
        if s.throttle != 0.0 {
            self.vertical = Vertical::Throttle;
        } else if self.vertical == Vertical::Throttle {
            self.vertical = Vertical::Hold(est.height);
        }
        if s.yaw != 0.0 {
            self.yaw = Yaw::Stick;
        } else if self.yaw == Yaw::Stick {
            self.yaw = Yaw::Hold(est.heading);
        }
    }

    /// (horizontal velocity, climb rate, yaw rate) setpoints
    fn setpoints(&mut self, est: &Estimate, tick: u64, level: f64) -> (Vec3, f64, f64) {
        if let Some(plan) = self.plan {
            let r = plan.reference(tick, DT);
            if r.finished && self.arrived(&plan, est) {
                self.finish_move(&plan);
            } else {
                return self.track(&r, est);
            }
        }
        let side = self.horizontal_setpoint(est, level);
        (
            side,
            self.climb_setpoint(est, level),
            self.yaw_setpoint(est, level),
        )
    }

    fn track(&mut self, r: &MoveRef, est: &Estimate) -> (Vec3, f64, f64) {
        let here = Vec3::new(est.position.x, est.position.y, est.height);
        let err = r.position - here;
        let side = r.velocity.horizontal() + err.horizontal() * self.p.position_gain;
        self.v_sp = side;
        self.accel_ff = r.accel;
        let up = r.velocity.z + err.z * self.p.height_gain;
        let yaw_rate = r.heading_rate + self.p.heading_gain * wrap_angle(r.heading - est.heading);
        (side, up, yaw_rate)
    }

    fn arrived(&self, plan: &MovePlan, est: &Estimate) -> bool {
        let here = Vec3::new(est.position.x, est.position.y, est.height);
        (plan.target() - here).norm() < self.p.move_arrive_distance
            && est.velocity.norm() < self.p.move_arrive_speed
            && wrap_angle(plan.target_heading() - est.heading).abs() < self.p.move_arrive_angle
    }

    fn finish_move(&mut self, plan: &MovePlan) {
        let t = plan.target();
        self.horizontal = Horizontal::Hold(t.horizontal());
        self.vertical = Vertical::Hold(t.z);
        self.yaw = Yaw::Hold(plan.target_heading());
        self.plan = None;
    }

    fn horizontal_setpoint(&mut self, est: &Estimate, level: f64) -> Vec3 {
        let top = self.p.top_speed * level;
        let v = match self.horizontal {
            Horizontal::Hold(spot) => control::clamp_norm(
                (spot - est.position).horizontal() * self.p.position_gain,
                top,
            ),
            Horizontal::Sticks => {
                let s = self.sticks;
                let local = Vec3::new(s.pitch, -s.roll, 0.0) * (top / STICK_MAX);
                let heading = if self.headless {
                    self.frame.heading
                } else {
                    est.heading
                };
                let want = frames::heading_to_world(local, heading);
                ramp(self.v_sp, want, self.p.stick_accel * DT)
            }
            Horizontal::Brake => {
                let v = ramp(self.v_sp, Vec3::ZERO, self.p.brake_decel * DT);
                let slow = est.velocity.horizontal().norm() < self.p.hold_capture_speed;
                if v == Vec3::ZERO && slow {
                    self.horizontal = Horizontal::Hold(est.position.horizontal());
                }
                v
            }
        };
        self.v_sp = v;
        v
    }

    fn climb_setpoint(&mut self, est: &Estimate, level: f64) -> f64 {
        let top = self.p.top_climb_speed * level;
        if self.vertical == Vertical::Climb && est.height >= self.p.takeoff_height {
            self.vertical = Vertical::Hold(self.p.takeoff_height);
        }
        match self.vertical {
            Vertical::Climb => self.p.takeoff_climb_speed,
            Vertical::Hold(h) => (self.p.height_gain * (h - est.height)).clamp(-top, top),
            Vertical::Throttle => {
                self.p.throttle_stick_sign * self.sticks.throttle / STICK_MAX * top
            }
            Vertical::Descend => -self.p.land_speed,
        }
    }

    fn yaw_setpoint(&self, est: &Estimate, level: f64) -> f64 {
        let top = self.p.top_yaw_rate * level;
        match self.yaw {
            Yaw::Hold(h) => (self.p.heading_gain * wrap_angle(h - est.heading)).clamp(-top, top),
            Yaw::Stick => self.p.yaw_stick_sign * self.sticks.yaw / STICK_MAX * top,
        }
    }
}

/// move `from` toward `to` by at most `step` (vector length)
fn ramp(from: Vec3, to: Vec3, step: f64) -> Vec3 {
    let d = to - from;
    let n = d.norm();
    if n <= step { to } else { from + d * (step / n) }
}
