//! the firmware model: what the real drone's flight controller does with
//! commands, in Position mode (the default, and the mode codrone_edu selects).
//!
//! flight states (ModeFlight): Ready -> TakeOff -> Flight -> Landing -> Ready,
//! plus Stop after a motor cut. timings come from the profile (measured on our
//! drone, hardware-notes.md):
//! - takeoff: stays Ready for takeoff_arm_delay (motors idling), then TakeOff
//!   for takeoff_time while it climbs to takeoff_height, then Flight
//! - land: Landing at once, descend at land_speed, motors off at touchdown,
//!   Ready land_time after the command
//! - stop / emergency stop: motors off at once from any state, Stop while it
//!   falls, Ready once it rests on the floor
//! - Start, Flip, Reverse, Accident, Error exist but nothing enters them yet
//!   (flips, reverse and return home give a NotEmulated notice)
//!
//! movement states (ModeMovement): Ready on the ground and during takeoff and
//! landing, Moving during a position move, Hovering otherwise in Flight
//! (assumed: what the real drone reports while flown on sticks is unknown).
//!
//! in Flight, sticks command velocities and the yaw rate; centred sticks brake
//! and then hold position, height and heading. the firmware only reads the
//! `Estimate`, never the true state.

mod control;
mod moves;

pub use control::{AttitudeCmd, NominalModel};
pub use moves::{MovePlan, MoveRef, Trapezoid};

use crate::clock::{DT, ticks};
use crate::command::{Command, Notice, PositionMove, STICK_MAX, Sticks};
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
    /// not emulated yet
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
        }
    }

    pub fn flight_state(&self) -> FlightState {
        self.flight
    }

    pub fn movement_state(&self) -> MovementState {
        match (self.flight, self.plan) {
            (FlightState::Flight, Some(_)) => MovementState::Moving,
            (FlightState::Flight, None) => MovementState::Hovering,
            _ => MovementState::Ready,
        }
    }

    pub fn speed_level(&self) -> u8 {
        self.speed_level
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
            Command::Flip(_) => notices.push(Notice::NotEmulated("flip")),
            Command::Reverse => notices.push(Notice::NotEmulated("reverse")),
            Command::ReturnHome => notices.push(Notice::NotEmulated("return home")),
        }
    }

    /// one control step: advance the state machine, return the motor duties
    pub fn update(&mut self, est: &Estimate, tick: u64) -> [f64; 4] {
        self.advance(est, tick);
        match self.flight {
            FlightState::TakeOff | FlightState::Flight => self.fly(est, tick),
            FlightState::Landing if !self.touched_down => self.fly(est, tick),
            FlightState::Ready if self.arming.is_some() => [self.idle_duty; 4],
            _ => [0.0; 4],
        }
    }

    fn on_takeoff(&mut self, tick: u64, notices: &mut Vec<Notice>) {
        if self.flight != FlightState::Ready {
            notices.push(self.ignored("takeoff"));
        } else if self.arming.is_none() {
            // the library resends TakeOff until it sees TakeOff; repeats change nothing
            self.arming = Some(tick);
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

    fn ignored(&self, command: &'static str) -> Notice {
        Notice::Ignored {
            command,
            state: self.flight,
        }
    }

    /// stop and emergency stop: motors off now, whatever the state
    fn cut_motors(&mut self, tick: u64) {
        self.arming = None;
        self.plan = None;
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
            FlightState::Landing => self.advance_landing(est, tick),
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
            self.set_state(FlightState::Ready, tick);
        }
    }

    fn resting(&self, est: &Estimate) -> bool {
        est.height <= self.p.ground_detect_height && est.velocity.norm() < self.p.rest_speed
    }

    fn start_takeoff(&mut self, est: &Estimate, tick: u64) {
        self.arming = None;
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
        self.accel_ff = Vec3::ZERO;
        let (v_side, v_up, yaw_rate) = self.setpoints(est, tick, level);
        let v_sp = Vec3::new(v_side.x, v_side.y, v_up);
        let accel = self.velocity_loop.update(&self.p, v_sp, est, DT) + self.accel_ff;
        let cmd =
            control::accel_to_attitude(&self.model, accel, yaw_rate, self.p.max_tilt * level, est);
        let rate_sp = control::attitude_to_rates(&self.p, &cmd, est.attitude);
        let torque = control::rates_to_torque(&self.p, &self.model, rate_sp, est.body_rates);
        let max_motor = self.model.max_motor_thrust(est.battery_voltage);
        let thrusts = control::mix(&self.model, cmd.thrust, torque, max_motor);
        control::duties(&self.model, thrusts, est.battery_voltage)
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
                let want = frames::heading_to_world(local, est.heading);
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
