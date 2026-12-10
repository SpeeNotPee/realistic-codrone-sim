//! drone telemetry replies built from a sim-core snapshot, in the exact
//! layouts and units of docs/protocol.md. only enum values the library knows
//! ever go out (an unknown one kills its receive thread).
//!
//! sensor values come from `Snapshot::sensors` (sim-core sensors: noise,
//! drift and limits per realism mode); units on the wire:
//! angles deg, rates deg/s, accel m/s2 x10, position m in the frame zeroed at
//! takeoff, range mm (9999 = timed out, bottom 0 while landed), pressure Pa.

use cde_protocol::enums::{
    Headless, ModeControlFlight, ModeFlight, ModeMovement, ModeSystem, ModeUpdate,
    SensorOrientation, error_sensor,
};
use cde_protocol::packets::{
    Altitude, Attitude, Bias, Count, Error, Information, Motion, Position, Range, RawFlow,
    RawMotion, State, Trim, Version,
};
use sim_core::environment::{STANDARD_GRAVITY, pressure_altitude};
use sim_core::firmware::{FlightState, MovementState};
use sim_core::frames::{self, ACCEL_TELEMETRY_SCALE};
use sim_core::math::Vec3;
use sim_core::profile::{Identity, SensorParams};
use sim_core::{ControlMode, Snapshot};
use std::time::Duration;

const MM_PER_M: f64 = 1000.0;
const MS_PER_S: f64 = 1000.0;
const PERCENT_MAX: f64 = 100.0;

pub fn mode_flight(s: FlightState) -> ModeFlight {
    match s {
        FlightState::Ready => ModeFlight::Ready,
        FlightState::Start => ModeFlight::Start,
        FlightState::TakeOff => ModeFlight::TakeOff,
        FlightState::Flight => ModeFlight::Flight,
        FlightState::Landing => ModeFlight::Landing,
        FlightState::Flip => ModeFlight::Flip,
        FlightState::Reverse => ModeFlight::Reverse,
        FlightState::Stop => ModeFlight::Stop,
        FlightState::Accident => ModeFlight::Accident,
        FlightState::Error => ModeFlight::Error,
    }
}

pub fn mode_movement(s: MovementState) -> ModeMovement {
    match s {
        MovementState::Ready => ModeMovement::Ready,
        MovementState::Hovering => ModeMovement::Hovering,
        MovementState::Moving => ModeMovement::Moving,
        MovementState::ReturnHome => ModeMovement::ReturnHome,
    }
}

pub fn mode_control(m: ControlMode) -> ModeControlFlight {
    match m {
        ControlMode::Attitude => ModeControlFlight::Attitude,
        ControlMode::Position => ModeControlFlight::Position,
        ControlMode::Manual => ModeControlFlight::Manual,
        ControlMode::Rate => ModeControlFlight::Rate,
        ControlMode::Function => ModeControlFlight::Function,
        ControlMode::BirdWing => ModeControlFlight::BirdWing,
        ControlMode::FixedWing => ModeControlFlight::FixedWing,
    }
}

/// the ModeControlFlight byte from a Command, None for values not in the enum
pub fn control_mode_from(raw: u8) -> Option<ControlMode> {
    Some(match ModeControlFlight::from_raw(raw)? {
        ModeControlFlight::Attitude => ControlMode::Attitude,
        ModeControlFlight::Position => ControlMode::Position,
        ModeControlFlight::Manual => ControlMode::Manual,
        ModeControlFlight::Rate => ControlMode::Rate,
        ModeControlFlight::Function => ControlMode::Function,
        ModeControlFlight::BirdWing => ControlMode::BirdWing,
        ModeControlFlight::FixedWing => ControlMode::FixedWing,
        ModeControlFlight::None | ModeControlFlight::EndOfType => return None,
    })
}

/// a float into an i16 field, rounded and clamped
fn i16_of(v: f64) -> i16 {
    if v.is_finite() {
        v.round().clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16
    } else {
        0
    }
}

fn deg(rad: f64) -> i16 {
    i16_of(rad.to_degrees())
}

/// the drone rests on the floor with its motors off (sensors underneath swap
/// to colour, the bottom range reads 0)
pub fn landed(s: &Snapshot) -> bool {
    s.flight_state == FlightState::Ready
}

pub fn state(s: &Snapshot) -> State {
    let upside_down = s.truth.attitude.rotate(Vec3::Z).z < 0.0;
    let orientation = if upside_down {
        SensorOrientation::Reversed
    } else {
        SensorOrientation::Normal
    };
    let headless = if s.headless {
        Headless::Headless
    } else {
        Headless::Normal
    };
    State {
        mode_system: ModeSystem::Running.raw(),
        mode_flight: mode_flight(s.flight_state).raw(),
        mode_control_flight: mode_control(s.control_mode).raw(),
        mode_movement: mode_movement(s.movement_state).raw(),
        headless: headless.raw(),
        control_speed: s.speed_level.clamp(1, 3),
        sensor_orientation: orientation.raw(),
        battery: s.battery.percent.round().clamp(0.0, PERCENT_MAX) as u8,
    }
}

/// (roll, pitch, yaw) in deg with yaw in the telemetry frame
fn angles(s: &Snapshot) -> (i16, i16, i16) {
    let (roll, pitch, _) = frames::euler(s.estimate.attitude);
    (deg(roll), deg(pitch), deg(s.telemetry_yaw()))
}

pub fn attitude(s: &Snapshot) -> Attitude {
    let (roll, pitch, yaw) = angles(s);
    Attitude { roll, pitch, yaw }
}

pub fn position(s: &Snapshot) -> Position {
    let p = s.telemetry_position();
    Position {
        x: p.x as f32,
        y: p.y as f32,
        z: p.z as f32,
    }
}

pub fn motion(s: &Snapshot) -> Motion {
    let a = s.sensors.accel * ACCEL_TELEMETRY_SCALE;
    let w = s.sensors.gyro;
    let (roll, pitch, yaw) = angles(s);
    Motion {
        accel_x: i16_of(a.x),
        accel_y: i16_of(a.y),
        accel_z: i16_of(a.z),
        gyro_roll: deg(w.x),
        gyro_pitch: deg(w.y),
        gyro_yaw: deg(w.z),
        angle_roll: roll,
        angle_pitch: pitch,
        angle_yaw: yaw,
    }
}

pub fn raw_motion(s: &Snapshot, p: &SensorParams) -> RawMotion {
    let a = s.sensors.accel * (p.imu_accel_counts_per_g / STANDARD_GRAVITY);
    let w = s.sensors.gyro;
    let g = |r: f64| i16_of(r.to_degrees() * p.imu_gyro_counts_per_dps);
    RawMotion {
        accel_x: i16_of(a.x),
        accel_y: i16_of(a.y),
        accel_z: i16_of(a.z),
        gyro_roll: g(w.x),
        gyro_pitch: g(w.y),
        gyro_yaw: g(w.z),
    }
}

/// optical flow: the body frame horizontal velocity, m/s (assumed meaning;
/// the library calls these get_flow_velocity_x/y)
pub fn raw_flow(s: &Snapshot) -> RawFlow {
    let v = s.sensors.flow_velocity;
    RawFlow {
        x: v.x as f32,
        y: v.y as f32,
    }
}

/// a range sensor reading in mm: the timeout value past range_max, never
/// below range_min_reading
fn range_mm(distance: Option<f64>, p: &SensorParams) -> i16 {
    match distance {
        Some(d) if d <= p.range_max => i16_of((d * MM_PER_M).max(p.range_min_reading)),
        _ => i16_of(p.range_timeout_reading),
    }
}

/// bottom range in mm: exactly 0 while landed
pub fn bottom_mm(s: &Snapshot, p: &SensorParams) -> i16 {
    if landed(s) || s.sensors.bottom_range_m == Some(0.0) {
        0
    } else {
        range_mm(s.sensors.bottom_range_m, p)
    }
}

/// front range in mm (on the ground the cone sees the floor 10-25 cm ahead,
/// as on the real drone)
pub fn front_mm(s: &Snapshot, p: &SensorParams) -> i16 {
    range_mm(s.sensors.front_range_m, p)
}

/// the library reads front and bottom only; the others stay 0 (the EDU has
/// no such sensors)
pub fn range(s: &Snapshot, p: &SensorParams) -> Range {
    Range {
        front: front_mm(s, p),
        bottom: bottom_mm(s, p),
        ..Range::default()
    }
}

/// the drone's own temperature and the barometer (sim-core sensors), the
/// altitude is the barometric elevation of that pressure
pub fn altitude(s: &Snapshot, p: &SensorParams) -> Altitude {
    let pressure = s.sensors.pressure_pa;
    Altitude {
        temperature: s.sensors.drone_temperature_c as f32,
        pressure: pressure as f32,
        altitude: pressure_altitude(pressure) as f32,
        range_height: (f64::from(bottom_mm(s, p)) / MM_PER_M) as f32,
    }
}

pub fn trim(s: &Snapshot) -> Trim {
    Trim {
        roll: s.trim.roll,
        pitch: s.trim.pitch,
        yaw: s.trim.yaw,
        throttle: s.trim.throttle,
    }
}

pub fn count(s: &Snapshot, uptime: Duration) -> Count {
    let c = s.counts;
    let u16_of = |v: u32| u16::try_from(v).unwrap_or(u16::MAX);
    Count {
        time_system: u32::try_from(uptime.as_secs()).unwrap_or(u32::MAX),
        time_flight: c.flight_time.max(0.0) as u32,
        count_take_off: u16_of(c.takeoffs),
        count_landing: u16_of(c.landings),
        count_accident: u16_of(c.accidents),
    }
}

/// only Motion_Calibrating is emulated; the state flags stay clear
pub fn error(s: &Snapshot, uptime: Duration) -> Error {
    let sensor = if s.gyro_calibrating {
        error_sensor::MOTION_CALIBRATING
    } else {
        0
    };
    Error {
        system_time: millis(uptime),
        error_flags_for_sensor: sensor,
        error_flags_for_state: 0,
    }
}

/// gyro and accel biases after calibration: zero for ideal sensors
pub fn bias() -> Bias {
    Bias::default()
}

pub fn millis(t: Duration) -> u64 {
    (t.as_secs_f64() * MS_PER_S) as u64
}

/// an Information reply for a model number (a cde_protocol model_number value)
pub fn information(model_number: u32, id: &Identity) -> Information {
    let [major, minor, build] = id.firmware_version;
    let [year, month, day] = id.firmware_date;
    Information {
        mode_update: ModeUpdate::RunApplication.raw(),
        model_number,
        version: Version {
            build,
            minor: minor.min(u16::from(u8::MAX)) as u8,
            major: major.min(u16::from(u8::MAX)) as u8,
        },
        year,
        month: month.min(u16::from(u8::MAX)) as u8,
        day: day.min(u16::from(u8::MAX)) as u8,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cde_protocol::enums::model_number;
    use cde_protocol::wire::Payload;
    use sim_core::{Command, Environment, Profile, Sim};

    fn landed_snapshot() -> Snapshot {
        let mut sim = Sim::new(&Profile::cde_default(), Environment::ideal(), 1);
        sim.run_for(0.1);
        sim.snapshot()
    }

    fn hovering() -> Snapshot {
        let mut sim = Sim::new(&Profile::cde_default(), Environment::ideal(), 1);
        sim.apply(Command::TakeOff);
        sim.run_for(6.0);
        sim.snapshot()
    }

    #[test]
    fn state_on_the_ground_reads_ready_and_full() {
        let s = state(&landed_snapshot());
        assert_eq!(s.mode_system, 0x12);
        assert_eq!(s.mode_flight, 0x10);
        assert_eq!(s.mode_control_flight, 0x11);
        assert_eq!(s.mode_movement, 0x01);
        assert_eq!(s.headless, 0x02);
        assert_eq!(s.control_speed, 2);
        assert_eq!(s.sensor_orientation, 0x01);
        assert_eq!(s.battery, 100);
        assert_eq!(s.encode().len(), 8);
    }

    #[test]
    fn hover_telemetry_has_the_documented_units() {
        let snap = hovering();
        let p = Profile::cde_default();
        let st = state(&snap);
        assert_eq!((st.mode_flight, st.mode_movement), (0x13, 0x02));
        let m = motion(&snap);
        assert!((m.accel_z - 98).abs() <= 1, "accel z {}", m.accel_z);
        assert_eq!((m.angle_roll, m.angle_pitch, m.angle_yaw), (0, 0, 0));
        let pos = position(&snap);
        assert!(pos.x.abs() < 0.01 && pos.y.abs() < 0.01);
        assert!((pos.z - 0.75).abs() < 0.05, "z {}", pos.z);
        let r = range(&snap, &p.sensors);
        assert_eq!(r.front, 9999);
        assert!((r.bottom - 750).abs() < 50, "bottom {}", r.bottom);
        let a = altitude(&snap, &p.sensors);
        assert_eq!(a.temperature, 15.0);
        assert!(
            (101_325.0 - a.pressure - 9.0).abs() < 1.0,
            "p {}",
            a.pressure
        );
        assert!((a.altitude - 0.75).abs() < 0.05, "alt {}", a.altitude);
        assert!((a.range_height - 0.75).abs() < 0.05);
        assert_eq!(a.encode().len(), 16);
    }

    #[test]
    fn landed_range_reads_zero_below_and_the_floor_ahead() {
        let p = Profile::cde_default();
        let snap = landed_snapshot();
        let r = range(&snap, &p.sensors);
        assert_eq!(r.bottom, 0);
        // the real drone reads 10-25 cm ahead on the ground (hardware-notes.md):
        // the range cone's lower edge meets the floor
        assert!((100..=250).contains(&r.front), "front {}", r.front);
        assert_eq!(r.encode().len(), 12);
        let mut close = snap;
        close.sensors.front_range_m = Some(0.0004);
        assert_eq!(range(&close, &p.sensors).front, 9, "never exactly 0");
        close.sensors.front_range_m = Some(1.2);
        assert_eq!(range(&close, &p.sensors).front, 1200);
        close.sensors.front_range_m = Some(1.6);
        assert_eq!(
            range(&close, &p.sensors).front,
            9999,
            "past 1.5 m it times out"
        );
        close.sensors.front_range_m = None;
        assert_eq!(range(&close, &p.sensors).front, 9999);
    }

    #[test]
    fn calibration_shows_in_the_error_flags() {
        let mut snap = landed_snapshot();
        assert_eq!(
            error(&snap, Duration::from_secs(2)).error_flags_for_sensor,
            0
        );
        snap.gyro_calibrating = true;
        let e = error(&snap, Duration::from_millis(2500));
        assert_eq!(e.error_flags_for_sensor, 0x8);
        assert_eq!(e.system_time, 2500);
        assert_eq!(e.encode().len(), 16);
    }

    #[test]
    fn information_matches_the_measured_controller_reply() {
        let id = Profile::cde_default().identity;
        let info = information(model_number::DRONE_4_CONTROLLER_P3, &id);
        // captured from the team's controller: 06 03 20 04 00 01 00 02 19 e9 07 02 15
        assert_eq!(
            info.encode(),
            vec![
                0x06, 0x03, 0x20, 0x04, 0x00, 0x01, 0x00, 0x02, 0x19, 0xe9, 0x07, 0x02, 0x15
            ]
        );
    }

    #[test]
    fn every_reply_has_the_library_size() {
        let snap = hovering();
        let p = Profile::cde_default();
        let up = Duration::from_secs(3);
        let sizes = [
            (state(&snap).encode().len(), 8),
            (attitude(&snap).encode().len(), 6),
            (position(&snap).encode().len(), 12),
            (altitude(&snap, &p.sensors).encode().len(), 16),
            (motion(&snap).encode().len(), 18),
            (raw_motion(&snap, &p.sensors).encode().len(), 12),
            (raw_flow(&snap).encode().len(), 8),
            (range(&snap, &p.sensors).encode().len(), 12),
            (trim(&snap).encode().len(), 8),
            (count(&snap, up).encode().len(), 14),
            (error(&snap, up).encode().len(), 16),
            (bias().encode().len(), 12),
        ];
        for (got, want) in sizes {
            assert_eq!(got, want);
        }
    }

    #[test]
    fn only_named_control_modes_are_accepted() {
        assert_eq!(control_mode_from(0x10), Some(ControlMode::Attitude));
        assert_eq!(control_mode_from(0x11), Some(ControlMode::Position));
        assert_eq!(control_mode_from(0x13), Some(ControlMode::Rate));
        assert_eq!(control_mode_from(0x00), None);
        assert_eq!(control_mode_from(0x99), None);
    }
}
