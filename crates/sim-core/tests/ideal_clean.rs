//! Ideal mode stays clean (M4 acceptance) and a disabled group is neutral.
//!
//! - Ideal mode with EVERY M4 group enabled at an extreme value flies bit for
//!   bit like Ideal with the defaults: truth, estimate, sensors, battery,
//!   everything in the snapshot, over a scripted flight with takeoff, sticks,
//!   a position move, a flip, attitude mode, a landing, a second takeoff and
//!   an emergency stop. the hard limits stay (they are the same code either
//!   way). with the air factors (M3) at extremes as well, the flight is still
//!   the same; only the barometer and the drone temperature read the room
//! - Realistic with every M4 group disabled, whatever values the groups hold,
//!   flies bit for bit like Realistic with the groups at their defaults (a
//!   disabled group is neutral); so does every group enabled at its neutral
//!   values (no wind, a healthy drone and battery, a perfect radio...)
//!
//! "today's Realistic" from before M4 isn't pinned bit for bit here: the
//! sensor models change the Realistic estimate on purpose. the physics they
//! fly with is pinned by sanity.rs, m1_acceptance.rs and flight.rs instead.
//! this file covers the sensor side too; keep it passing when sensors change.

mod common;

use common::*;
use sim_core::clock::ticks;
use sim_core::environment::{
    BatteryHealth, Drafts, DroneCondition, Floor, FloorSurface, Lighting, MAX_SUN_PATCHES,
    RadioConditions, SensorBias, SunPatch, Vent, VentKind,
};
use sim_core::{Command, Environment, FlipDirection, PositionMove, Realism, Sim, Snapshot, Vec3};

fn vent(kind: VentKind, x: f64) -> Option<Vent> {
    Some(Vent {
        kind,
        position: Vec3::new(x, -0.5, 0.8),
        direction: Vec3::new(-1.0, 0.4, -0.1),
        speed: 8.0,
        radius: 0.4,
        reach: 12.0,
    })
}

/// every M4 group enabled with an extreme value (the air stays standard)
fn extreme(realism: Realism) -> Environment {
    Environment {
        realism,
        battery_temperature_c: Some(-10.0),
        battery_start_charge: 1.0,
        drafts: Drafts {
            enabled: true,
            wind: Vec3::new(2.0, -1.5, 0.3),
            gust_strength: 3.0,
            turbulence: 1.5,
            vents: [
                vent(VentKind::Vent, 1.0),
                vent(VentKind::Fan, 0.5),
                vent(VentKind::Doorway, 2.0),
                vent(VentKind::Fan, -1.0),
            ],
        },
        lighting: Lighting {
            enabled: true,
            illuminance_lux: 5.0,
            sun_patches: [Some(SunPatch {
                center: Vec3::new(0.2, 0.1, 0.0),
                radius: 2.0,
                illuminance_lux: 100_000.0,
            }); MAX_SUN_PATCHES],
        },
        floor: Floor {
            enabled: true,
            surface: FloorSurface::GlossyTile,
        },
        radio: RadioConditions {
            enabled: true,
            extra_latency_ms: 200.0,
            jitter_ms: 50.0,
            loss: 0.5,
            bursts_per_minute: 30.0,
            burst_length_ms: 1500.0,
        },
        battery_health: BatteryHealth {
            enabled: true,
            capacity_factor: 0.3,
            resistance_factor: 5.0,
        },
        condition: DroneCondition {
            enabled: true,
            motor_thrust_factor: [0.6, 1.0, 0.75, 0.9],
            vibration: 1.0,
            payload_kg: 0.005,
            com_offset: Vec3::new(0.004, -0.003, 0.002),
            trim_offset_deg: [3.0, -4.0],
            sensor_bias: SensorBias {
                gyro_dps: Vec3::new(2.0, -3.0, 5.0),
                accel_ms2: Vec3::new(0.5, -0.4, 0.3),
                range_m: 0.05,
                pressure_pa: 120.0,
                flow_scale: 0.2,
            },
        },
        ..Environment::standard()
    }
}

/// the air factors (M3) at extremes too: hot, humid, thin
fn extreme_air(e: Environment) -> Environment {
    Environment {
        air_temperature_c: 45.0,
        pressure_pa: 80_000.0,
        relative_humidity: 1.0,
        ..e
    }
}

/// the same groups, all switched off but still holding the extreme values
fn disabled(e: Environment) -> Environment {
    Environment {
        drafts: Drafts {
            enabled: false,
            ..e.drafts
        },
        lighting: Lighting {
            enabled: false,
            ..e.lighting
        },
        floor: Floor {
            enabled: false,
            ..e.floor
        },
        radio: RadioConditions {
            enabled: false,
            ..e.radio
        },
        battery_health: BatteryHealth {
            enabled: false,
            ..e.battery_health
        },
        condition: DroneCondition {
            enabled: false,
            ..e.condition
        },
        ..e
    }
}

/// every group enabled with its neutral values
fn enabled_neutral(e: Environment) -> Environment {
    Environment {
        drafts: Drafts {
            enabled: true,
            ..Drafts::default()
        },
        radio: RadioConditions {
            enabled: true,
            ..RadioConditions::default()
        },
        battery_health: BatteryHealth {
            enabled: true,
            ..BatteryHealth::default()
        },
        condition: DroneCondition {
            enabled: true,
            ..DroneCondition::default()
        },
        ..e
    }
}

/// a flight that touches most of the firmware, as (seconds, command)
fn script() -> Vec<(f64, Command)> {
    vec![
        (0.2, Command::TakeOff),
        (4.0, sticks(20.0, 60.0, -30.0, 25.0)),
        (5.5, sticks(0.0, 0.0, 0.0, 0.0)),
        (7.0, Command::SetSpeedLevel(3)),
        (
            7.5,
            Command::PositionMove(PositionMove {
                x: 0.6,
                y: -0.4,
                z: 0.3,
                speed: 1.0,
                heading_deg: 60.0,
                rotation_speed_deg: 90.0,
            }),
        ),
        (12.0, Command::Flip(FlipDirection::Left)),
        (
            15.0,
            Command::SetControlMode(sim_core::ControlMode::Attitude),
        ),
        (15.5, sticks(-40.0, 0.0, 0.0, -20.0)),
        (16.5, sticks(0.0, 0.0, 0.0, 0.0)),
        (
            17.0,
            Command::SetControlMode(sim_core::ControlMode::Position),
        ),
        (19.0, Command::Land),
        (23.0, Command::TakeOff),
        (28.0, Command::EmergencyStop),
    ]
}

/// fly the script and return a debug print of the snapshot every 10 ticks
/// (Debug tells -0.0 from 0.0) plus the final sim
fn fly(e: Environment) -> (Vec<String>, Sim) {
    fly_seen(e, |s| format!("{s:?}"))
}

/// the same, printing each snapshot through `view`
fn fly_seen(e: Environment, view: impl Fn(Snapshot) -> String) -> (Vec<String>, Sim) {
    let mut sim = Sim::new(&profile(), e, 77);
    let mut prints = Vec::new();
    let end = ticks(31.0);
    let mut cmds = script().into_iter().peekable();
    while sim.tick() < end {
        while let Some((_, c)) = cmds.next_if(|(t, _)| ticks(*t) <= sim.tick()) {
            sim.apply(c);
        }
        sim.step();
        if sim.tick().is_multiple_of(10) {
            prints.push(view(sim.snapshot()));
        }
    }
    (prints, sim)
}

fn assert_same_flight(a: (Vec<String>, Sim), b: (Vec<String>, Sim), what: &str) {
    assert_eq!(a.0.len(), b.0.len());
    for (i, (x, y)) in a.0.iter().zip(&b.0).enumerate() {
        assert!(
            x == y,
            "{what}: differs at tick {}:\n{x}\n{y}",
            (i + 1) * 10
        );
    }
    assert_eq!(a.1.input_log(), b.1.input_log());
}

#[test]
fn ideal_mode_with_every_m4_factor_at_an_extreme_flies_bit_for_bit_like_ideal() {
    let clean = fly(Environment::ideal());
    // the flight really went somewhere, so the comparison means something
    let s = clean.1.snapshot();
    assert!(clean.0.len() > 3000 && s.counts.takeoffs == 2 && s.counts.landings == 1);
    assert_same_flight(fly(extreme(Realism::Ideal)), clean, "ideal extreme");
}

#[test]
fn ideal_mode_in_extreme_air_flies_the_same_and_only_the_baro_reads_the_room() {
    // Ideal flies in standard air. the barometer and the drone's temperature
    // still report the room (as before M4: a real reading, not an effect on
    // the flight), so those two are left out of the comparison
    let room_blind = |mut s: Snapshot| {
        s.sensors.pressure_pa = 0.0;
        s.sensors.drone_temperature_c = 0.0;
        format!("{s:?}")
    };
    let clean = fly_seen(Environment::ideal(), room_blind);
    let hot = fly_seen(extreme_air(extreme(Realism::Ideal)), room_blind);
    assert_same_flight(hot, clean, "ideal, extreme air");
}

#[test]
fn ideal_mode_reports_still_air_and_the_healthy_drone() {
    let (_, sim) = fly(extreme(Realism::Ideal));
    let s = sim.snapshot();
    assert_eq!(s.wind, Vec3::ZERO);
    assert_eq!(s.air_density, sim_core::environment::standard_air_density());
    assert!(sim_core::effects::all(&profile(), &sim.environment()).is_empty());
}

#[test]
fn realistic_with_every_group_disabled_is_realistic_with_the_defaults() {
    let base = Environment::standard();
    let reference = fly(base);
    // groups hold extreme values but are switched off; the air stays standard
    let off = Environment {
        air_temperature_c: base.air_temperature_c,
        pressure_pa: base.pressure_pa,
        relative_humidity: base.relative_humidity,
        battery_temperature_c: base.battery_temperature_c,
        ..disabled(extreme(Realism::Realistic))
    };
    assert_same_flight(fly(off), reference, "realistic, groups off");
}

#[test]
fn realistic_with_every_group_enabled_but_neutral_is_realistic_with_the_defaults() {
    let base = Environment::standard();
    let reference = fly(base);
    assert_same_flight(
        fly(enabled_neutral(base)),
        reference,
        "realistic, groups on at neutral values",
    );
}

#[test]
fn realistic_with_the_extremes_really_does_differ() {
    // guards the tests above against a broken comparison
    let a = fly(Environment::standard());
    let b = fly(extreme(Realism::Realistic));
    assert_ne!(a.0, b.0);
    assert_ne!(b.1.snapshot().wind, Vec3::ZERO);
}
