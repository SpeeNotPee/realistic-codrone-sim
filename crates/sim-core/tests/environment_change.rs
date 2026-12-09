//! runtime environment changes (the app's physics panel): the realism toggle
//! and air factors take effect on the next tick while the flight carries on

use sim_core::{Command, Environment, FlightState, Profile, Realism, Sim};

fn hovering(env: Environment) -> Sim {
    let mut sim = Sim::new(&Profile::cde_default(), env, 7);
    sim.apply(Command::TakeOff);
    sim.run_for(5.0);
    assert_eq!(sim.snapshot().flight_state, FlightState::Flight);
    sim
}

#[test]
fn switching_to_thin_air_mid_flight_keeps_flying_with_the_new_density() {
    let mut sim = hovering(Environment::ideal());
    let before = sim.snapshot();
    let thin = Environment::isa(2000.0);
    sim.set_environment(thin);
    assert_eq!(sim.environment(), thin);
    sim.step();
    let after = sim.snapshot();
    assert!(
        (after.air_density - thin.air_density()).abs() < 1e-9,
        "{} vs {}",
        after.air_density,
        thin.air_density()
    );
    assert!(after.air_density < before.air_density * 0.85);
    // nothing jumps: same tick count, position and charge carry on
    assert_eq!(after.tick, before.tick + 1);
    assert!((after.truth.position - before.truth.position).norm() < 0.01);
    assert!((after.battery.charge - before.battery.charge).abs() < 1e-4);
    sim.run_for(5.0);
    let s = sim.snapshot();
    assert_eq!(s.flight_state, FlightState::Flight);
    assert!(s.height > 0.5, "still hovering at {}", s.height);
}

#[test]
fn realism_toggle_switches_battery_sag_without_resetting_the_charge() {
    let mut sim = hovering(Environment::standard());
    sim.run_for(3.0);
    let loaded = sim.snapshot().battery;
    sim.set_environment(Environment::ideal());
    sim.step();
    let ideal = sim.snapshot().battery;
    assert!((ideal.charge - loaded.charge).abs() < 1e-4);
    // ideal has no sag: the terminal voltage jumps back up toward the ocv
    assert!(ideal.voltage > loaded.voltage, "{ideal:?} {loaded:?}");
    assert_eq!(sim.environment().realism, Realism::Ideal);
}
