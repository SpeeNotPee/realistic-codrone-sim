//! trace: takeoff -> hover 5 s -> a 1 m forward position move -> land, written
//! as csv (100 rows per second) for eyeballing in a spreadsheet or pandas.
//!
//!   cargo run -p sim-core --example trace              # csv to stdout
//!   cargo run -p sim-core --example trace -- out.csv   # csv to a file

use sim_core::clock::{DT, ticks};
use sim_core::frames::euler;
use sim_core::{
    Command, Environment, FlightState, MovementState, PositionMove, Profile, Sim, Snapshot,
};
use std::io::{BufWriter, Write};

/// write every this many ticks (10 ms)
const EVERY: u64 = 10;
/// give up on a phase after this long
const PHASE_LIMIT_S: f64 = 15.0;

const HEADER: &str = "t_s,x_m,y_m,z_m,height_m,vx_m_s,vy_m_s,vz_m_s,roll_deg,pitch_deg,yaw_deg,\
flight_state,movement_state,battery_v,battery_pct,battery_a,\
motor0_rad_s,motor1_rad_s,motor2_rad_s,motor3_rad_s";

fn row(s: &Snapshot) -> String {
    let (roll, pitch, yaw) = euler(s.truth.attitude);
    let p = s.truth.position;
    let v = s.truth.velocity;
    let m = s.motor_speeds;
    format!(
        "{:.3},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:?},{:?},{:.3},{:.1},{:.3},{:.1},{:.1},{:.1},{:.1}",
        s.time,
        p.x,
        p.y,
        p.z,
        s.height,
        v.x,
        v.y,
        v.z,
        roll.to_degrees(),
        pitch.to_degrees(),
        yaw.to_degrees(),
        s.flight_state,
        s.movement_state,
        s.battery.voltage,
        s.battery.percent,
        s.battery.current,
        m[0],
        m[1],
        m[2],
        m[3]
    )
}

/// steps the sim and writes rows
struct Tracer<W: Write> {
    sim: Sim,
    out: W,
}

impl<W: Write> Tracer<W> {
    fn step(&mut self) -> std::io::Result<()> {
        self.sim.step();
        if self.sim.tick().is_multiple_of(EVERY) {
            writeln!(self.out, "{}", row(&self.sim.snapshot()))?;
        }
        Ok(())
    }

    fn run_for(&mut self, seconds: f64) -> std::io::Result<()> {
        for _ in 0..ticks(seconds) {
            self.step()?;
        }
        Ok(())
    }

    fn run_until(&mut self, done: impl Fn(&Snapshot) -> bool) -> std::io::Result<()> {
        let limit = self.sim.tick() + ticks(PHASE_LIMIT_S);
        while !done(&self.sim.snapshot()) && self.sim.tick() < limit {
            self.step()?;
        }
        Ok(())
    }
}

fn main() -> std::io::Result<()> {
    let out: Box<dyn Write> = match std::env::args().nth(1) {
        Some(path) => Box::new(std::fs::File::create(path)?),
        None => Box::new(std::io::stdout().lock()),
    };
    let profile = Profile::cde_default();
    let mut t = Tracer {
        sim: Sim::new(&profile, Environment::standard(), 1),
        out: BufWriter::new(out),
    };
    writeln!(t.out, "{HEADER}")?;
    t.run_for(0.2)?;
    t.sim.apply(Command::TakeOff);
    t.run_until(|s| s.flight_state == FlightState::Flight)?;
    t.run_for(5.0)?;
    t.sim.apply(Command::PositionMove(PositionMove {
        x: 1.0,
        speed: 0.5,
        rotation_speed_deg: 90.0,
        ..PositionMove::default()
    }));
    t.step()?;
    t.run_until(|s| s.movement_state == MovementState::Hovering)?;
    t.run_for(1.0)?;
    t.sim.apply(Command::Land);
    t.step()?;
    t.run_until(|s| s.flight_state == FlightState::Ready)?;
    t.run_for(1.0)?;
    t.out.flush()?;
    eprintln!(
        "trace: {:.1} s simulated at {} Hz, a row every {} ms",
        t.sim.snapshot().time,
        (1.0 / DT).round(),
        EVERY
    );
    Ok(())
}
