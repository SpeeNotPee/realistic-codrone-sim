//! sim-made sessions (synth.rs): what goes on the wire matches the routine
//! and the library's blocking calls, telemetry comes at the measured link's
//! pacing, truth and the records line up, and the session round trips.

use calibration::routine::Routine;
use calibration::session::{self, Session, Source};
use calibration::synth::{SynthOptions, synthesize};
use cde_protocol::Packet;
use cde_protocol::enums::{FlightEvent, ModeFlight};
use device_emulator::device::flight_command;
use sim_core::{Profile, Realism};
use std::path::Path;

/// a small routine: hover, a step, a move with truth, a turn, captures
fn routine() -> Routine {
    Routine::parse(
        r#"{
  "format": 1, "name": "synth test", "area_m": [3.0, 3.0],
  "phases": [
    {"id": "hover", "title": "h", "flight": true, "min_battery": 40, "segments": [
      {"id": "takeoff", "kind": "takeoff"},
      {"id": "speed", "kind": "speed", "level": 2},
      {"id": "hold", "kind": "hover", "duration_s": 2.0},
      {"id": "land", "kind": "land"}]},
    {"id": "step", "title": "s", "flight": true, "min_battery": 40, "segments": [
      {"id": "takeoff", "kind": "takeoff"},
      {"id": "speed", "kind": "speed", "level": 1},
      {"id": "pitch+50-500ms", "kind": "step", "axis": "pitch", "amount": 50, "duration_s": 0.5, "rest_s": 2.5},
      {"id": "land", "kind": "land"}]},
    {"id": "move", "title": "m", "flight": true, "min_battery": 40, "segments": [
      {"id": "takeoff", "kind": "takeoff"},
      {"id": "speed", "kind": "speed", "level": 2},
      {"id": "move", "kind": "move", "direction": "forward", "distance_cm": 100.0, "speed_m_s": 0.5, "rest_s": 1.0},
      {"id": "land", "kind": "land"},
      {"id": "truth", "kind": "truth", "move_segment": "move"}]},
    {"id": "turn", "title": "t", "flight": true, "min_battery": 40, "segments": [
      {"id": "takeoff", "kind": "takeoff"},
      {"id": "speed", "kind": "speed", "level": 2},
      {"id": "left-90", "kind": "turn", "degrees": 90.0, "rest_s": 1.0},
      {"id": "land", "kind": "land"}]},
    {"id": "colors", "title": "c", "flight": false, "segments": [
      {"id": "red", "kind": "capture", "capture": "color", "label": "pad_red_ring", "prompt": "p",
       "duration_s": 1.0, "params": {"surface": "pad_red_ring", "class": "red"}}]},
    {"id": "ranges", "title": "r", "flight": false, "segments": [
      {"id": "front_wall_50cm", "kind": "capture", "capture": "range", "label": "front_wall_50cm", "prompt": "p",
       "duration_s": 1.0, "params": {"sensor": "front", "target": "wall", "distance_cm": 50}},
      {"id": "bottom_floor_50cm", "kind": "capture", "capture": "range", "label": "bottom_floor_50cm", "prompt": "p",
       "duration_s": 1.0, "params": {"sensor": "bottom", "target": "floor", "distance_cm": 50}}]},
    {"id": "sticks", "title": "k", "flight": false, "segments": [
      {"id": "centre", "kind": "capture", "capture": "controller", "label": "sticks_centre", "prompt": "p",
       "duration_s": 1.0, "params": {"step": "centre"}},
      {"id": "travel", "kind": "capture", "capture": "controller", "label": "left_x_full", "prompt": "p",
       "duration_s": 2.0, "params": {"step": "travel", "axis": "left_x"}},
      {"id": "l1", "kind": "capture", "capture": "controller", "label": "button_l1", "prompt": "p",
       "duration_s": 3.0, "params": {"step": "buttons", "button": "L1"}}]}
  ]
}"#,
    )
    .unwrap()
}

fn opts(realism: Realism, phases: &[&str]) -> SynthOptions {
    SynthOptions {
        realism,
        seed: 11,
        phases: phases.iter().map(|p| p.to_string()).collect(),
        ..SynthOptions::default()
    }
}

fn synth(realism: Realism, phases: &[&str]) -> Session {
    synthesize(&Profile::cde_default(), &routine(), &opts(realism, phases)).unwrap()
}

/// commands in a time window, decoded
fn packets(s: &Session, from: f64, to: f64) -> Vec<(f64, Packet)> {
    s.commands
        .iter()
        .filter(|c| c.t >= from && c.t <= to)
        .map(|c| (c.t, c.packet().unwrap()))
        .collect()
}

fn controls(s: &Session, from: f64, to: f64) -> Vec<(f64, [i8; 4])> {
    packets(s, from, to)
        .into_iter()
        .filter_map(|(t, p)| match p {
            Packet::ControlQuad8(c) => Some((t, [c.roll, c.pitch, c.yaw, c.throttle])),
            _ => None,
        })
        .collect()
}

fn flight_states(s: &Session) -> Vec<(f64, u8)> {
    let st = s.table("State").unwrap();
    st.series("mode_flight")
        .unwrap()
        .into_iter()
        .map(|(t, v)| (t, v as u8))
        .collect()
}

#[test]
fn a_hover_phase_takes_off_hovers_and_lands_like_a_recorded_one() {
    let s = synth(Realism::Ideal, &["hover"]);
    assert_eq!(s.meta.source, Source::Sim);
    let sim = s.meta.sim.as_ref().unwrap();
    assert_eq!((sim.realism.as_str(), sim.seed), ("ideal", 11));
    let phase = s.phase("hover").unwrap();
    assert_eq!(phase.ended, "done");
    assert!(phase.battery_start.unwrap() > phase.battery_end.unwrap() - 1e-9);
    // the state goes TakeOff, Flight, Landing, Ready in that order
    let states = flight_states(&s);
    let first = |m: ModeFlight| states.iter().position(|(_, v)| *v == m.raw());
    let takeoff = first(ModeFlight::TakeOff).expect("TakeOff seen");
    let flight = first(ModeFlight::Flight).expect("Flight seen");
    let landing = first(ModeFlight::Landing).expect("Landing seen");
    assert!(takeoff < flight && flight < landing, "{states:?}");
    assert_eq!(states.last().unwrap().1, ModeFlight::Ready.raw());
    // segments in order, inside the phase, with events
    let ids: Vec<&str> = s.meta.segments.iter().map(|g| g.id.as_str()).collect();
    assert_eq!(
        ids,
        ["hover.takeoff", "hover.speed", "hover.hold", "hover.land"]
    );
    for g in &s.meta.segments {
        assert!(g.ok && g.t_start <= g.t_end, "{g:?}");
        assert!(g.t_start >= phase.t_start && g.t_end <= phase.t_end);
        for kind in ["segment_start", "segment_end"] {
            assert!(
                s.events.iter().any(|e| e.kind == kind && e.detail == g.id),
                "{kind} {}",
                g.id
            );
        }
    }
    for kind in ["go", "phase_start", "phase_end"] {
        assert!(s.events.iter().any(|e| e.kind == kind), "{kind}");
    }
    // the hold is 2 s of zero Control every 50 ms
    let hold = s.segment("hover.hold").unwrap();
    assert!((hold.t_end - hold.t_start - 2.0).abs() < 0.06, "{hold:?}");
    let c = controls(&s, hold.t_start, hold.t_end - 1e-9);
    assert!((39..=41).contains(&c.len()), "{}", c.len());
    assert!(c.iter().all(|(_, v)| *v == [0; 4]));
    for w in c.windows(2) {
        assert!((w[1].0 - w[0].0 - 0.05).abs() < 0.0065, "{w:?}");
    }
    assert_eq!(hold.params["duration_s"], serde_json::json!(2.0));
}

#[test]
fn takeoff_and_land_follow_the_library_calls() {
    let s = synth(Realism::Ideal, &["hover"]);
    let takeoff = s.segment("hover.takeoff").unwrap();
    // the library's packets (the poller's requests go in between)
    let p: Vec<_> = packets(&s, takeoff.t_start, takeoff.t_end)
        .into_iter()
        .filter(|(_, p)| !matches!(p, Packet::Request(_)))
        .collect();
    // reset_move_values: three zero Controls, then TakeOff
    let firsts: Vec<String> = p
        .iter()
        .take(4)
        .map(|(_, p)| p.name().to_string())
        .collect();
    assert_eq!(
        firsts,
        ["ControlQuad8", "ControlQuad8", "ControlQuad8", "Command"]
    );
    let Packet::Command(c) = &p[3].1 else {
        panic!()
    };
    assert_eq!(c.option, FlightEvent::TakeOff.raw());
    // the library returns 4 s after it saw TakeOff (which comes ~0.5 s in)
    let len = takeoff.t_end - takeoff.t_start;
    assert!((4.3..5.0).contains(&len), "takeoff call took {len}");
    let land = s.segment("hover.land").unwrap();
    let len = land.t_end - land.t_start;
    assert!((4.0..4.8).contains(&len), "land call took {len}");
    let landings = packets(&s, land.t_start, land.t_end)
        .into_iter()
        .filter(|(_, p)| matches!(p, Packet::Command(c) if c.option == FlightEvent::Landing.raw()))
        .count();
    assert!(landings >= 1);
}

#[test]
fn the_pc_never_sends_two_packets_closer_than_6_ms_and_every_command_maps() {
    let s = synth(Realism::Realistic, &["hover", "step"]);
    for w in s.commands.windows(2) {
        assert!(w[1].t - w[0].t >= 0.006 - 1e-9, "{:?} {:?}", w[0], w[1]);
    }
    for c in &s.commands {
        let p = c.packet().unwrap();
        assert_eq!(c.to, "Drone");
        match &p {
            Packet::Request(_) => {}
            other => assert!(
                matches!(flight_command(other), Some(Ok(_))),
                "{c:?} doesn't map to a firmware command"
            ),
        }
    }
}

#[test]
fn telemetry_comes_one_request_at_a_time_at_the_measured_round_trip() {
    let s = synth(Realism::Ideal, &["hover"]);
    for kind in [
        "State", "Position", "Attitude", "Motion", "Range", "Altitude", "RawFlow",
    ] {
        let t = s.table(kind).unwrap_or_else(|| panic!("no {kind}"));
        assert_eq!(t.columns, session::telemetry_columns(kind).unwrap());
        assert!(t.len() > 20, "{kind}: {}", t.len());
        for r in &t.rows {
            // ideal mode: every reply 6.5 ms after its request
            assert!((r[0] - r[1] - 0.0065).abs() < 2e-6, "{kind} {r:?}");
        }
    }
    // the request rate: a request about every 6.5-7 ms while nothing else is sent
    let reqs = s
        .commands
        .iter()
        .filter(|c| c.data_type == "Request")
        .count();
    let phase = s.phase("hover").unwrap();
    let rate = reqs as f64 / (phase.t_end - phase.t_start);
    assert!((80.0..160.0).contains(&rate), "{rate} requests/s");
}

#[test]
fn realistic_mode_loses_about_one_reply_in_eight() {
    let s = synth(Realism::Realistic, &["hover", "step", "move"]);
    let reqs = s
        .commands
        .iter()
        .filter(|c| c.data_type == "Request")
        .count();
    let replies: usize = s.telemetry.values().map(|t| t.len()).sum();
    let lost = 1.0 - replies as f64 / reqs as f64;
    assert!((0.09..0.16).contains(&lost), "lost {lost} of {reqs}");
    for t in s.telemetry.values() {
        for r in &t.rows {
            let rt = r[0] - r[1];
            assert!((0.006 - 1e-6..=0.007 + 1e-6).contains(&rt), "{rt}");
        }
    }
}

#[test]
fn a_step_is_twenty_controls_a_second_then_three_centres_then_rest() {
    let s = synth(Realism::Ideal, &["step"]);
    let g = s.segment("step.pitch+50-500ms").unwrap();
    assert!((g.t_end - g.t_start - 3.0).abs() < 0.06, "{g:?}");
    let c = controls(&s, g.t_start, g.t_end - 1e-9);
    let pulse: Vec<_> = c.iter().filter(|(_, v)| *v == [0, 50, 0, 0]).collect();
    assert_eq!(pulse.len(), 10);
    assert!((pulse[9].0 - pulse[0].0 - 0.45).abs() < 0.0065);
    // the first zeros: three, about 6 ms apart, right after the pulse
    let after: Vec<_> = c.iter().filter(|(t, _)| *t > pulse[9].0).collect();
    assert!(after.iter().all(|(_, v)| *v == [0; 4]));
    for w in after[..3].windows(2) {
        assert!((w[1].0 - w[0].0) < 0.0105, "{w:?}");
    }
    assert!((after[0].0 - g.t_start - 0.5).abs() < 0.0105);
    // then every 50 ms for the rest
    assert!((after.len() as i64 - 3 - 50).abs() <= 2, "{}", after.len());
    // and the drone really went forward and came to rest
    let truth = s.truth.as_ref().unwrap();
    let x = truth.series("x").unwrap();
    let at = |t: f64| x.iter().find(|(tt, _)| *tt >= t).unwrap().1;
    assert!(
        at(g.t_end) - at(g.t_start) > 0.1,
        "{} {}",
        at(g.t_start),
        at(g.t_end)
    );
}

#[test]
fn a_move_lands_near_its_target_and_gets_a_truth_record() {
    let s = synth(Realism::Ideal, &["move"]);
    let g = s.segment("move.move").unwrap();
    // move_forward(100, "cm", 0.5): Moving seen, then 1/0.5 + 1 s, then 1 s rest
    let len = g.t_end - g.t_start;
    assert!((4.0..4.6).contains(&len), "{len}");
    let positions: Vec<_> = packets(&s, g.t_start, g.t_end)
        .into_iter()
        .filter_map(|(_, p)| match p {
            Packet::ControlPosition(c) => Some(c),
            _ => None,
        })
        .collect();
    assert!(!positions.is_empty());
    assert_eq!(
        (
            positions[0].position_x,
            positions[0].position_y,
            positions[0].velocity
        ),
        (1.0, 0.0, 0.5)
    );
    assert_eq!(s.meta.truth.len(), 1);
    let tr = &s.meta.truth[0];
    assert_eq!(tr.segment, "move.move");
    assert_eq!(tr.commanded_cm, [100.0, 0.0, 0.0]);
    let m = tr.measured_cm.unwrap();
    assert!((m[0] - 100.0).abs() < 10.0 && m[1].abs() < 10.0, "{m:?}");
    let e = tr.estimated_cm.unwrap();
    assert!((e[0] - 100.0).abs() < 10.0, "{e:?}");
    assert!(
        s.events
            .iter()
            .any(|e| e.kind == "truth" && e.detail == "move.move")
    );
    // measured = true landing point + tape noise (1 cm default)
    let truth = s.truth.as_ref().unwrap();
    let last = truth.rows.last().unwrap();
    assert!((m[0] - last[1] * 100.0).abs() < 5.0, "{m:?} vs {last:?}");
}

#[test]
fn a_turn_left_turns_the_drone_left() {
    let s = synth(Realism::Ideal, &["turn"]);
    let g = s.segment("turn.left-90").unwrap();
    let truth = s.truth.as_ref().unwrap();
    let yaw = truth.series("yaw").unwrap();
    let at = |t: f64| yaw.iter().find(|(tt, _)| *tt >= t).unwrap().1;
    let turned = at(g.t_end) - at(g.t_start);
    assert!((turned - 90.0).abs() < 10.0, "turned {turned}");
    // the library's loop: Motion requests between yaw Controls
    let c = controls(&s, g.t_start, g.t_end);
    assert!(c.iter().any(|(_, v)| v[2] > 0));
}

#[test]
fn truth_is_sampled_at_100_hz_in_the_takeoff_frame() {
    let s = synth(Realism::Ideal, &["hover"]);
    let t = s.truth.as_ref().unwrap();
    assert_eq!(t.columns, session::TRUTH_COLUMNS);
    let ts = t.column("t").unwrap();
    for w in ts.windows(2) {
        assert!((w[1] - w[0] - 0.01).abs() < 2e-6, "{w:?}");
    }
    let z = t.column("z").unwrap();
    let peak = z.iter().cloned().fold(0.0, f64::max);
    assert!((0.6..1.0).contains(&peak), "peak height {peak}");
    let soc = t.column("soc").unwrap();
    assert!(soc[0] <= 1.0 && soc.last().unwrap() < &soc[0]);
    let v = t.column("battery_v").unwrap();
    assert!((3.0..4.4).contains(&v[0]));
}

#[test]
fn captures_record_what_the_emulator_would_report() {
    let s = synth(Realism::Ideal, &["colors", "ranges", "sticks"]);
    // no flying at all, so no truth.csv
    assert!(s.commands.iter().all(|c| c.data_type == "Request"));
    assert!(s.truth.is_none());
    assert_eq!(s.meta.captures.len(), 6);
    let red = &s.meta.captures[0];
    assert_eq!(
        (red.kind.as_str(), red.label.as_str()),
        ("color", "pad_red_ring")
    );
    assert_eq!(red.params["class"], serde_json::json!("red"));
    let cc = s.table("CardColor").unwrap();
    let rows: Vec<_> = cc
        .rows
        .iter()
        .filter(|r| r[0] >= red.t_start && r[0] <= red.t_end)
        .collect();
    assert!(rows.len() > 20, "{}", rows.len());
    let red_index = f64::from(cde_protocol::enums::CardColorIndex::Red.raw());
    let c0 = cc.col("color_0").unwrap();
    assert!(rows.iter().all(|r| r[c0] == red_index), "{rows:?}");
    // the front sensor reads the wall at 50 cm; the bottom reads 0 while Ready
    let range = s.table("Range").unwrap();
    let front = range.col("front").unwrap();
    let bottom = range.col("bottom").unwrap();
    let window = |label: &str| {
        let c = s.meta.captures.iter().find(|c| c.label == label).unwrap();
        range
            .rows
            .iter()
            .filter(|r| r[0] >= c.t_start && r[0] <= c.t_end)
            .cloned()
            .collect::<Vec<_>>()
    };
    let w = window("front_wall_50cm");
    assert!(!w.is_empty());
    assert!(w.iter().all(|r| (r[front] - 500.0).abs() <= 20.0), "{w:?}");
    let w = window("bottom_floor_50cm");
    assert!(w.iter().all(|r| r[bottom] == 0.0), "{w:?}");
    // controller: pushed joystick (no t_ask) and L1 taps
    let js = s.table("Joystick").unwrap();
    assert!(js.rows.iter().all(|r| r[1].is_nan()));
    let lx = js.column("left_x").unwrap();
    assert!(lx.contains(&100.0) && lx.contains(&-100.0));
    let b = s.table("Button").unwrap();
    let l1: Vec<_> = b
        .rows
        .iter()
        .filter(|r| r[2] == 1.0 && r[3] == 1.0)
        .collect();
    assert_eq!(l1.len(), 3, "three L1 Down events");
}

#[test]
fn the_same_seed_gives_the_same_session_and_another_seed_differs() {
    let a = synth(Realism::Realistic, &["step"]);
    let b = synth(Realism::Realistic, &["step"]);
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
    let mut o = opts(Realism::Realistic, &["step"]);
    o.seed = 12;
    let c = synthesize(&Profile::cde_default(), &routine(), &o).unwrap();
    assert_ne!(format!("{a:?}"), format!("{c:?}"));
}

#[test]
fn a_synthesized_session_round_trips_through_its_folder() {
    let s = synth(Realism::Realistic, &["hover", "move", "colors"]);
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("synth-roundtrip");
    let _ = std::fs::remove_dir_all(&dir);
    s.save(&dir).unwrap();
    let back = Session::load(&dir).unwrap();
    assert_eq!(format!("{s:?}"), format!("{back:?}"));
}

#[test]
fn empty_phases_mean_every_flight_phase_and_unknown_ones_are_refused() {
    let all = synthesize(
        &Profile::cde_default(),
        &routine(),
        &SynthOptions {
            realism: Realism::Ideal,
            ..SynthOptions::default()
        },
    )
    .unwrap();
    let ids: Vec<&str> = all.meta.phases.iter().map(|p| p.id.as_str()).collect();
    assert_eq!(ids, ["hover", "step", "move", "turn"]);
    let e = synthesize(
        &Profile::cde_default(),
        &routine(),
        &opts(Realism::Ideal, &["nope"]),
    )
    .unwrap_err();
    assert!(e.contains("nope"), "{e}");
}

#[test]
fn phases_follow_each_other_on_one_clock_with_the_battery_carried_over() {
    let s = synth(Realism::Ideal, &["hover", "step"]);
    let (a, b) = (&s.meta.phases[0], &s.meta.phases[1]);
    assert!(b.t_start > a.t_end);
    assert!(b.battery_start.unwrap() <= a.battery_end.unwrap() + 2.0);
    assert!(s.commands.windows(2).all(|w| w[0].t <= w[1].t));
    // the firmware version comes from the profile
    let fw = Profile::cde_default().identity.firmware_version;
    assert_eq!(s.meta.drone.firmware, Some(fw));
}

#[test]
fn hover_until_battery_stops_at_the_floor() {
    let r = Routine::parse(
        r#"{"format": 1, "name": "b", "area_m": [3.0, 3.0], "phases": [
        {"id": "battery", "title": "b", "flight": true, "min_battery": 40, "segments": [
          {"id": "takeoff", "kind": "takeoff"},
          {"id": "hold", "kind": "hover", "duration_s": 120.0, "until_battery": 35.0},
          {"id": "land", "kind": "land"}]}]}"#,
    )
    .unwrap();
    let s = synthesize(
        &Profile::cde_default(),
        &r,
        &SynthOptions {
            realism: Realism::Ideal,
            start_battery: 0.45,
            ..SynthOptions::default()
        },
    )
    .unwrap();
    let hold = s.segment("battery.hold").unwrap();
    assert!(hold.ok);
    assert!(hold.t_end - hold.t_start < 119.0, "{hold:?}");
    let st = s.table("State").unwrap();
    let bat = st.col("battery").unwrap();
    let at_end = st.rows.iter().rfind(|r| r[0] <= hold.t_end).unwrap()[bat];
    assert!(at_end <= 35.0, "{at_end}");
}

#[test]
fn bundled_phases_of_every_kind_synthesize() {
    let r = Routine::bundled();
    let s = synthesize(
        &Profile::cde_default(),
        &r,
        &SynthOptions {
            phases: ["capture-color", "steps-s3-pitch", "move-left-200", "turns"]
                .iter()
                .map(|p| p.to_string())
                .collect(),
            // ideal: the landing point checks the logic, not the drift
            realism: Realism::Ideal,
            ..SynthOptions::default()
        },
    )
    .unwrap();
    assert_eq!(s.meta.phases.len(), 4);
    assert!(
        s.meta.segments.iter().all(|g| g.ok),
        "{:?}",
        s.meta.segments
    );
    // the 200 cm move phase lands about 100 cm left of the mark
    let tr = &s.meta.truth[0];
    assert_eq!(tr.segment, "move-left-200.move");
    assert_eq!(tr.commanded_cm, [0.0, 100.0, 0.0]);
    let m = tr.measured_cm.unwrap();
    assert!((m[1] - 100.0).abs() < 10.0 && m[0].abs() < 10.0, "{m:?}");
    // the predicted 1 m limit held in the sim too (it overestimates)
    let truth = s.truth.as_ref().unwrap();
    for (x, y) in truth
        .column("x")
        .unwrap()
        .iter()
        .zip(truth.column("y").unwrap())
    {
        assert!(x.abs() < 1.2 && y.abs() < 1.2, "{x} {y}");
    }
}

/// the whole routine, timed: `cargo test --release -p calibration --test
/// synth -- --ignored --nocapture`
#[test]
#[ignore]
fn the_full_routine_synthesizes_in_a_few_seconds() {
    let r = Routine::bundled();
    let all: Vec<String> = r.phases.iter().map(|p| p.id.clone()).collect();
    let started = std::time::Instant::now();
    let s = synthesize(
        &Profile::cde_default(),
        &r,
        &SynthOptions {
            phases: all,
            ..SynthOptions::default()
        },
    )
    .unwrap();
    let took = started.elapsed().as_secs_f64();
    let flown = s.meta.phases.last().unwrap().t_end;
    let rows: usize = s.telemetry.values().map(|t| t.len()).sum();
    println!(
        "full routine: {} phases, {:.0} s of session in {took:.2} s ({:.0}x), {} commands, {rows} telemetry rows, {} truth rows",
        s.meta.phases.len(),
        flown,
        flown / took,
        s.commands.len(),
        s.truth.as_ref().unwrap().len()
    );
    assert!(s.meta.segments.iter().all(|g| g.ok));
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("synth-full");
    let _ = std::fs::remove_dir_all(&dir);
    s.save(&dir).unwrap();
    let size: u64 = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().metadata().unwrap().len())
        .sum();
    println!("saved {} MB to {}", size / 1_000_000, dir.display());
    assert!(took < 30.0, "{took} s");
}

/// sizes of single phases on disk, to pick the sample fixture:
/// `cargo test -p calibration --test synth phase_sizes -- --ignored --nocapture`
#[test]
#[ignore]
fn phase_sizes() {
    let r = Routine::bundled();
    for id in [
        "hover",
        "takeoff-land-1",
        "steps-s1-pitch",
        "steps-s2-roll",
        "move-forward-100-1",
        "move-forward-50",
        "turns",
        "capture-color",
        "capture-range-front",
        "capture-range-bottom",
        "capture-controller",
    ] {
        let s = synthesize(
            &Profile::cde_default(),
            &r,
            &SynthOptions {
                phases: vec![id.to_string()],
                ..SynthOptions::default()
            },
        )
        .unwrap();
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("size-{id}"));
        let _ = std::fs::remove_dir_all(&dir);
        s.save(&dir).unwrap();
        let mut files: Vec<(String, u64)> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| {
                let e = e.unwrap();
                (
                    e.file_name().into_string().unwrap(),
                    e.metadata().unwrap().len(),
                )
            })
            .collect();
        files.sort();
        let total: u64 = files.iter().map(|f| f.1).sum();
        println!(
            "{id}: {:.0} s, {} KB: {}",
            s.meta.phases[0].t_end - s.meta.phases[0].t_start,
            total / 1000,
            files
                .iter()
                .map(|(n, l)| format!("{n} {}", l / 1000))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
}

/// the committed sample sessions (tests/fixtures/sessions/, for other
/// tests): a flight and the captures, Realistic mode, seed 1. regenerate with
/// `CALIBRATION_WRITE_SAMPLES=1 cargo test -p calibration --test synth sample`
fn sample_sessions() -> Vec<(&'static str, Session)> {
    let profile = Profile::cde_default();
    let mut r = Routine::bundled();
    let flight = synthesize(
        &profile,
        &r,
        &SynthOptions {
            phases: vec!["takeoff-land-1".into()],
            created: "2026-12-15T09:00:00-06:00".into(),
            ..SynthOptions::default()
        },
    )
    .unwrap();
    // capture windows shortened so the folder stays small; labels and
    // params as in the routine
    for p in &mut r.phases {
        for g in &mut p.segments {
            if let calibration::routine::SegmentKind::Capture {
                capture,
                duration_s,
                ..
            } = &mut g.kind
            {
                *duration_s = match capture {
                    calibration::routine::CaptureKind::Controller => duration_s.min(3.0),
                    _ => 1.0,
                };
            }
        }
    }
    let captures = synthesize(
        &profile,
        &r,
        &SynthOptions {
            phases: [
                "capture-color",
                "capture-range-front",
                "capture-range-bottom",
                "capture-controller",
            ]
            .iter()
            .map(|p| p.to_string())
            .collect(),
            created: "2026-12-15T09:30:00-06:00".into(),
            ..SynthOptions::default()
        },
    )
    .unwrap();
    vec![("sim-takeoff-land", flight), ("sim-captures", captures)]
}

/// the folder's files and their bytes
fn files(dir: &Path) -> Vec<(String, Vec<u8>)> {
    let mut out: Vec<(String, Vec<u8>)> = std::fs::read_dir(dir)
        .unwrap()
        .map(|e| {
            let e = e.unwrap();
            (
                e.file_name().into_string().unwrap(),
                std::fs::read(e.path()).unwrap(),
            )
        })
        .collect();
    out.sort();
    out
}

#[test]
fn the_sample_sessions_load_and_save_back_byte_for_byte() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/sessions");
    if std::env::var_os("CALIBRATION_WRITE_SAMPLES").is_some() {
        for (name, s) in sample_sessions() {
            let dir = root.join(name);
            let _ = std::fs::remove_dir_all(&dir);
            s.save(&dir).unwrap();
        }
    }
    for (name, phases) in [
        ("sim-takeoff-land", vec!["takeoff-land-1"]),
        (
            "sim-captures",
            vec![
                "capture-color",
                "capture-range-front",
                "capture-range-bottom",
                "capture-controller",
            ],
        ),
    ] {
        let dir = root.join(name);
        let s = Session::load(&dir).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(s.meta.source, Source::Sim);
        let ids: Vec<&str> = s.meta.phases.iter().map(|p| p.id.as_str()).collect();
        assert_eq!(ids, phases, "{name}");
        let size: usize = files(&dir).iter().map(|f| f.1.len()).sum();
        assert!(size < 300_000, "{name}: {size} bytes");
        let again = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("resave-{name}"));
        let _ = std::fs::remove_dir_all(&again);
        s.save(&again).unwrap();
        assert!(files(&dir) == files(&again), "{name}: not byte for byte");
    }
}
