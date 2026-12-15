//! the session folder format (docs/log-format.md): csv column lists, number
//! formats, the round trip and malformed input.

use calibration::session::{
    self, CaptureRecord, CommandRow, DroneInfo, EventRow, LogError, PhaseRecord, RoutineRef,
    SegmentRecord, Session, SessionMeta, SimInfo, Source, Table, TruthRecord, Venue, columns, row,
};
use cde_protocol::Packet;
use cde_protocol::packets::{CardColor, Joystick, JoystickBlock, Position, State};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

fn tmp(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("format-{name}"));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn read(dir: &Path, file: &str) -> String {
    std::fs::read_to_string(dir.join(file)).unwrap()
}

fn write(dir: &Path, file: &str, text: &str) {
    std::fs::write(dir.join(file), text).unwrap();
}

/// the pinned lists from the contract, without t and t_ask
fn pinned() -> Vec<(&'static str, &'static str)> {
    vec![
        (
            "State",
            "mode_system,mode_flight,mode_control_flight,mode_movement,headless,control_speed,sensor_orientation,battery",
        ),
        ("Attitude", "roll,pitch,yaw"),
        ("Position", "x,y,z"),
        ("Altitude", "temperature,pressure,altitude,range_height"),
        (
            "Motion",
            "accel_x,accel_y,accel_z,gyro_roll,gyro_pitch,gyro_yaw,angle_roll,angle_pitch,angle_yaw",
        ),
        (
            "RawMotion",
            "accel_x,accel_y,accel_z,gyro_roll,gyro_pitch,gyro_yaw",
        ),
        ("RawFlow", "x,y"),
        ("Range", "left,front,right,rear,top,bottom"),
        ("Trim", "roll,pitch,yaw,throttle"),
        (
            "Count",
            "time_system,time_flight,count_take_off,count_landing,count_accident",
        ),
        (
            "CardColor",
            "hsvl_0_0,hsvl_0_1,hsvl_0_2,hsvl_0_3,hsvl_1_0,hsvl_1_1,hsvl_1_2,hsvl_1_3,color_0,color_1,card",
        ),
        (
            "Joystick",
            "left_x,left_y,left_direction,left_event,right_x,right_y,right_direction,right_event",
        ),
        ("Button", "button,event"),
    ]
}

// ---------------------------------------------------------------- columns

#[test]
fn columns_are_the_pinned_wire_field_lists() {
    for (kind, cols) in pinned() {
        let want: Vec<String> = cols.split(',').map(String::from).collect();
        assert_eq!(columns(kind), Some(want), "{kind}");
    }
    assert_eq!(session::TELEMETRY.len(), pinned().len());
    assert_eq!(columns("Control"), None);
    assert_eq!(columns("Nope"), None);
}

#[test]
fn the_columns_fixture_matches_the_generated_lists() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/columns.json");
    let text = session::columns_json();
    if std::env::var_os("CALIBRATION_WRITE_COLUMNS").is_some() {
        std::fs::write(&path, &text).unwrap();
    }
    let on_disk = std::fs::read_to_string(&path)
        .expect("tests/fixtures/columns.json (regenerate with CALIBRATION_WRITE_COLUMNS=1)");
    assert_eq!(on_disk, text);
    let parsed: BTreeMap<String, Vec<String>> = serde_json::from_str(&on_disk).unwrap();
    assert_eq!(parsed.len(), pinned().len());
    for (kind, cols) in pinned() {
        assert_eq!(parsed[kind].join(","), cols);
    }
}

#[test]
fn row_flattens_a_telemetry_packet_in_wire_order() {
    let state = Packet::State(State {
        mode_system: 1,
        mode_flight: 0x12,
        mode_control_flight: 3,
        mode_movement: 4,
        headless: 5,
        control_speed: 2,
        sensor_orientation: 7,
        battery: 88,
    });
    assert_eq!(
        row(&state),
        Some((
            "State".to_string(),
            vec![1.0, 18.0, 3.0, 4.0, 5.0, 2.0, 7.0, 88.0]
        ))
    );
    let cc = Packet::CardColor(CardColor {
        hsvl: [[1, 2, 3, 4], [5, 6, 7, 8]],
        color: [9, 10],
        card: 11,
    });
    let (k, v) = row(&cc).unwrap();
    assert_eq!(k, "CardColor");
    assert_eq!(v, (1..=11).map(f64::from).collect::<Vec<_>>());
    let js = Packet::Joystick(Joystick {
        left: JoystickBlock {
            x: -100,
            y: 50,
            direction: 0x22,
            event: 1,
        },
        right: JoystickBlock::default(),
    });
    assert_eq!(
        row(&js).unwrap().1,
        vec![-100.0, 50.0, 34.0, 1.0, 0.0, 0.0, 0.0, 0.0]
    );
    // f32 values become the f64 of their shortest decimal (what the csv
    // holds), which still reads back as the same f32
    let pos = Packet::Position(Position {
        x: 0.1,
        y: -2.5,
        z: 0.76,
    });
    assert_eq!(row(&pos).unwrap().1, vec![0.1, -2.5, 0.76]);
    for v in [
        0.1f32,
        0.76,
        -1.0e-5,
        1234.5,
        101_325.0,
        f32::MIN_POSITIVE,
        3.0e38,
    ] {
        let w = session::f32_value(v);
        assert_eq!(w as f32, v, "{v}");
    }
    // commands aren't telemetry
    let control = Packet::decode(0x10, &[0, 0, 0, 0]).unwrap();
    assert_eq!(row(&control), None);
}

// ---------------------------------------------------------------- round trip

fn sample() -> Session {
    let mut params = BTreeMap::new();
    params.insert("axis".to_string(), serde_json::json!("pitch"));
    params.insert("amount".to_string(), serde_json::json!(50));
    params.insert("duration_s".to_string(), serde_json::json!(0.5));
    params.insert("odd".to_string(), serde_json::json!(1.0 / 3.0));
    let meta = SessionMeta {
        format: session::FORMAT,
        source: Source::Sim,
        created: "2026-12-15T12:07:01.123456-06:00".into(),
        drone: DroneInfo {
            name: "team-drone-a".into(),
            battery_id: "B2".into(),
            edition: "standard".into(),
            firmware: Some([25, 2, 1]),
            controller_firmware: Some([25, 2, 1]),
            model_number: Some(0x0004_2002),
        },
        venue: Venue {
            floor: "gym_hardwood".into(),
            lighting: "normal".into(),
            lux: None,
            temperature_c: Some(21.5),
            elevation_m: Some(180.0),
            humidity_pct: None,
            notes: "gym, \"north\" end".into(),
        },
        software: [("codrone_edu".to_string(), "2.11".to_string())].into(),
        sim: Some(SimInfo {
            profile: "cde-default".into(),
            realism: "realistic".into(),
            seed: 7,
        }),
        routine: Some(RoutineRef {
            name: "r".into(),
            format: 1,
            sha256: "ab".repeat(32),
        }),
        phases: vec![PhaseRecord {
            id: "steps-s1-pitch".into(),
            t_start: 1.0,
            t_end: 50.25,
            battery_start: Some(90.0),
            battery_end: Some(71.0),
            ended: "done".into(),
            notes: String::new(),
        }],
        segments: vec![SegmentRecord {
            id: "steps-s1-pitch.pitch+50-500ms".into(),
            phase: "steps-s1-pitch".into(),
            kind: "step".into(),
            params,
            t_start: 8.5,
            t_end: 11.5,
            ok: true,
            notes: String::new(),
        }],
        truth: vec![TruthRecord {
            segment: "move-forward-100-1.move".into(),
            t: 20.0,
            commanded_cm: [100.0, 0.0, 0.0],
            estimated_cm: Some([98.2, 1.5, 75.0]),
            measured_cm: Some([101.0, -2.0]),
            notes: String::new(),
        }],
        captures: vec![CaptureRecord {
            kind: "color".into(),
            label: "pad_red_ring".into(),
            t_start: 60.0,
            t_end: 70.0,
            params: [("surface".to_string(), serde_json::json!("pad_red_ring"))].into(),
        }],
        notes: "multi\nline".into(),
    };
    let commands = vec![
        CommandRow {
            t: 0.5,
            data_type: "Request".into(),
            to: "Drone".into(),
            payload: vec![0x40],
            summary: "Request State".into(),
        },
        CommandRow {
            t: 0.506,
            data_type: "Control".into(),
            to: "Drone".into(),
            payload: vec![0, 50, 0, 0],
            summary: "Control roll 0, pitch 50, yaw 0, throttle 0".into(),
        },
        CommandRow {
            t: 1.000001,
            data_type: "Command".into(),
            to: "Drone".into(),
            payload: vec![0x01, 0x11],
            summary: String::new(),
        },
    ];
    let mut telemetry = BTreeMap::new();
    telemetry.insert(
        "State".to_string(),
        Table {
            columns: telemetry_columns("State"),
            rows: vec![
                vec![0.5065, 0.5, 1.0, 16.0, 0.0, 0.0, 0.0, 2.0, 0.0, 88.0],
                vec![3.25, f64::NAN, 1.0, 18.0, 0.0, 0.0, 0.0, 2.0, 0.0, 87.0],
            ],
        },
    );
    telemetry.insert(
        "Position".to_string(),
        Table {
            columns: telemetry_columns("Position"),
            rows: vec![vec![
                0.52,
                0.513,
                session::f32_value(0.1),
                session::f32_value(-1.0e-5),
                session::f32_value(1234.5),
            ]],
        },
    );
    telemetry.insert(
        "RawFlow".to_string(),
        Table {
            columns: telemetry_columns("RawFlow"),
            rows: vec![],
        },
    );
    let events = vec![
        EventRow {
            t: 1.0,
            kind: "phase_start".into(),
            detail: "steps-s1-pitch".into(),
        },
        EventRow {
            t: 2.0,
            kind: "note".into(),
            detail: "a comma, a \"quote\" and\na newline".into(),
        },
        EventRow {
            t: 3.0,
            kind: "go".into(),
            detail: String::new(),
        },
    ];
    let truth = Table {
        columns: session::TRUTH_COLUMNS
            .iter()
            .map(|c| c.to_string())
            .collect(),
        rows: vec![
            vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4.15, 0.9],
            vec![
                0.01, 0.123456, -0.5, 0.75, 1e-7, 2.0, -0.0, 1.5, -2.25, 179.9, 4.1, 0.899999,
            ],
        ],
    };
    Session {
        meta,
        commands,
        telemetry,
        events,
        truth: Some(truth),
    }
}

fn telemetry_columns(kind: &str) -> Vec<String> {
    let mut c = vec!["t".to_string(), "t_ask".to_string()];
    c.extend(columns(kind).unwrap());
    c
}

/// NaN != NaN, so compare tables through their bits
fn same(a: &Session, b: &Session) -> bool {
    fn bits(t: &Table) -> (Vec<String>, Vec<Vec<u64>>) {
        (
            t.columns.clone(),
            t.rows
                .iter()
                .map(|r| {
                    r.iter()
                        .map(|v| if v.is_nan() { 1 } else { v.to_bits() })
                        .collect()
                })
                .collect(),
        )
    }
    a.meta == b.meta
        && a.commands == b.commands
        && a.events == b.events
        && a.telemetry.len() == b.telemetry.len()
        && a.telemetry
            .iter()
            .zip(&b.telemetry)
            .all(|((ka, ta), (kb, tb))| ka == kb && bits(ta) == bits(tb))
        && a.truth.as_ref().map(bits) == b.truth.as_ref().map(bits)
}

#[test]
fn save_then_load_gives_the_same_session() {
    let s = sample();
    let dir = tmp("roundtrip");
    s.save(&dir).unwrap();
    let back = Session::load(&dir).unwrap();
    assert!(same(&s, &back), "{s:#?}\n!=\n{back:#?}");
}

#[test]
fn loading_and_saving_again_gives_byte_identical_files() {
    let a = tmp("bytes-a");
    let b = tmp("bytes-b");
    sample().save(&a).unwrap();
    Session::load(&a).unwrap().save(&b).unwrap();
    let mut files: Vec<String> = std::fs::read_dir(&a)
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .collect();
    files.sort();
    assert_eq!(
        files,
        [
            "commands.csv",
            "events.csv",
            "position.csv",
            "raw_flow.csv",
            "session.json",
            "state.csv",
            "truth.csv"
        ]
    );
    for f in &files {
        assert_eq!(read(&a, f), read(&b, f), "{f}");
    }
}

#[test]
fn the_files_use_the_documented_text_formats() {
    let dir = tmp("text");
    sample().save(&dir).unwrap();
    let commands = read(&dir, "commands.csv");
    assert_eq!(
        commands,
        "t,data_type,to,payload,summary\n\
         0.5,Request,Drone,40,Request State\n\
         0.506,Control,Drone,00320000,\"Control roll 0, pitch 50, yaw 0, throttle 0\"\n\
         1.000001,Command,Drone,0111,\n"
    );
    let state = read(&dir, "state.csv");
    assert_eq!(
        state,
        "t,t_ask,mode_system,mode_flight,mode_control_flight,mode_movement,headless,control_speed,sensor_orientation,battery\n\
         0.5065,0.5,1,16,0,0,0,2,0,88\n\
         3.25,,1,18,0,0,0,2,0,87\n"
    );
    // f32 fields: the shortest decimal of the f32, python repr style
    assert_eq!(
        read(&dir, "position.csv"),
        "t,t_ask,x,y,z\n0.52,0.513,0.1,-1e-05,1234.5\n"
    );
    assert_eq!(read(&dir, "raw_flow.csv"), "t,t_ask,x,y\n");
    let events = read(&dir, "events.csv");
    assert_eq!(
        events,
        "t,kind,detail\n1,phase_start,steps-s1-pitch\n2,note,\"a comma, a \"\"quote\"\" and\na newline\"\n3,go,\n"
    );
    let truth = read(&dir, "truth.csv");
    let mut lines = truth.lines();
    assert_eq!(
        lines.next(),
        Some("t,x,y,z,vx,vy,vz,roll,pitch,yaw,battery_v,soc")
    );
    assert_eq!(
        lines.next(),
        Some("0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,4.15,0.9")
    );
    assert_eq!(
        lines.next(),
        Some("0.01,0.123456,-0.5,0.75,1e-07,2.0,-0.0,1.5,-2.25,179.9,4.1,0.899999")
    );
    let json = read(&dir, "session.json");
    assert!(
        json.starts_with("{\n  \"format\": 1,\n  \"source\": \"sim\","),
        "{json}"
    );
    assert!(json.ends_with("}\n"));
}

#[test]
fn times_are_kept_to_the_microsecond() {
    let mut s = sample();
    s.commands[0].t = 0.123_456_789;
    s.events[0].t = 2.000_000_4;
    let dir = tmp("micro");
    s.save(&dir).unwrap();
    let back = Session::load(&dir).unwrap();
    assert_eq!(back.commands[0].t, 0.123457);
    assert_eq!(back.events[0].t, 2.0);
    assert_eq!(session::round_t(0.123_456_789), 0.123457);
}

#[test]
fn commands_decode_after_a_load() {
    let dir = tmp("decode");
    sample().save(&dir).unwrap();
    let back = Session::load(&dir).unwrap();
    for c in &back.commands {
        c.packet().unwrap();
    }
    assert_eq!(back.commands[1].packet().unwrap().name(), "ControlQuad8");
}

#[test]
fn a_session_without_telemetry_or_truth_round_trips() {
    let mut s = sample();
    s.telemetry.clear();
    s.truth = None;
    s.meta.source = Source::Real;
    s.meta.sim = None;
    let dir = tmp("bare");
    s.save(&dir).unwrap();
    assert!(!dir.join("truth.csv").exists());
    assert!(same(&s, &Session::load(&dir).unwrap()));
}

#[test]
fn saving_over_an_old_folder_drops_stale_tables() {
    let dir = tmp("stale");
    sample().save(&dir).unwrap();
    let mut s = sample();
    s.telemetry.remove("Position");
    s.truth = None;
    s.save(&dir).unwrap();
    assert!(!dir.join("position.csv").exists());
    assert!(!dir.join("truth.csv").exists());
    assert!(same(&s, &Session::load(&dir).unwrap()));
}

#[test]
fn unknown_files_in_the_folder_are_left_alone() {
    let dir = tmp("extra");
    sample().save(&dir).unwrap();
    write(&dir, "notes.txt", "hello");
    write(&dir, "photo_of_grid.csv", "a,b\n1,2\n");
    let back = Session::load(&dir).unwrap();
    assert!(same(&sample(), &back));
}

// ---------------------------------------------------------------- malformed input

fn saved(name: &str) -> PathBuf {
    let dir = tmp(name);
    sample().save(&dir).unwrap();
    dir
}

#[test]
fn a_missing_session_json_is_an_io_error_naming_the_file() {
    let dir = saved("no-json");
    std::fs::remove_file(dir.join("session.json")).unwrap();
    let e = Session::load(&dir).unwrap_err();
    assert!(matches!(e, LogError::Io(_)), "{e:?}");
    assert!(e.to_string().contains("session.json"), "{e}");
}

#[test]
fn a_missing_commands_csv_is_an_error() {
    let dir = saved("no-commands");
    std::fs::remove_file(dir.join("commands.csv")).unwrap();
    let e = Session::load(&dir).unwrap_err();
    assert!(e.to_string().contains("commands.csv"), "{e}");
}

#[test]
fn a_missing_folder_is_an_error() {
    let e = Session::load(Path::new("/nonexistent/codrone-session")).unwrap_err();
    assert!(matches!(e, LogError::Io(_)), "{e:?}");
}

#[test]
fn bad_hex_names_the_file_and_line() {
    let dir = saved("hex");
    let text = read(&dir, "commands.csv").replace("00320000", "0032zz00");
    write(&dir, "commands.csv", &text);
    match Session::load(&dir).unwrap_err() {
        LogError::Csv { file, line, reason } => {
            assert_eq!(file, "commands.csv");
            assert_eq!(line, 3);
            assert!(reason.contains("hex"), "{reason}");
        }
        e => panic!("{e:?}"),
    }
    // an odd number of digits too
    let text = read(&dir, "commands.csv").replace("0032zz00", "003200");
    write(&dir, "commands.csv", &text.replace(",40,", ",4,"));
    assert!(matches!(
        Session::load(&dir).unwrap_err(),
        LogError::Csv { line: 2, .. }
    ));
}

#[test]
fn a_short_row_names_the_file_and_line() {
    let dir = saved("short");
    let text = read(&dir, "state.csv").replace("3.25,,1,18,0,0,0,2,0,87", "3.25,,1,18");
    write(&dir, "state.csv", &text);
    match Session::load(&dir).unwrap_err() {
        LogError::Csv { file, line, reason } => {
            assert_eq!(file, "state.csv");
            assert_eq!(line, 3);
            assert!(reason.contains("cells"), "{reason}");
        }
        e => panic!("{e:?}"),
    }
}

#[test]
fn a_cell_that_is_not_a_number_is_refused() {
    let dir = saved("nan-cell");
    let text = read(&dir, "position.csv").replace("1234.5", "12x");
    write(&dir, "position.csv", &text);
    assert!(matches!(
        Session::load(&dir).unwrap_err(),
        LogError::Csv { line: 2, .. }
    ));
}

#[test]
fn a_wrong_header_is_refused() {
    let dir = saved("header");
    let text = read(&dir, "position.csv").replace("t,t_ask,x,y,z", "t,t_ask,x,z,y");
    write(&dir, "position.csv", &text);
    match Session::load(&dir).unwrap_err() {
        LogError::Csv { file, line, .. } => {
            assert_eq!((file.as_str(), line), ("position.csv", 1));
        }
        e => panic!("{e:?}"),
    }
}

#[test]
fn an_unknown_command_data_type_is_refused() {
    let dir = saved("dtype");
    let text = read(&dir, "commands.csv").replace(",Request,", ",Bogus,");
    write(&dir, "commands.csv", &text);
    assert!(matches!(
        Session::load(&dir).unwrap_err(),
        LogError::Csv { line: 2, .. }
    ));
}

#[test]
fn an_unterminated_quote_is_refused() {
    let dir = saved("quote");
    write(&dir, "events.csv", "t,kind,detail\n1,note,\"open\n");
    assert!(matches!(
        Session::load(&dir).unwrap_err(),
        LogError::Csv { .. }
    ));
}

#[test]
fn a_newer_format_is_refused_by_number() {
    let dir = saved("newer");
    let text = read(&dir, "session.json").replace("\"format\": 1,", "\"format\": 2,");
    // a newer file may also carry fields this build doesn't know
    let text = text.replacen('{', "{\n  \"future\": {\"x\": 1},", 1);
    write(&dir, "session.json", &text);
    let e = Session::load(&dir).unwrap_err();
    assert!(matches!(e, LogError::Format(2)), "{e:?}");
    assert!(e.to_string().contains("newer"));
}

#[test]
fn a_broken_session_json_is_a_meta_error() {
    let dir = saved("badjson");
    write(
        &dir,
        "session.json",
        "{\"format\": 1, \"source\": \"moon\"}",
    );
    let e = Session::load(&dir).unwrap_err();
    assert!(matches!(e, LogError::Meta(_)), "{e:?}");
}

#[test]
fn saving_a_table_with_the_wrong_columns_is_refused() {
    let mut s = sample();
    s.telemetry.get_mut("Position").unwrap().columns.pop();
    let e = s.save(&tmp("save-bad")).unwrap_err();
    assert!(e.to_string().contains("position.csv"), "{e}");
}

#[test]
fn crlf_line_endings_load_too() {
    let dir = saved("crlf");
    let text = read(&dir, "state.csv").replace('\n', "\r\n");
    write(&dir, "state.csv", &text);
    let back = Session::load(&dir).unwrap();
    assert_eq!(back.table("State").unwrap().len(), 2);
}
