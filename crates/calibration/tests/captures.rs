//! captures::analyze on hand-built sessions: colour windows (stats, the
//! firmware class check, a surface table that loads in both loaders, the
//! floor's colour spread), range windows (stats, the fitted noise, reliable
//! maximum and timeout reading) and controller windows (centre, travel,
//! resolution, direction bytes, buttons, timing). then on sim-made capture
//! sessions (synth): they must read back the profile they were made with.

use calibration::GroupId;
use calibration::captures::{self, AXES, CaptureResult, RangeSensor};
use calibration::metrics::Metric;
use calibration::session::{CaptureRecord, Session, SessionMeta, Table};
use device_emulator::colors::SurfaceTable;
use serde_json::json;
use sim_core::Profile;
use sim_core::sensors::color::{ColorClass, ColorModel};
use std::collections::BTreeMap;

const DEFAULT_TOML: &str = include_str!("../../../profiles/cde-default.toml");

// ------------------------------------------------------------------ helpers

/// deterministic standard normal draws (xorshift + box-muller)
struct Gauss(u64);

impl Gauss {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn draw(&mut self) -> f64 {
        let (u, v) = (self.uniform(), self.uniform());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

/// session.json built through serde, so fields added later with defaults
/// don't break the test
fn meta(captures: Vec<CaptureRecord>, lighting: &str) -> SessionMeta {
    let mut m: SessionMeta = serde_json::from_value(json!({
        "format": 1,
        "source": "real",
        "created": "2026-12-20T10:00:00-06:00",
        "drone": {"name": "team-drone-a"},
        "venue": {"floor": "gym_hardwood", "lighting": lighting},
    }))
    .expect("meta");
    m.captures = captures;
    m
}

fn session(captures: Vec<CaptureRecord>, tables: Vec<(&str, Table)>) -> Session {
    Session {
        meta: meta(captures, "normal"),
        commands: Vec::new(),
        telemetry: tables
            .into_iter()
            .map(|(k, t)| (k.to_string(), t))
            .collect(),
        events: Vec::new(),
        truth: None,
    }
}

fn capture(kind: &str, label: &str, t0: f64, t1: f64, params: serde_json::Value) -> CaptureRecord {
    let params: BTreeMap<String, serde_json::Value> =
        serde_json::from_value(params).expect("params");
    CaptureRecord {
        kind: kind.into(),
        label: label.into(),
        t_start: t0,
        t_end: t1,
        params,
    }
}

fn table(cols: &[&str], rows: Vec<Vec<f64>>) -> Table {
    let mut columns = vec!["t".to_string(), "t_ask".to_string()];
    columns.extend(cols.iter().map(|c| c.to_string()));
    Table { columns, rows }
}

const CARD_COLS: [&str; 11] = [
    "hsvl_0_0", "hsvl_0_1", "hsvl_0_2", "hsvl_0_3", "hsvl_1_0", "hsvl_1_1", "hsvl_1_2", "hsvl_1_3",
    "color_0", "color_1", "card",
];

fn card_row(t: f64, front: [f64; 4], rear: [f64; 4], classes: [u8; 2]) -> Vec<f64> {
    let mut r = vec![t, t - 0.0065];
    r.extend(front);
    r.extend(rear);
    r.push(f64::from(classes[0]));
    r.push(f64::from(classes[1]));
    r.push(f64::from(classes[0] * 16 + classes[1]));
    r
}

fn check<'a>(r: &'a CaptureResult, id: &str) -> &'a Metric {
    r.checks.iter().find(|m| m.id == id).unwrap_or_else(|| {
        let ids: Vec<&str> = r.checks.iter().map(|m| m.id.as_str()).collect();
        panic!("no check {id}; have {ids:?}")
    })
}

fn red() -> u8 {
    ColorClass::Red.index()
}

/// a colour session: red pad (front misnamed 5 % of the time), blue track
/// (front called light blue 60 % of the time), the gym floor (noisy, no
/// class) and the programming mat (no expected class)
fn colour_session(g: &mut Gauss) -> Session {
    let mut rows = Vec::new();
    // red pad, t 10..20: front hue either side of 0
    for i in 0..200 {
        let t = 10.0 + 0.05 * i as f64;
        let h = if i % 2 == 0 { 356.0 } else { 4.0 };
        let front = [h, 80.0 + if i % 2 == 0 { 2.0 } else { -2.0 }, 70.0, 40.0];
        let c = if i % 20 == 0 { 0 } else { red() };
        rows.push(card_row(t, front, [2.0, 82.0, 72.0, 41.0], [c, red()]));
    }
    // a reading outside every window
    rows.push(card_row(25.0, [120.0; 4], [120.0; 4], [4, 4]));
    // blue track, t 30..40
    for i in 0..200 {
        let t = 30.0 + 0.05 * i as f64;
        let c = if i % 5 < 3 {
            ColorClass::LightBlue.index()
        } else {
            ColorClass::Blue.index()
        };
        rows.push(card_row(
            t,
            [215.0, 70.0, 60.0, 39.0],
            [221.0, 75.0, 58.0, 36.0],
            [c, ColorClass::Blue.index()],
        ));
    }
    // gym floor, t 50..60: spread 3 deg hue, 2 S, 1.5 V, 1 L
    for i in 0..400 {
        let t = 50.0 + 0.025 * i as f64;
        let mut s = |m: f64, sd: f64| m + sd * g.draw();
        let front = [s(32.0, 3.0), s(28.0, 2.0), s(50.0, 1.5), s(38.0, 1.0)];
        let rear = [s(32.0, 3.0), s(28.0, 2.0), s(50.0, 1.5), s(38.0, 1.0)];
        rows.push(card_row(t, front, rear, [0, 0]));
    }
    // programming mat, t 70..80, plus two blank rows
    for i in 0..100 {
        let t = 70.0 + 0.1 * i as f64;
        rows.push(card_row(
            t,
            [0.0, 3.0, 90.0, 88.0],
            [0.0, 3.0, 90.0, 88.0],
            [1, 1],
        ));
    }
    rows.push(card_row(79.95, [0.0; 4], [0.0; 4], [0, 0]));
    rows.push(card_row(79.96, [0.0; 4], [0.0; 4], [0, 0]));
    let caps = vec![
        capture(
            "color",
            "pad_red",
            10.0,
            20.0,
            json!({"surface": "pad_red", "class": "red"}),
        ),
        capture(
            "color",
            "track_blue",
            30.0,
            40.0,
            json!({"surface": "track_blue", "class": "blue"}),
        ),
        capture(
            "color",
            "gym_floor",
            50.0,
            60.0,
            json!({"surface": "gym_floor"}),
        ),
        capture(
            "color",
            "programming_mat",
            70.0,
            80.0,
            json!({"surface": "programming_mat"}),
        ),
    ];
    session(caps, vec![("CardColor", table(&CARD_COLS, rows))])
}

// ------------------------------------------------------------------ colour

#[test]
fn colour_windows_give_hsvl_stats_per_sensor_and_class_histograms() {
    let mut g = Gauss(7);
    let s = colour_session(&mut g);
    let c = captures::collect(&[s], &Profile::cde_default());
    let pad = c
        .colors
        .iter()
        .find(|x| x.label == "pad_red")
        .expect("pad_red");
    assert_eq!(pad.expected, Some(ColorClass::Red));
    assert_eq!(
        pad.sensors[0].n, 200,
        "rows outside the window are left out"
    );
    // circular hue: 356 and 4 average to 0, not 180
    let h = pad.sensors[0].mean[0];
    assert!(h < 0.01 || h > 359.99, "hue {h}");
    assert!(
        (pad.sensors[0].sd[0] - 4.0).abs() < 0.1,
        "{:?}",
        pad.sensors[0].sd
    );
    assert!((pad.sensors[0].mean[1] - 80.0).abs() < 1e-9);
    assert!((pad.sensors[0].sd[1] - 2.0).abs() < 0.02);
    assert_eq!(pad.sensors[1].mean[2], 72.0);
    assert_eq!(pad.sensors[1].sd[2], 0.0);
    assert_eq!(pad.classes[0][0], 10);
    assert_eq!(pad.classes[0][usize::from(red())], 190);
    assert_eq!(pad.classes[1][usize::from(red())], 200);
    let floor = c.colors.iter().find(|x| x.label == "gym_floor").unwrap();
    assert_eq!(
        floor.expected,
        Some(ColorClass::Unknown),
        "a floor has no class"
    );
    let mat = c
        .colors
        .iter()
        .find(|x| x.label == "programming_mat")
        .unwrap();
    assert_eq!(mat.expected, None);
    assert_eq!(mat.blank, 2, "all-zero rows are no reading");
    assert_eq!(mat.sensors[0].n, 100);
}

#[test]
fn the_class_check_compares_the_firmware_class_with_the_expected_one() {
    let mut g = Gauss(7);
    let r = captures::analyze(&[colour_session(&mut g)], &Profile::cde_default());
    let pad = check(&r, "color.pad_red.front_class");
    assert_eq!(pad.unit, "%");
    assert!((pad.value.unwrap() - 5.0).abs() < 1e-9);
    assert_eq!(pad.pass, Some(true));
    assert!(pad.note.contains("red 190"), "{}", pad.note);
    assert_eq!(check(&r, "color.pad_red.rear_class").value, Some(0.0));
    let track = check(&r, "color.track_blue.front_class");
    assert!((track.value.unwrap() - 60.0).abs() < 1e-9);
    assert_eq!(track.pass, Some(false));
    assert!(track.note.contains("light_blue 120"), "{}", track.note);
    assert_eq!(check(&r, "color.gym_floor.front_class").pass, Some(true));
    // no expected class: reported, not judged
    let mat = check(&r, "color.programming_mat.front_class");
    assert_eq!((mat.value, mat.pass), (None, None));
    assert!(mat.note.contains("white 100"), "{}", mat.note);
}

#[test]
fn the_colour_table_loads_in_both_loaders_and_carries_the_measurements() {
    let mut g = Gauss(7);
    let r = captures::analyze(&[colour_session(&mut g)], &Profile::cde_default());
    let text = r.colors_toml.as_deref().expect("a colour table");
    // both loaders take it
    let model = ColorModel::from_surface_table(text).expect("sim-core loads it");
    let surfaces = SurfaceTable::parse(text).expect("device-emulator loads it");
    // red is measured: the centre of both sensors' readings
    let red = surfaces.get("red").unwrap();
    // pooled: hue 356/4 and 2 -> 1, S 78/82 and 82 -> median 82, V 70 and
    // 72 -> 71, L 40 and 41 -> 40.5 -> 41
    assert_eq!(red.hsvl, [1, 82, 71, 41], "{text}");
    assert_eq!(
        model.center(ColorClass::Red).unwrap()[0],
        [1.0, 82.0, 71.0, 41.0]
    );
    let blue = surfaces.get("blue").unwrap();
    assert_eq!(blue.hsvl[0], 218);
    // the floor is the plain 'unknown' surface; the mat is left out
    let plain = surfaces.get("unknown").unwrap().hsvl;
    assert!(
        (plain[0] - 32).abs() <= 1 && (plain[2] - 50).abs() <= 1,
        "{plain:?}"
    );
    // purple wasn't captured: the bundled entry, still assumed
    let bundled = SurfaceTable::bundled();
    assert_eq!(surfaces.get("purple"), bundled.get("purple"));
    let doc: BTreeMap<String, BTreeMap<String, toml_value::V>> = toml_value::parse(text);
    assert_eq!(doc["red"]["source"].s(), "measured");
    assert_eq!(doc["unknown"]["source"].s(), "measured");
    assert_eq!(doc["purple"]["source"].s(), "assumed");
    assert!(doc["red"]["note"].s().contains("pad_red"));
    assert!(doc["purple"]["note"].s().contains("not captured"));
    assert_eq!(
        doc.len(),
        9,
        "every class plus unknown, like the bundled file"
    );
    assert!(
        !r.warnings.iter().any(|w| w.contains("lighting")),
        "{:?}",
        r.warnings
    );
}

/// a tiny reader for the generated table (calibration's own toml_edit)
mod toml_value {
    use std::collections::BTreeMap;
    pub struct V(pub String);
    impl V {
        pub fn s(&self) -> &str {
            &self.0
        }
    }
    pub fn parse(text: &str) -> BTreeMap<String, BTreeMap<String, V>> {
        let doc: toml_edit::DocumentMut = text.parse().expect("valid toml");
        let mut out = BTreeMap::new();
        for (k, item) in doc.iter() {
            let mut fields = BTreeMap::new();
            for (f, v) in item.as_table().expect("a table").iter() {
                let s = v
                    .as_str()
                    .map(str::to_string)
                    .unwrap_or_else(|| v.to_string());
                fields.insert(f.to_string(), V(s));
            }
            out.insert(k.to_string(), fields);
        }
        out
    }
}

#[test]
fn the_floor_capture_measures_the_colour_spread() {
    let mut g = Gauss(7);
    let base = Profile::cde_default();
    let r = captures::analyze(&[colour_session(&mut g)], &base);
    let p = r
        .params
        .iter()
        .find(|p| p.key == "sensors.color_spread")
        .expect("colour spread");
    assert_eq!(p.group, GroupId::SensorNoise);
    assert_eq!(p.unit, "hsvl");
    assert_eq!(p.before, base.params["sensors.color_spread"].value);
    for (got, want) in p.after.iter().zip([3.0, 2.0, 1.5, 1.0]) {
        assert!((got - want).abs() < 0.12 * want, "{:?}", p.after);
    }
    assert!(
        p.sigma.iter().all(|s| *s > 0.0 && *s < 0.2),
        "{:?}",
        p.sigma
    );
}

#[test]
fn the_plain_floor_entry_comes_from_the_floor_not_other_classless_surfaces() {
    let mut rows = Vec::new();
    for i in 0..40 {
        let t = i as f64 * 0.1;
        rows.push(card_row(
            t,
            [30.0, 20.0, 50.0, 40.0],
            [30.0, 20.0, 50.0, 40.0],
            [0, 0],
        ));
        rows.push(card_row(
            t + 10.0,
            [0.0, 2.0, 92.0, 91.0],
            [0.0, 2.0, 92.0, 91.0],
            [0, 0],
        ));
    }
    let caps = vec![
        capture("color", "floor", 0.0, 5.0, json!({"surface": "floor"})),
        capture(
            "color",
            "programming_mat",
            10.0,
            15.0,
            json!({"surface": "programming_mat", "class": "unknown"}),
        ),
    ];
    let s = session(caps, vec![("CardColor", table(&CARD_COLS, rows))]);
    let r = captures::analyze(&[s], &Profile::cde_default());
    let text = r.colors_toml.expect("a table");
    let plain = SurfaceTable::parse(&text)
        .unwrap()
        .get("unknown")
        .unwrap()
        .hsvl;
    assert_eq!(plain, [30, 20, 50, 40], "{text}");
    assert!(
        r.warnings
            .iter()
            .any(|w| w.contains("programming_mat") && w.contains("floor")),
        "{:?}",
        r.warnings
    );
    // and the colour spread comes from the floor alone (no spread there)
    let spread = r
        .params
        .iter()
        .find(|p| p.key == "sensors.color_spread")
        .unwrap();
    assert_eq!(spread.after, vec![0.0; 4]);
}

#[test]
fn no_colour_captures_means_no_table() {
    let r = captures::analyze(&[session(Vec::new(), Vec::new())], &Profile::cde_default());
    assert_eq!(r.colors_toml, None);
    assert!(r.params.is_empty() && r.checks.is_empty());
    assert!(
        r.warnings.iter().any(|w| w.contains("no capture")),
        "{:?}",
        r.warnings
    );
}

#[test]
fn the_expected_class_comes_from_params_then_the_surface_name() {
    let rows: Vec<Vec<f64>> = (0..10)
        .map(|i| {
            card_row(
                i as f64,
                [60.0, 80.0, 90.0, 54.0],
                [60.0, 80.0, 90.0, 54.0],
                [3, 3],
            )
        })
        .collect();
    let caps = vec![
        capture("color", "y1", 0.0, 1.5, json!({"surface": "yellow"})),
        capture("color", "track_light_blue", 2.0, 3.5, json!({})),
        capture("color", "floor", 4.0, 5.5, json!({})),
        capture(
            "color",
            "odd",
            6.0,
            7.5,
            json!({"surface": "x", "class": "green"}),
        ),
        capture("color", "bad", 8.0, 9.5, json!({"class": "pink"})),
    ];
    let c = captures::collect(
        &[session(caps, vec![("CardColor", table(&CARD_COLS, rows))])],
        &Profile::cde_default(),
    );
    let class = |l: &str| c.colors.iter().find(|x| x.label == l).unwrap().expected;
    assert_eq!(class("y1"), Some(ColorClass::Yellow));
    assert_eq!(class("track_light_blue"), Some(ColorClass::LightBlue));
    assert_eq!(class("floor"), Some(ColorClass::Unknown));
    assert_eq!(class("odd"), Some(ColorClass::Green));
    assert_eq!(class("bad"), None);
    assert!(
        c.warnings.iter().any(|w| w.contains("pink")),
        "{:?}",
        c.warnings
    );
}

#[test]
fn colour_windows_with_one_label_are_pooled_across_sessions() {
    let make = |lighting: &str, hue: f64| {
        let rows = (0..20)
            .map(|i| {
                card_row(
                    i as f64 * 0.1,
                    [hue, 80.0, 60.0, 36.0],
                    [hue, 80.0, 60.0, 36.0],
                    [4, 4],
                )
            })
            .collect();
        let caps = vec![capture(
            "color",
            "track_green",
            0.0,
            2.0,
            json!({"class": "green"}),
        )];
        let mut s = session(caps, vec![("CardColor", table(&CARD_COLS, rows))]);
        s.meta.venue.lighting = lighting.into();
        s
    };
    let r = captures::analyze(
        &[make("normal", 118.0), make("dim", 122.0)],
        &Profile::cde_default(),
    );
    let m = check(&r, "color.track_green.front_class");
    assert_eq!(m.segments, 2);
    let text = r.colors_toml.unwrap();
    let green = SurfaceTable::parse(&text)
        .unwrap()
        .get("green")
        .unwrap()
        .hsvl;
    assert_eq!(green[0], 120);
    assert!(
        r.warnings.iter().any(|w| w.contains("lighting")),
        "mixed lighting is flagged: {:?}",
        r.warnings
    );
}

// ------------------------------------------------------------------ range

const RANGE_COLS: [&str; 6] = ["left", "front", "right", "rear", "top", "bottom"];

/// a range sensor as sim-core models it: the noise law, the limit (m) and
/// the no-reading value (mm)
#[derive(Clone, Copy)]
struct Law {
    noise: [f64; 2],
    max: f64,
    timeout: f64,
}

/// readings of one sensor at `d` m with the profile's noise law, timeouts
/// past the limit (like sim-core's sensors::measured)
fn range_rows(g: &mut Gauss, t0: f64, n: usize, d: f64, law: &Law, bottom: bool) -> Vec<Vec<f64>> {
    let Law {
        noise,
        max,
        timeout,
    } = *law;
    let share = (d / max).clamp(0.0, 1.0);
    let sigma = noise[0] + (noise[1] - noise[0]) * share * share;
    (0..n)
        .map(|i| {
            let x = d + sigma * g.draw();
            let mm = if x <= max {
                (x * 1000.0).round()
            } else {
                timeout
            };
            let (front, bot) = if bottom { (timeout, mm) } else { (mm, 0.0) };
            vec![
                t0 + 0.03 * i as f64,
                t0 + 0.03 * i as f64 - 0.0065,
                0.0,
                front,
                0.0,
                0.0,
                0.0,
                bot,
            ]
        })
        .collect()
}

/// front sensor against a wall at the routine's distances
fn wall_session(
    g: &mut Gauss,
    noise: [f64; 2],
    max: f64,
    distances: &[f64],
    timeout: f64,
) -> Session {
    let mut rows = Vec::new();
    let mut caps = Vec::new();
    for (i, d) in distances.iter().enumerate() {
        let t0 = 20.0 * i as f64;
        rows.extend(range_rows(
            g,
            t0,
            300,
            *d,
            &Law {
                noise,
                max,
                timeout,
            },
            false,
        ));
        let cm = d * 100.0;
        caps.push(capture(
            "range",
            &format!("wall_{cm}cm"),
            t0,
            t0 + 10.0,
            json!({"sensor": "front", "target": "wall", "distance_cm": cm}),
        ));
    }
    session(caps, vec![("Range", table(&RANGE_COLS, rows))])
}

fn param<'a>(r: &'a CaptureResult, key: &str) -> &'a calibration::FittedParam {
    r.params
        .iter()
        .find(|p| p.key == key)
        .unwrap_or_else(|| panic!("no {key}: {:?} / {:?}", r.params, r.warnings))
}

/// the base profile text with one parameter's value replaced
fn with_value(text: &str, key: &str, value: &str) -> String {
    let header = format!("[{key}]\n");
    let at = text.find(&header).expect("key") + header.len();
    let end = at + text[at..].find('\n').unwrap();
    assert!(text[at..end].starts_with("value = "));
    format!("{}value = {value}{}", &text[..at], &text[end..])
}

#[test]
fn range_windows_give_mean_spread_and_dropout() {
    let mut g = Gauss(3);
    let law = Law {
        noise: [0.005, 0.005],
        max: 1.5,
        timeout: 9999.0,
    };
    let mut rows = range_rows(&mut g, 0.0, 200, 0.5, &law, false);
    // 50 timeouts and two wild readings (the person's hand)
    for i in 0..50 {
        rows.push(vec![
            6.0 + 0.01 * i as f64,
            f64::NAN,
            0.0,
            9999.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]);
    }
    rows.push(vec![6.6, f64::NAN, 0.0, 120.0, 0.0, 0.0, 0.0, 0.0]);
    rows.push(vec![6.7, f64::NAN, 0.0, 80.0, 0.0, 0.0, 0.0, 0.0]);
    rows.push(vec![6.8, f64::NAN, 0.0, f64::NAN, 0.0, 0.0, 0.0, 0.0]);
    let caps = vec![capture(
        "range",
        "wall_50cm",
        0.0,
        7.0,
        json!({"sensor": "front", "target": "wall", "distance_cm": 50}),
    )];
    let s = session(caps, vec![("Range", table(&RANGE_COLS, rows))]);
    let c = captures::collect(std::slice::from_ref(&s), &Profile::cde_default());
    let w = &c.ranges[0];
    assert_eq!((w.sensor, w.target.as_str()), (RangeSensor::Front, "wall"));
    assert_eq!(w.distance_m, 0.5);
    assert_eq!(w.readings_m.len(), 202);
    assert_eq!(w.outliers, 2);
    assert_eq!(w.no_reading, 50);
    assert_eq!(w.no_reading_codes[&9999], 50);
    assert!((w.dropout() - 50.0 / 252.0).abs() < 1e-12);
    assert!((w.mean_m - 0.5).abs() < 0.001, "{}", w.mean_m);
    assert!((w.sd_m - 0.005).abs() < 0.001, "{}", w.sd_m);
    assert!((w.median_m - 0.5).abs() < 0.002);
    let r = captures::analyze(&[s], &Profile::cde_default());
    let m = check(&r, "range.front.wall.50cm");
    assert_eq!(m.unit, "cm");
    assert!(m.value.unwrap() < 0.2 && m.pass == Some(true), "{m:?}");
    assert!(
        m.note.contains("20 % no reading") || m.note.contains("19.8 % no reading"),
        "{}",
        m.note
    );
}

#[test]
fn the_range_noise_and_reliable_maximum_are_fitted_from_the_wall_windows() {
    let mut g = Gauss(11);
    let distances = [0.2, 0.5, 1.0, 1.25, 1.5, 2.0];
    let s = wall_session(&mut g, [0.004, 0.04], 1.52, &distances, 9999.0);
    let base = Profile::cde_default();
    let r = captures::analyze(&[s], &base);
    let noise = param(&r, "sensors.range_noise");
    assert_eq!(noise.group, GroupId::SensorNoise);
    assert_eq!(noise.unit, "m");
    assert_eq!(noise.before, vec![0.003, 0.03]);
    assert!((noise.after[0] - 0.004).abs() < 0.0008, "{:?}", noise.after);
    assert!((noise.after[1] - 0.04).abs() < 0.008, "{:?}", noise.after);
    assert!(
        noise.sigma.iter().all(|s| s.is_finite() && *s > 0.0),
        "{:?}",
        noise.sigma
    );
    let max = param(&r, "sensors.range_max");
    assert_eq!(max.before, vec![1.5]);
    assert!(
        (max.after[0] - 1.52).abs() < 0.02,
        "{:?} {}",
        max.after,
        max.note
    );
    assert!(max.sigma[0] > 0.0 && max.sigma[0] < 0.02, "{:?}", max.sigma);
    let timeout = param(&r, "sensors.range_timeout_reading");
    assert_eq!(
        (timeout.after.clone(), timeout.sigma.clone()),
        (vec![9999.0], vec![0.0])
    );
    // the fitted values load in a profile
    let mut text = with_value(
        DEFAULT_TOML,
        "sensors.range_noise",
        &format!("[{}, {}]", noise.after[0], noise.after[1]),
    );
    text = with_value(&text, "sensors.range_max", &max.after[0].to_string());
    let p = Profile::from_toml_str(&text).expect("loads");
    assert_eq!(p.sensors.range_noise, [noise.after[0], noise.after[1]]);
}

#[test]
fn the_reliable_maximum_is_bracketed_when_no_distance_drops_out_partly() {
    let mut g = Gauss(5);
    let distances = [0.2, 0.5, 1.0, 1.5, 2.0];
    let s = wall_session(&mut g, [0.003, 0.03], 1.8, &distances, 9999.0);
    // the default 1.5 m reads at 150 and times out at 200: consistent, kept
    let r = captures::analyze(std::slice::from_ref(&s), &Profile::cde_default());
    let max = param(&r, "sensors.range_max");
    assert_eq!(max.after, vec![1.5], "{}", max.note);
    assert!((max.sigma[0] - 0.5 / 12f64.sqrt()).abs() < 1e-9);
    // a profile saying 1.2 m is contradicted: the middle of the bracket
    let low = with_value(DEFAULT_TOML, "sensors.range_max", "1.2");
    let r = captures::analyze(
        std::slice::from_ref(&s),
        &Profile::from_toml_str(&low).unwrap(),
    );
    assert!((param(&r, "sensors.range_max").after[0] - 1.75).abs() < 1e-9);
    // reads everywhere: the limit is beyond the farthest distance
    let far = wall_session(&mut g, [0.003, 0.03], 2.5, &distances, 9999.0);
    let r = captures::analyze(&[far], &Profile::cde_default());
    let max = param(&r, "sensors.range_max");
    assert_eq!(max.after, vec![2.0]);
    assert!(max.sigma[0].is_nan());
    assert!(max.note.contains("beyond"), "{}", max.note);
}

#[test]
fn a_window_that_sees_something_else_does_not_place_the_reliable_maximum() {
    let mut g = Gauss(13);
    // a sensor good to 1.8 m reads the wall fully at 150 cm
    let mut s = wall_session(&mut g, [0.003, 0.03], 1.8, &[0.5, 1.0, 1.5], 9999.0);
    // at 200 cm a person stood 130 cm away: it reads, but not the wall
    let law = Law {
        noise: [0.003, 0.03],
        max: 1.8,
        timeout: 9999.0,
    };
    let rows = range_rows(&mut g, 100.0, 300, 1.3, &law, false);
    s.telemetry.get_mut("Range").unwrap().rows.extend(rows);
    s.meta.captures.push(capture(
        "range",
        "front_wall_200cm",
        100.0,
        110.0,
        json!({"sensor": "front", "target": "wall", "distance_cm": 200}),
    ));
    let r = captures::analyze(&[s], &Profile::cde_default());
    // nothing timed out on the wall and nothing read past 150 cm: the 1.5 m
    // limit is neither confirmed nor contradicted
    assert!(
        r.params.iter().all(|p| p.key != "sensors.range_max"),
        "{:?}",
        r.params
    );
    assert!(
        r.warnings.iter().any(|w| w.contains("front_wall_200cm")),
        "{:?}",
        r.warnings
    );
    let m = check(&r, "range.front.wall.200cm");
    assert_eq!(m.pass, Some(false));
    assert!(m.note.contains("off target"), "{}", m.note);
}

#[test]
fn ideal_sim_sessions_fit_no_noise() {
    let mut g = Gauss(17);
    let mut s = wall_session(&mut g, [0.0, 0.0], 1.5, &[0.2, 0.5, 1.0, 2.0], 9999.0);
    s.meta.source = calibration::session::Source::Sim;
    s.meta.sim = Some(calibration::session::SimInfo {
        profile: "cde-default".into(),
        realism: "ideal".into(),
        seed: 1,
    });
    let mut c = colour_session(&mut g);
    c.meta.sim = s.meta.sim.clone();
    let r = captures::analyze(&[s, c], &Profile::cde_default());
    for key in ["sensors.range_noise", "sensors.color_spread"] {
        assert!(
            r.params.iter().all(|p| p.key != key),
            "{key}: {:?}",
            r.params
        );
    }
    assert!(
        r.warnings.iter().any(|w| w.contains("Ideal")),
        "{:?}",
        r.warnings
    );
    // the limits are still read
    assert!(
        r.params
            .iter()
            .any(|p| p.key == "sensors.range_timeout_reading")
    );
}

#[test]
fn the_timeout_reading_is_whatever_the_sensor_reports_with_nothing_in_view() {
    let mut g = Gauss(9);
    let s = wall_session(&mut g, [0.003, 0.03], 1.5, &[0.5, 2.0], 8190.0);
    let r = captures::analyze(&[s], &Profile::cde_default());
    let t = param(&r, "sensors.range_timeout_reading");
    assert_eq!(t.unit, "mm");
    assert_eq!(
        (t.before.clone(), t.after.clone()),
        (vec![9999.0], vec![8190.0])
    );
    // the 200 cm window has no reading at all
    let m = check(&r, "range.front.wall.200cm");
    assert_eq!((m.value, m.pass), (None, None));
    assert!(m.note.contains("no reading"), "{}", m.note);
}

#[test]
fn a_bottom_sensor_reading_zero_while_landed_is_flagged_not_fitted() {
    let rows: Vec<Vec<f64>> = (0..100)
        .map(|i| vec![i as f64 * 0.05, f64::NAN, 0.0, 120.0, 0.0, 0.0, 0.0, 0.0])
        .collect();
    let caps = vec![capture(
        "range",
        "floor_50cm",
        0.0,
        5.0,
        json!({"sensor": "bottom", "target": "floor", "distance_cm": 50}),
    )];
    let s = session(caps, vec![("Range", table(&RANGE_COLS, rows))]);
    let r = captures::analyze(&[s], &Profile::cde_default());
    assert!(
        r.warnings
            .iter()
            .any(|w| w.contains("bottom") && w.contains("0")),
        "{:?}",
        r.warnings
    );
    assert!(r.params.iter().all(|p| p.key != "sensors.range_noise"));
    let m = check(&r, "range.bottom.floor.50cm");
    assert_eq!(m.value, None);
}

#[test]
fn bottom_windows_over_the_floor_feed_the_noise_fit_with_the_floor_reach() {
    // a dark carpet halves the reach (ir 0.25): the share of the noise law
    // is d / (1.5 * 0.5)
    let mut g = Gauss(21);
    let mut rows = Vec::new();
    let mut caps = Vec::new();
    for (i, d) in [0.2, 0.4, 0.6].iter().enumerate() {
        let t0 = 20.0 * i as f64;
        let law = Law {
            noise: [0.004, 0.04],
            max: 0.75,
            timeout: 9999.0,
        };
        rows.extend(range_rows(&mut g, t0, 400, *d, &law, true));
        caps.push(capture(
            "range",
            &format!("floor_{}cm", d * 100.0),
            t0,
            t0 + 15.0,
            json!({"sensor": "bottom", "target": "floor", "distance_cm": d * 100.0}),
        ));
    }
    let mut s = session(caps, vec![("Range", table(&RANGE_COLS, rows))]);
    s.meta.venue.floor = "dark_carpet".into();
    let r = captures::analyze(&[s], &Profile::cde_default());
    let noise = param(&r, "sensors.range_noise");
    assert!((noise.after[0] - 0.004).abs() < 0.001, "{:?}", noise.after);
    assert!((noise.after[1] - 0.04).abs() < 0.01, "{:?}", noise.after);
    assert!(
        r.params.iter().all(|p| p.key != "sensors.range_max"),
        "walls only"
    );
}

// ------------------------------------------------------------------ controller

const JOY_COLS: [&str; 8] = [
    "left_x",
    "left_y",
    "left_direction",
    "left_event",
    "right_x",
    "right_y",
    "right_direction",
    "right_event",
];

fn direction(x: f64, y: f64, p: &Profile) -> f64 {
    f64::from(device_emulator::inputs::direction(x as i8, y as i8, &p.controller).raw())
}

fn joy_row(t: f64, s: [f64; 4], p: &Profile) -> Vec<f64> {
    vec![
        t,
        f64::NAN,
        s[0],
        s[1],
        direction(s[0], s[1], p),
        0.0,
        s[2],
        s[3],
        direction(s[2], s[3], p),
        0.0,
    ]
}

/// a controller session: centre 10 s, a slow sweep of each axis, every
/// measured button tapped and held. `limits` builds the direction bytes
/// (the profile's own by default)
fn controller_session(
    centre: [f64; 4],
    travel_max: f64,
    buttons: &[u16],
    limits: &Profile,
) -> Session {
    let mut joy = Vec::new();
    let mut t = 0.0;
    for _ in 0..250 {
        joy.push(joy_row(t, centre, limits));
        t += 0.04;
    }
    let travel_start = 20.0;
    t = travel_start;
    for axis in 0..4 {
        let mut v = -100.0;
        while v <= travel_max {
            let mut s = [0.0; 4];
            s[axis] = v;
            joy.push(joy_row(t, s, limits));
            t += 0.04;
            v += 1.0;
        }
    }
    let travel_end = t;
    let mut btn = Vec::new();
    let mut t = 100.0;
    for b in buttons {
        let b = f64::from(*b);
        btn.push(vec![t, f64::NAN, b, 1.0]);
        btn.push(vec![t + 0.04, f64::NAN, b, 2.0]);
        btn.push(vec![t + 0.12, f64::NAN, b, 2.0]);
        btn.push(vec![t + 0.20, f64::NAN, b, 2.0]);
        btn.push(vec![t + 0.25, f64::NAN, b, 3.0]);
        t += 1.0;
    }
    let caps = vec![
        capture(
            "controller",
            "sticks_centre",
            0.0,
            10.0,
            json!({"step": "centre"}),
        ),
        capture(
            "controller",
            "sticks_full_travel",
            travel_start,
            travel_end,
            json!({"step": "travel"}),
        ),
        capture(
            "controller",
            "buttons",
            100.0,
            t,
            json!({"step": "buttons"}),
        ),
    ];
    session(
        caps,
        vec![
            ("Joystick", table(&JOY_COLS, joy)),
            ("Button", table(&["button", "event"], btn)),
        ],
    )
}

/// the 11 button codes measured on 2026-12-08 (docs/hardware-notes.md)
const MEASURED: [u16; 11] = [
    0x0001, 0x0002, 0x0004, 0x0008, 0x0010, 0x0040, 0x0080, 0x0100, 0x0200, 0x0400, 0x0800,
];

#[test]
fn a_controller_like_the_measured_one_passes_every_check() {
    let p = Profile::cde_default();
    let s = controller_session([0.0; 4], 100.0, &MEASURED, &p);
    let c = captures::collect(std::slice::from_ref(&s), &p);
    let travel = c.controller.travel.as_ref().expect("travel");
    assert_eq!((travel[0].min, travel[0].max), (-100.0, 100.0));
    assert_eq!(c.controller.all.as_ref().unwrap()[3].step, Some(1.0));
    assert_eq!(c.controller.middle_max, Some(29.0));
    assert_eq!(c.controller.edge_min, Some(51.0));
    assert_eq!(c.controller.buttons.len(), 11);
    let r = captures::analyze(&[s], &p);
    for axis in AXES {
        for kind in ["centre", "travel", "resolution"] {
            let m = check(&r, &format!("controller.{kind}.{axis}"));
            assert_eq!(m.pass, Some(true), "{m:?}");
        }
    }
    assert_eq!(check(&r, "controller.resolution.left_x").value, Some(1.0));
    for id in [
        "controller.direction_limits",
        "controller.joystick_push_interval",
        "controller.buttons.unknown",
        "controller.buttons.missing",
        "controller.button_first_press",
        "controller.button_repeat",
    ] {
        assert_eq!(check(&r, id).pass, Some(true), "{:?}", check(&r, id));
    }
    assert!(check(&r, "controller.buttons.missing").note.contains("L1"));
    assert!(r.params.is_empty(), "controller windows only check");
}

#[test]
fn an_off_centre_stick_short_travel_and_odd_buttons_fail_their_checks() {
    let p = Profile::cde_default();
    let mut buttons: Vec<u16> = MEASURED[..10].to_vec();
    buttons.push(0x1000);
    let s = controller_session([0.0, 0.0, 2.0, 0.0], 97.0, &buttons, &p);
    let r = captures::analyze(&[s], &p);
    let centre = check(&r, "controller.centre.right_x");
    assert_eq!((centre.value, centre.pass), (Some(2.0), Some(false)));
    assert_eq!(check(&r, "controller.centre.left_x").pass, Some(true));
    let travel = check(&r, "controller.travel.left_y");
    assert_eq!((travel.value, travel.pass), (Some(3.0), Some(false)));
    let unknown = check(&r, "controller.buttons.unknown");
    assert_eq!((unknown.value, unknown.pass), (Some(1.0), Some(false)));
    assert!(unknown.note.contains("0x1000"), "{}", unknown.note);
    let missing = check(&r, "controller.buttons.missing");
    assert_eq!((missing.value, missing.pass), (Some(1.0), Some(false)));
    assert!(missing.note.contains("P"), "{}", missing.note);
}

#[test]
fn direction_bytes_that_disagree_with_the_profile_limits_fail() {
    let p = Profile::cde_default();
    let other = Profile::from_toml_str(&with_value(
        &with_value(DEFAULT_TOML, "controller.stick_middle_limit", "20"),
        "controller.stick_edge_limit",
        "40",
    ))
    .unwrap();
    let s = controller_session([0.0; 4], 100.0, &MEASURED, &other);
    let c = captures::collect(std::slice::from_ref(&s), &p);
    assert_eq!(
        (c.controller.middle_max, c.controller.edge_min),
        (Some(20.0), Some(40.0))
    );
    let r = captures::analyze(&[s], &p);
    let m = check(&r, "controller.direction_limits");
    assert_eq!(m.pass, Some(false));
    assert!(m.note.contains("20") && m.note.contains("40"), "{}", m.note);
}

#[test]
fn slow_button_repeats_and_a_quick_sweep_are_caught() {
    let p = Profile::cde_default();
    let mut s = controller_session([0.0; 4], 100.0, &MEASURED, &p);
    // press repeats every 160 ms instead of 80
    let b = s.telemetry.get_mut("Button").unwrap();
    for r in &mut b.rows {
        let base = (r[0] - 100.0).floor() + 100.0;
        let dt = r[0] - base;
        if (dt - 0.12).abs() < 1e-6 {
            r[0] = base + 0.20;
        } else if (dt - 0.20).abs() < 1e-6 {
            r[0] = base + 0.36;
        } else if (dt - 0.25).abs() < 1e-6 {
            r[0] = base + 0.40;
        }
    }
    // keep only every 25th joystick sample: too few values to judge the step
    let j = s.telemetry.get_mut("Joystick").unwrap();
    j.rows = j.rows.iter().step_by(25).cloned().collect();
    let r = captures::analyze(&[s], &p);
    let rep = check(&r, "controller.button_repeat");
    assert_eq!(rep.pass, Some(false), "{rep:?}");
    assert!((rep.value.unwrap() - 100.0).abs() < 1e-6);
    let res = check(&r, "controller.resolution.left_x");
    assert_eq!((res.value, res.pass), (None, None), "{res:?}");
}

#[test]
fn a_button_window_naming_its_button_checks_the_code_it_sent() {
    // the routine's shape: one window per button, params.button its name,
    // three taps (Down, Press 40 ms later, Up)
    let mut rows = Vec::new();
    let mut caps = Vec::new();
    for (i, (name, code)) in [("L1", 0x0001u16), ("P", 0x0400)].iter().enumerate() {
        let t0 = 10.0 * i as f64;
        for k in 0..3 {
            let t = t0 + 1.0 + k as f64;
            rows.push(vec![t, f64::NAN, f64::from(*code), 1.0]);
            rows.push(vec![t + 0.04, f64::NAN, f64::from(*code), 2.0]);
            rows.push(vec![t + 0.1, f64::NAN, f64::from(*code), 3.0]);
        }
        caps.push(capture(
            "controller",
            &format!("button_{}", name.to_lowercase()),
            t0,
            t0 + 5.0,
            json!({"step": "buttons", "button": name}),
        ));
    }
    let s = session(caps, vec![("Button", table(&["button", "event"], rows))]);
    let r = captures::analyze(&[s], &Profile::cde_default());
    let l1 = check(&r, "controller.button.L1");
    assert_eq!((l1.value, l1.pass), (Some(0.0), Some(true)), "{l1:?}");
    let p = check(&r, "controller.button.P");
    assert_eq!(p.pass, Some(false));
    assert!(
        p.note.contains("0x0800") && p.note.contains("0x0400"),
        "{}",
        p.note
    );
    // taps only: first presses, but no repeats to time
    assert_eq!(check(&r, "controller.button_first_press").pass, Some(true));
    assert_eq!(check(&r, "controller.button_repeat").value, None);
}

#[test]
fn requested_joystick_packets_dont_count_as_the_push_stream() {
    let p = Profile::cde_default();
    let mut s = controller_session([0.0; 4], 100.0, &MEASURED, &p);
    let j = s.telemetry.get_mut("Joystick").unwrap();
    for r in &mut j.rows {
        r[1] = r[0] - 0.0003;
    }
    let r = captures::analyze(&[s], &p);
    let m = check(&r, "controller.joystick_push_interval");
    assert_eq!(m.value, None);
}

// ------------------------------------------------------------------ general

#[test]
fn captures_of_every_kind_in_one_session_and_odd_records_are_reported() {
    let mut g = Gauss(1);
    let p = Profile::cde_default();
    let mut s = colour_session(&mut g);
    s.meta
        .captures
        .push(capture("smell", "x", 0.0, 1.0, json!({})));
    s.meta.captures.push(capture(
        "range",
        "wall_50cm",
        0.0,
        1.0,
        json!({"distance_cm": 50}),
    ));
    let r = captures::analyze(&[s], &p);
    assert!(
        r.warnings.iter().any(|w| w.contains("smell")),
        "{:?}",
        r.warnings
    );
    assert!(
        r.warnings
            .iter()
            .any(|w| w.contains("wall_50cm") && w.contains("Range")),
        "a range window without a Range table: {:?}",
        r.warnings
    );
}

// ------------------------------------------------------------------ sim-made capture sessions

const CAPTURE_PHASES: [&str; 4] = [
    "capture-color",
    "capture-range-front",
    "capture-range-bottom",
    "capture-controller",
];

fn synth_captures(profile: &Profile, realism: sim_core::Realism, phases: &[&str]) -> Session {
    let opts = calibration::synth::SynthOptions {
        realism,
        seed: 5,
        phases: phases.iter().map(|p| p.to_string()).collect(),
        ..calibration::synth::SynthOptions::default()
    };
    calibration::synth::synthesize(profile, &calibration::Routine::bundled(), &opts).expect("synth")
}

#[test]
fn a_synth_capture_session_reads_back_the_profile_it_was_made_with() {
    let base = Profile::cde_default();
    let s = synth_captures(&base, sim_core::Realism::Realistic, &CAPTURE_PHASES);
    let r = captures::analyze(&[s], &base);
    // colour: every surface with a class is named right, and the table
    // holds the bundled readings the sim drew
    for label in [
        "pad_red_ring",
        "pad_blue_ring",
        "track_green",
        "track_blue",
        "track_yellow",
        "floor",
    ] {
        for sensor in ["front", "rear"] {
            let m = check(&r, &format!("color.{label}.{sensor}_class"));
            assert_eq!(m.pass, Some(true), "{m:?}");
        }
    }
    let text = r.colors_toml.as_deref().expect("a colour table");
    ColorModel::from_surface_table(text).expect("sim-core loads it");
    let table = SurfaceTable::parse(text).expect("device-emulator loads it");
    let bundled = SurfaceTable::bundled();
    for class in ["red", "blue", "green", "yellow"] {
        assert_eq!(table.get(class), bundled.get(class), "{class}\n{text}");
    }
    let spread = param(&r, "sensors.color_spread");
    for (got, want) in spread.after.iter().zip(&spread.before) {
        assert!(
            (got / want - 1.0).abs() < 0.2,
            "{:?} vs {:?}",
            spread.after,
            spread.before
        );
    }
    // range: the noise law and the limit come back
    let noise = param(&r, "sensors.range_noise");
    assert!(
        (noise.after[0] / 0.003 - 1.0).abs() < 0.3,
        "{:?} {}",
        noise.after,
        noise.note
    );
    assert!(
        (noise.after[1] / 0.03 - 1.0).abs() < 0.3,
        "{:?} {}",
        noise.after,
        noise.note
    );
    let max = param(&r, "sensors.range_max");
    assert!(
        (max.after[0] - 1.5).abs() < 0.03,
        "{:?} {}",
        max.after,
        max.note
    );
    assert_eq!(
        param(&r, "sensors.range_timeout_reading").after,
        vec![9999.0]
    );
    for d in [20, 50, 100] {
        let m = check(&r, &format!("range.front.wall.{d}cm"));
        assert_eq!(m.pass, Some(true), "{m:?}");
    }
    // the bottom sensor reads 0 while landed
    assert!(
        r.warnings
            .iter()
            .any(|w| w.contains("bottom range read exactly 0"))
    );
    // controller: centre, travel, every button with its code, the timings
    for axis in AXES {
        for kind in ["centre", "travel"] {
            let m = check(&r, &format!("controller.{kind}.{axis}"));
            assert_eq!(m.pass, Some(true), "{m:?}");
        }
    }
    for id in [
        "controller.buttons.missing",
        "controller.buttons.unknown",
        "controller.button.L1",
        "controller.button.P",
        "controller.joystick_push_interval",
        "controller.button_first_press",
    ] {
        assert_eq!(check(&r, id).pass, Some(true), "{:?}", check(&r, id));
    }
}

#[test]
fn a_synth_capture_session_made_with_a_secret_profile_gives_it_back() {
    let secret = Profile::from_toml_str(&with_value(
        &with_value(
            &with_value(DEFAULT_TOML, "sensors.range_noise", "[0.005, 0.045]"),
            "sensors.range_max",
            "1.52",
        ),
        "sensors.color_spread",
        "[6.0, 4.5, 4.5, 4.5]",
    ))
    .unwrap();
    let s = synth_captures(
        &secret,
        sim_core::Realism::Realistic,
        &["capture-color", "capture-range-front"],
    );
    let r = captures::analyze(&[s], &Profile::cde_default());
    let noise = param(&r, "sensors.range_noise");
    assert!(
        (noise.after[0] / 0.005 - 1.0).abs() < 0.3,
        "{:?} {}",
        noise.after,
        noise.note
    );
    assert!(
        (noise.after[1] / 0.045 - 1.0).abs() < 0.3,
        "{:?} {}",
        noise.after,
        noise.note
    );
    let max = param(&r, "sensors.range_max");
    assert!(
        (max.after[0] - 1.52).abs() < 0.03,
        "{:?} {}",
        max.after,
        max.note
    );
    let spread = param(&r, "sensors.color_spread");
    for (got, want) in spread.after.iter().zip([6.0, 4.5, 4.5, 4.5]) {
        assert!((got / want - 1.0).abs() < 0.2, "{:?}", spread.after);
    }
}

#[test]
fn an_ideal_synth_capture_session_names_every_class_and_fits_no_noise() {
    let base = Profile::cde_default();
    let s = synth_captures(
        &base,
        sim_core::Realism::Ideal,
        &["capture-color", "capture-range-front"],
    );
    let r = captures::analyze(&[s], &base);
    for m in r.checks.iter().filter(|m| m.id.starts_with("color.")) {
        assert!(m.pass != Some(false), "{m:?}");
    }
    assert!(r.params.iter().all(|p| p.key != "sensors.range_noise"));
    assert!(r.params.iter().all(|p| p.key != "sensors.color_spread"));
    // ideal readings sit exactly on the taped distance
    let m = check(&r, "range.front.wall.100cm");
    assert_eq!(m.value, Some(0.0), "{m:?}");
}
