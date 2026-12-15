//! no-fly captures: colour sensor readings on each official surface under
//! the team's lighting, range readings at measured distances from walls,
//! gate posts, the net and the floor, and raw controller values.
//!
//! a capture window is a session `CaptureRecord` (kind color, range or
//! controller, t_start..t_end, params) over the telemetry tables CardColor,
//! Range, Joystick and Button. `collect` turns the windows into statistics,
//! `analyze` turns those into
//! - checks (Metric): the firmware's colour class per surface, the range
//!   reading per target and distance, the controller's centre, travel,
//!   resolution, direction bytes, button codes and timing
//! - fitted profile parameters (group SensorNoise): the colour spread of the
//!   plain floor, range noise, the reliable range maximum and the timeout
//!   reading
//! - a surface-colors.toml for this drone and lighting.
//!
//! docs/captures.md describes the params each window needs and every rule.
//!
//! owner: captures (M6 agent C). CaptureResult and `analyze` are pinned by
//! the groundwork (report and app read them).

use crate::fit::FittedParam;
use crate::groups::GroupId;
use crate::metrics::Metric;
use crate::session::{CaptureRecord, Session, Table};
use cde_protocol::enums::{ButtonEvent, button};
use sim_core::Profile;
use sim_core::command::STICK_MAX;
use sim_core::sensors::color::{ColorClass, Hsvl, SURFACE_COLORS_TOML};
use sim_core::sensors::floors::FLOORS_TOML;
use std::collections::{BTreeMap, BTreeSet};

/// what the captures say
#[derive(Clone, Debug, Default)]
pub struct CaptureResult {
    /// profile parameters the captures measure (range sensor noise and
    /// bias, ...), written into the profile like the fit's
    pub params: Vec<FittedParam>,
    /// a surface-colors.toml for this drone and lighting (same format as
    /// profiles/surface-colors.toml), None without colour captures
    pub colors_toml: Option<String>,
    /// checks against the profile (controller centre and travel, colour
    /// classes the firmware picked, ...)
    pub checks: Vec<Metric>,
    pub warnings: Vec<String>,
}

// ---------------------------------------------------------------- thresholds

/// % of readings whose firmware class may differ from the surface's expected
/// class. assumed: sim-core's classifier names 90 to 100 % of readings right
/// in Realistic mode (docs/sensors.md), so a real surface named worse than
/// that is worth a look
pub const MAX_WRONG_CLASS_PCT: f64 = 10.0;

/// readings needed before a spread is written into a profile. assumed: the
/// standard deviation of a standard deviation is about sd / sqrt(2 n), so
/// 16 % at 20 readings
pub const MIN_SPREAD_SAMPLES: usize = 20;

/// mm: range values at or above this are the sensor's no-reading code, not a
/// distance. assumed: more than twice both the routine's farthest target
/// (200 cm) and the published 1.5 m reach. the measured code is 9999
pub const NO_READING_MIN_MM: f64 = 4000.0;

/// m: the Range packet carries whole millimetres
const RANGE_QUANTUM_M: f64 = 0.001;

/// range readings further than this many robust standard deviations from a
/// window's median are outliers (a finger or the floor in the cone).
/// assumed: 5 sigma keeps every honest reading of a normal sample
pub const OUTLIER_SIGMAS: f64 = 5.0;

/// median absolute deviation to standard deviation, normal data
const MAD_TO_SD: f64 = 1.4826;

/// windows whose dropout share is above this stay out of the noise fit.
/// assumed: past it the readings are cut at the limit and their spread shrinks
pub const MAX_NOISE_DROPOUT: f64 = 0.1;

/// a wall window whose dropout share lies inside this band places the
/// reliable maximum directly: the noise straddles the limit. assumed: at
/// least 5 % of the samples on either side
pub const PARTIAL_DROPOUT: [f64; 2] = [0.05, 0.95];

/// a window "reads" when fewer than this share of its samples drop out
const READS_BELOW_DROPOUT: f64 = 0.5;

/// cm a window's mean range reading may sit from the taped distance.
/// assumed: a drone placed by hand against a tape measure is good to about
/// 1 to 2 cm
pub const RANGE_PLACEMENT_CM: f64 = 2.0;

/// cm: a window whose median reading is further than this from the taped
/// distance saw something else (the floor, a hand) and doesn't place the
/// reliable maximum. assumed: five times the placement tolerance
pub const OFF_TARGET_CM: f64 = 10.0;

/// targets the range sensors' reach model knows: a wall is sim-core's
/// reference target (reflectivity 1), the floor reflects its floors.toml
/// infrared reflectivity. gate posts and netting have no reach prediction
const REFERENCE_TARGETS: [&str; 2] = ["wall", "floor"];

/// stick value with the sticks centred. measured: exactly 0 with no jitter
/// (docs/hardware-notes.md, 2026-12-08)
pub const STICK_CENTRE: f64 = 0.0;

/// smallest stick step. measured: steps of 1 (docs/hardware-notes.md)
pub const STICK_STEP: f64 = 1.0;

/// distinct values a sweep needs before its smallest gap says anything about
/// the step. 40 values spread at random over the 201 positions have no two
/// neighbours with a chance of 6e-5 when the step is 1
pub const MIN_DISTINCT_FOR_STEP: usize = 40;

/// % a measured controller timing may differ from the profile's. assumed:
/// arrival times on the pc carry a few ms of usb and scheduler jitter
pub const TIMING_TOLERANCE_PCT: f64 = 25.0;

/// samples needed for a timing check. assumed: fewer give a median that a
/// single late packet can move
pub const MIN_TIMING_SAMPLES: usize = 5;

/// fitted values are rounded to these steps, far below their uncertainty,
/// so the written profile stays readable
const ROUND_RANGE_NOISE_M: f64 = 1e-4;
const ROUND_RANGE_MAX_M: f64 = 1e-3;
const ROUND_COLOR_SPREAD: f64 = 1e-2;

/// the button codes measured on the real controller in LINK mode
/// (docs/hardware-notes.md, 2026-12-08), with their names
const MEASURED_BUTTONS: [(u16, &str); 11] = [
    (button::FRONT_LEFT_TOP, "L1"),
    (button::FRONT_LEFT_BOTTOM, "L2"),
    (button::FRONT_RIGHT_TOP, "R1"),
    (button::FRONT_RIGHT_BOTTOM, "R2"),
    (button::TOP_LEFT, "H"),
    (button::MID_UP, "Up"),
    (button::MID_LEFT, "Left"),
    (button::MID_RIGHT, "Right"),
    (button::MID_DOWN, "Down"),
    (button::BOTTOM_LEFT, "S"),
    (button::BOTTOM_RIGHT, "P"),
];

/// in the library's button flags but never seen on hardware (power)
const LIBRARY_ONLY_BUTTONS: [(u16, &str); 1] = [(button::TOP_RIGHT, "Power")];

/// the CardColor columns: front H S V L, rear H S V L, front and rear class
const CARD_COLUMNS: [&str; 10] = [
    "hsvl_0_0", "hsvl_0_1", "hsvl_0_2", "hsvl_0_3", "hsvl_1_0", "hsvl_1_1", "hsvl_1_2", "hsvl_1_3",
    "color_0", "color_1",
];

// ---------------------------------------------------------------- statistics types

/// HSVL statistics of one colour sensor
#[derive(Clone, Debug, PartialEq, Default)]
pub struct HsvlStats {
    pub n: usize,
    /// circular mean hue, mean S V L
    pub mean: Hsvl,
    /// circular standard deviation of the hue (deg), standard deviation of S V L
    pub sd: Hsvl,
    /// circular mean hue, median S V L: the centre the sim reads in Ideal mode
    pub center: Hsvl,
}

/// every colour window with one label, pooled over the sessions
#[derive(Clone, Debug, PartialEq, Default)]
pub struct ColorSurface {
    pub label: String,
    /// params.surface, else the label
    pub surface: String,
    /// the class the firmware should report on it (params.class, else from
    /// the surface name); None = not known, no class check
    pub expected: Option<ColorClass>,
    /// Session::name of each session it came from
    pub sessions: Vec<String>,
    /// capture windows pooled
    pub windows: usize,
    /// front, rear
    pub sensors: [HsvlStats; 2],
    /// raw readings, front and rear
    pub samples: [Vec<Hsvl>; 2],
    /// firmware class counts per sensor by CardColor index (0 unknown .. 8 black)
    pub classes: [[usize; 9]; 2],
    /// class values outside 0..=8
    pub odd_classes: [usize; 2],
    /// rows where everything was 0 (no reading)
    pub blank: usize,
}

/// which range sensor
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RangeSensor {
    Front,
    Bottom,
}

impl RangeSensor {
    /// the Range column and the name in ids
    pub fn name(self) -> &'static str {
        match self {
            RangeSensor::Front => "front",
            RangeSensor::Bottom => "bottom",
        }
    }

    fn from_name(s: &str) -> Option<RangeSensor> {
        match s.trim().to_lowercase().as_str() {
            "front" => Some(RangeSensor::Front),
            "bottom" => Some(RangeSensor::Bottom),
            _ => None,
        }
    }

    fn title(self) -> &'static str {
        match self {
            RangeSensor::Front => "Front",
            RangeSensor::Bottom => "Bottom",
        }
    }
}

/// the range windows of one sensor, target and distance, pooled over the
/// sessions
#[derive(Clone, Debug, PartialEq)]
pub struct RangeWindow {
    pub sensor: RangeSensor,
    /// "wall", "gate_post", "net", "floor", ...
    pub target: String,
    /// m, from the sensor face to the target
    pub distance_m: f64,
    pub labels: Vec<String>,
    pub sessions: Vec<String>,
    pub windows: usize,
    /// venue floor of the first session (floors.toml key)
    pub floor: String,
    /// m, every real reading (no timeouts, no blanks), outliers included
    pub readings_m: Vec<f64>,
    /// readings more than OUTLIER_SIGMAS robust deviations from the median
    pub outliers: usize,
    /// timeouts (the no-reading value)
    pub no_reading: usize,
    /// the no-reading values seen, mm -> count
    pub no_reading_codes: BTreeMap<i64, usize>,
    /// readings of exactly 0 (the bottom sensor while landed)
    pub blank: usize,
    /// m, over the readings without outliers (NaN when there are none)
    pub mean_m: f64,
    pub sd_m: f64,
    pub median_m: f64,
}

impl RangeWindow {
    /// share of samples with no reading (timeouts over readings plus
    /// timeouts; blanks don't count)
    pub fn dropout(&self) -> f64 {
        let n = self.readings_m.len() + self.no_reading;
        if n == 0 {
            f64::NAN
        } else {
            self.no_reading as f64 / n as f64
        }
    }

    /// readings left after the outliers
    pub fn kept(&self) -> usize {
        self.readings_m.len() - self.outliers
    }

    fn samples(&self) -> usize {
        self.readings_m.len() + self.no_reading
    }

    /// readings, and their median within OFF_TARGET_CM of the taped distance
    pub fn on_target(&self) -> bool {
        self.kept() > 0 && (self.median_m - self.distance_m).abs() * 100.0 <= OFF_TARGET_CM
    }

    fn id(&self) -> String {
        format!(
            "range.{}.{}.{}cm",
            self.sensor.name(),
            self.target,
            fmt_num(self.distance_m * 100.0)
        )
    }
}

/// statistics of one stick axis
#[derive(Clone, Debug, PartialEq, Default)]
pub struct AxisStats {
    pub n: usize,
    pub min: f64,
    pub max: f64,
    pub mean: f64,
    pub max_abs: f64,
    /// distinct values seen
    pub distinct: usize,
    /// smallest gap between two distinct values (None with fewer than two)
    pub step: Option<f64>,
}

/// the Joystick columns of the four axes, in check order
pub const AXES: [&str; 4] = ["left_x", "left_y", "right_x", "right_y"];

/// what the controller windows saw
#[derive(Clone, Debug, PartialEq, Default)]
pub struct ControllerCapture {
    pub windows: usize,
    /// sticks centred: per axis in AXES order
    pub centre: Option<[AxisStats; 4]>,
    /// full travel windows
    pub travel: Option<[AxisStats; 4]>,
    /// every joystick sample of every controller window
    pub all: Option<[AxisStats; 4]>,
    /// stick blocks whose direction byte was compared with the profile limits
    pub direction_samples: usize,
    pub direction_mismatches: usize,
    /// largest |axis| the controller still called the middle, smallest it
    /// called an edge (both sticks, both axes)
    pub middle_max: Option<f64>,
    pub edge_min: Option<f64>,
    /// s between pushed (unrequested) Joystick packets
    pub push_intervals: Vec<f64>,
    /// button bits seen -> events with that bit set
    pub buttons: BTreeMap<u16, usize>,
    /// windows naming one button (params.button): name -> codes seen on Down
    /// (or any event when no Down arrived) -> count
    pub named_buttons: BTreeMap<String, BTreeMap<u16, usize>>,
    /// s from Down to the first Press
    pub first_press: Vec<f64>,
    /// s between Press repeats
    pub repeats: Vec<f64>,
}

/// everything the capture windows of the sessions hold
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Captures {
    pub colors: Vec<ColorSurface>,
    pub ranges: Vec<RangeWindow>,
    pub controller: ControllerCapture,
    pub warnings: Vec<String>,
}

// ---------------------------------------------------------------- collect

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Color,
    Range,
    Controller,
}

fn kind_of(s: &str) -> Option<Kind> {
    match s.trim().to_lowercase().as_str() {
        "color" | "colour" => Some(Kind::Color),
        "range" => Some(Kind::Range),
        "controller" => Some(Kind::Controller),
        _ => None,
    }
}

/// reads every capture window of the sessions into statistics
pub fn collect(sessions: &[Session], base: &Profile) -> Captures {
    let mut out = Captures::default();
    let mut colors: BTreeMap<String, ColorSurface> = BTreeMap::new();
    let mut ranges: BTreeMap<(RangeSensor, String, i64), RangeWindow> = BTreeMap::new();
    let mut ctl = ControllerAcc::default();
    let mut lightings = BTreeSet::new();
    let mut any = false;
    for s in sessions {
        let name = s.name();
        let w = &mut out.warnings;
        for rec in &s.meta.captures {
            any = true;
            match kind_of(&rec.kind) {
                Some(Kind::Color) => {
                    lightings.insert(s.meta.venue.lighting.clone());
                    color_window(s, &name, rec, &mut colors, w);
                }
                Some(Kind::Range) => range_window(s, &name, rec, &mut ranges, w),
                Some(Kind::Controller) => ctl.window(s, &name, rec, base, w),
                None => w.push(format!(
                    "{name}: capture {} has kind '{}', not color, range or controller; ignored",
                    rec.label, rec.kind
                )),
            }
        }
    }
    if !any {
        out.warnings
            .push("no capture windows in these sessions (session.json captures is empty)".into());
    }
    if lightings.len() > 1 {
        let l: Vec<String> = lightings.into_iter().collect();
        out.warnings.push(format!(
            "colour captures come from different lighting ({}); the surface table mixes them",
            l.join(", ")
        ));
    }
    for mut c in colors.into_values() {
        c.sensors = [hsvl_stats(&c.samples[0]), hsvl_stats(&c.samples[1])];
        out.colors.push(c);
    }
    for mut r in ranges.into_values() {
        range_stats(&mut r);
        if r.sensor == RangeSensor::Bottom && r.blank > 0 && r.kept() == 0 {
            out.warnings.push(format!(
                "bottom range read exactly 0 in {} samples of {} and never a distance: the \
                 firmware reports 0 while the drone is landed (flight state Ready), even held \
                 up by hand (docs/sensors.md), so these windows carry no distance",
                r.blank,
                r.labels.join(", ")
            ));
        }
        out.ranges.push(r);
    }
    out.controller = ctl.finish();
    out
}

fn rows_in<'a>(t: &'a Table, rec: &CaptureRecord) -> impl Iterator<Item = &'a [f64]> + 'a {
    let (a, b) = (rec.t_start, rec.t_end);
    t.rows
        .iter()
        .filter(move |r| r.first().is_some_and(|t| *t >= a && *t <= b))
        .map(|r| r.as_slice())
}

fn cell(r: &[f64], i: usize) -> f64 {
    r.get(i).copied().unwrap_or(f64::NAN)
}

fn param_str(rec: &CaptureRecord, key: &str) -> Option<String> {
    match rec.params.get(key)? {
        serde_json::Value::String(s) => Some(s.trim().to_string()).filter(|s| !s.is_empty()),
        serde_json::Value::Number(n) => Some(n.to_string()),
        _ => None,
    }
}

fn param_f64(rec: &CaptureRecord, key: &str) -> Option<f64> {
    let v = match rec.params.get(key)? {
        serde_json::Value::Number(n) => n.as_f64(),
        serde_json::Value::String(s) => s.trim().parse().ok(),
        _ => None,
    };
    v.filter(|x| x.is_finite())
}

/// a name's words: "Track-Light Blue" -> ["track", "light", "blue"]
fn words(name: &str) -> Vec<String> {
    name.trim()
        .to_lowercase()
        .split(['_', '-', ' '])
        .filter(|w| !w.is_empty())
        .map(str::to_string)
        .collect()
}

fn is_floor(name: &str) -> bool {
    words(name).iter().any(|w| w == "floor")
}

// ---------------------------------------------------------------- colour windows

/// the expected class of a surface name: a class name, a name ending in one
/// ("pad_red", "track_light_blue"), or a floor (no class)
fn class_from_name(name: &str) -> Option<ColorClass> {
    if let Some(c) = ColorClass::from_name(name) {
        return Some(c);
    }
    if is_floor(name) {
        return Some(ColorClass::Unknown);
    }
    let key = words(name).join("_").replace("lightblue", "light_blue");
    let mut classes = ColorClass::COLORS.to_vec();
    // longest first, so light_blue wins over blue
    classes.sort_by_key(|c| std::cmp::Reverse(c.name().len()));
    classes
        .into_iter()
        .find(|c| key.ends_with(&format!("_{}", c.name())))
}

fn expected_class(rec: &CaptureRecord, session: &str, w: &mut Vec<String>) -> Option<ColorClass> {
    if let Some(c) = param_str(rec, "class").or_else(|| param_str(rec, "expected_class")) {
        let class = ColorClass::from_name(&c);
        if class.is_none() {
            w.push(format!(
                "{session}: colour window {}: class '{c}' is not a colour class (unknown, white, \
                 red, yellow, green, light_blue, blue, purple, black); no class check",
                rec.label
            ));
        }
        return class;
    }
    let surface = param_str(rec, "surface").unwrap_or_else(|| rec.label.clone());
    class_from_name(&surface).or_else(|| class_from_name(&rec.label))
}

fn color_window(
    s: &Session,
    session: &str,
    rec: &CaptureRecord,
    colors: &mut BTreeMap<String, ColorSurface>,
    w: &mut Vec<String>,
) {
    let Some(t) = s.table("CardColor") else {
        w.push(format!(
            "{session}: colour window {} but the session has no CardColor table",
            rec.label
        ));
        return;
    };
    let Some(cols) = CARD_COLUMNS
        .iter()
        .map(|c| t.col(c))
        .collect::<Option<Vec<usize>>>()
    else {
        w.push(format!(
            "{session}: the CardColor table lacks some of {}",
            CARD_COLUMNS.join(", ")
        ));
        return;
    };
    let expected = expected_class(rec, session, w);
    let entry = colors
        .entry(rec.label.clone())
        .or_insert_with(|| ColorSurface {
            label: rec.label.clone(),
            surface: param_str(rec, "surface").unwrap_or_else(|| rec.label.clone()),
            expected,
            ..ColorSurface::default()
        });
    if entry.expected != expected {
        w.push(format!(
            "{session}: colour window {} expects {}, an earlier one with that label {}; kept the first",
            rec.label,
            class_name(expected),
            class_name(entry.expected)
        ));
    }
    if !entry.sessions.iter().any(|n| n == session) {
        entry.sessions.push(session.to_string());
    }
    entry.windows += 1;
    let mut readings = 0;
    for r in rows_in(t, rec) {
        let v: Vec<f64> = cols.iter().map(|&i| cell(r, i)).collect();
        if v.iter().any(|x| !x.is_finite()) {
            continue;
        }
        if v.iter().all(|x| *x == 0.0) {
            entry.blank += 1;
            continue;
        }
        readings += 1;
        for k in 0..2 {
            entry.samples[k].push([v[4 * k], v[4 * k + 1], v[4 * k + 2], v[4 * k + 3]]);
            let c = v[8 + k];
            if (0.0..=8.0).contains(&c) && c.fract() == 0.0 {
                entry.classes[k][c as usize] += 1;
            } else {
                entry.odd_classes[k] += 1;
            }
        }
    }
    if readings == 0 {
        w.push(format!(
            "{session}: colour window {} ({}-{} s) has no CardColor readings",
            rec.label,
            fmt_num(rec.t_start),
            fmt_num(rec.t_end)
        ));
    }
}

fn class_name(c: Option<ColorClass>) -> &'static str {
    c.map_or("no class", ColorClass::name)
}

/// circular mean and standard deviation of hues (deg). the mean falls back
/// to the median when the hues cancel out (sim-core's center_of does the same)
fn circular(h: &[f64]) -> (f64, f64) {
    let (mut sx, mut sy) = (0.0, 0.0);
    for x in h {
        let (s, c) = x.to_radians().sin_cos();
        sx += c;
        sy += s;
    }
    let n = h.len() as f64;
    let mean = if sx.abs() + sy.abs() < 1e-9 {
        median(h)
    } else {
        sy.atan2(sx).to_degrees().rem_euclid(360.0)
    };
    let r = ((sx * sx + sy * sy).sqrt() / n).min(1.0);
    let sd = if r >= 1.0 {
        0.0
    } else {
        (-2.0 * r.max(f64::MIN_POSITIVE).ln()).sqrt().to_degrees()
    };
    (mean, sd)
}

fn mean(x: &[f64]) -> f64 {
    x.iter().sum::<f64>() / x.len() as f64
}

/// sample standard deviation (0 for one value)
fn sd(x: &[f64]) -> f64 {
    if x.len() < 2 {
        return 0.0;
    }
    let m = mean(x);
    (x.iter().map(|v| (v - m).powi(2)).sum::<f64>() / (x.len() - 1) as f64).sqrt()
}

fn median(x: &[f64]) -> f64 {
    let mut v = x.to_vec();
    v.sort_by(f64::total_cmp);
    match v.len() {
        0 => f64::NAN,
        n if n % 2 == 1 => v[n / 2],
        n => (v[n / 2 - 1] + v[n / 2]) / 2.0,
    }
}

fn hsvl_stats(samples: &[Hsvl]) -> HsvlStats {
    if samples.is_empty() {
        return HsvlStats {
            n: 0,
            mean: [f64::NAN; 4],
            sd: [f64::NAN; 4],
            center: [f64::NAN; 4],
        };
    }
    let ch = |j: usize| -> Vec<f64> { samples.iter().map(|s| s[j]).collect() };
    let (hm, hsd) = circular(&ch(0));
    let (s, v, l) = (ch(1), ch(2), ch(3));
    HsvlStats {
        n: samples.len(),
        mean: [hm, mean(&s), mean(&v), mean(&l)],
        sd: [hsd, sd(&s), sd(&v), sd(&l)],
        center: [hm, median(&s), median(&v), median(&l)],
    }
}

/// a centre in the packet's integer ranges, like sim-core rounds its readings
fn to_wire(h: Hsvl) -> [i64; 4] {
    let hue = h[0].rem_euclid(360.0).round();
    let hue = if hue >= 360.0 { 0.0 } else { hue };
    [
        hue as i64,
        h[1].round().clamp(0.0, 100.0) as i64,
        h[2].round().clamp(0.0, 100.0) as i64,
        h[3].round().clamp(0.0, 100.0) as i64,
    ]
}

// ---------------------------------------------------------------- range windows

/// "front_wall_50cm" -> 50
fn cm_from_label(label: &str) -> Option<f64> {
    words(label)
        .iter()
        .find_map(|w| w.strip_suffix("cm")?.parse::<f64>().ok())
}

/// "front_gate_post_50cm" -> "gate_post"
fn target_from_label(label: &str) -> Option<String> {
    let rest: Vec<String> = words(label)
        .into_iter()
        .filter(|w| w != "front" && w != "bottom" && cm_from_label(w).is_none())
        .collect();
    (!rest.is_empty()).then(|| rest.join("_"))
}

fn range_window(
    s: &Session,
    session: &str,
    rec: &CaptureRecord,
    ranges: &mut BTreeMap<(RangeSensor, String, i64), RangeWindow>,
    w: &mut Vec<String>,
) {
    let Some(t) = s.table("Range") else {
        w.push(format!(
            "{session}: range window {} but the session has no Range table",
            rec.label
        ));
        return;
    };
    let sensor = param_str(rec, "sensor")
        .and_then(|x| RangeSensor::from_name(&x))
        .or_else(|| {
            words(&rec.label)
                .iter()
                .find_map(|x| RangeSensor::from_name(x))
        });
    let Some(sensor) = sensor else {
        w.push(format!(
            "{session}: range window {} names no sensor (params.sensor front or bottom); ignored",
            rec.label
        ));
        return;
    };
    let Some(cm) = param_f64(rec, "distance_cm").or_else(|| cm_from_label(&rec.label)) else {
        w.push(format!(
            "{session}: range window {} has no distance (params.distance_cm); ignored",
            rec.label
        ));
        return;
    };
    if cm <= 0.0 {
        w.push(format!(
            "{session}: range window {} has distance {cm} cm; ignored",
            rec.label
        ));
        return;
    }
    let Some(ci) = t.col(sensor.name()) else {
        w.push(format!(
            "{session}: the Range table has no {} column",
            sensor.name()
        ));
        return;
    };
    let target = param_str(rec, "target")
        .map(|x| words(&x).join("_"))
        .or_else(|| target_from_label(&rec.label))
        .unwrap_or_else(|| "unknown".into());
    let key = (sensor, target.clone(), (cm * 10.0).round() as i64);
    let win = ranges.entry(key).or_insert_with(|| RangeWindow {
        sensor,
        target,
        distance_m: cm / 100.0,
        labels: Vec::new(),
        sessions: Vec::new(),
        windows: 0,
        floor: s.meta.venue.floor.clone(),
        readings_m: Vec::new(),
        outliers: 0,
        no_reading: 0,
        no_reading_codes: BTreeMap::new(),
        blank: 0,
        mean_m: f64::NAN,
        sd_m: f64::NAN,
        median_m: f64::NAN,
    });
    if win.target == "floor" && win.floor != s.meta.venue.floor {
        w.push(format!(
            "{session}: floor window {} is on {}, pooled with {} (the first session's floor sets the reach)",
            rec.label, s.meta.venue.floor, win.floor
        ));
    }
    win.windows += 1;
    if !win.labels.contains(&rec.label) {
        win.labels.push(rec.label.clone());
    }
    if !win.sessions.iter().any(|n| n == session) {
        win.sessions.push(session.to_string());
    }
    let mut samples = 0;
    for r in rows_in(t, rec) {
        let v = cell(r, ci);
        if !v.is_finite() {
            continue;
        }
        samples += 1;
        if v >= NO_READING_MIN_MM {
            win.no_reading += 1;
            *win.no_reading_codes.entry(v.round() as i64).or_insert(0) += 1;
        } else if v <= 0.0 {
            win.blank += 1;
        } else {
            win.readings_m.push(v / 1000.0);
        }
    }
    if samples == 0 {
        w.push(format!(
            "{session}: range window {} ({}-{} s) has no Range samples",
            rec.label,
            fmt_num(rec.t_start),
            fmt_num(rec.t_end)
        ));
    }
}

/// outliers by the median absolute deviation, then mean, sd and median of
/// the rest
fn range_stats(r: &mut RangeWindow) {
    if r.readings_m.is_empty() {
        return;
    }
    let med = median(&r.readings_m);
    let dev: Vec<f64> = r.readings_m.iter().map(|x| (x - med).abs()).collect();
    let robust = MAD_TO_SD * median(&dev);
    let cut = OUTLIER_SIGMAS * robust.max(RANGE_QUANTUM_M);
    let kept: Vec<f64> = r
        .readings_m
        .iter()
        .copied()
        .filter(|x| (x - med).abs() <= cut)
        .collect();
    r.outliers = r.readings_m.len() - kept.len();
    r.mean_m = mean(&kept);
    r.sd_m = sd(&kept);
    r.median_m = median(&kept);
}

/// infrared reflectivity of a floors.toml floor (the reference floor when
/// the key is unknown)
fn floor_ir(floor: &str) -> f64 {
    let Ok(doc) = FLOORS_TOML.parse::<toml_edit::DocumentMut>() else {
        return 1.0;
    };
    let get = |k: &str| {
        let v = doc.get(k)?.get("ir_reflectivity")?;
        v.as_float().or_else(|| v.as_integer().map(|i| i as f64))
    };
    get(floor).or_else(|| get("reference")).unwrap_or(1.0)
}

/// m: how far the sensor sees this window's target (sim-core sensors/range.rs
/// at the reference room light, straight on); None = no prediction
fn reach(r: &RangeWindow, range_max: f64) -> Option<f64> {
    match r.target.as_str() {
        "wall" => Some(range_max),
        "floor" => Some((range_max * floor_ir(&r.floor).max(0.0).sqrt()).min(range_max)),
        _ => None,
    }
}

/// the profile's noise law: sigma = near + (far - near) (d / reach)^2
fn noise_at(noise: [f64; 2], d: f64, reach: f64) -> f64 {
    let share = (d / reach.max(1e-6)).clamp(0.0, 1.0);
    noise[0] + (noise[1] - noise[0]) * share * share
}

// ---------------------------------------------------------------- controller windows

#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    Centre,
    Travel,
    Buttons,
    Other,
}

fn step_of(rec: &CaptureRecord) -> Step {
    let s = param_str(rec, "step")
        .unwrap_or_else(|| rec.label.clone())
        .to_lowercase();
    if s.contains("centre") || s.contains("center") {
        Step::Centre
    } else if s.contains("travel") {
        Step::Travel
    } else if s.contains("button") {
        Step::Buttons
    } else {
        Step::Other
    }
}

#[derive(Default)]
struct ControllerAcc {
    out: ControllerCapture,
    centre: [Vec<f64>; 4],
    travel: [Vec<f64>; 4],
    all: [Vec<f64>; 4],
}

const JOY_COLUMNS: [&str; 6] = [
    "left_x",
    "left_y",
    "left_direction",
    "right_x",
    "right_y",
    "right_direction",
];

impl ControllerAcc {
    fn window(
        &mut self,
        s: &Session,
        session: &str,
        rec: &CaptureRecord,
        base: &Profile,
        w: &mut Vec<String>,
    ) {
        self.out.windows += 1;
        let step = step_of(rec);
        let (joy, btn) = (s.table("Joystick"), s.table("Button"));
        if joy.is_none() && btn.is_none() {
            w.push(format!(
                "{session}: controller window {} but the session has no Joystick or Button table",
                rec.label
            ));
            return;
        }
        if let Some(t) = joy {
            match JOY_COLUMNS
                .iter()
                .map(|c| t.col(c))
                .collect::<Option<Vec<usize>>>()
            {
                Some(c) => self.joystick(t, &c, rec, step, base),
                None => w.push(format!(
                    "{session}: the Joystick table lacks some of {}",
                    JOY_COLUMNS.join(", ")
                )),
            }
        }
        if let Some(t) = btn {
            match (t.col("button"), t.col("event")) {
                (Some(b), Some(e)) => self.buttons(t, b, e, rec),
                _ => w.push(format!("{session}: the Button table lacks button or event")),
            }
        }
    }

    fn joystick(
        &mut self,
        t: &Table,
        c: &[usize],
        rec: &CaptureRecord,
        step: Step,
        base: &Profile,
    ) {
        let o = &mut self.out;
        let mut last_push: Option<f64> = None;
        for r in rows_in(t, rec) {
            let v = [cell(r, c[0]), cell(r, c[1]), cell(r, c[3]), cell(r, c[4])];
            if v.iter().any(|x| !x.is_finite()) {
                continue;
            }
            for a in 0..4 {
                self.all[a].push(v[a]);
                match step {
                    Step::Centre => self.centre[a].push(v[a]),
                    Step::Travel => self.travel[a].push(v[a]),
                    _ => {}
                }
            }
            for (x, y, d) in [(v[0], v[1], cell(r, c[2])), (v[2], v[3], cell(r, c[5]))] {
                if !d.is_finite() {
                    continue;
                }
                let d = d as u8;
                let want =
                    device_emulator::inputs::direction(x as i8, y as i8, &base.controller).raw();
                o.direction_samples += 1;
                if d != want {
                    o.direction_mismatches += 1;
                }
                if d == 0 {
                    continue;
                }
                // low nibble horizontal (x), high nibble vertical (y): 2 = middle, 1 or 4 = an edge
                for (val, nibble) in [(x, d & 0x0f), (y, d >> 4)] {
                    if nibble == 0x2 {
                        o.middle_max = Some(o.middle_max.map_or(val.abs(), |m| m.max(val.abs())));
                    } else if nibble == 0x1 || nibble == 0x4 {
                        o.edge_min = Some(o.edge_min.map_or(val.abs(), |m| m.min(val.abs())));
                    }
                }
            }
            if !cell(r, 1).is_finite() {
                let now = r[0];
                if let Some(p) = last_push {
                    o.push_intervals.push(now - p);
                }
                last_push = Some(now);
            }
        }
    }

    fn buttons(&mut self, t: &Table, bc: usize, ec: usize, rec: &CaptureRecord) {
        let o = &mut self.out;
        let named = param_str(rec, "button");
        let mut downs: BTreeMap<u16, usize> = BTreeMap::new();
        let mut any: BTreeMap<u16, usize> = BTreeMap::new();
        // per code: time of Down, time of the last Press
        let mut held: BTreeMap<u16, (Option<f64>, Option<f64>)> = BTreeMap::new();
        for r in rows_in(t, rec) {
            let (b, e) = (cell(r, bc), cell(r, ec));
            if !b.is_finite() || !(1.0..=f64::from(u16::MAX)).contains(&b) {
                continue;
            }
            let code = b as u16;
            for bit in (0..16).map(|i| 1u16 << i).filter(|bit| code & bit != 0) {
                *o.buttons.entry(bit).or_insert(0) += 1;
            }
            *any.entry(code).or_insert(0) += 1;
            let event = e
                .is_finite()
                .then(|| ButtonEvent::from_raw(e as u8))
                .flatten();
            let now = r[0];
            match event {
                Some(ButtonEvent::Down) => {
                    *downs.entry(code).or_insert(0) += 1;
                    held.insert(code, (Some(now), None));
                }
                Some(ButtonEvent::Press) => {
                    let h = held.entry(code).or_insert((None, None));
                    match *h {
                        (Some(d), None) => o.first_press.push(now - d),
                        (_, Some(p)) => o.repeats.push(now - p),
                        _ => {}
                    }
                    h.1 = Some(now);
                }
                Some(ButtonEvent::Up) => {
                    held.remove(&code);
                }
                _ => {}
            }
        }
        if let Some(n) = named {
            let seen = if downs.is_empty() { any } else { downs };
            let e = o.named_buttons.entry(n).or_default();
            for (code, k) in seen {
                *e.entry(code).or_insert(0) += k;
            }
        }
    }

    fn finish(self) -> ControllerCapture {
        let stats = |v: &[Vec<f64>; 4]| -> Option<[AxisStats; 4]> {
            (!v[0].is_empty()).then(|| {
                [
                    axis_stats(&v[0]),
                    axis_stats(&v[1]),
                    axis_stats(&v[2]),
                    axis_stats(&v[3]),
                ]
            })
        };
        ControllerCapture {
            centre: stats(&self.centre),
            travel: stats(&self.travel),
            all: stats(&self.all),
            ..self.out
        }
    }
}

fn axis_stats(v: &[f64]) -> AxisStats {
    let mut distinct: Vec<f64> = v.to_vec();
    distinct.sort_by(f64::total_cmp);
    distinct.dedup();
    let step = distinct
        .windows(2)
        .map(|p| p[1] - p[0])
        .min_by(f64::total_cmp);
    AxisStats {
        n: v.len(),
        min: v.iter().copied().fold(f64::INFINITY, f64::min),
        max: v.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        mean: mean(v),
        max_abs: v.iter().map(|x| x.abs()).fold(0.0, f64::max),
        distinct: distinct.len(),
        step,
    }
}

// ---------------------------------------------------------------- analyze

/// reads every capture window of the sessions
pub fn analyze(sessions: &[Session], base: &Profile) -> CaptureResult {
    let c = collect(sessions, base);
    let mut r = CaptureResult {
        warnings: c.warnings.clone(),
        ..CaptureResult::default()
    };
    let ideal = sessions.iter().any(|s| {
        !s.meta.captures.is_empty()
            && s.meta
                .sim
                .as_ref()
                .is_some_and(|x| x.realism.eq_ignore_ascii_case("ideal"))
    });
    if ideal {
        r.warnings.push(
            "Ideal-mode sim sessions have no sensor noise, so sensors.color_spread and \
             sensors.range_noise are not fitted"
                .into(),
        );
    }
    color_checks(&c, &mut r.checks);
    r.colors_toml = colors_toml(&c, sessions, &mut r.warnings);
    if !ideal && let Some(p) = color_spread(&c, base, &mut r.warnings) {
        r.params.push(p);
    }
    range_results(&c, base, !ideal, &mut r);
    controller_checks(&c.controller, base, &mut r.checks);
    r
}

// ---------------------------------------------------------------- colour results

fn histogram(classes: &[usize; 9], odd: usize) -> String {
    let mut v: Vec<(usize, &str)> = classes
        .iter()
        .enumerate()
        .filter(|(_, n)| **n > 0)
        .map(|(i, n)| {
            let name = ColorClass::from_index(i as u8).map_or("?", ColorClass::name);
            (*n, name)
        })
        .collect();
    v.sort_by_key(|x| std::cmp::Reverse(x.0));
    let mut parts: Vec<String> = v.iter().map(|(n, c)| format!("{c} {n}")).collect();
    if odd > 0 {
        parts.push(format!("other {odd}"));
    }
    if parts.is_empty() {
        "none".into()
    } else {
        parts.join(", ")
    }
}

fn color_checks(c: &Captures, checks: &mut Vec<Metric>) {
    for s in &c.colors {
        for (k, sensor) in ["front", "rear"].iter().enumerate() {
            let id = format!("color.{}.{sensor}_class", s.label);
            let name = format!("Colour class on {} ({sensor} sensor)", s.surface);
            let total: usize = s.classes[k].iter().sum::<usize>() + s.odd_classes[k];
            let st = &s.sensors[k];
            let detail = format!(
                "firmware: {}; HSVL mean {} sd {} (n {}); {} window(s), sessions {}",
                histogram(&s.classes[k], s.odd_classes[k]),
                fmt_hsvl(st.mean),
                fmt_hsvl(st.sd),
                st.n,
                s.windows,
                s.sessions.join(", ")
            );
            let m = Metric::missing(&id, &name, "%", MAX_WRONG_CLASS_PCT, "");
            let m = match (s.expected, total) {
                (_, 0) => Metric {
                    note: format!("no readings ({} blank rows)", s.blank),
                    ..m
                },
                (None, _) => Metric {
                    note: format!(
                        "no expected class for this surface (params.class), not judged; {detail}"
                    ),
                    ..m
                },
                (Some(e), _) => {
                    let wrong = total - s.classes[k][usize::from(e.index())];
                    Metric {
                        note: format!(
                            "% of readings not {}; expected {}; {detail}",
                            e.name(),
                            e.name()
                        ),
                        ..m
                    }
                    .with_value(100.0 * wrong as f64 / total as f64, s.windows)
                }
            };
            checks.push(m);
        }
    }
}

/// the surfaces that make up one class's table entry. the plain floor
/// ('unknown') is the venue floor when one was captured
fn class_members(c: &Captures, class: ColorClass) -> Vec<&ColorSurface> {
    let mut m: Vec<&ColorSurface> = c
        .colors
        .iter()
        .filter(|s| s.expected == Some(class) && s.sensors[0].n + s.sensors[1].n > 0)
        .collect();
    if class == ColorClass::Unknown && m.iter().any(|s| is_floor(&s.surface) || is_floor(&s.label))
    {
        m.retain(|s| is_floor(&s.surface) || is_floor(&s.label));
    }
    m
}

/// one bundled surface-colors.toml entry
struct BundledSurface {
    hsvl: Vec<i64>,
    class: String,
    source: String,
    note: String,
}

fn bundled_surfaces() -> BTreeMap<String, BundledSurface> {
    let mut out = BTreeMap::new();
    let Ok(doc) = SURFACE_COLORS_TOML.parse::<toml_edit::DocumentMut>() else {
        return out;
    };
    for (k, item) in doc.iter() {
        let Some(t) = item.as_table() else { continue };
        let s = |f: &str| t.get(f).and_then(|v| v.as_str()).unwrap_or("").to_string();
        let hsvl = t
            .get("hsvl")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_integer()).collect())
            .unwrap_or_default();
        out.insert(
            k.to_string(),
            BundledSurface {
                hsvl,
                class: s("class"),
                source: s("source"),
                note: s("note"),
            },
        );
    }
    out
}

/// a toml basic string
fn toml_str(s: &str) -> String {
    let mut out = String::from("\"");
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 || c as u32 == 0x7f => {
                out.push_str(&format!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// one line for a comment
fn oneline(s: &str) -> String {
    s.chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect()
}

fn distinct_of<'a>(it: impl Iterator<Item = &'a str>) -> String {
    let set: BTreeSet<&str> = it.filter(|s| !s.is_empty()).collect();
    if set.is_empty() {
        "not recorded".into()
    } else {
        set.into_iter().collect::<Vec<_>>().join(", ")
    }
}

fn colors_toml(c: &Captures, sessions: &[Session], w: &mut Vec<String>) -> Option<String> {
    if c.colors.is_empty() {
        return None;
    }
    let classes: Vec<ColorClass> = std::iter::once(ColorClass::Unknown)
        .chain(ColorClass::COLORS)
        .collect();
    if classes.iter().all(|k| class_members(c, *k).is_empty()) {
        w.push("no colour window has an expected class (params.class), so no surface table".into());
        return None;
    }
    let with_colors: Vec<&Session> = sessions
        .iter()
        .filter(|s| {
            s.meta
                .captures
                .iter()
                .any(|r| kind_of(&r.kind) == Some(Kind::Color))
        })
        .collect();
    let lighting = distinct_of(with_colors.iter().map(|s| s.meta.venue.lighting.as_str()));
    let floor = distinct_of(with_colors.iter().map(|s| s.meta.venue.floor.as_str()));
    let drones = distinct_of(with_colors.iter().map(|s| s.meta.drone.name.as_str()));
    let names: Vec<String> = with_colors.iter().map(|s| oneline(&s.name())).collect();
    let mut out = String::new();
    out.push_str(
        "# what this drone's two colour sensors (front and rear, underneath) report over each\n\
         # surface under the team's lighting, measured with the no-fly colour captures\n\
         # (calibration::captures, docs/captures.md). same format as profiles/surface-colors.toml.\n",
    );
    out.push_str(&format!(
        "# drone: {}; lighting: {}; venue floor: {}\n# sessions: {}\n",
        oneline(&drones),
        oneline(&lighting),
        oneline(&floor),
        names.join(", ")
    ));
    out.push_str(
        "#\n# hsvl is the centre of both sensors' readings (circular mean hue, median S V L), so\n\
         # the sim reads it on both. class is the colour the surface is (what the firmware\n\
         # should name). entries no capture measured keep the bundled values and their source.\n",
    );
    let bundled = bundled_surfaces();
    for class in classes {
        let key = class.name();
        let members = class_members(c, class);
        out.push_str(&format!("\n[{key}]\n"));
        if members.is_empty() {
            match bundled.get(key) {
                Some(b) if b.hsvl.len() == 4 => {
                    let h: Vec<String> = b.hsvl.iter().map(i64::to_string).collect();
                    out.push_str(&format!("hsvl = [{}]\n", h.join(", ")));
                    out.push_str(&format!("class = {}\n", toml_str(&b.class)));
                    out.push_str(&format!("source = {}\n", toml_str(&b.source)));
                    out.push_str(&format!(
                        "note = {}\n",
                        toml_str(&format!(
                            "not captured, kept from profiles/surface-colors.toml: {}",
                            b.note
                        ))
                    ));
                }
                _ => {
                    // the bundled file always has every class; this keeps the table loadable
                    let center = sim_core::sensors::color::ColorModel::bundled()
                        .center(class)
                        .map_or([0.0; 4], |c| c[0]);
                    let h = to_wire(center);
                    out.push_str(&format!(
                        "hsvl = [{}, {}, {}, {}]\nclass = \"{key}\"\nsource = \"assumed\"\nnote = \"not captured and not in the bundled table\"\n",
                        h[0], h[1], h[2], h[3]
                    ));
                }
            }
            continue;
        }
        let mut all: Vec<Hsvl> = Vec::new();
        let (mut front, mut rear) = (Vec::new(), Vec::new());
        let (mut named, mut total) = (0usize, 0usize);
        for m in &members {
            all.extend(&m.samples[0]);
            all.extend(&m.samples[1]);
            front.extend(&m.samples[0]);
            rear.extend(&m.samples[1]);
            for k in 0..2 {
                named += m.classes[k][usize::from(class.index())];
                total += m.classes[k].iter().sum::<usize>() + m.odd_classes[k];
            }
        }
        let h = to_wire(hsvl_stats(&all).center);
        let (f, r) = (hsvl_stats(&front), hsvl_stats(&rear));
        let labels: Vec<&str> = members.iter().map(|m| m.label.as_str()).collect();
        let windows: usize = members.iter().map(|m| m.windows).sum();
        let note = format!(
            "measured on {} ({} window(s), {} readings per sensor): front {} sd {}, rear {} sd {}; \
             the firmware named it {} in {} % of readings; lighting {}, floor {}",
            labels.join(", "),
            windows,
            f.n,
            fmt_hsvl(f.center),
            fmt_hsvl(f.sd),
            fmt_hsvl(r.center),
            fmt_hsvl(r.sd),
            key,
            fmt_num(round_to(100.0 * named as f64 / total.max(1) as f64, 0.1)),
            lighting,
            floor
        );
        out.push_str(&format!(
            "hsvl = [{}, {}, {}, {}]\nclass = \"{key}\"\nsource = \"measured\"\nnote = {}\n",
            h[0],
            h[1],
            h[2],
            h[3],
            toml_str(&oneline(&note))
        ));
    }
    // other class-less surfaces don't make the plain floor
    let plain: BTreeSet<&str> = class_members(c, ColorClass::Unknown)
        .iter()
        .map(|s| s.label.as_str())
        .collect();
    for s in &c.colors {
        if s.expected == Some(ColorClass::Unknown) && !plain.contains(s.label.as_str()) {
            w.push(format!(
                "{} (class unknown) is not the floor, so it is left out of the table's plain floor entry",
                s.label
            ));
        }
    }
    Some(out)
}

/// sensors.color_spread from the plain floor windows: the sim adds this
/// spread to the floor's reading (sim-core sensors/color.rs)
fn color_spread(c: &Captures, base: &Profile, w: &mut Vec<String>) -> Option<FittedParam> {
    let members = class_members(c, ColorClass::Unknown);
    let mut var = [0.0; 4];
    let mut dof = 0.0;
    let mut n = 0;
    for m in &members {
        for st in &m.sensors {
            if st.n < 2 {
                continue;
            }
            let k = (st.n - 1) as f64;
            for j in 0..4 {
                var[j] += k * st.sd[j] * st.sd[j];
            }
            dof += k;
            n += st.n;
        }
    }
    if members.is_empty() {
        return None;
    }
    if n < MIN_SPREAD_SAMPLES {
        w.push(format!(
            "the floor colour windows have {n} readings, fewer than {MIN_SPREAD_SAMPLES}: no colour spread"
        ));
        return None;
    }
    let before = base.params.get("sensors.color_spread")?.value.clone();
    let after: Vec<f64> = var
        .iter()
        .map(|v| round_to((v / dof).sqrt(), ROUND_COLOR_SPREAD))
        .collect();
    let sigma = after.iter().map(|a| a / (2.0 * dof).sqrt()).collect();
    let labels: Vec<&str> = members.iter().map(|m| m.label.as_str()).collect();
    Some(FittedParam {
        key: "sensors.color_spread".into(),
        unit: "hsvl".into(),
        before,
        after,
        sigma,
        group: GroupId::SensorNoise,
        note: format!(
            "spread (1 sigma, H S V L) of the plain floor reading, {n} readings of {} on both sensors",
            labels.join(", ")
        ),
    })
}

// ---------------------------------------------------------------- range results

fn range_results(c: &Captures, base: &Profile, fit_noise_too: bool, r: &mut CaptureResult) {
    let p = &base.sensors;
    let before_noise = p.range_noise;
    // noise with the profile's maximum, then the maximum, then the noise again
    let noise1 = fit_noise(c, before_noise, p.range_max);
    let noise_now = noise1
        .as_ref()
        .filter(|_| fit_noise_too)
        .map_or(before_noise, |n| n.0);
    let max = fit_range_max(c, noise_now, p.range_max, &mut r.warnings);
    let max_now = max.as_ref().map_or(p.range_max, |m| m.0);
    let noise = if max.is_some() {
        fit_noise(c, before_noise, max_now)
    } else {
        noise1
    };
    if let Some((after, sigma, note)) = noise.filter(|_| fit_noise_too) {
        r.params.push(FittedParam {
            key: "sensors.range_noise".into(),
            unit: "m".into(),
            before: before_noise.to_vec(),
            after: after.to_vec(),
            sigma: sigma.to_vec(),
            group: GroupId::SensorNoise,
            note,
        });
    }
    if let Some((after, sigma, note)) = max {
        r.params.push(FittedParam {
            key: "sensors.range_max".into(),
            unit: "m".into(),
            before: vec![p.range_max],
            after: vec![after],
            sigma: vec![sigma],
            group: GroupId::SensorNoise,
            note,
        });
    }
    if let Some(t) = fit_timeout(c, p.range_timeout_reading, &mut r.warnings) {
        r.params.push(t);
    }
    let noise_now = r
        .params
        .iter()
        .find(|x| x.key == "sensors.range_noise")
        .map_or(before_noise, |x| [x.after[0], x.after[1]]);
    for w in &c.ranges {
        r.checks.push(range_check(w, base, noise_now));
    }
}

/// weighted least squares of y = a + b s with a, b >= 0: (a, b) and their
/// covariance (NaN without spare points)
fn fit_line(pts: &[(f64, f64, f64)]) -> Option<([f64; 2], [[f64; 2]; 2])> {
    let (mut s0, mut s1, mut s2, mut sy, mut ssy) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (s, y, w) in pts {
        s0 += w;
        s1 += w * s;
        s2 += w * s * s;
        sy += w * y;
        ssy += w * s * y;
    }
    let det = s0 * s2 - s1 * s1;
    if s0 <= 0.0 || det <= 1e-12 * s0 * s0 {
        return None;
    }
    let mut b = (s0 * ssy - s1 * sy) / det;
    let mut a = (sy - b * s1) / s0;
    // which parameters are free after the constraints
    let (free_a, free_b) = if b < 0.0 {
        b = 0.0;
        a = sy / s0;
        (true, false)
    } else if a < 0.0 {
        a = 0.0;
        b = ssy / s2;
        (false, true)
    } else {
        (true, true)
    };
    let np = usize::from(free_a) + usize::from(free_b);
    let rss: f64 = pts
        .iter()
        .map(|(s, y, w)| w * (y - a - b * s).powi(2))
        .sum();
    let mut cov = [[f64::NAN; 2]; 2];
    if pts.len() > np {
        let s2r = rss / (pts.len() - np) as f64;
        match (free_a, free_b) {
            (true, true) => {
                cov = [
                    [s2r * s2 / det, -s2r * s1 / det],
                    [-s2r * s1 / det, s2r * s0 / det],
                ];
            }
            (true, false) => cov = [[s2r / s0, 0.0], [0.0, 0.0]],
            _ => cov = [[0.0, 0.0], [0.0, s2r / s2]],
        }
    }
    Some(([a, b], cov))
}

/// sensors.range_noise from the reference target windows (walls, the floor)
fn fit_noise(
    c: &Captures,
    before: [f64; 2],
    range_max: f64,
) -> Option<([f64; 2], [f64; 2], String)> {
    let mut pts = Vec::new();
    let mut used = Vec::new();
    for w in &c.ranges {
        if !REFERENCE_TARGETS.contains(&w.target.as_str())
            || w.kept() < MIN_SPREAD_SAMPLES
            || w.dropout() > MAX_NOISE_DROPOUT
        {
            continue;
        }
        let Some(reach) = reach(w, range_max) else {
            continue;
        };
        // the noise law needs the distance to what was hit: the median reading
        let s = (w.median_m / reach).clamp(0.0, 1.0).powi(2);
        // take the 1 mm rounding back out of the spread
        let y = (w.sd_m.powi(2) - RANGE_QUANTUM_M.powi(2) / 12.0)
            .max(0.0)
            .sqrt();
        pts.push((s, y, (w.kept() - 1) as f64));
        used.push(format!(
            "{} {} {} cm sd {} mm",
            w.sensor.name(),
            w.target,
            fmt_num(w.distance_m * 100.0),
            fmt_num(round_to(y * 1000.0, 0.01))
        ));
    }
    if pts.is_empty() {
        return None;
    }
    let spread = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max)
        - pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let readings: usize = pts.iter().map(|p| p.2 as usize + 1).sum();
    let (near, far, sn, sf, how) = match fit_line(&pts).filter(|_| spread > 1e-3) {
        Some(([a, b], cov)) => {
            let sn = cov[0][0].sqrt();
            let sf = (cov[0][0] + 2.0 * cov[0][1] + cov[1][1]).sqrt();
            (a, a + b, sn, sf, "fitted near and far")
        }
        None => {
            // one distance: scale the profile's curve
            let m: Vec<f64> = pts
                .iter()
                .map(|(s, _, _)| before[0] + (before[1] - before[0]) * s)
                .collect();
            let num: f64 = pts.iter().zip(&m).map(|((_, y, w), m)| w * y * m).sum();
            let den: f64 = pts.iter().zip(&m).map(|((_, _, w), m)| w * m * m).sum();
            if den <= 0.0 {
                return None;
            }
            let k = num / den;
            let sk = if pts.len() > 1 {
                let rss: f64 = pts
                    .iter()
                    .zip(&m)
                    .map(|((_, y, w), m)| w * (y - k * m).powi(2))
                    .sum();
                (rss / (pts.len() - 1) as f64 / den).sqrt()
            } else {
                f64::NAN
            };
            (
                k * before[0],
                k * before[1],
                sk * before[0],
                sk * before[1],
                "one distance only: the profile's curve scaled",
            )
        }
    };
    let near = round_to(near, ROUND_RANGE_NOISE_M);
    let far = round_to(far, ROUND_RANGE_NOISE_M).max(near);
    Some((
        [near, far],
        [sn, sf],
        format!(
            "{how} from {} window(s), {readings} readings ({}); range_max {} m",
            pts.len(),
            used.join(", "),
            fmt_num(range_max)
        ),
    ))
}

/// inverse of the standard normal cdf (Acklam's rational approximation,
/// relative error below 1.2e-9)
fn normal_quantile(p: f64) -> f64 {
    const A: [f64; 6] = [
        -3.969_683_028_665_376e1,
        2.209_460_984_245_205e2,
        -2.759_285_104_469_687e2,
        1.383_577_518_672_69e2,
        -3.066_479_806_614_716e1,
        2.506_628_277_459_239,
    ];
    const B: [f64; 5] = [
        -5.447_609_879_822_406e1,
        1.615_858_368_580_409e2,
        -1.556_989_798_598_866e2,
        6.680_131_188_771_972e1,
        -1.328_068_155_288_572e1,
    ];
    const C: [f64; 6] = [
        -7.784_894_002_430_293e-3,
        -3.223_964_580_411_365e-1,
        -2.400_758_277_161_838,
        -2.549_732_539_343_734,
        4.374_664_141_464_968,
        2.938_163_982_698_783,
    ];
    const D: [f64; 4] = [
        7.784_695_709_041_462e-3,
        3.224_671_290_700_398e-1,
        2.445_134_137_142_996,
        3.754_408_661_907_416,
    ];
    const LOW: f64 = 0.024_25;
    let tail = |q: f64| {
        (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    };
    if p <= 0.0 {
        f64::NEG_INFINITY
    } else if p >= 1.0 {
        f64::INFINITY
    } else if p < LOW {
        tail((-2.0 * p.ln()).sqrt())
    } else if p <= 1.0 - LOW {
        let q = p - 0.5;
        let r = q * q;
        (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q
            / (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1.0)
    } else {
        -tail((-2.0 * (1.0 - p).ln()).sqrt())
    }
}

fn normal_pdf(z: f64) -> f64 {
    (-0.5 * z * z).exp() / std::f64::consts::TAU.sqrt()
}

/// sensors.range_max from the wall windows: where the noise straddles the
/// limit the dropout share places it (a reading counts while d + noise <=
/// range_max, sim-core sensors/mod.rs), else the distances that read and
/// those that time out bracket it
fn fit_range_max(
    c: &Captures,
    noise: [f64; 2],
    before: f64,
    w: &mut Vec<String>,
) -> Option<(f64, f64, String)> {
    let mut walls: Vec<&RangeWindow> = Vec::new();
    for r in c
        .ranges
        .iter()
        .filter(|r| r.target == "wall" && r.samples() > 0)
    {
        if r.dropout() < READS_BELOW_DROPOUT && !r.on_target() {
            w.push(format!(
                "{} reads {} cm, not the wall at {} cm (something else in the cone); left out of range_max",
                r.labels.join(", "),
                fmt_num(round_to(r.median_m * 100.0, 0.1)),
                fmt_num(r.distance_m * 100.0)
            ));
            continue;
        }
        walls.push(r);
    }
    if walls.is_empty() {
        return None;
    }
    let full = walls
        .iter()
        .filter(|r| r.dropout() <= PARTIAL_DROPOUT[0])
        .map(|r| r.distance_m)
        .fold(f64::NEG_INFINITY, f64::max);
    let (mut sum, mut weight, mut used) = (0.0, 0.0, Vec::new());
    for r in &walls {
        let p = r.dropout();
        if p <= PARTIAL_DROPOUT[0]
            || p >= PARTIAL_DROPOUT[1]
            || r.samples() < MIN_SPREAD_SAMPLES
            || !r.on_target()
        {
            continue;
        }
        if r.distance_m < full {
            w.push(format!(
                "{} drops out {} % of the time though {} cm reads fully; left out of range_max",
                r.labels.join(", "),
                fmt_num(round_to(100.0 * p, 0.1)),
                fmt_num(full * 100.0)
            ));
            continue;
        }
        let sigma = noise_at(noise, r.distance_m, before);
        if sigma <= 0.0 {
            continue;
        }
        let z = normal_quantile(1.0 - p);
        let est = r.distance_m + sigma * z;
        let se = sigma * (p * (1.0 - p) / r.samples() as f64).sqrt() / normal_pdf(z);
        let wt = 1.0 / (se * se).max(1e-12);
        sum += wt * est;
        weight += wt;
        used.push(format!(
            "{} cm drops out {} %",
            fmt_num(r.distance_m * 100.0),
            fmt_num(round_to(100.0 * p, 0.1))
        ));
    }
    if weight > 0.0 {
        let after = round_to(sum / weight, ROUND_RANGE_MAX_M);
        return Some((
            after,
            (1.0 / weight).sqrt(),
            format!(
                "from the wall windows where the noise straddles the limit ({}), sensor noise {} m",
                used.join(", "),
                fmt_pair(noise)
            ),
        ));
    }
    let reads = walls
        .iter()
        .filter(|r| r.dropout() < READS_BELOW_DROPOUT)
        .map(|r| r.distance_m)
        .fold(f64::NEG_INFINITY, f64::max);
    if !reads.is_finite() {
        w.push("no wall distance read reliably, so range_max is not measured".into());
        return None;
    }
    let dead = walls
        .iter()
        .filter(|r| r.dropout() >= READS_BELOW_DROPOUT && r.distance_m > reads)
        .map(|r| r.distance_m)
        .fold(f64::INFINITY, f64::min);
    let (lo, hi) = (reads * 100.0, dead * 100.0);
    if !dead.is_finite() {
        if reads <= before {
            w.push(format!(
                "range_max not measured: every wall window read, the farthest at {} cm, inside the profile's {} m",
                fmt_num(lo),
                fmt_num(before)
            ));
            return None;
        }
        return Some((
            reads,
            f64::NAN,
            format!(
                "reads at every wall distance up to {} cm, past the profile's {} m; the limit lies beyond (a lower bound)",
                fmt_num(lo),
                fmt_num(before)
            ),
        ));
    }
    let sigma = (dead - reads) / 12f64.sqrt();
    if (reads..=dead).contains(&before) {
        Some((
            before,
            sigma,
            format!(
                "consistent: reads at {} cm, times out at {} cm",
                fmt_num(lo),
                fmt_num(hi)
            ),
        ))
    } else {
        Some((
            round_to((reads + dead) / 2.0, ROUND_RANGE_MAX_M),
            sigma,
            format!(
                "reads at {} cm, times out at {} cm, so the profile's {} m is outside; the middle of the two",
                fmt_num(lo),
                fmt_num(hi),
                fmt_num(before)
            ),
        ))
    }
}

/// sensors.range_timeout_reading: what the sensors report with nothing in view
fn fit_timeout(c: &Captures, before: f64, w: &mut Vec<String>) -> Option<FittedParam> {
    let mut codes: BTreeMap<i64, usize> = BTreeMap::new();
    for r in &c.ranges {
        for (k, n) in &r.no_reading_codes {
            *codes.entry(*k).or_insert(0) += n;
        }
    }
    let (&code, _) = codes
        .iter()
        .max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))?;
    let total: usize = codes.values().sum();
    let list: Vec<String> = codes.iter().map(|(k, n)| format!("{k} x{n}")).collect();
    let sigma = if codes.len() == 1 {
        0.0
    } else {
        w.push(format!(
            "the range sensors reported several no-reading values ({}); took the most common",
            list.join(", ")
        ));
        f64::NAN
    };
    Some(FittedParam {
        key: "sensors.range_timeout_reading".into(),
        unit: "mm".into(),
        before: vec![before],
        after: vec![code as f64],
        sigma: vec![sigma],
        group: GroupId::SensorNoise,
        note: format!(
            "{total} no-reading samples in the range windows: {}",
            list.join(", ")
        ),
    })
}

fn range_check(w: &RangeWindow, base: &Profile, noise: [f64; 2]) -> Metric {
    let d_cm = w.distance_m * 100.0;
    let name = format!(
        "{} range, {} at {} cm",
        w.sensor.title(),
        w.target.replace('_', " "),
        fmt_num(d_cm)
    );
    let expect = match reach(w, base.sensors.range_max) {
        Some(reach) if w.distance_m <= reach => format!(
            "the profile expects a reading here (sd {} cm)",
            fmt_num(round_to(noise_at(noise, w.distance_m, reach) * 100.0, 0.01))
        ),
        Some(reach) => format!(
            "the profile expects no reading here (reach {} m)",
            fmt_num(round_to(reach, 0.01))
        ),
        None => "not a reference target, no prediction".into(),
    };
    let counts = format!(
        "{} samples, {} % no reading, {} outliers, {} blank; {} window(s): {}",
        w.samples() + w.blank,
        fmt_num(round_to(100.0 * w.dropout().max(0.0), 0.1)),
        w.outliers,
        w.blank,
        w.windows,
        w.labels.join(", ")
    );
    let m = Metric::missing(&w.id(), &name, "cm", RANGE_PLACEMENT_CM, "");
    if w.kept() == 0 {
        return Metric {
            note: format!("no reading; {counts}; {expect}"),
            ..m
        };
    }
    let off = if w.on_target() {
        String::new()
    } else {
        format!(
            "off target: the median is {} cm from the taped distance, so the sensor saw something else; ",
            fmt_num(round_to((w.median_m * 100.0 - d_cm).abs(), 0.1))
        )
    };
    Metric {
        note: format!(
            "{off}|mean - distance|; mean {} cm, sd {} cm, median {} cm; {counts}; {expect}",
            fmt_num(round_to(w.mean_m * 100.0, 0.01)),
            fmt_num(round_to(w.sd_m * 100.0, 0.01)),
            fmt_num(round_to(w.median_m * 100.0, 0.01))
        ),
        ..m
    }
    .with_value((w.mean_m * 100.0 - d_cm).abs(), w.windows)
}

// ---------------------------------------------------------------- controller results

fn timing_check(id: &str, name: &str, xs: &[f64], want: f64, what: &str) -> Metric {
    let m = Metric::missing(id, name, "%", TIMING_TOLERANCE_PCT, "");
    let xs: Vec<f64> = xs.iter().copied().filter(|x| *x > 0.0).collect();
    if xs.len() < MIN_TIMING_SAMPLES {
        return Metric {
            note: format!(
                "{} {what}, fewer than {MIN_TIMING_SAMPLES}; profile {} ms",
                xs.len(),
                fmt_num(want * 1000.0)
            ),
            ..m
        };
    }
    let med = median(&xs);
    Metric {
        note: format!(
            "|median / profile - 1|; median {} ms over {} {what}, profile {} ms",
            fmt_num(round_to(med * 1000.0, 0.1)),
            xs.len(),
            fmt_num(want * 1000.0)
        ),
        ..m
    }
    .with_value(100.0 * (med / want - 1.0).abs(), 1)
}

fn button_name(bit: u16) -> String {
    MEASURED_BUTTONS
        .iter()
        .chain(&LIBRARY_ONLY_BUTTONS)
        .find(|(b, _)| *b == bit)
        .map_or_else(|| format!("{bit:#06x}"), |(_, n)| (*n).to_string())
}

fn controller_checks(cc: &ControllerCapture, base: &Profile, checks: &mut Vec<Metric>) {
    if cc.windows == 0 {
        return;
    }
    match &cc.centre {
        Some(st) => {
            for (a, s) in AXES.iter().zip(st) {
                checks.push(
                    Metric::missing(
                        &format!("controller.centre.{a}"),
                        &format!("Stick centre, {a}"),
                        "stick",
                        STICK_CENTRE,
                        &format!(
                            "largest |value| with the sticks centred; mean {}, min {}, max {} over {} samples. measured: exactly 0 with no jitter",
                            fmt_num(round_to(s.mean, 0.01)),
                            fmt_num(s.min),
                            fmt_num(s.max),
                            s.n
                        ),
                    )
                    .with_value((s.max_abs - STICK_CENTRE).abs(), 1),
                );
            }
        }
        None => checks.push(Metric::missing(
            "controller.centre",
            "Stick centre",
            "stick",
            STICK_CENTRE,
            "no centre window (params.step centre)",
        )),
    }
    match &cc.travel {
        Some(st) => {
            for (a, s) in AXES.iter().zip(st) {
                let short = (s.min + STICK_MAX).abs().max((s.max - STICK_MAX).abs());
                checks.push(
                    Metric::missing(
                        &format!("controller.travel.{a}"),
                        &format!("Stick full travel, {a}"),
                        "stick",
                        0.0,
                        &format!(
                            "how far the extremes miss -{STICK_MAX} and +{STICK_MAX}; min {}, max {} over {} samples. measured: -100 to +100",
                            fmt_num(s.min),
                            fmt_num(s.max),
                            s.n
                        ),
                    )
                    .with_value(short, 1),
                );
            }
        }
        None => checks.push(Metric::missing(
            "controller.travel",
            "Stick full travel",
            "stick",
            0.0,
            "no full travel window (params.step travel)",
        )),
    }
    if let Some(st) = &cc.all {
        for (a, s) in AXES.iter().zip(st) {
            let id = format!("controller.resolution.{a}");
            let name = format!("Stick resolution, {a}");
            let m = Metric::missing(&id, &name, "stick", STICK_STEP, "");
            checks.push(match s.step {
                Some(step) if s.distinct >= MIN_DISTINCT_FOR_STEP => Metric {
                    note: format!(
                        "smallest gap between the {} distinct values seen. measured: steps of 1",
                        s.distinct
                    ),
                    ..m
                }
                .with_value(step, 1),
                _ => Metric {
                    note: format!(
                        "only {} distinct values, fewer than {MIN_DISTINCT_FOR_STEP}: move the stick slowly through its travel",
                        s.distinct
                    ),
                    ..m
                },
            });
        }
    }
    if cc.direction_samples > 0 {
        let c = &base.controller;
        let seen = |x: Option<f64>| x.map_or_else(|| "-".into(), fmt_num);
        checks.push(
            Metric::missing(
                "controller.direction_limits",
                "Joystick direction bytes against the profile's stick limits",
                "%",
                0.0,
                &format!(
                    "{} of {} stick samples disagree with the middle limit {} and edge limit {}; seen: middle up to {}, edge from {}",
                    cc.direction_mismatches,
                    cc.direction_samples,
                    fmt_num(c.stick_middle_limit),
                    fmt_num(c.stick_edge_limit),
                    seen(cc.middle_max),
                    seen(cc.edge_min)
                ),
            )
            .with_value(
                100.0 * cc.direction_mismatches as f64 / cc.direction_samples as f64,
                1,
            ),
        );
    }
    if cc.all.is_some() {
        let mut m = timing_check(
            "controller.joystick_push_interval",
            "Joystick push interval (LINK mode)",
            &cc.push_intervals,
            base.controller.joystick_push_interval,
            "pushed intervals",
        );
        if cc.push_intervals.is_empty() {
            m.note = "no pushed Joystick packets (all were requested)".into();
        }
        checks.push(m);
    }
    let named_windows = !cc.named_buttons.is_empty();
    if cc.buttons.is_empty() && !named_windows {
        return;
    }
    let known: BTreeSet<u16> = MEASURED_BUTTONS
        .iter()
        .chain(&LIBRARY_ONLY_BUTTONS)
        .map(|(b, _)| *b)
        .collect();
    let seen: Vec<String> = cc.buttons.keys().map(|b| button_name(*b)).collect();
    let unknown: Vec<String> = cc
        .buttons
        .keys()
        .filter(|b| !known.contains(b))
        .map(|b| format!("{b:#06x}"))
        .collect();
    checks.push(
        Metric::missing(
            "controller.buttons.unknown",
            "Button codes not on the measured list",
            "count",
            0.0,
            &format!(
                "seen: {}; unknown: {}",
                list_or_none(&seen),
                list_or_none(&unknown)
            ),
        )
        .with_value(unknown.len() as f64, 1),
    );
    let missing: Vec<&str> = MEASURED_BUTTONS
        .iter()
        .filter(|(b, _)| !cc.buttons.contains_key(b))
        .map(|(_, n)| *n)
        .collect();
    checks.push(
        Metric::missing(
            "controller.buttons.missing",
            "Measured buttons not pressed",
            "count",
            0.0,
            &format!(
                "seen: {}; not seen: {}",
                list_or_none(&seen),
                list_or_none(&missing)
            ),
        )
        .with_value(missing.len() as f64, 1),
    );
    for (name, codes) in &cc.named_buttons {
        let want = MEASURED_BUTTONS
            .iter()
            .chain(&LIBRARY_ONLY_BUTTONS)
            .find(|(_, n)| n.eq_ignore_ascii_case(name))
            .map(|(b, _)| *b);
        let id = format!("controller.button.{name}");
        let title = format!("Button code of {name}");
        let list: Vec<String> = codes
            .iter()
            .map(|(c, n)| format!("{c:#06x} x{n}"))
            .collect();
        let m = Metric::missing(&id, &title, "count", 0.0, "");
        checks.push(match want {
            None => Metric {
                note: format!("'{name}' is not a measured button; seen {}", list_or_none(&list)),
                ..m
            },
            Some(want) => {
                let wrong = codes.keys().filter(|c| **c != want).count()
                    + usize::from(!codes.contains_key(&want));
                Metric {
                    note: format!(
                        "codes other than the measured one, plus 1 if it never came; expected {want:#06x}; seen {}",
                        list_or_none(&list)
                    ),
                    ..m
                }
                .with_value(wrong as f64, 1)
            }
        });
    }
    checks.push(timing_check(
        "controller.button_first_press",
        "Button Down to first Press",
        &cc.first_press,
        base.controller.button_first_press,
        "presses",
    ));
    checks.push(timing_check(
        "controller.button_repeat",
        "Button Press repeat while held",
        &cc.repeats,
        base.controller.button_repeat,
        "repeats (hold a button to get them)",
    ));
}

fn list_or_none<S: AsRef<str>>(v: &[S]) -> String {
    if v.is_empty() {
        "none".into()
    } else {
        v.iter().map(|s| s.as_ref()).collect::<Vec<_>>().join(", ")
    }
}

// ---------------------------------------------------------------- formatting

/// rounds to a decimal step (0.1, 0.01, ...): dividing by the whole inverse
/// gives the double nearest the decimal, so it prints cleanly
fn round_to(x: f64, step: f64) -> f64 {
    let inv = (1.0 / step).round();
    (x * inv).round() / inv
}

/// a number without float noise: 50 for 50.0, 0.004 for 0.0040000000001
fn fmt_num(x: f64) -> String {
    if !x.is_finite() {
        return format!("{x}");
    }
    let s = format!("{:.6}", x);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.to_string() }
}

fn fmt_hsvl(h: Hsvl) -> String {
    let v: Vec<String> = h.iter().map(|x| fmt_num(round_to(*x, 0.1))).collect();
    format!("[{}]", v.join(", "))
}

fn fmt_pair(p: [f64; 2]) -> String {
    format!("[{}, {}]", fmt_num(p[0]), fmt_num(p[1]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_normal_quantile_matches_known_values() {
        for (p, z) in [
            (0.5, 0.0),
            (0.975, 1.959_963_984_540_054),
            (0.1, -1.281_551_565_544_601),
            (0.01, -2.326_347_874_040_841),
            (0.999, 3.090_232_306_167_813),
        ] {
            assert!(
                (normal_quantile(p) - z).abs() < 1e-8,
                "{p}: {}",
                normal_quantile(p)
            );
        }
    }

    #[test]
    fn surface_names_give_their_class() {
        assert_eq!(class_from_name("pad_red_ring"), None);
        assert_eq!(class_from_name("pad_red"), Some(ColorClass::Red));
        assert_eq!(
            class_from_name("track_light_blue"),
            Some(ColorClass::LightBlue)
        );
        assert_eq!(class_from_name("track_blue"), Some(ColorClass::Blue));
        assert_eq!(class_from_name("Light Blue"), Some(ColorClass::LightBlue));
        assert_eq!(class_from_name("gym floor"), Some(ColorClass::Unknown));
        assert_eq!(class_from_name("programming_mat"), None);
    }

    #[test]
    fn labels_give_distances_and_targets() {
        assert_eq!(cm_from_label("front_wall_50cm"), Some(50.0));
        assert_eq!(cm_from_label("front_wall"), None);
        assert_eq!(
            target_from_label("front_gate_post_150cm").as_deref(),
            Some("gate_post")
        );
    }

    #[test]
    fn toml_strings_escape_quotes_and_control_characters() {
        assert_eq!(toml_str("a \"b\" \\ c\n"), "\"a \\\"b\\\" \\\\ c\\n\"");
    }

    #[test]
    fn numbers_print_without_float_noise() {
        assert_eq!(fmt_num(50.0), "50");
        assert_eq!(fmt_num(0.1 + 0.2), "0.3");
        assert_eq!(fmt_num(-0.0000001), "0");
    }
}
