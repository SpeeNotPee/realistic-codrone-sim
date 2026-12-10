//! the two colour sensors underneath (front and rear). they only read while
//! the drone is landed (SPEC). each reading is H S V L per sensor plus the
//! firmware's colour class.
//!
//! where the numbers come from:
//! - the per colour distributions are the HSVL samples codrone_edu ships in
//!   its `data/` folder (one file per colour, rows of `t, front H S V L, rear
//!   H S V L`). they are read at runtime from the user's installed library
//!   (device-emulator finds the folder) and never copied into this repo.
//! - without that folder: profiles/surface-colors.toml, one reading per colour
//!   with an assumed spread (sensors.color_spread).
//!
//! Ideal mode reads the centre of each distribution (circular mean hue,
//! median S V L) and reports the true class. Realistic mode draws a sample
//! row, brightens it with the ambient light that leaks under the drone, and
//! classifies it the way the library's own classifier does (k nearest
//! neighbours on raw HSVL); the real firmware's classifier is unknown.

use crate::profile::SensorParams;
use crate::rng::Rng;
use crate::sensors::noise::Normal;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, OnceLock};

/// profiles/surface-colors.toml
pub const SURFACE_COLORS_TOML: &str = include_str!("../../../../profiles/surface-colors.toml");

/// H, S, V, L as floats (H 0..360, the rest 0..100)
pub type Hsvl = [f64; 4];

/// the firmware's colour classes, in CardColor index order (0 = Unknown)
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub enum ColorClass {
    #[default]
    Unknown,
    White,
    Red,
    Yellow,
    Green,
    LightBlue,
    Blue,
    Purple,
    Black,
}

impl ColorClass {
    /// every real colour (not Unknown), in index order
    pub const COLORS: [ColorClass; 8] = [
        ColorClass::White,
        ColorClass::Red,
        ColorClass::Yellow,
        ColorClass::Green,
        ColorClass::LightBlue,
        ColorClass::Blue,
        ColorClass::Purple,
        ColorClass::Black,
    ];

    /// the CardColor index (0 unknown .. 8 black)
    pub fn index(self) -> u8 {
        self as u8
    }

    pub fn from_index(i: u8) -> Option<ColorClass> {
        match i {
            0 => Some(ColorClass::Unknown),
            1..=8 => Some(ColorClass::COLORS[usize::from(i) - 1]),
            _ => None,
        }
    }

    /// the name in surface-colors.toml / the control port
    pub fn name(self) -> &'static str {
        match self {
            ColorClass::Unknown => "unknown",
            ColorClass::White => "white",
            ColorClass::Red => "red",
            ColorClass::Yellow => "yellow",
            ColorClass::Green => "green",
            ColorClass::LightBlue => "light_blue",
            ColorClass::Blue => "blue",
            ColorClass::Purple => "purple",
            ColorClass::Black => "black",
        }
    }

    /// accepts "light blue", "Light-Blue", "lightblue" and the library's file stems
    pub fn from_name(name: &str) -> Option<ColorClass> {
        let key = name.trim().to_lowercase().replace([' ', '-'], "_");
        let key = if key == "lightblue" {
            "light_blue".to_string()
        } else {
            key
        };
        std::iter::once(ColorClass::Unknown)
            .chain(ColorClass::COLORS)
            .find(|c| c.name() == key)
    }
}

/// what both colour sensors report, front then rear
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct ColorReading {
    pub hsvl: [[i16; 4]; 2],
    pub class: [ColorClass; 2],
}

/// samples of one colour, front and rear sensor
#[derive(Clone, Debug, PartialEq)]
struct ClassSamples {
    front: Vec<Hsvl>,
    rear: Vec<Hsvl>,
    center: [Hsvl; 2],
}

#[derive(Debug, PartialEq)]
struct ColorData {
    source: String,
    /// indexed by class index - 1
    classes: Vec<ClassSamples>,
    /// a plain floor that is none of the classes (surface-colors 'unknown')
    plain: Hsvl,
    /// fewest samples any class has (the classifier's k can't exceed it)
    fewest: usize,
}

/// per colour HSVL distributions. cheap to clone (shared)
#[derive(Clone, PartialEq)]
pub struct ColorModel {
    data: Arc<ColorData>,
}

impl fmt::Debug for ColorModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "ColorModel({}, {} samples per colour at least)",
            self.data.source, self.data.fewest
        )
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawSurface {
    hsvl: [i16; 4],
    class: String,
    #[allow(dead_code)]
    source: String,
    #[allow(dead_code)]
    note: String,
}

/// the one row layout of codrone_edu's data files: t, front HSVL, rear HSVL
pub const SAMPLE_COLUMNS: usize = 9;

impl ColorModel {
    /// the fallback built from profiles/surface-colors.toml (parsed once)
    pub fn bundled() -> ColorModel {
        static MODEL: OnceLock<ColorModel> = OnceLock::new();
        MODEL
            .get_or_init(|| {
                ColorModel::from_surface_table(SURFACE_COLORS_TOML)
                    .expect("bundled surface-colors.toml is valid")
            })
            .clone()
    }

    /// one reading per colour from a surface-colors.toml text
    pub fn from_surface_table(text: &str) -> Result<ColorModel, String> {
        let raw: BTreeMap<String, RawSurface> = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut rows: Vec<(ColorClass, Vec<[f64; SAMPLE_COLUMNS]>)> = Vec::new();
        let mut plain = None;
        for (name, r) in &raw {
            let class = ColorClass::from_name(&r.class)
                .ok_or_else(|| format!("{name}: unknown colour class '{}'", r.class))?;
            let h = r.hsvl.map(f64::from);
            if class == ColorClass::Unknown {
                plain = Some(h);
                continue;
            }
            rows.push((
                class,
                vec![[0.0, h[0], h[1], h[2], h[3], h[0], h[1], h[2], h[3]]],
            ));
        }
        let plain = plain.ok_or("no 'unknown' surface")?;
        ColorModel::from_rows("profiles/surface-colors.toml".into(), rows, plain)
    }

    /// distributions from sample rows (the codrone_edu data file layout).
    /// every colour needs at least one row
    pub fn from_rows(
        source: String,
        rows: Vec<(ColorClass, Vec<[f64; SAMPLE_COLUMNS]>)>,
        plain: Hsvl,
    ) -> Result<ColorModel, String> {
        let mut classes = Vec::new();
        for c in ColorClass::COLORS {
            let mut front = Vec::new();
            let mut rear = Vec::new();
            for (class, rs) in &rows {
                if *class != c {
                    continue;
                }
                for r in rs {
                    if r.iter().any(|v| !v.is_finite()) {
                        return Err(format!("{}: a sample is not a number", c.name()));
                    }
                    front.push([r[1], r[2], r[3], r[4]]);
                    rear.push([r[5], r[6], r[7], r[8]]);
                }
            }
            if front.is_empty() {
                return Err(format!("no samples for {}", c.name()));
            }
            let center = [center_of(&front), center_of(&rear)];
            classes.push(ClassSamples {
                front,
                rear,
                center,
            });
        }
        let fewest = classes.iter().map(|c| c.front.len()).min().unwrap_or(1);
        Ok(ColorModel {
            data: Arc::new(ColorData {
                source,
                classes,
                plain,
                fewest,
            }),
        })
    }

    /// parse one codrone_edu data file (whitespace separated numbers, 9 per row)
    pub fn parse_sample_file(text: &str) -> Result<Vec<[f64; SAMPLE_COLUMNS]>, String> {
        let mut out = Vec::new();
        for (i, line) in text.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let vals: Vec<f64> = line
                .split_whitespace()
                .map(str::parse)
                .collect::<Result<_, _>>()
                .map_err(|e| format!("line {}: {e}", i + 1))?;
            let row: [f64; SAMPLE_COLUMNS] = vals
                .try_into()
                .map_err(|v: Vec<f64>| format!("line {}: {} values, expected 9", i + 1, v.len()))?;
            out.push(row);
        }
        if out.is_empty() {
            return Err("no samples".into());
        }
        Ok(out)
    }

    /// where the distributions came from (a folder, or the bundled table)
    pub fn source(&self) -> &str {
        &self.data.source
    }

    /// samples of the colour with the fewest
    pub fn fewest_samples(&self) -> usize {
        self.data.fewest
    }

    /// the plain floor reading (no class) when the Floor group is off
    pub fn plain_floor(&self) -> Hsvl {
        self.data.plain
    }

    /// the ideal reading of a colour, front and rear
    pub fn center(&self, c: ColorClass) -> Option<[Hsvl; 2]> {
        let i = usize::from(c.index()).checked_sub(1)?;
        Some(self.data.classes[i].center)
    }

    /// the firmware class of one reading of sensor `rear` (0 front, 1 rear):
    /// a k nearest neighbour vote on raw HSVL like the library's classifier,
    /// Unknown when even the nearest samples are far (a plain floor)
    pub fn classify(&self, x: Hsvl, rear: bool, p: &SensorParams) -> ColorClass {
        const MAX_K: usize = 16;
        let k = p.color_neighbours.clamp(1, MAX_K).min(self.data.fewest);
        let mut best = [(f64::INFINITY, 0u8); MAX_K];
        for (ci, cs) in self.data.classes.iter().enumerate() {
            let samples = if rear { &cs.rear } else { &cs.front };
            for s in samples {
                let d2 = (0..4).map(|j| (s[j] - x[j]).powi(2)).sum::<f64>();
                if d2 < best[k - 1].0 {
                    let mut j = k - 1;
                    while j > 0 && best[j - 1].0 > d2 {
                        best[j] = best[j - 1];
                        j -= 1;
                    }
                    best[j] = (d2, ci as u8);
                }
            }
        }
        let mean = best[..k].iter().map(|(d2, _)| d2.sqrt()).sum::<f64>() / k as f64;
        if mean > p.color_unknown_distance {
            return ColorClass::Unknown;
        }
        let mut votes = [0usize; 8];
        for (_, ci) in &best[..k] {
            votes[usize::from(*ci)] += 1;
        }
        // ties go to the nearest sample's class
        let top = votes.iter().copied().max().unwrap_or(0);
        let winner = best[..k]
            .iter()
            .find(|(_, ci)| votes[usize::from(*ci)] == top)
            .map_or(0, |(_, ci)| *ci);
        ColorClass::COLORS[usize::from(winner)]
    }

    /// one reading. `under` is the colour pad under each sensor (None = the
    /// bare floor). see `ColorLook` for ideal vs realistic
    pub fn read(
        &self,
        under: [Option<ColorClass>; 2],
        look: &ColorLook,
        normal: &mut Normal,
        rng: &mut Rng,
    ) -> ColorReading {
        let mut out = ColorReading::default();
        match look.realistic {
            None => {
                for i in 0..2 {
                    let (h, class) = match under[i].and_then(|c| Some((self.center(c)?, c))) {
                        Some((center, c)) => (center[i], c),
                        None => (self.data.plain, ColorClass::Unknown),
                    };
                    out.hsvl[i] = to_i16(h);
                    out.class[i] = class;
                }
            }
            Some((p, floor)) => {
                // one sample row per colour, shared by both sensors (the rows
                // were captured from both sensors at once)
                let mut rows: [Option<usize>; 8] = [None; 8];
                for i in 0..2 {
                    let raw = match under[i].filter(|c| *c != ColorClass::Unknown) {
                        Some(c) => {
                            let ci = usize::from(c.index()) - 1;
                            let cs = &self.data.classes[ci];
                            let n = cs.front.len();
                            let row = *rows[ci].get_or_insert_with(|| {
                                ((rng.next_f64() * n as f64) as usize).min(n - 1)
                            });
                            if i == 0 { cs.front[row] } else { cs.rear[row] }
                        }
                        None => {
                            let s = p.color_spread;
                            let mut h = floor;
                            for j in 0..4 {
                                h[j] += s[j] * normal.draw(rng);
                            }
                            h
                        }
                    };
                    let h = brighten(raw, look.light_gain[i]);
                    out.hsvl[i] = to_i16(h);
                    out.class[i] = self.classify(h, i == 1, p);
                }
            }
        }
        out
    }
}

/// how a reading is taken: ideal (`realistic` None: distribution centres and
/// the true class) or realistic with the profile's colour settings and the
/// bare floor's own colour; plus the light gain per sensor (1 = reference)
pub struct ColorLook<'a> {
    pub realistic: Option<(&'a SensorParams, Hsvl)>,
    pub light_gain: [f64; 2],
}

/// brightness gain from ambient light under a landed sensor, relative to the
/// reference room light: the sensor's own light plus the share of the room
/// light that leaks under the body
pub fn light_gain(lux: f64, p: &SensorParams) -> f64 {
    let lit = |e: f64| 1.0 + p.color_ambient_leak * e.max(0.0) / p.color_led_lux;
    lit(lux) / lit(p.reference_lux)
}

/// scale the reflected rgb by `gain`, clip at full scale and go back to HSVL
/// (L is the HSL lightness of the same colour, as the library's samples show:
/// L = V (1 - S/2))
pub fn brighten(h: Hsvl, gain: f64) -> Hsvl {
    if (gain - 1.0).abs() < 1e-12 {
        return h;
    }
    let (r, g, b) = hsv_to_rgb(h[0], h[1] / 100.0, h[2] / 100.0);
    let (r, g, b) = (
        (r * gain).clamp(0.0, 1.0),
        (g * gain).clamp(0.0, 1.0),
        (b * gain).clamp(0.0, 1.0),
    );
    let (hue, s, v) = rgb_to_hsv(r, g, b);
    // keep the hue of a grey (undefined) as it was
    let hue = if s < 1e-9 { h[0] } else { hue };
    [hue, s * 100.0, v * 100.0, v * (1.0 - s / 2.0) * 100.0]
}

fn hsv_to_rgb(h: f64, s: f64, v: f64) -> (f64, f64, f64) {
    let h = h.rem_euclid(360.0) / 60.0;
    let c = v * s;
    let x = c * (1.0 - (h % 2.0 - 1.0).abs());
    let (r, g, b) = match h as u32 {
        0 => (c, x, 0.0),
        1 => (x, c, 0.0),
        2 => (0.0, c, x),
        3 => (0.0, x, c),
        4 => (x, 0.0, c),
        _ => (c, 0.0, x),
    };
    let m = v - c;
    (r + m, g + m, b + m)
}

fn rgb_to_hsv(r: f64, g: f64, b: f64) -> (f64, f64, f64) {
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let d = max - min;
    let h = if d <= 0.0 {
        0.0
    } else if max == r {
        60.0 * ((g - b) / d).rem_euclid(6.0)
    } else if max == g {
        60.0 * ((b - r) / d + 2.0)
    } else {
        60.0 * ((r - g) / d + 4.0)
    };
    let s = if max > 0.0 { d / max } else { 0.0 };
    (h, s, max)
}

/// circular mean hue, median S V L
fn center_of(samples: &[Hsvl]) -> Hsvl {
    let (mut sx, mut sy) = (0.0, 0.0);
    for s in samples {
        let (y, x) = s[0].to_radians().sin_cos();
        sx += x;
        sy += y;
    }
    let hue = if sx.abs() + sy.abs() < 1e-9 {
        median(samples.iter().map(|s| s[0]))
    } else {
        sy.atan2(sx).to_degrees().rem_euclid(360.0)
    };
    [
        hue,
        median(samples.iter().map(|s| s[1])),
        median(samples.iter().map(|s| s[2])),
        median(samples.iter().map(|s| s[3])),
    ]
}

fn median(xs: impl Iterator<Item = f64>) -> f64 {
    let mut v: Vec<f64> = xs.collect();
    v.sort_by(f64::total_cmp);
    match v.len() {
        0 => 0.0,
        n if n % 2 == 1 => v[n / 2],
        n => (v[n / 2 - 1] + v[n / 2]) / 2.0,
    }
}

/// clamp into the packet's ranges: H 0..360, S V L 0..100
fn to_i16(h: Hsvl) -> [i16; 4] {
    let hue = h[0].rem_euclid(360.0).round();
    let hue = if hue >= 360.0 { 0.0 } else { hue };
    [
        hue as i16,
        h[1].round().clamp(0.0, 100.0) as i16,
        h[2].round().clamp(0.0, 100.0) as i16,
        h[3].round().clamp(0.0, 100.0) as i16,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::Profile;

    #[test]
    fn names_and_indices_round_trip() {
        for (i, c) in std::iter::once(ColorClass::Unknown)
            .chain(ColorClass::COLORS)
            .enumerate()
        {
            assert_eq!(c.index() as usize, i);
            assert_eq!(ColorClass::from_index(i as u8), Some(c));
            assert_eq!(ColorClass::from_name(c.name()), Some(c));
        }
        assert_eq!(
            ColorClass::from_name("Light Blue"),
            Some(ColorClass::LightBlue)
        );
        assert_eq!(
            ColorClass::from_name("lightblue"),
            Some(ColorClass::LightBlue)
        );
        assert_eq!(ColorClass::from_name("pink"), None);
        assert_eq!(ColorClass::from_index(9), None);
    }

    #[test]
    fn the_bundled_model_reads_each_colour_exactly_in_ideal_mode() {
        let m = ColorModel::bundled();
        let mut rng = Rng::new(1);
        let before = rng.clone();
        let look = ColorLook {
            realistic: None,
            light_gain: [1.0, 1.0],
        };
        let mut n = Normal::default();
        let red = m.read([Some(ColorClass::Red); 2], &look, &mut n, &mut rng);
        assert_eq!(red.class, [ColorClass::Red; 2]);
        assert_eq!(red.hsvl[0], [0, 85, 70, 37]);
        let floor = m.read([None, None], &look, &mut n, &mut rng);
        assert_eq!(floor.class, [ColorClass::Unknown; 2]);
        assert_eq!(floor.hsvl[0], [30, 25, 45, 35]);
        assert_eq!(rng, before, "ideal draws nothing");
    }

    #[test]
    fn the_classifier_finds_every_colour_and_refuses_plain_floors() {
        let p = Profile::cde_default().sensors;
        let m = ColorModel::bundled();
        for c in ColorClass::COLORS {
            let center = m.center(c).unwrap();
            assert_eq!(m.classify(center[0], false, &p), c);
            assert_eq!(m.classify(center[1], true, &p), c);
        }
        // far from every colour: the plain tan floor
        assert_eq!(
            m.classify([30.0, 25.0, 45.0, 35.0], false, &p),
            ColorClass::Unknown
        );
    }

    #[test]
    fn brightening_washes_colours_out_and_keeps_l_consistent() {
        let red = [0.0, 85.0, 70.0, 40.25];
        assert_eq!(brighten(red, 1.0), red);
        let b = brighten(red, 1.2);
        assert!((b[0] - 0.0).abs() < 1e-9);
        assert!(b[2] > red[2], "brighter: {b:?}");
        let sun = brighten(red, 3.0);
        assert!(
            sun[2] >= 99.999 && sun[1] < red[1],
            "clipped and paler: {sun:?}"
        );
        for h in [b, sun] {
            assert!((h[3] - h[2] * (1.0 - h[1] / 200.0)).abs() < 1e-9);
        }
        // a hue round trip through rgb
        let teal = brighten([195.0, 60.0, 50.0, 35.0], 1.1);
        assert!((teal[0] - 195.0).abs() < 1e-6, "{teal:?}");
    }

    #[test]
    fn sample_files_parse_like_the_library_writes_them() {
        let text = "9.59e+00 0.0e+00 9.5e+01 8.5e+01 4.4e+01 0.0e+00 9.6e+01 9.6e+01 5.0e+01\n\
                    9.60e+00 1.0e+00 9.5e+01 8.5e+01 4.4e+01 0.0e+00 9.6e+01 9.6e+01 5.0e+01\n";
        let rows = ColorModel::parse_sample_file(text).unwrap();
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[1][1], 1.0);
        assert!(ColorModel::parse_sample_file("1 2 3\n").is_err());
        assert!(ColorModel::parse_sample_file("").is_err());
        assert!(ColorModel::parse_sample_file("1 2 3 4 5 6 7 8 x\n").is_err());
    }

    #[test]
    fn the_centre_uses_a_circular_hue() {
        // reds either side of 0 degrees average to about 0, not 180
        let c = center_of(&[[350.0, 80.0, 80.0, 48.0], [10.0, 80.0, 80.0, 48.0]]);
        assert!(c[0] < 1e-6 || c[0] > 359.999, "{c:?}");
    }
}
