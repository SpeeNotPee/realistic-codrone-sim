//! the colour sensors on the wire: the names the control port's
//! set_floor_color accepts, the CardColor reply built from the snapshot's
//! colour reading (sim-core sensors::color), and finding the user's
//! installed codrone_edu sample folder so the readings follow real HSVL
//! distributions. the samples are read at runtime and never copied into
//! this repo; without them profiles/surface-colors.toml is the fallback.

use cde_protocol::enums::CardColorIndex;
use cde_protocol::packets::CardColor;
use sim_core::sensors::color::{
    ColorClass, ColorModel, ColorReading, SAMPLE_COLUMNS, SURFACE_COLORS_TOML,
};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// the surface the drone starts on
pub const DEFAULT_SURFACE: &str = "unknown";

/// environment variable naming a codrone_edu style sample folder
pub const COLOR_DATA_ENV: &str = "CODRONE_SIM_COLOR_DATA";

/// one surface as both colour sensors read it in the bundled table
#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    pub name: String,
    pub hsvl: [i16; 4],
    pub class: CardColorIndex,
}

/// every known surface by name (profiles/surface-colors.toml)
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceTable {
    surfaces: BTreeMap<String, Surface>,
}

/// the CardColor index of a colour class (same order)
pub fn class_index(c: ColorClass) -> CardColorIndex {
    match c {
        ColorClass::Unknown => CardColorIndex::Unknown,
        ColorClass::White => CardColorIndex::White,
        ColorClass::Red => CardColorIndex::Red,
        ColorClass::Yellow => CardColorIndex::Yellow,
        ColorClass::Green => CardColorIndex::Green,
        ColorClass::LightBlue => CardColorIndex::Cyan,
        ColorClass::Blue => CardColorIndex::Blue,
        ColorClass::Purple => CardColorIndex::Magenta,
        ColorClass::Black => CardColorIndex::Black,
    }
}

impl SurfaceTable {
    /// the embedded table
    pub fn bundled() -> SurfaceTable {
        SurfaceTable::parse(SURFACE_COLORS_TOML).expect("bundled surface table is valid")
    }

    pub fn parse(text: &str) -> Result<SurfaceTable, String> {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Raw {
            hsvl: [i16; 4],
            class: String,
            #[allow(dead_code)]
            source: String,
            #[allow(dead_code)]
            note: String,
        }
        let raw: BTreeMap<String, Raw> = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut surfaces = BTreeMap::new();
        for (name, r) in raw {
            let class = ColorClass::from_name(&r.class)
                .ok_or_else(|| format!("{name}: unknown colour class '{}'", r.class))?;
            let surface = Surface {
                name: name.clone(),
                hsvl: r.hsvl,
                class: class_index(class),
            };
            surfaces.insert(name, surface);
        }
        if !surfaces.contains_key(DEFAULT_SURFACE) {
            return Err(format!("no '{DEFAULT_SURFACE}' surface"));
        }
        Ok(SurfaceTable { surfaces })
    }

    /// look a surface up, accepting "light blue" / "lightblue" for light_blue
    pub fn get(&self, name: &str) -> Option<&Surface> {
        let key = ColorClass::from_name(name).map_or_else(
            || name.trim().to_lowercase().replace([' ', '-'], "_"),
            |c| c.name().to_string(),
        );
        self.surfaces.get(&key)
    }

    pub fn names(&self) -> Vec<String> {
        self.surfaces.keys().cloned().collect()
    }
}

/// the sim's colour under the drone for a surface name: None = bare floor
pub fn floor_color_of(name: &str) -> Option<ColorClass> {
    ColorClass::from_name(name).filter(|c| *c != ColorClass::Unknown)
}

/// the CardColor reply for the snapshot's colour reading (None = in the air:
/// zero HSVL and the Unknown class, assumed "inactive in flight"). card is
/// front * 16 + rear when both are real colours
pub fn card_color(reading: Option<ColorReading>) -> CardColor {
    let Some(r) = reading else {
        return CardColor::default();
    };
    let c = r.class.map(|c| class_index(c).raw());
    let card = if c.iter().all(|x| (1..=8).contains(x)) {
        c[0] * 16 + c[1]
    } else {
        0
    };
    CardColor {
        hsvl: r.hsvl,
        color: c,
        card,
    }
}

/// codrone_edu's file stem for each colour
fn file_stem(c: ColorClass) -> &'static str {
    match c {
        ColorClass::LightBlue => "lightblue",
        other => other.name(),
    }
}

/// build the colour distributions from a codrone_edu style folder (one
/// `<colour>.txt` per colour, rows of `t, front H S V L, rear H S V L`)
pub fn load_color_data(dir: &Path) -> Result<ColorModel, String> {
    let mut rows: Vec<(ColorClass, Vec<[f64; SAMPLE_COLUMNS]>)> = Vec::new();
    for c in ColorClass::COLORS {
        let path = dir.join(format!("{}.txt", file_stem(c)));
        let text =
            std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let r =
            ColorModel::parse_sample_file(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        rows.push((c, r));
    }
    let plain = ColorModel::bundled().plain_floor();
    ColorModel::from_rows(dir.display().to_string(), rows, plain)
}

/// where the colour samples come from: an explicit folder (--color-data),
/// then $CODRONE_SIM_COLOR_DATA, then a best effort search for an installed
/// codrone_edu. None = use the bundled table
pub fn resolve_color_data(explicit: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return Some(p.to_path_buf());
    }
    if let Some(p) = std::env::var_os(COLOR_DATA_ENV).filter(|v| !v.is_empty()) {
        return Some(PathBuf::from(p));
    }
    find_color_data(|k| std::env::var_os(k))
}

/// site-packages folders to look in for codrone_edu/data
fn candidate_site_packages(var: &impl Fn(&str) -> Option<std::ffi::OsString>) -> Vec<PathBuf> {
    let mut bases: Vec<PathBuf> = Vec::new();
    let mut venvs: Vec<PathBuf> = Vec::new();
    if let Some(v) = var("VIRTUAL_ENV") {
        venvs.push(PathBuf::from(v));
    }
    let mut roots: Vec<PathBuf> = std::env::current_dir().ok().into_iter().collect();
    if let Ok(exe) = std::env::current_exe() {
        roots.extend(exe.ancestors().skip(1).map(Path::to_path_buf));
    }
    for r in roots {
        venvs.push(r.join(".venv"));
        venvs.push(r.join("venv"));
    }
    for v in venvs {
        bases.push(v.join("Lib").join("site-packages"));
        bases.extend(python_dirs(&v.join("lib")).map(|d| d.join("site-packages")));
    }
    if let Some(home) = var("HOME").or_else(|| var("USERPROFILE")) {
        let home = PathBuf::from(home);
        bases
            .extend(python_dirs(&home.join(".local").join("lib")).map(|d| d.join("site-packages")));
    }
    if let Some(app) = var("APPDATA") {
        bases.extend(
            python_dirs(&PathBuf::from(app).join("Python")).map(|d| d.join("site-packages")),
        );
    }
    if let Some(local) = var("LOCALAPPDATA") {
        let progs = PathBuf::from(local).join("Programs").join("Python");
        bases.extend(python_dirs(&progs).map(|d| d.join("Lib").join("site-packages")));
    }
    for sys in ["/usr/lib", "/usr/local/lib"] {
        bases.extend(python_dirs(Path::new(sys)).map(|d| d.join("site-packages")));
        bases.extend(python_dirs(Path::new(sys)).map(|d| d.join("dist-packages")));
    }
    bases
}

/// the python3* folders in `dir`, newest name last
fn python_dirs(dir: &Path) -> impl Iterator<Item = PathBuf> {
    let mut found: Vec<PathBuf> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.to_lowercase().starts_with("python3"))
        })
        .collect();
    found.sort();
    found.into_iter().rev()
}

/// best effort: the first codrone_edu/data folder with every colour file
fn find_color_data(var: impl Fn(&str) -> Option<std::ffi::OsString>) -> Option<PathBuf> {
    candidate_site_packages(&var)
        .into_iter()
        .map(|b| b.join("codrone_edu").join("data"))
        .find(|d| {
            ColorClass::COLORS
                .iter()
                .all(|c| d.join(format!("{}.txt", file_stem(*c))).is_file())
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_table_has_every_class_the_library_knows() {
        let t = SurfaceTable::bundled();
        let names = [
            "unknown",
            "white",
            "red",
            "yellow",
            "green",
            "light_blue",
            "blue",
            "purple",
            "black",
        ];
        for (i, n) in names.iter().enumerate() {
            assert_eq!(t.get(n).unwrap().class.raw() as usize, i, "{n}");
        }
        assert_eq!(t.get("Light Blue").unwrap().name, "light_blue");
        assert_eq!(t.get("lightblue").unwrap().name, "light_blue");
        assert!(t.get("pink").is_none());
    }

    #[test]
    fn landed_readings_carry_the_class_and_card() {
        let red = ColorReading {
            hsvl: [[0, 85, 70, 37]; 2],
            class: [ColorClass::Red; 2],
        };
        let c = card_color(Some(red));
        assert_eq!(c.color, [2, 2]);
        assert_eq!(c.card, 0x22);
        assert_eq!(c.hsvl[0], [0, 85, 70, 37]);
        let mixed = card_color(Some(ColorReading {
            class: [ColorClass::Red, ColorClass::Black],
            ..red
        }));
        assert_eq!((mixed.color, mixed.card), ([2, 8], 0x28));
        let unknown = card_color(Some(ColorReading {
            class: [ColorClass::Unknown; 2],
            ..red
        }));
        assert_eq!((unknown.color, unknown.card), ([0, 0], 0));
        // the 19 byte layout the library parses
        assert_eq!(cde_protocol::wire::Payload::encode(&c).len(), 19);
    }

    #[test]
    fn the_sensors_read_nothing_in_the_air() {
        assert_eq!(card_color(None), CardColor::default());
    }

    #[test]
    fn a_bad_class_is_refused() {
        let bad = "[unknown]\nhsvl=[0,0,0,0]\nclass=\"pink\"\nsource=\"assumed\"\nnote=\"x\"\n";
        assert!(SurfaceTable::parse(bad).is_err());
    }

    #[test]
    fn surface_names_map_to_floor_colours() {
        assert_eq!(floor_color_of("red"), Some(ColorClass::Red));
        assert_eq!(floor_color_of("Light Blue"), Some(ColorClass::LightBlue));
        assert_eq!(floor_color_of("unknown"), None);
        for n in SurfaceTable::bundled().names() {
            assert!(n == "unknown" || floor_color_of(&n).is_some(), "{n}");
        }
    }

    #[test]
    fn a_sample_folder_loads_and_a_broken_one_is_refused() {
        let dir = std::env::temp_dir().join(format!("cde-colors-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (i, c) in ColorClass::COLORS.iter().enumerate() {
            let h = (i * 40) as f64;
            let row = format!("1.0 {h} 50 50 37.5 {h} 50 50 37.5\n2.0 {h} 52 50 37 {h} 52 50 37\n");
            std::fs::write(dir.join(format!("{}.txt", file_stem(*c))), row).unwrap();
        }
        let m = load_color_data(&dir).expect("loads");
        assert_eq!(m.fewest_samples(), 2);
        assert!(m.source().contains("cde-colors"));
        // found by the search when a venv in the working dir holds it? no:
        // an explicit folder always wins
        assert_eq!(resolve_color_data(Some(&dir)), Some(dir.clone()));
        std::fs::write(dir.join("red.txt"), "1 2 3\n").unwrap();
        assert!(load_color_data(&dir).is_err());
        std::fs::remove_file(dir.join("red.txt")).unwrap();
        assert!(load_color_data(&dir).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_search_finds_a_venv_site_packages_folder() {
        let root = std::env::temp_dir().join(format!("cde-venv-{}", std::process::id()));
        let data = root.join("lib/python3.13/site-packages/codrone_edu/data");
        std::fs::create_dir_all(&data).unwrap();
        for c in ColorClass::COLORS {
            std::fs::write(
                data.join(format!("{}.txt", file_stem(c))),
                "0 0 0 0 0 0 0 0 0\n",
            )
            .unwrap();
        }
        let venv = root.clone();
        let found =
            find_color_data(move |k| (k == "VIRTUAL_ENV").then(|| venv.clone().into_os_string()));
        assert_eq!(found, Some(data));
        let _ = std::fs::remove_dir_all(&root);
    }
}
