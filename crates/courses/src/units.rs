//! units of a course file. files keep the units the documents use (the
//! manual measures in inches and feet); everything inside the sim is SI.
//! every conversion between file units and SI goes through here. owner C

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum LengthUnit {
    M,
    Cm,
    Mm,
    In,
    Ft,
}

impl LengthUnit {
    /// metres per unit
    pub fn metres(self) -> f64 {
        match self {
            LengthUnit::M => 1.0,
            LengthUnit::Cm => 0.01,
            LengthUnit::Mm => 0.001,
            LengthUnit::In => 0.0254,
            LengthUnit::Ft => 0.3048,
        }
    }

    /// the unit as files write it
    pub fn name(self) -> &'static str {
        match self {
            LengthUnit::M => "m",
            LengthUnit::Cm => "cm",
            LengthUnit::Mm => "mm",
            LengthUnit::In => "in",
            LengthUnit::Ft => "ft",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum AngleUnit {
    Deg,
    Rad,
}

impl AngleUnit {
    /// radians per unit
    pub fn radians(self) -> f64 {
        match self {
            AngleUnit::Deg => std::f64::consts::PI / 180.0,
            AngleUnit::Rad => 1.0,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            AngleUnit::Deg => "deg",
            AngleUnit::Rad => "rad",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Units {
    pub length: LengthUnit,
    pub angle: AngleUnit,
}

impl Units {
    /// metres and radians
    pub const SI: Units = Units {
        length: LengthUnit::M,
        angle: AngleUnit::Rad,
    };

    /// inches and degrees, what the RECF documents use
    pub const INCH_DEG: Units = Units {
        length: LengthUnit::In,
        angle: AngleUnit::Deg,
    };

    /// a length in these units -> metres
    pub fn length_si(&self, v: f64) -> f64 {
        v * self.length.metres()
    }

    /// an angle in these units -> radians
    pub fn angle_si(&self, v: f64) -> f64 {
        v * self.angle.radians()
    }

    /// metres -> a length in these units
    pub fn length_from_si(&self, metres: f64) -> f64 {
        metres / self.length.metres()
    }

    /// radians -> an angle in these units
    pub fn angle_from_si(&self, radians: f64) -> f64 {
        radians / self.angle.radians()
    }

    /// a floor point [x, y] in these units -> metres
    pub fn point_si(&self, p: [f64; 2]) -> [f64; 2] {
        [self.length_si(p[0]), self.length_si(p[1])]
    }

    /// a length given in `from` units -> these units
    pub fn length_from(&self, v: f64, from: Units) -> f64 {
        self.length_from_si(from.length_si(v))
    }

    /// an angle given in `from` units -> these units
    pub fn angle_from(&self, v: f64, from: Units) -> f64 {
        self.angle_from_si(from.angle_si(v))
    }
}

/// SI factor of a plain number param's `unit` (element library): masses to
/// kg, times to s, percent to a fraction, "" or "1" as written. None for a
/// unit this crate doesn't know
pub fn number_unit_si(unit: &str) -> Option<f64> {
    match unit {
        "" | "1" => Some(1.0),
        "%" => Some(0.01),
        "s" => Some(1.0),
        "ms" => Some(0.001),
        "kg" => Some(1.0),
        "g" => Some(0.001),
        "oz" => Some(0.028_349_523_125),
        "lb" => Some(0.453_592_37),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inches_and_degrees_convert_exactly() {
        let u = Units::INCH_DEG;
        assert_eq!(u.length_si(100.0), 2.54);
        assert!((u.angle_si(180.0) - std::f64::consts::PI).abs() < 1e-15);
        assert!((u.length_from_si(2.54) - 100.0).abs() < 1e-12);
        assert!((u.angle_from_si(std::f64::consts::FRAC_PI_2) - 90.0).abs() < 1e-12);
        assert_eq!(u.point_si([10.0, -20.0]), [0.254, -0.508]);
    }

    #[test]
    fn lengths_move_between_file_units() {
        let ft = Units {
            length: LengthUnit::Ft,
            angle: AngleUnit::Rad,
        };
        assert!((Units::INCH_DEG.length_from(20.0, ft) - 240.0).abs() < 1e-9);
        assert!((ft.length_from(6.0, Units::INCH_DEG) - 0.5).abs() < 1e-12);
        let cm = Units {
            length: LengthUnit::Cm,
            angle: AngleUnit::Deg,
        };
        assert!((Units::SI.length_from(17.0, cm) - 0.17).abs() < 1e-15);
        assert!((Units::SI.angle_from(90.0, cm) - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert_eq!(LengthUnit::Mm.metres(), 0.001);
        assert_eq!(LengthUnit::In.name(), "in");
        assert_eq!(AngleUnit::Deg.name(), "deg");
    }

    #[test]
    fn number_units_cover_masses_and_fractions() {
        assert_eq!(number_unit_si("g"), Some(0.001));
        assert_eq!(number_unit_si("%"), Some(0.01));
        assert_eq!(number_unit_si(""), Some(1.0));
        assert!((number_unit_si("oz").unwrap() - 0.0283495).abs() < 1e-6);
        assert_eq!(number_unit_si("furlong"), None);
    }
}
