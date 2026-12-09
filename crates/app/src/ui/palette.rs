//! interface colours. the default is the okabe-ito palette (safe for the
//! common forms of colour blindness); every status also carries text or a
//! symbol, so nothing depends on colour alone. field elements keep their real
//! colours, this only covers panels, lights and plots.

use bevy_egui::egui::Color32;

/// semantic colours used by the panels
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Palette {
    /// pass, connected, button held
    pub good: Color32,
    /// needs attention
    pub warn: Color32,
    /// danger banner, fail
    pub bad: Color32,
    /// informational accents
    pub info: Color32,
    /// unlit lights, disabled text
    pub off: Color32,
    /// stick plot lines: left x, left y, right x, right y
    pub axes: [Color32; 4],
}

// okabe & ito (2008), "color universal design"
const OI_ORANGE: Color32 = Color32::from_rgb(230, 159, 0);
const OI_SKY_BLUE: Color32 = Color32::from_rgb(86, 180, 233);
const OI_BLUISH_GREEN: Color32 = Color32::from_rgb(0, 158, 115);
const OI_YELLOW: Color32 = Color32::from_rgb(240, 228, 66);
const OI_BLUE: Color32 = Color32::from_rgb(0, 114, 178);
const OI_VERMILLION: Color32 = Color32::from_rgb(213, 94, 0);
const OI_REDDISH_PURPLE: Color32 = Color32::from_rgb(204, 121, 167);
const OFF_GREY: Color32 = Color32::from_rgb(90, 90, 90);

impl Palette {
    /// okabe-ito: blue = good, orange = warning, vermillion = bad
    pub const COLORBLIND_SAFE: Palette = Palette {
        good: OI_SKY_BLUE,
        warn: OI_ORANGE,
        bad: OI_VERMILLION,
        info: OI_BLUISH_GREEN,
        off: OFF_GREY,
        axes: [OI_SKY_BLUE, OI_ORANGE, OI_BLUISH_GREEN, OI_REDDISH_PURPLE],
    };

    /// conventional traffic light colours, for people who prefer them
    pub const TRAFFIC_LIGHT: Palette = Palette {
        good: Color32::from_rgb(60, 180, 75),
        warn: OI_YELLOW,
        bad: Color32::from_rgb(220, 50, 47),
        info: OI_BLUE,
        off: OFF_GREY,
        axes: [
            Color32::from_rgb(60, 180, 75),
            OI_YELLOW,
            Color32::from_rgb(220, 50, 47),
            OI_SKY_BLUE,
        ],
    };

    pub fn for_settings(colorblind_safe: bool) -> Palette {
        if colorblind_safe {
            Palette::COLORBLIND_SAFE
        } else {
            Palette::TRAFFIC_LIGHT
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lum(c: Color32) -> f32 {
        // relative luminance, wcag
        let f = |v: u8| {
            let s = v as f32 / 255.0;
            if s <= 0.039_28 {
                s / 12.92
            } else {
                ((s + 0.055) / 1.055).powf(2.4)
            }
        };
        0.2126 * f(c.r()) + 0.7152 * f(c.g()) + 0.0722 * f(c.b())
    }

    #[test]
    fn good_and_bad_differ_in_brightness_not_just_hue() {
        // red/green blindness keeps luminance, so the safe palette must
        // separate good and bad by it too
        let p = Palette::COLORBLIND_SAFE;
        assert!((lum(p.good) - lum(p.bad)).abs() > 0.1);
        assert_ne!(p.good, p.bad);
        assert_ne!(p.warn, p.bad);
    }
}
