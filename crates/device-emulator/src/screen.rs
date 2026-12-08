//! the virtual controller's 128 x 64 one bit lcd, drawn by the Display
//! packets (docs/protocol.md, "Controller display"). a pixel is either dark
//! (DisplayPixel Black, shown as 1) or light (White, shown as 0); the screen
//! starts light. coordinates outside the screen are clipped.
//!
//! the library's controller_draw_* helpers draw on a PIL canvas on the pc and
//! send it as one DisplayDrawPoint per dark pixel, so those come out exact.
//! the shape packets (line, rect, circle) are drawn the obvious way; how the
//! real firmware rounds their edges, and its dotted/dashed patterns, are
//! assumed. strings need the controller's LiberationMono glyphs, which we
//! don't have: each character is drawn as a box filling its cell and the
//! text itself is kept in `texts` so tests can still read it.

use cde_protocol::enums::{DisplayAlign, DisplayFont, DisplayLine, DisplayPixel};

pub const WIDTH: usize = 128;
/// x, y, width, height
pub type Rect = (i32, i32, i32, i32);
pub const HEIGHT: usize = 64;

/// dashed lines: this many pixels on, then off (assumed)
const DASH_ON: usize = 4;
const DASH_OFF: usize = 2;

/// a string drawn on the screen, kept as text
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScreenText {
    pub x: i32,
    pub y: i32,
    pub font: u8,
    pub text: String,
}

/// the lcd
#[derive(Clone, Debug, PartialEq)]
pub struct Screen {
    /// row major, true = dark
    pixels: Vec<bool>,
    pub texts: Vec<ScreenText>,
}

impl Default for Screen {
    fn default() -> Screen {
        Screen {
            pixels: vec![false; WIDTH * HEIGHT],
            texts: Vec::new(),
        }
    }
}

/// how a drawing op changes a pixel. Outline is treated like Black (assumed)
fn paint(old: bool, pixel: DisplayPixel) -> bool {
    match pixel {
        DisplayPixel::Black | DisplayPixel::Outline => true,
        DisplayPixel::White => false,
        DisplayPixel::Inverse => !old,
    }
}

/// glyph cell (width, height) of a DisplayFont
fn cell(font: DisplayFont) -> (i32, i32) {
    match font {
        DisplayFont::LiberationMono5x8 => (5, 8),
        DisplayFont::LiberationMono10x16 => (10, 16),
    }
}

impl Screen {
    pub fn get(&self, x: i32, y: i32) -> bool {
        Screen::index(x, y).is_some_and(|i| self.pixels[i])
    }

    /// "0101..." strings, one per row, 1 = dark
    pub fn rows(&self) -> Vec<String> {
        self.pixels
            .chunks(WIDTH)
            .map(|row| row.iter().map(|p| if *p { '1' } else { '0' }).collect())
            .collect()
    }

    pub fn dark_pixels(&self) -> usize {
        self.pixels.iter().filter(|p| **p).count()
    }

    fn index(x: i32, y: i32) -> Option<usize> {
        let inside = (0..WIDTH as i32).contains(&x) && (0..HEIGHT as i32).contains(&y);
        inside.then(|| y as usize * WIDTH + x as usize)
    }

    pub fn point(&mut self, x: i32, y: i32, pixel: DisplayPixel) {
        if let Some(i) = Screen::index(x, y) {
            self.pixels[i] = paint(self.pixels[i], pixel);
        }
    }

    /// DisplayClear with one byte: the whole screen
    pub fn clear_all(&mut self, pixel: DisplayPixel) {
        for p in &mut self.pixels {
            *p = paint(*p, pixel);
        }
        self.texts.clear();
    }

    /// DisplayClear with a rectangle
    pub fn clear(&mut self, x: i32, y: i32, w: i32, h: i32, pixel: DisplayPixel) {
        self.fill(x, y, w, h, pixel);
    }

    pub fn invert(&mut self, x: i32, y: i32, w: i32, h: i32) {
        self.fill(x, y, w, h, DisplayPixel::Inverse);
    }

    fn fill(&mut self, x: i32, y: i32, w: i32, h: i32, pixel: DisplayPixel) {
        for yy in y..y.saturating_add(h) {
            for xx in x..x.saturating_add(w) {
                self.point(xx, yy, pixel);
            }
        }
    }

    /// bresenham line, both ends included
    pub fn line(
        &mut self,
        from: (i32, i32),
        to: (i32, i32),
        pixel: DisplayPixel,
        style: DisplayLine,
    ) {
        for (n, (x, y)) in line_points(from, to).into_iter().enumerate() {
            if drawn(n, style) {
                self.point(x, y, pixel);
            }
        }
    }

    /// x..x+w-1 by y..y+h-1, outline or filled
    pub fn rect(&mut self, r: Rect, pixel: DisplayPixel, fill: bool, style: DisplayLine) {
        let (x, y, w, h) = r;
        if w <= 0 || h <= 0 {
            return;
        }
        if fill {
            self.fill(x, y, w, h, pixel);
            return;
        }
        let (r, b) = (x + w - 1, y + h - 1);
        self.line((x, y), (r, y), pixel, style);
        if h > 1 {
            self.line((x, b), (r, b), pixel, style);
        }
        if h > 2 {
            self.line((x, y + 1), (x, b - 1), pixel, style);
            if w > 1 {
                self.line((r, y + 1), (r, b - 1), pixel, style);
            }
        }
    }

    /// midpoint circle around (cx, cy)
    pub fn circle(&mut self, cx: i32, cy: i32, radius: i32, pixel: DisplayPixel, fill: bool) {
        if radius < 0 {
            return;
        }
        let mut seen = std::collections::BTreeSet::new();
        for (dx, dy) in circle_octant(radius) {
            for (sx, sy) in [(dx, dy), (dy, dx)] {
                for (px, py) in [(sx, sy), (-sx, sy), (sx, -sy), (-sx, -sy)] {
                    if fill {
                        for x in -px.abs()..=px.abs() {
                            seen.insert((cx + x, cy + py));
                        }
                    } else {
                        seen.insert((cx + px, cy + py));
                    }
                }
            }
        }
        // each pixel once, so Inverse doesn't cancel itself out
        for (x, y) in seen {
            self.point(x, y, pixel);
        }
    }

    /// DisplayDrawString: one box per character (see the module comment)
    pub fn string(&mut self, at: (i32, i32), font: DisplayFont, pixel: DisplayPixel, text: &str) {
        let (x, y) = at;
        let (w, h) = cell(font);
        for (i, c) in text.chars().enumerate() {
            if !c.is_whitespace() {
                let cx = x + i as i32 * w;
                self.rect((cx, y, w - 1, h - 1), pixel, true, DisplayLine::Solid);
            }
        }
        self.texts.push(ScreenText {
            x,
            y,
            font: font.raw(),
            text: text.to_string(),
        });
    }

    /// DisplayDrawStringAlign: the string placed inside x_start..x_end at y
    pub fn string_align(
        &mut self,
        span: (i32, i32, i32),
        align: DisplayAlign,
        font: DisplayFont,
        pixel: DisplayPixel,
        text: &str,
    ) {
        let width = cell(font).0 * text.chars().count() as i32;
        let (start, end, y) = span;
        let x = match align {
            DisplayAlign::Left => start,
            DisplayAlign::Center => (start + end - width) / 2,
            DisplayAlign::Right => end - width,
        };
        self.string((x, y), font, pixel, text);
    }
}

/// is the n-th pixel of a line drawn in this style
fn drawn(n: usize, style: DisplayLine) -> bool {
    match style {
        DisplayLine::Solid => true,
        DisplayLine::Dotted => n.is_multiple_of(2),
        DisplayLine::Dashed => n % (DASH_ON + DASH_OFF) < DASH_ON,
    }
}

fn line_points(from: (i32, i32), to: (i32, i32)) -> Vec<(i32, i32)> {
    let (mut x, mut y) = from;
    let dx = (to.0 - x).abs();
    let dy = -(to.1 - y).abs();
    let sx = if x < to.0 { 1 } else { -1 };
    let sy = if y < to.1 { 1 } else { -1 };
    let mut err = dx + dy;
    let mut out = vec![(x, y)];
    while (x, y) != to {
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
        out.push((x, y));
    }
    out
}

/// (x, y) of one octant of a midpoint circle, x from r down to y
fn circle_octant(r: i32) -> Vec<(i32, i32)> {
    let (mut x, mut y, mut d) = (r, 0, 1 - r);
    let mut out = Vec::new();
    while x >= y {
        out.push((x, y));
        y += 1;
        if d < 0 {
            d += 2 * y + 1;
        } else {
            x -= 1;
            d += 2 * (y - x) + 1;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use DisplayPixel::{Black, Inverse, White};

    #[test]
    fn starts_light_and_points_paint_and_clip() {
        let mut s = Screen::default();
        assert_eq!(s.dark_pixels(), 0);
        assert_eq!(s.rows().len(), HEIGHT);
        assert!(s.rows().iter().all(|r| r.len() == WIDTH));
        s.point(0, 0, Black);
        s.point(127, 63, Black);
        s.point(128, 0, Black);
        s.point(-1, 5, Black);
        assert_eq!(s.dark_pixels(), 2);
        assert!(s.rows()[0].starts_with("10"));
        assert!(s.rows()[63].ends_with('1'));
        s.point(0, 0, Inverse);
        s.point(127, 63, White);
        assert_eq!(s.dark_pixels(), 0);
    }

    #[test]
    fn lines_include_both_ends_and_follow_the_style() {
        let mut s = Screen::default();
        s.line((10, 5), (19, 5), Black, DisplayLine::Solid);
        assert_eq!(s.dark_pixels(), 10);
        let mut s = Screen::default();
        s.line((0, 0), (9, 9), Black, DisplayLine::Solid);
        assert!((0..10).all(|i| s.get(i, i)));
        let mut s = Screen::default();
        s.line((0, 0), (9, 0), Black, DisplayLine::Dotted);
        assert_eq!(s.dark_pixels(), 5);
        let mut s = Screen::default();
        s.line((0, 0), (11, 0), Black, DisplayLine::Dashed);
        assert_eq!(s.dark_pixels(), 8);
    }

    #[test]
    fn rectangles_outline_or_fill_width_by_height() {
        let mut s = Screen::default();
        s.rect((2, 3, 10, 5), Black, false, DisplayLine::Solid);
        assert_eq!(s.dark_pixels(), 2 * 10 + 2 * 3);
        assert!(s.get(2, 3) && s.get(11, 7) && !s.get(12, 7) && !s.get(5, 5));
        let mut s = Screen::default();
        s.rect((2, 3, 10, 5), Black, true, DisplayLine::Solid);
        assert_eq!(s.dark_pixels(), 50);
        s.clear(2, 3, 5, 5, White);
        assert_eq!(s.dark_pixels(), 25);
        s.invert(0, 0, 128, 64);
        assert_eq!(s.dark_pixels(), WIDTH * HEIGHT - 25);
    }

    #[test]
    fn circles_are_symmetric_and_fill() {
        let mut s = Screen::default();
        s.circle(60, 30, 10, Black, false);
        assert!(s.get(70, 30) && s.get(50, 30) && s.get(60, 20) && s.get(60, 40));
        assert!(!s.get(60, 30));
        let ring = s.dark_pixels();
        let mut f = Screen::default();
        f.circle(60, 30, 10, Black, true);
        assert!(f.get(60, 30) && f.dark_pixels() > ring);
        // area close to pi r^2
        let area = f.dark_pixels() as f64;
        assert!((area - std::f64::consts::PI * 100.0).abs() < 40.0, "{area}");
    }

    #[test]
    fn strings_are_boxes_with_the_text_kept() {
        let mut s = Screen::default();
        s.string((0, 0), DisplayFont::LiberationMono5x8, Black, "A b");
        assert_eq!(s.dark_pixels(), 2 * 4 * 7);
        assert_eq!(s.texts[0].text, "A b");
        s.string_align(
            (0, 127, 20),
            DisplayAlign::Right,
            DisplayFont::LiberationMono5x8,
            Black,
            "OK",
        );
        assert_eq!(s.texts[1].x, 127 - 10);
        s.clear_all(White);
        assert!(s.texts.is_empty() && s.dark_pixels() == 0);
        s.clear_all(Black);
        assert_eq!(s.dark_pixels(), WIDTH * HEIGHT);
    }
}
