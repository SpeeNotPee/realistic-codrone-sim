//! the on-screen copy of the controller's 128 x 64 one bit lcd. the
//! emulator gives row major pixels (1 = dark); this turns them into an egui
//! image that is drawn with nearest filtering so every pixel stays crisp.

use super::UiData;
use super::bridge;
use crate::settings::Settings;
use crate::sim_link::SimLink;
use bevy::prelude::*;
use bevy_egui::egui::{Color32, ColorImage};
use bevy_egui::{EguiContexts, egui};

#[derive(Resource, Default)]
pub struct ScreenUi {
    texture: Option<egui::TextureHandle>,
    revision: Option<u64>,
    /// the copy shows (a script drew on the screen)
    pub showing: bool,
}

/// show the copy whenever a script has drawn on the controller screen
pub fn draw_copy(
    mut contexts: EguiContexts,
    mut st: ResMut<ScreenUi>,
    link: Res<SimLink>,
    settings: Res<Settings>,
    data: Res<UiData>,
) -> Result {
    let screen = bridge::controller_screen(&link).filter(|s| s.drawn_by_script);
    st.showing = screen.is_some() && settings.ui.show_controller_screen;
    let Some(screen) = screen.filter(|_| settings.ui.show_controller_screen) else {
        return Ok(());
    };
    let ctx = contexts.ctx_mut()?;
    let rgb = |c: [u8; 3]| Color32::from_rgb(c[0], c[1], c[2]);
    if st.revision != Some(screen.revision) || st.texture.is_none() {
        let image = to_image(
            screen.width,
            screen.height,
            &screen.pixels,
            rgb(data.screen_dark),
            rgb(data.screen_light),
        );
        match &mut st.texture {
            Some(t) => t.set(image, egui::TextureOptions::NEAREST),
            None => {
                st.texture = Some(ctx.load_texture(
                    "controller-screen",
                    image,
                    egui::TextureOptions::NEAREST,
                ));
            }
        }
        st.revision = Some(screen.revision);
    }
    let Some(texture) = &st.texture else {
        return Ok(());
    };
    // whole screen pixels per lcd pixel, so nothing blurs. egui's zoom (the ui
    // scale) multiplies points into pixels, so divide it back out
    let zoom = ctx.zoom_factor();
    let ppp = ctx.pixels_per_point();
    let scale = ((data.screen_scale as f32 * zoom).round()).max(1.0);
    let size = egui::vec2(screen.width as f32, screen.height as f32) * scale / ppp;
    let rect = ctx.content_rect();
    egui::Window::new("Controller screen")
        .resizable(false)
        .collapsible(true)
        .default_pos([rect.right() - size.x - 40.0, rect.bottom() - size.y - 80.0])
        .show(ctx, |ui| {
            ui.image((texture.id(), size));
            let note = if screen.texts.is_empty() {
                "drawn by the script".to_string()
            } else {
                // DisplayDrawString packets: the glyphs are drawn as boxes
                format!(
                    "drawn by the script; text packets as boxes: {}",
                    screen.texts.join(" | ")
                )
            };
            ui.label(egui::RichText::new(note).small());
        });
    Ok(())
}

/// pixels (row major, nonzero = dark) as an image. a short buffer leaves the
/// rest light, extra values are ignored
pub fn to_image<T>(
    width: usize,
    height: usize,
    pixels: &[T],
    dark: Color32,
    light: Color32,
) -> ColorImage
where
    T: Copy,
    u8: From<T>,
{
    let mut out = vec![light; width * height];
    for (o, &p) in out.iter_mut().zip(pixels) {
        if u8::from(p) != 0 {
            *o = dark;
        }
    }
    ColorImage::new([width, height], out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const DARK: Color32 = Color32::from_rgb(20, 24, 20);
    const LIGHT: Color32 = Color32::from_rgb(170, 190, 160);

    #[test]
    fn pixels_map_row_major_with_dark_for_one() {
        let (w, h) = (128, 64);
        let mut px = vec![0u8; w * h];
        px[0] = 1; // top left
        px[5 * w + 10] = 1; // x 10, y 5
        px[w * h - 1] = 1; // bottom right
        let img = to_image(w, h, &px, DARK, LIGHT);
        assert_eq!(img.size, [128, 64]);
        assert_eq!(img.pixels.len(), w * h);
        assert_eq!(img.pixels[0], DARK);
        assert_eq!(img.pixels[1], LIGHT);
        assert_eq!(img.pixels[5 * w + 10], DARK);
        assert_eq!(img.pixels[10 * w + 5], LIGHT, "not transposed");
        assert_eq!(img.pixels[w * h - 1], DARK);
        assert_eq!(img.pixels.iter().filter(|&&c| c == DARK).count(), 3);
    }

    #[test]
    fn bools_work_too_and_short_buffers_stay_light() {
        let img = to_image(4, 2, &[true, false, true], DARK, LIGHT);
        assert_eq!(
            img.pixels,
            [DARK, LIGHT, DARK, LIGHT, LIGHT, LIGHT, LIGHT, LIGHT]
        );
    }
}
