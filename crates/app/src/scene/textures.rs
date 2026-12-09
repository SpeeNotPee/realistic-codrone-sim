//! procedural textures (the floor planks, the net) with their mip chains, so
//! the floor gives depth cues without shimmering in the distance. the pixel
//! work is pure; `image()` wraps it for bevy

use bevy::asset::RenderAssetUsages;
use bevy::image::{Image, ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};

/// a square rgba8 texture and its mips, level 0 first
#[derive(Debug, Clone, PartialEq)]
pub struct Texture {
    pub size: u32,
    pub levels: Vec<Vec<u8>>,
}

/// small deterministic hash so textures are the same every run
fn hash(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    x
}

fn unit(x: u32) -> f32 {
    (hash(x) & 0xffff) as f32 / 65535.0
}

/// box filtered mips down to 1x1. `size` must be a power of two
pub fn mip_chain(size: u32, base: Vec<u8>) -> Vec<Vec<u8>> {
    let mut levels = vec![base];
    let mut s = size;
    while s > 1 {
        let prev = levels.last().map_or(&[][..], |v| v.as_slice());
        let n = s / 2;
        let mut next = vec![0u8; (n * n * 4) as usize];
        for y in 0..n {
            for x in 0..n {
                for c in 0..4 {
                    let at = |xx: u32, yy: u32| u32::from(prev[((yy * s + xx) * 4 + c) as usize]);
                    let sum = at(2 * x, 2 * y)
                        + at(2 * x + 1, 2 * y)
                        + at(2 * x, 2 * y + 1)
                        + at(2 * x + 1, 2 * y + 1);
                    next[((y * n + x) * 4 + c) as usize] = ((sum + 2) / 4) as u8;
                }
            }
        }
        levels.push(next);
        s = n;
    }
    levels
}

/// maple strip flooring: `planks` boards across (u), each split into boards of
/// varying length along v, with seams and a little grain. one texture repeat
/// covers `planks` board widths across and `boards` board lengths along
pub fn floor_planks(size: u32, planks: u32, boards: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let plank_px = size / planks;
    let board_px = size / boards;
    // light maple, srgb
    let base = [196.0f32, 160.0, 112.0];
    for y in 0..size {
        for x in 0..size {
            let col = x / plank_px;
            // each column's boards are offset so seams don't line up
            let offset = (unit(col * 7919) * board_px as f32) as u32;
            let yy = (y + offset) % size;
            let board = yy / board_px;
            let id = col * 131 + board;
            let tone = 0.85 + 0.25 * unit(id);
            let grain = 0.94 + 0.06 * ((x as f32 * 0.9 + unit(id + 1) * 40.0).sin() * 0.5 + 0.5);
            let fleck = 0.97 + 0.03 * unit(x * 9176 + y * 31337);
            let seam_x = x.is_multiple_of(plank_px);
            let seam_y = yy.is_multiple_of(board_px);
            let shade = if seam_x || seam_y { 0.7 } else { 1.0 };
            let k = tone * grain * fleck * shade;
            let i = ((y * size + x) * 4) as usize;
            for c in 0..3 {
                px[i + c] = (base[c] * k).clamp(0.0, 255.0) as u8;
            }
            px[i + 3] = 255;
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// a net: dark cords on transparent, one mesh cell per texture repeat.
/// `cord` is the cord thickness as a share of the cell
pub fn net(size: u32, cord: f32, opacity: f32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let edge = ((size as f32 * cord).ceil() as u32).max(1);
    let alpha = (opacity.clamp(0.0, 1.0) * 255.0) as u8;
    for y in 0..size {
        for x in 0..size {
            let on = x < edge || y < edge;
            let i = ((y * size + x) * 4) as usize;
            px[i..i + 4].copy_from_slice(&[30, 30, 34, if on { alpha } else { 0 }]);
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// a soft round shadow: white, alpha falling off from the centre (the
/// material's colour tints it)
pub fn blob(size: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let c = (size as f32 - 1.0) / 2.0;
    for y in 0..size {
        for x in 0..size {
            let r = ((x as f32 - c).hypot(y as f32 - c) / c).min(1.0);
            // smooth falloff, full in the middle
            let a = (1.0 - r * r).powf(1.5);
            let i = ((y * size + x) * 4) as usize;
            px[i..i + 4].copy_from_slice(&[255, 255, 255, (a * 255.0) as u8]);
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// a bevy image with the mips, repeating, trilinear + anisotropic filtering
pub fn image(t: &Texture, srgb: bool) -> Image {
    let data: Vec<u8> = t.levels.concat();
    let format = if srgb {
        TextureFormat::Rgba8UnormSrgb
    } else {
        TextureFormat::Rgba8Unorm
    };
    let mut img = Image::new_uninit(
        Extent3d {
            width: t.size,
            height: t.size,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        format,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.data = Some(data);
    img.texture_descriptor.mip_level_count = t.levels.len() as u32;
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        address_mode_w: ImageAddressMode::Repeat,
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 16,
        ..Default::default()
    });
    img
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mips_go_down_to_one_pixel_and_average() {
        let base = vec![
            0u8, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 255,
        ];
        let levels = mip_chain(2, base);
        assert_eq!(levels.len(), 2);
        assert_eq!(levels[1], vec![128, 128, 128, 255]);
        let t = floor_planks(64, 4, 2);
        assert_eq!(t.levels.len(), 7);
        assert_eq!(t.levels[0].len(), 64 * 64 * 4);
        assert_eq!(t.levels[6].len(), 4);
    }

    #[test]
    fn the_floor_has_visible_seams_and_is_deterministic() {
        let t = floor_planks(128, 4, 2);
        assert_eq!(t, floor_planks(128, 4, 2));
        let px = &t.levels[0];
        let lum = |x: u32, y: u32| u32::from(px[((y * 128 + x) * 4) as usize]);
        assert!(lum(0, 7) < lum(5, 7), "a seam is darker than the board");
    }

    #[test]
    fn the_blob_is_dark_in_the_middle_and_clear_at_the_edge() {
        let t = blob(32);
        let a = |x: u32, y: u32| t.levels[0][((y * 32 + x) * 4 + 3) as usize];
        assert!(a(16, 16) > 240);
        assert_eq!(a(0, 0), 0);
    }

    #[test]
    fn the_net_is_see_through_between_cords() {
        let t = net(32, 0.06, 0.35);
        let a = |x: u32, y: u32| t.levels[0][((y * 32 + x) * 4 + 3) as usize];
        assert_eq!(a(16, 16), 0);
        assert_eq!(a(0, 16), (0.35f32 * 255.0) as u8);
    }
}
