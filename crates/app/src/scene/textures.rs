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

fn put(px: &mut [u8], size: u32, x: u32, y: u32, rgb: [f32; 3], k: f32) {
    let i = ((y * size + x) * 4) as usize;
    for c in 0..3 {
        px[i + c] = (rgb[c] * k).clamp(0.0, 255.0) as u8;
    }
    px[i + 3] = 255;
}

/// smooth value noise in 0..1 with `cells` cells across the (tiling) texture
fn value_noise(x: u32, y: u32, size: u32, cells: u32, salt: u32) -> f32 {
    let cell = size as f32 / cells as f32;
    let (fx, fy) = (x as f32 / cell, y as f32 / cell);
    let (x0, y0) = (fx.floor() as u32, fy.floor() as u32);
    let (tx, ty) = (fx - x0 as f32, fy - y0 as f32);
    let (sx, sy) = (tx * tx * (3.0 - 2.0 * tx), ty * ty * (3.0 - 2.0 * ty));
    let at = |i: u32, j: u32| unit((i % cells) * 92_821 + (j % cells) * 68_917 + salt);
    let top = at(x0, y0) + (at(x0 + 1, y0) - at(x0, y0)) * sx;
    let bottom = at(x0, y0 + 1) + (at(x0 + 1, y0 + 1) - at(x0, y0 + 1)) * sx;
    top + (bottom - top) * sy
}

/// a competition mat: grey foam tiles, `tiles` across one repeat, with a
/// fine dimpled surface and dark seams
pub fn foam_mat(size: u32, tiles: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let tile_px = size / tiles;
    let base = [118.0f32, 124.0, 132.0];
    for y in 0..size {
        for x in 0..size {
            let id = (x / tile_px) * 31 + y / tile_px;
            let tone = 0.94 + 0.08 * unit(id + 977);
            let dimple = 0.9 + 0.1 * unit(x * 7_919 + y * 104_729);
            let seam = x.is_multiple_of(tile_px) || y.is_multiple_of(tile_px);
            put(
                &mut px,
                size,
                x,
                y,
                base,
                tone * dimple * if seam { 0.55 } else { 1.0 },
            );
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// dark carpet: charcoal blue fibres, fine noise over a soft mottle
pub fn carpet(size: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let base = [52.0f32, 54.0, 66.0];
    for y in 0..size {
        for x in 0..size {
            let fibre = 0.75 + 0.5 * unit(x.wrapping_mul(15_485_863) ^ y.wrapping_mul(32_452_843));
            let mottle = 0.9 + 0.2 * value_noise(x, y, size, 8, 5);
            put(&mut px, size, x, y, base, fibre * mottle);
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// glossy tile: near white squares, `tiles` across one repeat, thin grout,
/// almost no texture on the tiles themselves
pub fn glossy_tile(size: u32, tiles: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let tile_px = size / tiles;
    let grout = (tile_px / 40).max(1);
    let base = [204.0f32, 200.0, 190.0];
    for y in 0..size {
        for x in 0..size {
            let line = x % tile_px < grout || y % tile_px < grout;
            let id = (x / tile_px) * 17 + y / tile_px;
            let tone = 0.985 + 0.015 * unit(id + 13);
            put(&mut px, size, x, y, base, if line { 0.8 } else { tone });
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// plain concrete: light grey with a faint, low contrast mottle
pub fn concrete(size: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let base = [168.0f32, 166.0, 160.0];
    for y in 0..size {
        for x in 0..size {
            let mottle =
                0.93 + 0.1 * value_noise(x, y, size, 6, 11) + 0.04 * value_noise(x, y, size, 24, 3);
            let speck = 0.98 + 0.02 * unit(x * 49_157 + y * 98_317);
            put(&mut px, size, x, y, base, mottle * speck);
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// a sunlit patch: white, full in the middle with a soft rim (the material
/// colour sets the strength)
pub fn patch(size: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let c = (size as f32 - 1.0) / 2.0;
    for y in 0..size {
        for x in 0..size {
            let r = (x as f32 - c).hypot(y as f32 - c) / c;
            // flat to 80 % of the radius, then a smooth edge
            let a = ((1.0 - r) / 0.2).clamp(0.0, 1.0);
            let a = a * a * (3.0 - 2.0 * a);
            let i = ((y * size + x) * 4) as usize;
            px[i..i + 4].copy_from_slice(&[255, 255, 255, (a * 255.0) as u8]);
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// mean luminance (0..255) and contrast (standard deviation) of level 0
#[cfg(test)]
pub fn stats(t: &Texture) -> (f32, f32) {
    let px = &t.levels[0];
    let lum: Vec<f32> = px
        .as_chunks::<4>()
        .0
        .iter()
        .map(|p| 0.2126 * f32::from(p[0]) + 0.7152 * f32::from(p[1]) + 0.0722 * f32::from(p[2]))
        .collect();
    let n = lum.len() as f32;
    let mean = lum.iter().sum::<f32>() / n;
    let var = lum.iter().map(|l| (l - mean).powi(2)).sum::<f32>() / n;
    (mean, var.sqrt())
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

/// a programming mat's print (assumed look, the real print isn't drawn in
/// the documents): near white vinyl with a thin dark border and a light grid
/// of 8 x 8 squares, multiplied by the mat's colour
pub fn mat_print(size: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    let cell = (size / 8).max(1);
    let border = (size / 64).max(1);
    let line = (size / 256).max(1);
    for y in 0..size {
        for x in 0..size {
            let edge = x < border || y < border || x >= size - border || y >= size - border;
            let grid = x % cell < line || y % cell < line;
            let k = if edge {
                0.25
            } else if grid {
                0.7
            } else {
                0.97 + 0.03 * unit(x * 7_919 + y * 104_729)
            };
            put(&mut px, size, x, y, [255.0; 3], k);
        }
    }
    Texture {
        size,
        levels: mip_chain(size, px),
    }
}

/// a fine woven look for fabric and cloth: light, low contrast threads
/// (multiplied by the part's colour)
pub fn weave(size: u32) -> Texture {
    let mut px = vec![0u8; (size * size * 4) as usize];
    for y in 0..size {
        for x in 0..size {
            let over = (x / 2 + y / 2) % 2 == 0;
            let thread = if over { 0.95 } else { 0.86 };
            let fleck = 0.97 + 0.03 * unit(x * 31_337 + y * 7_919);
            put(&mut px, size, x, y, [255.0; 3], thread * fleck);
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
    fn floor_surfaces_differ_the_way_the_real_ones_do() {
        let wood = stats(&floor_planks(128, 8, 4));
        let mat = stats(&foam_mat(128, 2));
        let dark = stats(&carpet(128));
        let tile = stats(&glossy_tile(128, 4));
        let concrete = stats(&concrete(128));
        // dark carpet is the darkest, glossy tile the lightest
        for other in [wood, mat, tile, concrete] {
            assert!(dark.0 < other.0 - 30.0, "{dark:?} vs {other:?}");
            assert!(tile.0 >= other.0, "{tile:?} vs {other:?}");
        }
        // tile and concrete are plain: less texture than wood or the mat
        assert!(concrete.1 < wood.1 && concrete.1 < mat.1, "{concrete:?}");
        assert!(tile.1 < wood.1, "{tile:?} vs {wood:?}");
        assert_eq!(carpet(64), carpet(64), "deterministic");
    }

    #[test]
    fn a_sun_patch_is_full_inside_and_clear_outside() {
        let t = patch(64);
        let a = |x: u32, y: u32| t.levels[0][((y * 64 + x) * 4 + 3) as usize];
        assert_eq!(a(32, 32), 255);
        assert_eq!(a(40, 32), 255);
        assert_eq!(a(0, 0), 0);
        assert_eq!(a(0, 32), 0);
    }

    #[test]
    fn the_mat_print_has_a_dark_border_and_a_light_grid() {
        let t = mat_print(128);
        let lum = |x: u32, y: u32| t.levels[0][((y * 128 + x) * 4) as usize];
        assert!(lum(0, 64) < 80, "border");
        assert!(lum(16, 70) < lum(20, 70), "grid line darker than the vinyl");
        assert!(lum(20, 70) > 230);
        assert_eq!(t, mat_print(128));
        let w = weave(16);
        assert_eq!(w.levels.len(), 5);
        let (mean, contrast) = stats(&w);
        assert!(mean > 200.0 && contrast < 20.0, "{mean} {contrast}");
    }

    #[test]
    fn the_net_is_see_through_between_cords() {
        let t = net(32, 0.06, 0.35);
        let a = |x: u32, y: u32| t.levels[0][((y * 32 + x) * 4 + 3) as usize];
        assert_eq!(a(16, 16), 0);
        assert_eq!(a(0, 16), (0.35f32 * 255.0) as u8);
    }
}
