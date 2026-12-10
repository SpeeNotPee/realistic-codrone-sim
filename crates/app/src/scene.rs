//! the gym, the netted field and the lights. dimensions come from
//! assets/scenes/free-flight.toml, which cites the official documents (see
//! `layout`). owner: core (B1)

pub mod env_visuals;
pub mod layout;
pub mod textures;
pub mod world;

pub use layout::Scene;

use crate::frames;
use bevy::light::{CascadeShadowConfigBuilder, NotShadowCaster};
use bevy::math::Affine2;
use bevy::prelude::*;
use std::path::{Path, PathBuf};

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        let scene = load_scene();
        app.insert_resource(SceneLayout(scene))
            .add_systems(Startup, spawn_scene)
            .add_systems(
                Update,
                (
                    env_visuals::follow_environment,
                    env_visuals::show_training_aids,
                    world::load_world,
                ),
            );
    }
}

/// the loaded scene file
#[derive(Resource, Debug, Clone)]
pub struct SceneLayout(pub Scene);

/// the overhead light; perf.rs turns its shadow maps on for Medium and High
#[derive(Component)]
pub struct SceneSun;

const SCENE_FILE: &str = "assets/scenes/free-flight.toml";

/// a data file next to the repo (above the executable) or in the working
/// directory, like the drone profile
pub fn find_asset(relative: &str) -> Option<PathBuf> {
    let exe_dirs = std::env::current_exe()
        .ok()
        .map(|exe| {
            exe.ancestors()
                .skip(1)
                .map(Path::to_path_buf)
                .collect::<Vec<_>>()
        })
        .unwrap_or_default();
    exe_dirs
        .into_iter()
        .chain(std::env::current_dir().ok())
        .map(|d| d.join(relative))
        .find(|p| p.is_file())
}

/// the scene file from disk if there is one (so edits apply without a
/// rebuild), else the built-in copy. a broken file is reported, then the
/// built-in copy is used
fn load_scene() -> Scene {
    if let Some(path) = find_asset(SCENE_FILE) {
        match std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| Scene::from_toml(&t))
        {
            Ok(s) => {
                info!("[scene] {}", path.display());
                return s;
            }
            Err(e) => error!("[scene] {}: {e}; using the built-in copy", path.display()),
        }
    }
    Scene::from_toml(layout::FREE_FLIGHT_TOML).expect("the built-in scene is valid (tested)")
}

/// a sim frame point as a bevy translation
fn at(x: f64, y: f64, z: f64) -> Vec3 {
    frames::position(sim_core::Vec3::new(x, y, z))
}

/// an axis aligned box given in the sim frame (centre and size along x, y, z)
fn sim_box(centre: [f64; 3], size: [f64; 3]) -> (Cuboid, Transform) {
    (
        Cuboid::new(size[1] as f32, size[2] as f32, size[0] as f32),
        Transform::from_translation(at(centre[0], centre[1], centre[2])),
    )
}

/// how many board widths and lengths one floor texture repeat covers
const FLOOR_TEX_PLANKS: u32 = 8;
const FLOOR_TEX_BOARDS: u32 = 4;
const FLOOR_TEX_SIZE: u32 = 512;
const NET_TEX_SIZE: u32 = 32;
/// cord thickness as a share of one mesh cell, as drawn
const NET_CORD_SHARE: f32 = 0.05;
/// thin floor markings sit this far above the floor so they don't z-fight
const MARKING_LIFT: f64 = 0.001;
const MARKING_THICKNESS: f64 = 0.002;
const WALL_THICKNESS: f64 = 0.2;
/// the bleachers run along this share of the gym's length
const BLEACHER_SHARE: f64 = 0.6;

fn spawn_scene(
    mut commands: Commands,
    layout: Res<SceneLayout>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let s = &layout.0;
    let (gx0, gx1) = s.gym_x_range();
    let (gy0, gy1) = s.gym_y_range();
    let (fx0, fx1) = s.field_x_range();
    let (fy0, fy1) = s.field_y_range();
    let (gcx, gcy) = ((gx0 + gx1) / 2.0, (gy0 + gy1) / 2.0);
    let (fcx, fcy) = s.field_centre();

    // floor: maple strips running along x
    let floor_tex = images.add(textures::image(
        &textures::floor_planks(FLOOR_TEX_SIZE, FLOOR_TEX_PLANKS, FLOOR_TEX_BOARDS),
        true,
    ));
    let repeat_across = s.plank_width * f64::from(FLOOR_TEX_PLANKS);
    let repeat_along = s.plank_length * f64::from(FLOOR_TEX_BOARDS);
    let hardwood = env_visuals::floor_look(
        sim_core::environment::FloorSurface::GymHardwood,
        s.plank_width,
        s.plank_length,
    );
    let floor_mat = materials.add(StandardMaterial {
        base_color_texture: Some(floor_tex),
        perceptual_roughness: hardwood.roughness,
        reflectance: hardwood.reflectance,
        uv_transform: Affine2::from_scale(Vec2::new(
            (s.gym_width / repeat_across) as f32,
            (s.gym_length / repeat_along) as f32,
        )),
        ..default()
    });
    let hardwood_mat = floor_mat.clone();
    commands.spawn((
        Name::new("floor"),
        env_visuals::SceneFloor,
        Mesh3d(meshes.add(Plane3d::new(
            Vec3::Y,
            Vec2::new((s.gym_width / 2.0) as f32, (s.gym_length / 2.0) as f32),
        ))),
        MeshMaterial3d(floor_mat),
        Transform::from_translation(at(gcx, gcy, 0.0)),
    ));

    // field markings: white perimeter, the pilot station and the start strip
    let white = materials.add(StandardMaterial {
        base_color: Color::srgb(0.95, 0.95, 0.95),
        perceptual_roughness: 0.8,
        ..default()
    });
    let w = s.perimeter_line_width;
    let z = MARKING_LIFT + MARKING_THICKNESS / 2.0;
    let lines = [
        ([fx0, fcy, z], [w, s.field_width + w, MARKING_THICKNESS]),
        ([fx1, fcy, z], [w, s.field_width + w, MARKING_THICKNESS]),
        ([fcx, fy0, z], [s.field_length + w, w, MARKING_THICKNESS]),
        ([fcx, fy1, z], [s.field_length + w, w, MARKING_THICKNESS]),
    ];
    for (c, size) in lines {
        let (cuboid, t) = sim_box(c, size);
        commands.spawn((
            Name::new("perimeter"),
            Mesh3d(meshes.add(cuboid)),
            MeshMaterial3d(white.clone()),
            t,
        ));
    }
    // colours as drawn in figure 5.2 (manual p41): blue pilot station, green start strip
    let station_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.22, 0.24, 0.62),
        perceptual_roughness: 0.9,
        ..default()
    });
    let (cuboid, t) = sim_box(
        [fx0 - w / 2.0 - s.station_depth / 2.0, 0.0, z],
        [s.station_depth, s.station_length, MARKING_THICKNESS],
    );
    commands.spawn((
        Name::new("pilot station"),
        Mesh3d(meshes.add(cuboid)),
        MeshMaterial3d(station_mat),
        t,
    ));
    let strip_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.10, 0.55, 0.15),
        perceptual_roughness: 0.9,
        ..default()
    });
    let (cuboid, t) = sim_box(
        [fx0 + w / 2.0 + s.start_strip_depth / 2.0, 0.0, z],
        [s.start_strip_depth, s.station_length, MARKING_THICKNESS],
    );
    commands.spawn((
        Name::new("start strip"),
        Mesh3d(meshes.add(cuboid)),
        MeshMaterial3d(strip_mat),
        t,
    ));

    spawn_net(&mut commands, s, &mut meshes, &mut materials, &mut images);
    let (panel_mat, panel_emissive) = spawn_gym(&mut commands, s, &mut meshes, &mut materials);
    commands.insert_resource(env_visuals::RoomLook::new(
        panel_mat,
        panel_emissive,
        hardwood_mat,
    ));
}

fn spawn_net(
    commands: &mut Commands,
    s: &Scene,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    images: &mut Assets<Image>,
) {
    let (fx0, fx1) = s.field_x_range();
    let (fy0, fy1) = s.field_y_range();
    let (fcx, fcy) = s.field_centre();
    let tex = images.add(textures::image(
        &textures::net(NET_TEX_SIZE, NET_CORD_SHARE, s.net_opacity as f32),
        true,
    ));
    let h = s.net_height;
    // (centre, length, normal axis is x?)
    let sides = [
        ([fx0, fcy], s.field_width, true),
        ([fx1, fcy], s.field_width, true),
        ([fcx, fy0], s.field_length, false),
        ([fcx, fy1], s.field_length, false),
    ];
    for (c, len, across_x) in sides {
        let mat = materials.add(StandardMaterial {
            base_color_texture: Some(tex.clone()),
            alpha_mode: AlphaMode::Blend,
            unlit: true,
            double_sided: true,
            cull_mode: None,
            uv_transform: Affine2::from_scale(Vec2::new(
                (len / s.net_mesh_size) as f32,
                (h / s.net_mesh_size) as f32,
            )),
            ..default()
        });
        // Rectangle lies in bevy's xy plane facing +z
        let rot = if across_x {
            // a side at constant sim x = constant bevy z: faces bevy z already
            Quat::IDENTITY
        } else {
            Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)
        };
        commands.spawn((
            Name::new("net"),
            Mesh3d(meshes.add(Rectangle::new(len as f32, h as f32))),
            MeshMaterial3d(mat),
            Transform::from_translation(at(c[0], c[1], h / 2.0)).with_rotation(rot),
            NotShadowCaster,
        ));
    }
    // posts at the corners and every post_spacing along each side, and a top rope
    let post_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.15, 0.15, 0.16),
        metallic: 0.6,
        perceptual_roughness: 0.4,
        ..default()
    });
    let post_mesh = meshes.add(Cylinder::new((s.net_post_diameter / 2.0) as f32, h as f32));
    let mut posts: Vec<[f64; 2]> = Vec::new();
    let mut along = |a: [f64; 2], b: [f64; 2]| {
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        let n = (len / s.net_post_spacing).ceil().max(1.0) as usize;
        for i in 0..n {
            let t = i as f64 / n as f64;
            posts.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        }
    };
    along([fx0, fy0], [fx1, fy0]);
    along([fx1, fy0], [fx1, fy1]);
    along([fx1, fy1], [fx0, fy1]);
    along([fx0, fy1], [fx0, fy0]);
    for p in posts {
        commands.spawn((
            Name::new("net post"),
            Mesh3d(post_mesh.clone()),
            MeshMaterial3d(post_mat.clone()),
            Transform::from_translation(at(p[0], p[1], h / 2.0)),
        ));
    }
    let d = s.net_post_diameter / 2.0;
    for (c, size) in [
        ([fx0, fcy, h], [d, s.field_width, d]),
        ([fx1, fcy, h], [d, s.field_width, d]),
        ([fcx, fy0, h], [s.field_length, d, d]),
        ([fcx, fy1, h], [s.field_length, d, d]),
    ] {
        let (cuboid, t) = sim_box(c, size);
        commands.spawn((
            Name::new("net rope"),
            Mesh3d(meshes.add(cuboid)),
            MeshMaterial3d(post_mat.clone()),
            t,
            NotShadowCaster,
        ));
    }
}

/// returns the light panels' material and glow (the lighting factor dims them)
fn spawn_gym(
    commands: &mut Commands,
    s: &Scene,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> (Handle<StandardMaterial>, LinearRgba) {
    let (gx0, gx1) = s.gym_x_range();
    let (gy0, gy1) = s.gym_y_range();
    let (gcx, gcy) = ((gx0 + gx1) / 2.0, (gy0 + gy1) / 2.0);
    let h = s.gym_height;
    let t = WALL_THICKNESS;
    let wall_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.80, 0.76, 0.68),
        perceptual_roughness: 0.9,
        ..default()
    });
    // a darker band along the bottom of the walls gives the room a horizon
    let band_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.20, 0.32, 0.52),
        perceptual_roughness: 0.9,
        ..default()
    });
    let band = 1.8_f64.min(h / 3.0);
    let walls = [
        ([gx0 - t / 2.0, gcy], [t, s.gym_width + 2.0 * t]),
        ([gx1 + t / 2.0, gcy], [t, s.gym_width + 2.0 * t]),
        ([gcx, gy0 - t / 2.0], [s.gym_length, t]),
        ([gcx, gy1 + t / 2.0], [s.gym_length, t]),
    ];
    for (c, size) in walls {
        let (cuboid, tr) = sim_box(
            [c[0], c[1], band + (h - band) / 2.0],
            [size[0], size[1], h - band],
        );
        // the room doesn't cast shadows: the overhead light hangs under the
        // ceiling, so only things inside the room may shade the floor
        commands.spawn((
            Name::new("wall"),
            Mesh3d(meshes.add(cuboid)),
            MeshMaterial3d(wall_mat.clone()),
            tr,
            NotShadowCaster,
        ));
        let (cuboid, tr) = sim_box([c[0], c[1], band / 2.0], [size[0], size[1], band]);
        commands.spawn((
            Name::new("wall band"),
            Mesh3d(meshes.add(cuboid)),
            MeshMaterial3d(band_mat.clone()),
            tr,
            NotShadowCaster,
        ));
    }
    let ceiling_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.35, 0.35, 0.38),
        perceptual_roughness: 1.0,
        ..default()
    });
    let (cuboid, tr) = sim_box(
        [gcx, gcy, h + t / 2.0],
        [s.gym_length + 2.0 * t, s.gym_width + 2.0 * t, t],
    );
    commands.spawn((
        Name::new("ceiling"),
        Mesh3d(meshes.add(cuboid)),
        MeshMaterial3d(ceiling_mat),
        tr,
        NotShadowCaster,
    ));

    // bleachers along the +y wall
    let seat_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.55, 0.38, 0.22),
        perceptual_roughness: 0.7,
        ..default()
    });
    let stand_len = s.gym_length * BLEACHER_SHARE;
    for row in 0..s.bleacher_rows {
        let r = f64::from(row);
        let depth = s.bleacher_row_depth;
        let top = (r + 1.0) * s.bleacher_row_rise;
        let y = gy1 - (f64::from(s.bleacher_rows) - r - 0.5) * depth;
        let (cuboid, tr) = sim_box([gcx, y, top / 2.0], [stand_len, depth, top]);
        commands.spawn((
            Name::new("bleacher row"),
            Mesh3d(meshes.add(cuboid)),
            MeshMaterial3d(seat_mat.clone()),
            tr,
        ));
    }

    // ceiling light panels (emissive, they don't light anything themselves) and
    // the one overhead light that does: straight down, so the drone's shadow
    // falls right under it like under high bay lights
    let panel_emissive = LinearRgba::rgb(8.0, 8.0, 7.5);
    let panel_mat = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        emissive: panel_emissive,
        unlit: true,
        ..default()
    });
    let panel = s.light_panel_size;
    let panel_mesh = meshes.add(Cuboid::new(panel as f32, 0.08, (panel / 2.0) as f32));
    for i in 0..s.light_rows {
        for j in 0..s.light_columns {
            let x = gx0 + s.gym_length * (f64::from(i) + 0.5) / f64::from(s.light_rows);
            let y = gy0 + s.gym_width * (f64::from(j) + 0.5) / f64::from(s.light_columns);
            commands.spawn((
                Name::new("ceiling light"),
                Mesh3d(panel_mesh.clone()),
                MeshMaterial3d(panel_mat.clone()),
                Transform::from_translation(at(x, y, h - 0.05)),
                NotShadowCaster,
            ));
        }
    }
    let direct = s.light_lux * (1.0 - s.ambient);
    commands.spawn((
        Name::new("overhead light"),
        SceneSun,
        DirectionalLight {
            illuminance: direct as f32,
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
        CascadeShadowConfigBuilder {
            first_cascade_far_bound: 4.0,
            maximum_distance: (s.gym_length.max(s.gym_width)) as f32,
            ..default()
        }
        .build(),
    ));
    // indirect light: illuminance -> luminance of a white diffuse surface (E / pi)
    commands.insert_resource(GlobalAmbientLight {
        color: Color::WHITE,
        brightness: (s.light_lux * s.ambient / std::f64::consts::PI) as f32,
        ..default()
    });
    (panel_mat, panel_emissive)
}
