//! the room follows the running environment (M4): the floor surface, the
//! light level and sun patches, and the vents, fans and doorways with an
//! arrow along their jet. the scene reads the environment the sim runs (not
//! the physics form), so what you see is what the sensors get. it follows the
//! enabled groups in both realism modes: Ideal switches the effects off, not
//! the room. nothing here adds lights or shadow casters, so Low stays cheap:
//! sun patches are unlit additive discs, markers are a few small meshes.

use super::{SceneLayout, SceneSun, at, textures};
use crate::frames;
use crate::shared::FlightView;
use crate::sim_link::SimLink;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::math::Affine2;
use bevy::prelude::*;
use sim_core::Environment;
use sim_core::environment::{FloorSurface, MAX_SUN_PATCHES, MAX_VENTS, SunPatch, Vent, VentKind};

/// the gym floor; its material follows the floor surface
#[derive(Component)]
pub struct SceneFloor;

/// sun patches and vent markers, rebuilt when they change
#[derive(Component)]
pub struct EnvMarker;

/// shown in the training view only (the vent arrows)
#[derive(Component)]
pub struct TrainingAid;

/// what the room's look depends on
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoomState {
    pub surface: FloorSurface,
    /// general light on the floor, lux
    pub lux: f64,
    pub patches: [Option<SunPatch>; MAX_SUN_PATCHES],
    pub vents: [Option<Vent>; MAX_VENTS],
}

/// the room for an environment: disabled groups look like the scene file
/// (hardwood, its lights, no patches, no vents)
pub fn room_state(env: &Environment, scene_lux: f64) -> RoomState {
    let g = &env.lighting;
    RoomState {
        surface: if env.floor.enabled {
            env.floor.surface
        } else {
            FloorSurface::default()
        },
        lux: if g.enabled {
            g.illuminance_lux
        } else {
            scene_lux
        },
        patches: if g.enabled {
            g.sun_patches
        } else {
            [None; MAX_SUN_PATCHES]
        },
        vents: if env.drafts.enabled {
            env.drafts.vents
        } else {
            [None; MAX_VENTS]
        },
    }
}

/// the overhead light's illuminance and the ambient brightness for `lux` on
/// the floor, split by the scene's ambient share (as at startup)
pub fn light_levels(lux: f64, ambient_share: f64) -> (f32, f32) {
    let direct = lux * (1.0 - ambient_share);
    // illuminance -> luminance of a white diffuse surface (E / pi)
    let ambient = lux * ambient_share / std::f64::consts::PI;
    (direct as f32, ambient as f32)
}

/// how bright a sun patch is drawn, 0..1 of white added: the more it
/// outshines the room the brighter (log scale), capped so the floor stays
/// visible. a visual cue only, the sensors use the lux values
pub fn patch_strength(patch_lux: f64, room_lux: f64) -> f32 {
    const PER_DOUBLING: f64 = 0.12;
    const CAP: f64 = 0.9;
    const FLOOR: f64 = 0.1;
    let ratio = (patch_lux / room_lux.max(1.0)).max(1.0);
    (ratio.log2() * PER_DOUBLING).clamp(FLOOR, CAP) as f32
}

/// how a floor surface is drawn. look only: the optical and infrared
/// properties the sensors use are in sim-core's data, not here
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloorLook {
    pub roughness: f32,
    pub reflectance: f32,
    /// one texture repeat along x (across) and y, m
    pub repeat_m: [f64; 2],
}

/// textures are this many pixels across
const FLOOR_TEX_SIZE: u32 = 512;
/// foam mat tiles are commonly 2 ft (0.61 m) squares; glossy tiles 30 cm
const MAT_TILE_M: f64 = 0.6096;
const MAT_TILES_PER_TEX: u32 = 2;
const GLOSSY_TILE_M: f64 = 0.3;
const GLOSSY_TILES_PER_TEX: u32 = 4;
const CARPET_REPEAT_M: f64 = 1.0;
const CONCRETE_REPEAT_M: f64 = 3.0;

pub fn floor_look(surface: FloorSurface, plank_width: f64, plank_length: f64) -> FloorLook {
    match surface {
        FloorSurface::GymHardwood => FloorLook {
            roughness: 0.45,
            reflectance: 0.3,
            repeat_m: [
                plank_width * f64::from(super::FLOOR_TEX_PLANKS),
                plank_length * f64::from(super::FLOOR_TEX_BOARDS),
            ],
        },
        FloorSurface::CompetitionMat => FloorLook {
            roughness: 0.95,
            reflectance: 0.2,
            repeat_m: [MAT_TILE_M * f64::from(MAT_TILES_PER_TEX); 2],
        },
        FloorSurface::DarkCarpet => FloorLook {
            roughness: 1.0,
            reflectance: 0.1,
            repeat_m: [CARPET_REPEAT_M; 2],
        },
        // glossy, but not a mirror: with no reflections to show, a lower
        // roughness only washes the floor out under the overhead light
        FloorSurface::GlossyTile => FloorLook {
            roughness: 0.3,
            reflectance: 0.5,
            repeat_m: [GLOSSY_TILE_M * f64::from(GLOSSY_TILES_PER_TEX); 2],
        },
        FloorSurface::PlainConcrete => FloorLook {
            roughness: 0.8,
            reflectance: 0.3,
            repeat_m: [CONCRETE_REPEAT_M; 2],
        },
    }
}

pub fn floor_texture(surface: FloorSurface) -> textures::Texture {
    let n = FLOOR_TEX_SIZE;
    match surface {
        FloorSurface::GymHardwood => {
            textures::floor_planks(n, super::FLOOR_TEX_PLANKS, super::FLOOR_TEX_BOARDS)
        }
        FloorSurface::CompetitionMat => textures::foam_mat(n, MAT_TILES_PER_TEX),
        FloorSurface::DarkCarpet => textures::carpet(n),
        FloorSurface::GlossyTile => textures::glossy_tile(n, GLOSSY_TILES_PER_TEX),
        FloorSurface::PlainConcrete => textures::concrete(n),
    }
}

/// arrow length for a jet: 0.25 m per m/s at the outlet, at least 0.3 m and
/// never past the jet's reach (a visual scale, not physics)
pub fn arrow_length(v: &Vent) -> f64 {
    const PER_MS: f64 = 0.25;
    const MIN: f64 = 0.3;
    (v.speed * PER_MS).max(MIN).min(v.reach.max(MIN))
}

/// unit direction of a vent, +x if it has none
pub fn vent_direction(v: &Vent) -> sim_core::Vec3 {
    let n = v.direction.norm();
    if n > 0.0 {
        v.direction / n
    } else {
        sim_core::Vec3::X
    }
}

/// the scene's floor materials (one per surface, made on first use) and the
/// light panel material whose glow follows the light level
#[derive(Resource)]
pub struct RoomLook {
    pub panel_material: Handle<StandardMaterial>,
    pub panel_emissive: LinearRgba,
    pub floors: Vec<(FloorSurface, Handle<StandardMaterial>)>,
    patch_texture: Option<Handle<Image>>,
    applied: Option<RoomState>,
}

impl RoomLook {
    pub fn new(
        panel_material: Handle<StandardMaterial>,
        panel_emissive: LinearRgba,
        hardwood: Handle<StandardMaterial>,
    ) -> RoomLook {
        RoomLook {
            panel_material,
            panel_emissive,
            floors: vec![(FloorSurface::GymHardwood, hardwood)],
            patch_texture: None,
            applied: None,
        }
    }
}

const SKY_BLUE: Color = Color::srgb(0.34, 0.71, 0.91);
const ARROW_RADIUS: f32 = 0.02;
const ARROW_HEAD: f32 = 0.08;
/// sun patches sit just above the floor markings
const PATCH_LIFT: f64 = 0.004;
const PATCH_COLOUR: [f32; 3] = [1.0, 0.92, 0.75];
/// doorways are drawn as an opening this tall (a standard door, assumed look)
const DOOR_HEIGHT: f64 = 2.1;

#[allow(clippy::too_many_arguments)]
pub fn follow_environment(
    link: Res<SimLink>,
    layout: Res<SceneLayout>,
    look: Option<ResMut<RoomLook>>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mut floors: Query<&mut MeshMaterial3d<StandardMaterial>, With<SceneFloor>>,
    mut suns: Query<&mut DirectionalLight, With<SceneSun>>,
    ambient: Option<ResMut<GlobalAmbientLight>>,
    markers: Query<Entity, With<EnvMarker>>,
    view: Res<FlightView>,
) {
    let (Some(mut look), Some(emulator)) = (look, link.emulator()) else {
        return;
    };
    let s = &layout.0;
    let room = room_state(&emulator.environment(), s.light_lux);
    let before = look.applied;
    if before == Some(room) {
        return;
    }
    look.applied = Some(room);

    if before.is_none_or(|b| b.surface != room.surface) {
        let made = look
            .floors
            .iter()
            .find(|f| f.0 == room.surface)
            .map(|f| f.1.clone());
        let handle = match made {
            Some(h) => h,
            None => {
                let started = std::time::Instant::now();
                let f = floor_look(room.surface, s.plank_width, s.plank_length);
                let tex = images.add(textures::image(&floor_texture(room.surface), true));
                let h = materials.add(StandardMaterial {
                    base_color_texture: Some(tex),
                    perceptual_roughness: f.roughness,
                    reflectance: f.reflectance,
                    uv_transform: Affine2::from_scale(Vec2::new(
                        (s.gym_width / f.repeat_m[0]) as f32,
                        (s.gym_length / f.repeat_m[1]) as f32,
                    )),
                    ..default()
                });
                debug!(
                    "[scene] floor {:?} made in {:?}",
                    room.surface,
                    started.elapsed()
                );
                look.floors.push((room.surface, h.clone()));
                h
            }
        };
        for mut m in &mut floors {
            m.0 = handle.clone();
        }
    }

    if before.is_none_or(|b| b.lux != room.lux) {
        let (direct, ambient_brightness) = light_levels(room.lux, s.ambient);
        for mut l in &mut suns {
            l.illuminance = direct;
        }
        if let Some(mut a) = ambient {
            a.brightness = ambient_brightness;
        }
        let k = (room.lux / s.light_lux) as f32;
        let base = look.panel_emissive;
        if let Some(mut m) = materials.get_mut(&look.panel_material) {
            m.emissive = LinearRgba::rgb(base.red * k, base.green * k, base.blue * k);
            m.base_color = Color::WHITE.with_luminance(k.min(1.0));
        }
    }

    if before.is_some_and(|b| b.patches == room.patches && b.vents == room.vents) {
        return;
    }
    for e in &markers {
        commands.entity(e).despawn();
    }
    let patch_tex = look
        .patch_texture
        .get_or_insert_with(|| images.add(textures::image(&textures::patch(64), true)))
        .clone();
    let disc = meshes.add(Circle::new(1.0));
    for p in room.patches.iter().flatten() {
        let k = patch_strength(p.illuminance_lux, room.lux);
        let [r, g, b] = PATCH_COLOUR.map(|c| c * k);
        let mat = materials.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            base_color_texture: Some(patch_tex.clone()),
            alpha_mode: AlphaMode::Add,
            unlit: true,
            ..default()
        });
        let radius = p.radius as f32;
        commands.spawn((
            Name::new("sun patch"),
            EnvMarker,
            Mesh3d(disc.clone()),
            MeshMaterial3d(mat),
            Transform::from_translation(at(p.center.x, p.center.y, PATCH_LIFT))
                .with_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2))
                .with_scale(Vec3::new(radius, radius, 1.0)),
            NotShadowCaster,
            NotShadowReceiver,
        ));
    }
    let arrow_mat = materials.add(StandardMaterial {
        base_color: SKY_BLUE,
        unlit: true,
        ..default()
    });
    let body_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.75, 0.76, 0.78),
        perceptual_roughness: 0.6,
        ..default()
    });
    let dark_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.08, 0.08, 0.09),
        perceptual_roughness: 0.9,
        ..default()
    });
    let visible = if *view == FlightView::Training {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    for v in room.vents.iter().flatten() {
        let dir = vent_direction(v);
        let bevy_dir = frames::position(dir).normalize_or(Vec3::X);
        let facing = Quat::from_rotation_arc(Vec3::Z, bevy_dir);
        let centre = at(v.position.x, v.position.y, v.position.z);
        let r = v.radius as f32;
        match v.kind {
            VentKind::Vent => {
                commands.spawn((
                    Name::new("vent"),
                    EnvMarker,
                    Mesh3d(meshes.add(Cuboid::new(2.0 * r, 2.0 * r, 0.04))),
                    MeshMaterial3d(body_mat.clone()),
                    Transform::from_translation(centre).with_rotation(facing),
                    NotShadowCaster,
                ));
            }
            VentKind::Fan => {
                commands.spawn((
                    Name::new("fan"),
                    EnvMarker,
                    Mesh3d(meshes.add(Cylinder::new(r, 0.08))),
                    MeshMaterial3d(dark_mat.clone()),
                    Transform::from_translation(centre)
                        .with_rotation(Quat::from_rotation_arc(Vec3::Y, bevy_dir)),
                    NotShadowCaster,
                ));
                // the stand down to the floor
                let h = v.position.z.max(0.0);
                if h > 0.05 {
                    commands.spawn((
                        Name::new("fan stand"),
                        EnvMarker,
                        Mesh3d(meshes.add(Cylinder::new(0.02, h as f32))),
                        MeshMaterial3d(dark_mat.clone()),
                        Transform::from_translation(at(v.position.x, v.position.y, h / 2.0)),
                        NotShadowCaster,
                    ));
                }
            }
            VentKind::Doorway => {
                // a dark opening from the floor, as wide as the doorway
                let h = DOOR_HEIGHT.max(v.position.z * 2.0);
                let up = Quat::from_rotation_arc(
                    Vec3::Z,
                    Vec3::new(bevy_dir.x, 0.0, bevy_dir.z).normalize_or(Vec3::Z),
                );
                commands.spawn((
                    Name::new("doorway"),
                    EnvMarker,
                    Mesh3d(meshes.add(Cuboid::new(2.0 * r, h as f32, 0.05))),
                    MeshMaterial3d(dark_mat.clone()),
                    Transform::from_translation(at(v.position.x, v.position.y, h / 2.0))
                        .with_rotation(up),
                    NotShadowCaster,
                ));
            }
        }
        // the arrow along the jet: shaft and head (training aid)
        let len = arrow_length(v) as f32;
        let shaft = (len - ARROW_HEAD).max(0.0);
        let along = Quat::from_rotation_arc(Vec3::Y, bevy_dir);
        commands.spawn((
            Name::new("vent arrow"),
            EnvMarker,
            TrainingAid,
            visible,
            Mesh3d(meshes.add(Cylinder::new(ARROW_RADIUS, shaft))),
            MeshMaterial3d(arrow_mat.clone()),
            Transform::from_translation(centre + bevy_dir * (shaft / 2.0)).with_rotation(along),
            NotShadowCaster,
        ));
        commands.spawn((
            Name::new("vent arrow head"),
            EnvMarker,
            TrainingAid,
            visible,
            Mesh3d(meshes.add(Cone::new(ARROW_RADIUS * 3.0, ARROW_HEAD))),
            MeshMaterial3d(arrow_mat.clone()),
            Transform::from_translation(centre + bevy_dir * (shaft + ARROW_HEAD / 2.0))
                .with_rotation(along),
            NotShadowCaster,
        ));
    }
}

/// training aids only show in the training view
pub fn show_training_aids(view: Res<FlightView>, mut q: Query<&mut Visibility, With<TrainingAid>>) {
    if !view.is_changed() {
        return;
    }
    let v = if *view == FlightView::Training {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    for mut vis in &mut q {
        vis.set_if_neq(v);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::environment::{Lighting, VentKind};

    fn vent(speed: f64, reach: f64) -> Vent {
        Vent {
            kind: VentKind::Fan,
            position: sim_core::Vec3::new(1.0, 2.0, 1.0),
            direction: sim_core::Vec3::new(0.0, 2.0, 0.0),
            speed,
            radius: 0.2,
            reach,
        }
    }

    #[test]
    fn disabled_groups_look_like_the_scene_file() {
        let mut env = Environment::standard();
        env.lighting.illuminance_lux = 50.0;
        env.lighting.sun_patches[0] = Some(SunPatch {
            center: sim_core::Vec3::ZERO,
            radius: 1.0,
            illuminance_lux: 1e4,
        });
        env.floor.surface = FloorSurface::DarkCarpet;
        env.drafts.vents[0] = Some(vent(2.0, 4.0));
        let off = room_state(&env, 500.0);
        assert_eq!(off.lux, 500.0);
        assert_eq!(off.surface, FloorSurface::GymHardwood);
        assert!(off.patches.iter().all(Option::is_none) && off.vents.iter().all(Option::is_none));
        env.lighting.enabled = true;
        env.floor.enabled = true;
        env.drafts.enabled = true;
        let on = room_state(&env, 500.0);
        assert_eq!(on.lux, 50.0);
        assert_eq!(on.surface, FloorSurface::DarkCarpet);
        assert!(on.patches[0].is_some() && on.vents[0].is_some());
        // ideal mode keeps the room (it switches effects off, not the gym)
        env.realism = sim_core::Realism::Ideal;
        assert_eq!(room_state(&env, 500.0), on);
        assert_eq!(Lighting::default().illuminance_lux, 0.0);
    }

    #[test]
    fn light_follows_lux_and_keeps_the_scenes_split() {
        let (d, a) = light_levels(500.0, 0.35);
        assert!((f64::from(d) - 325.0).abs() < 1e-3);
        assert!((f64::from(a) - 175.0 / std::f64::consts::PI).abs() < 1e-3);
        let (d2, a2) = light_levels(150.0, 0.35);
        assert!((d2 / d - 0.3).abs() < 1e-6 && (a2 / a - 0.3).abs() < 1e-6);
    }

    #[test]
    fn brighter_patches_are_drawn_brighter_but_capped() {
        let weak = patch_strength(1000.0, 500.0);
        let strong = patch_strength(20_000.0, 500.0);
        assert!(weak < strong, "{weak} {strong}");
        assert_eq!(patch_strength(1e6, 10.0), 0.9);
        assert_eq!(patch_strength(100.0, 500.0), 0.1);
        // the same patch stands out more in a dim room
        assert!(patch_strength(20_000.0, 150.0) > strong);
    }

    #[test]
    fn floors_get_their_own_look() {
        let wood = floor_look(FloorSurface::GymHardwood, 0.0571, 1.2);
        assert!((wood.repeat_m[0] - 0.0571 * 8.0).abs() < 1e-12);
        let tile = floor_look(FloorSurface::GlossyTile, 0.0571, 1.2);
        let carpet = floor_look(FloorSurface::DarkCarpet, 0.0571, 1.2);
        assert!(tile.roughness < wood.roughness && wood.roughness < carpet.roughness);
        assert!(tile.reflectance > carpet.reflectance);
    }

    #[test]
    fn arrows_scale_with_speed_within_reach() {
        assert!((arrow_length(&vent(2.0, 4.0)) - 0.5).abs() < 1e-12);
        assert_eq!(arrow_length(&vent(0.0, 4.0)), 0.3);
        assert_eq!(arrow_length(&vent(8.0, 1.0)), 1.0);
        let d = vent_direction(&vent(1.0, 1.0));
        assert!((d.y - 1.0).abs() < 1e-12);
        let mut still = vent(1.0, 1.0);
        still.direction = sim_core::Vec3::ZERO;
        assert_eq!(vent_direction(&still), sim_core::Vec3::X);
    }
}
