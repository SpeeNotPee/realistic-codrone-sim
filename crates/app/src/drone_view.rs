//! the true to size drone model, spinning props, leds and its shadow.
//! owner: core (B1)
//!
//! the outline, motor spacing, prop size and centre of mass height come from
//! the drone profile the emulator runs; the look from
//! assets/scenes/drone-model.toml.
//!
//! no interpolation: every frame draws `SimLink::latest`, read in PreUpdate.
//! physics publishes a snapshot every 1 ms tick, so what's drawn is at most
//! about 1 ms older than the read, well under one frame at any frame rate;
//! interpolating between two snapshots would add latency instead of hiding
//! any (SPEC architecture asks for interpolation; see docs/app.md).

use crate::frames;
use crate::scene::find_asset;
use crate::scene::textures;
use crate::sim_link::SimLink;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::prelude::*;
use serde::Deserialize;
use sim_core::{Led, Profile, Snapshot};

pub struct DroneViewPlugin;

impl Plugin for DroneViewPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(load_model())
            .add_systems(Startup, spawn_drone)
            .add_systems(
                Update,
                (place_drone, spin_props, light_leds, place_shadow).in_set(DroneViewSet),
            );
    }
}

/// the systems that move the model; cameras run after them
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct DroneViewSet;

const MODEL_FILE: &str = "assets/scenes/drone-model.toml";
const MODEL_TOML: &str = include_str!("../../../assets/scenes/drone-model.toml");

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct Hub {
    pub size: [f64; 2],
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct Guard {
    pub thickness: f64,
    pub height: f64,
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct Feet {
    pub radius: f64,
    pub height: f64,
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct Props {
    pub chord_share: f64,
    pub blur_above: f64,
    pub front_color: [f32; 3],
    pub rear_color: [f32; 3],
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct BodyLed {
    pub size: f64,
    pub unset_color: [f32; 3],
    pub glow: f32,
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct NavLeds {
    pub size: f64,
    pub front_color: [f32; 3],
    pub rear_color: [f32; 3],
    pub glow: f32,
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct Shell {
    pub color: [f32; 3],
    pub frame_color: [f32; 3],
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
pub struct BlobShadow {
    pub radius_share: f64,
    pub opacity: f32,
    pub fade_height: f64,
}

/// assets/scenes/drone-model.toml (the `source`/`note` keys are for people)
#[derive(Resource, Debug, Clone, Deserialize, PartialEq)]
pub struct DroneModel {
    pub hub: Hub,
    pub guard: Guard,
    pub feet: Feet,
    pub props: Props,
    pub body_led: BodyLed,
    pub nav_leds: NavLeds,
    pub shell: Shell,
    pub blob_shadow: BlobShadow,
}

impl DroneModel {
    pub fn from_toml(text: &str) -> Result<DroneModel, String> {
        let m: DroneModel = toml::from_str(text).map_err(|e| e.to_string())?;
        let positive = [
            m.hub.size[0],
            m.hub.size[1],
            m.guard.thickness,
            m.guard.height,
            m.feet.radius,
            m.feet.height,
            m.props.chord_share,
            m.props.blur_above,
            m.body_led.size,
            m.nav_leds.size,
            m.blob_shadow.radius_share,
            m.blob_shadow.fade_height,
        ];
        if positive.iter().any(|v| !(v.is_finite() && *v > 0.0)) {
            return Err("every size in the drone model must be positive".into());
        }
        Ok(m)
    }
}

fn load_model() -> DroneModel {
    if let Some(path) = find_asset(MODEL_FILE) {
        match std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| DroneModel::from_toml(&t))
        {
            Ok(m) => return m,
            Err(e) => error!("[drone] {}: {e}; using the built-in copy", path.display()),
        }
    }
    DroneModel::from_toml(MODEL_TOML).expect("the built-in drone model is valid (tested)")
}

/// where the parts go, in the body frame (x forward, y left, z up, metres,
/// origin at the centre of mass). pure, so true-to-size is testable
#[derive(Debug, Clone, PartialEq)]
pub struct Geometry {
    /// motor centres, order FR RR RL FL (the profile's motor order)
    pub motors: [[f64; 2]; 4],
    pub prop_radius: f64,
    pub guard_outer: f64,
    pub guard_inner: f64,
    /// z of the feet's bottom (the floor when landed)
    pub bottom: f64,
    /// z of the top of the guards (bottom + published height)
    pub top: f64,
    pub prop_z: f64,
    pub hub_centre_z: f64,
    /// hub height: from the top of the feet to `top`
    pub hub_height: f64,
    /// z of the guard band's centre (the prop plane, kept under `top`)
    pub guard_z: f64,
    pub guard_height: f64,
}

impl Geometry {
    pub fn new(p: &Profile, m: &DroneModel) -> Geometry {
        let a = p.motors.arm_offset;
        let size = p.airframe.size;
        let bottom = -p.airframe.cg_height;
        // the guards make the outline: their outer edge touches the published size
        let guard_outer = (size.x.min(size.y) / 2.0 - a).max(p.motors.prop_diameter / 2.0);
        let top = bottom + size.z;
        let prop_z = bottom + p.motors.rotor_height;
        let hub_bottom = bottom + m.feet.height;
        let guard_height = m.guard.height.min(size.z - m.feet.height);
        let guard_z = prop_z
            .min(top - guard_height / 2.0)
            .max(hub_bottom + guard_height / 2.0);
        Geometry {
            motors: [[a, -a], [-a, -a], [-a, a], [a, a]],
            prop_radius: p.motors.prop_diameter / 2.0,
            guard_outer,
            guard_inner: guard_outer - m.guard.thickness,
            bottom,
            top,
            prop_z,
            hub_centre_z: (hub_bottom + top) / 2.0,
            hub_height: top - hub_bottom,
            guard_z,
            guard_height,
        }
    }

    /// the outline the model fills: (length x, width y, height z)
    pub fn extent(&self) -> [f64; 3] {
        let max_x = self
            .motors
            .iter()
            .map(|m| m[0].abs() + self.guard_outer)
            .fold(0.0, f64::max);
        let max_y = self
            .motors
            .iter()
            .map(|m| m[1].abs() + self.guard_outer)
            .fold(0.0, f64::max);
        let highest =
            (self.hub_centre_z + self.hub_height / 2.0).max(self.guard_z + self.guard_height / 2.0);
        [2.0 * max_x, 2.0 * max_y, highest - self.bottom]
    }

    pub fn is_front(i: usize) -> bool {
        i == 0 || i == 3
    }
}

/// a body-frame point as a bevy local translation
fn body(x: f64, y: f64, z: f64) -> Vec3 {
    frames::position(sim_core::Vec3::new(x, y, z))
}

/// body led brightness 0..1 for a light mode at time `t` (s), and whether the
/// colour should be replaced by a rainbow hue (0..1). the codes are the
/// protocol's LightModeDrone body modes; the pattern timings are assumed
/// (one cycle per `interval` ms), see docs/app.md
pub fn led_pattern(led: &Led, t: f64) -> (f32, Option<f32>) {
    let period = (f64::from(led.interval.max(1)) / 1000.0).max(0.05);
    let phase = ((t / period).fract()) as f32;
    match led.mode {
        0x00 | 0x20 => (0.0, None),
        0x23 => (if phase < 0.5 { 1.0 } else { 0.0 }, None),
        0x24 => (
            if phase < 0.15 || (0.3..0.45).contains(&phase) {
                1.0
            } else {
                0.0
            },
            None,
        ),
        0x25 => (0.5 - 0.5 * (phase * std::f32::consts::TAU).cos(), None),
        0x26 => (phase, None),
        0x27 => (1.0 - phase, None),
        0x28 | 0x29 => (1.0, Some(phase)),
        _ => (1.0, None),
    }
}

#[derive(Component)]
pub struct DroneRoot;

#[derive(Component)]
struct Prop {
    index: usize,
    angle: f32,
    blades: Entity,
    disc: Handle<StandardMaterial>,
    color: [f32; 3],
    blurred: bool,
}

/// how opaque a blurred prop disc is
const DISC_ALPHA: f32 = 0.35;

#[derive(Component)]
struct BodyLedLight(Handle<StandardMaterial>);

#[derive(Component)]
struct Blob(Handle<StandardMaterial>);

#[derive(Resource)]
struct DroneGeometry(Geometry);

fn srgb(c: [f32; 3]) -> Color {
    Color::srgb(c[0], c[1], c[2])
}

fn spawn_drone(
    mut commands: Commands,
    link: Res<SimLink>,
    model: Res<DroneModel>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let g = Geometry::new(&link.profile, &model);
    let m = &*model;
    let shell = materials.add(StandardMaterial {
        base_color: srgb(m.shell.color),
        perceptual_roughness: 0.5,
        ..default()
    });
    let frame = materials.add(StandardMaterial {
        base_color: srgb(m.shell.frame_color),
        perceptual_roughness: 0.6,
        ..default()
    });
    let root = commands
        .spawn((
            Name::new("drone"),
            DroneRoot,
            Transform::default(),
            Visibility::default(),
        ))
        .id();
    let mut children = Vec::new();
    let part =
        |commands: &mut Commands,
         mesh: Handle<Mesh>,
         mat: Handle<StandardMaterial>,
         t: Transform| { commands.spawn((Mesh3d(mesh), MeshMaterial3d(mat), t)).id() };

    // hub (sizes are body x/y/z -> local z/x/y)
    let hs = [m.hub.size[0], m.hub.size[1], g.hub_height];
    let hub = meshes.add(Cuboid::new(hs[1] as f32, hs[2] as f32, hs[0] as f32));
    children.push(part(
        &mut commands,
        hub,
        shell.clone(),
        Transform::from_translation(body(0.0, 0.0, g.hub_centre_z)),
    ));
    // feet under the hub corners
    let foot = meshes.add(Cylinder::new(m.feet.radius as f32, m.feet.height as f32));
    for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        let x = sx * (hs[0] / 2.0 - m.feet.radius);
        let y = sy * (hs[1] / 2.0 - m.feet.radius);
        children.push(part(
            &mut commands,
            foot.clone(),
            frame.clone(),
            Transform::from_translation(body(x, y, g.bottom + m.feet.height / 2.0)),
        ));
    }
    // arms, guards, motors, props, nav leds
    let arm_len = (g.motors[0][0].hypot(g.motors[0][1]) - g.guard_inner).max(0.01);
    let arm_w = m.guard.thickness * 3.0;
    let arm = meshes.add(Cuboid::new(arm_w as f32, arm_w as f32, arm_len as f32));
    let ring = meshes.add(Extrusion::new(
        Annulus::new(g.guard_inner as f32, g.guard_outer as f32),
        g.guard_height as f32,
    ));
    let motor_h = (g.prop_z - (g.bottom + m.feet.height)).max(0.006);
    let motor = meshes.add(Cylinder::new((g.prop_radius * 0.18) as f32, motor_h as f32));
    let chord = g.prop_radius * 2.0 * m.props.chord_share;
    let blade = meshes.add(Cuboid::new(
        (g.prop_radius * 2.0) as f32,
        0.001,
        chord as f32,
    ));
    let disc = meshes.add(Circle::new(g.prop_radius as f32));
    let nav = meshes.add(Sphere::new((m.nav_leds.size / 2.0) as f32));
    for (i, mp) in g.motors.iter().enumerate() {
        let [x, y] = *mp;
        // arm: from the hub centre toward the motor, ending at the guard
        let mid = body(x * 0.5, y * 0.5, g.prop_z.min(g.top - arm_w));
        let dir = body(x, y, 0.0).normalize();
        children.push(part(
            &mut commands,
            arm.clone(),
            frame.clone(),
            Transform::from_translation(mid).looking_to(dir, Vec3::Y),
        ));
        let ring_z = g.guard_z;
        children.push(part(
            &mut commands,
            ring.clone(),
            frame.clone(),
            Transform::from_translation(body(x, y, ring_z))
                .with_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
        ));
        children.push(part(
            &mut commands,
            motor.clone(),
            frame.clone(),
            Transform::from_translation(body(x, y, g.prop_z - motor_h / 2.0)),
        ));
        let front = Geometry::is_front(i);
        let color = if front {
            m.props.front_color
        } else {
            m.props.rear_color
        };
        let blade_mat = materials.add(StandardMaterial {
            base_color: srgb(color),
            perceptual_roughness: 0.4,
            ..default()
        });
        let disc_mat = materials.add(StandardMaterial {
            base_color: srgb(color).with_alpha(0.0),
            alpha_mode: AlphaMode::Blend,
            double_sided: true,
            cull_mode: None,
            unlit: true,
            ..default()
        });
        let blades = commands
            .spawn((
                Mesh3d(blade.clone()),
                MeshMaterial3d(blade_mat),
                Transform::default(),
            ))
            .id();
        // the disc is always drawn (transparent while the blades show), so
        // its pipeline is built at startup, not mid flight when the props
        // first blur (no hitch on the hot path)
        let disc_e = commands
            .spawn((
                Mesh3d(disc.clone()),
                MeshMaterial3d(disc_mat.clone()),
                Transform::from_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
                NotShadowCaster,
            ))
            .id();
        let prop = commands
            .spawn((
                Prop {
                    index: i,
                    angle: i as f32,
                    blades,
                    disc: disc_mat,
                    color,
                    blurred: false,
                },
                Transform::from_translation(body(x, y, g.prop_z)),
                Visibility::default(),
            ))
            .add_children(&[blades, disc_e])
            .id();
        children.push(prop);
        // nav led on the outer edge of the guard, facing out
        let out = (x.hypot(y) + g.guard_outer) / x.hypot(y);
        let c = if front {
            m.nav_leds.front_color
        } else {
            m.nav_leds.rear_color
        };
        let led_mat = materials.add(StandardMaterial {
            base_color: srgb(c),
            emissive: LinearRgba::from(srgb(c)) * m.nav_leds.glow,
            ..default()
        });
        children.push(
            commands
                .spawn((
                    Mesh3d(nav.clone()),
                    MeshMaterial3d(led_mat),
                    Transform::from_translation(body(x * out, y * out, g.prop_z)),
                    NotShadowCaster,
                ))
                .id(),
        );
    }
    // the programmable body led on top of the hub, toward the back
    let led_mat = materials.add(StandardMaterial {
        base_color: srgb(m.body_led.unset_color),
        emissive: LinearRgba::from(srgb(m.body_led.unset_color)) * m.body_led.glow,
        ..default()
    });
    let led = meshes.add(Cuboid::new(
        (m.body_led.size * 1.6) as f32,
        (m.body_led.size * 0.3) as f32,
        m.body_led.size as f32,
    ));
    children.push(
        commands
            .spawn((
                Mesh3d(led),
                MeshMaterial3d(led_mat.clone()),
                Transform::from_translation(body(
                    -hs[0] * 0.25,
                    0.0,
                    g.hub_centre_z + hs[2] / 2.0 + m.body_led.size * 0.15,
                )),
                BodyLedLight(led_mat),
                NotShadowCaster,
            ))
            .id(),
    );
    commands.entity(root).add_children(&children);

    // blob shadow: always on, every preset
    let blob_tex = images.add(textures::image(&textures::blob(64), true));
    let blob_mat = materials.add(StandardMaterial {
        base_color: Color::BLACK.with_alpha(m.blob_shadow.opacity),
        base_color_texture: Some(blob_tex),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        depth_bias: 10.0,
        ..default()
    });
    let span = g.extent()[0].max(g.extent()[1]);
    commands.spawn((
        Name::new("drone blob shadow"),
        Blob(blob_mat.clone()),
        Mesh3d(meshes.add(Circle::new(
            (span / 2.0 * m.blob_shadow.radius_share) as f32,
        ))),
        MeshMaterial3d(blob_mat),
        Transform::from_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
        NotShadowCaster,
        NotShadowReceiver,
    ));
    commands.insert_resource(DroneGeometry(g));
}

/// the drone's bevy transform for a snapshot
pub fn drone_transform(s: &Snapshot) -> Transform {
    Transform::from_translation(frames::position(s.truth.position))
        .with_rotation(frames::rotation(s.truth.attitude))
}

fn place_drone(link: Res<SimLink>, mut q: Query<&mut Transform, With<DroneRoot>>) {
    let Some(s) = &link.latest else {
        return;
    };
    for mut t in &mut q {
        *t = drone_transform(s);
    }
}

fn spin_props(
    link: Res<SimLink>,
    model: Res<DroneModel>,
    time: Res<Time>,
    clock: Res<crate::pilot_input::SimClock>,
    mut props: Query<(&mut Prop, &mut Transform)>,
    mut vis: Query<&mut Visibility>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Some(s) = &link.latest else {
        return;
    };
    let spin = link.profile.motors.spin;
    let dt = time.delta_secs_f64() * clock.scale();
    for (mut p, mut t) in &mut props {
        let w = s.motor_speeds[p.index];
        p.angle = ((f64::from(p.angle) + spin[p.index] * w * dt) % std::f64::consts::TAU) as f32;
        t.rotation = Quat::from_rotation_y(p.angle);
        let blurred = w.abs() > model.props.blur_above;
        if blurred == p.blurred {
            continue;
        }
        p.blurred = blurred;
        if let Ok(mut v) = vis.get_mut(p.blades) {
            v.set_if_neq(if blurred {
                Visibility::Hidden
            } else {
                Visibility::Inherited
            });
        }
        if let Some(mut m) = materials.get_mut(&p.disc) {
            let a = if blurred { DISC_ALPHA } else { 0.0 };
            m.base_color = srgb(p.color).with_alpha(a);
        }
    }
}

fn light_leds(
    link: Res<SimLink>,
    model: Res<DroneModel>,
    time: Res<Time>,
    q: Query<&BodyLedLight>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Some(s) = &link.latest else {
        return;
    };
    let (color, k) = match &s.led {
        None => (srgb(model.body_led.unset_color), 1.0),
        Some(led) => {
            let (k, hue) = led_pattern(led, time.elapsed_secs_f64());
            let c = match hue {
                Some(h) => Color::hsl(h * 360.0, 1.0, 0.5),
                None => Color::srgb_u8(led.color[0], led.color[1], led.color[2]),
            };
            (c, k)
        }
    };
    for l in &q {
        if let Some(mut mat) = materials.get_mut(&l.0) {
            mat.base_color = color.mix(&Color::BLACK, 1.0 - k * 0.8);
            mat.emissive = LinearRgba::from(color) * model.body_led.glow * k;
        }
    }
}

fn place_shadow(
    link: Res<SimLink>,
    model: Res<DroneModel>,
    geometry: Option<Res<DroneGeometry>>,
    mut q: Query<(&Blob, &mut Transform)>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let (Some(s), Some(g)) = (&link.latest, geometry) else {
        return;
    };
    let p = s.truth.position;
    let feet = (p.z + g.0.bottom).max(0.0);
    let fade = (1.0 - feet / model.blob_shadow.fade_height).clamp(0.0, 1.0) as f32;
    // a bit wider and softer the higher the drone is
    let scale = (1.0 + feet * 0.4) as f32;
    for (blob, mut t) in &mut q {
        t.translation = frames::position(sim_core::Vec3::new(p.x, p.y, 0.003));
        t.scale = Vec3::splat(scale);
        if let Some(mut mat) = materials.get_mut(&blob.0) {
            mat.base_color = Color::BLACK.with_alpha(model.blob_shadow.opacity * fade);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> DroneModel {
        DroneModel::from_toml(MODEL_TOML).unwrap()
    }

    #[test]
    fn the_model_fills_the_published_outline() {
        let p = Profile::cde_default();
        let g = Geometry::new(&p, &model());
        let e = g.extent();
        assert!((e[0] - 0.1385).abs() < 0.0005, "length {e:?}");
        assert!((e[1] - 0.1385).abs() < 0.0005, "width {e:?}");
        assert!((e[2] - 0.0348).abs() < 1e-9, "height {e:?}");
        assert!(g.guard_z + g.guard_height / 2.0 <= g.top + 1e-12);
        assert!(g.prop_radius < g.guard_inner, "props fit in the guards");
        assert!(g.bottom < g.hub_centre_z && g.hub_centre_z < g.top);
        assert!(g.bottom < g.prop_z && g.prop_z < g.top);
    }

    #[test]
    fn the_front_motors_are_forward_and_the_order_matches_the_profile() {
        let g = Geometry::new(&Profile::cde_default(), &model());
        // FR RR RL FL
        assert!(g.motors[0][0] > 0.0 && g.motors[0][1] < 0.0);
        assert!(g.motors[1][0] < 0.0 && g.motors[1][1] < 0.0);
        assert!(g.motors[2][0] < 0.0 && g.motors[2][1] > 0.0);
        assert!(g.motors[3][0] > 0.0 && g.motors[3][1] > 0.0);
        assert!(Geometry::is_front(0) && Geometry::is_front(3));
        assert!(!Geometry::is_front(1) && !Geometry::is_front(2));
    }

    #[test]
    fn red_props_are_at_the_front() {
        let m = model();
        assert!(m.props.front_color[0] > 0.5 && m.props.front_color[1] < 0.3);
    }

    #[test]
    fn the_front_of_the_model_faces_bevy_minus_z_at_the_start_pose() {
        // the start pose (identity attitude) faces sim +x, away from the pilot
        let s = sim_core::Sim::new(&Profile::cde_default(), sim_core::Environment::ideal(), 1)
            .snapshot();
        let t = drone_transform(&s);
        let nose = t.rotation * body(1.0, 0.0, 0.0);
        assert!((nose - Vec3::NEG_Z).length() < 1e-5);
    }

    #[test]
    fn led_patterns() {
        let led = |mode| Led {
            mode,
            color: [255, 0, 0],
            interval: 1000,
        };
        assert_eq!(led_pattern(&led(0x22), 0.3).0, 1.0);
        assert_eq!(led_pattern(&led(0x20), 0.3).0, 0.0);
        assert_eq!(led_pattern(&led(0x23), 0.25).0, 1.0);
        assert_eq!(led_pattern(&led(0x23), 0.75).0, 0.0);
        let dim = led_pattern(&led(0x25), 0.5).0;
        assert!((dim - 1.0).abs() < 1e-5);
        assert!(led_pattern(&led(0x28), 0.5).1.is_some());
    }

    #[test]
    fn a_broken_model_file_is_rejected() {
        let bad = MODEL_TOML.replace("thickness = 0.0015", "thickness = -1.0");
        assert!(DroneModel::from_toml(&bad).is_err());
    }
}
