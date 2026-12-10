//! the front range sensor's cone in the 3D view (training view only; the
//! Interface settings tab can switch it off): from the sensor along the nose,
//! as long as the reading, or out to the sensor's reach and grey on a
//! timeout. a training aid for seeing what the sensor sees; one small mesh.

use crate::frames;
use crate::settings::Settings;
use crate::shared::{AppState, FlightView};
use crate::sim_link::SimLink;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::prelude::*;
use sim_core::Snapshot;

pub struct SensorViewPlugin;

impl Plugin for SensorViewPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, spawn_cone)
            .add_systems(Update, place_cone);
    }
}

/// where the cone is, sim frame
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConeGeometry {
    /// the sensor
    pub apex: sim_core::Vec3,
    /// unit, along the nose
    pub axis: sim_core::Vec3,
    pub length: f64,
    pub radius: f64,
    /// false on a timeout (nothing within reach)
    pub hit: bool,
}

/// the cone for a snapshot: sensor `front_offset` ahead of the centre of
/// mass, `half_angle` rad, out to the reading or `reach` on a timeout
pub fn cone_geometry(s: &Snapshot, front_offset: f64, half_angle: f64, reach: f64) -> ConeGeometry {
    let q = s.truth.attitude;
    let axis = q.rotate(sim_core::Vec3::X);
    let apex = s.truth.position + axis * front_offset;
    let (length, hit) = match s.sensors.front_range_m {
        Some(d) => (d.max(0.0), true),
        None => (reach, false),
    };
    ConeGeometry {
        apex,
        axis,
        length,
        radius: length * half_angle.tan(),
        hit,
    }
}

#[derive(Component)]
struct RangeCone {
    hit: Handle<StandardMaterial>,
    miss: Handle<StandardMaterial>,
}

const HIT_RGBA: [f32; 4] = [0.34, 0.71, 0.91, 0.22];
const MISS_RGBA: [f32; 4] = [0.6, 0.6, 0.6, 0.10];
/// below this the cone isn't drawn (a covered sensor), m
const MIN_LENGTH: f64 = 0.005;

fn spawn_cone(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let mat = |m: &mut Assets<StandardMaterial>, [r, g, b, a]: [f32; 4]| {
        m.add(StandardMaterial {
            base_color: Color::srgba(r, g, b, a),
            alpha_mode: AlphaMode::Blend,
            unlit: true,
            cull_mode: None,
            ..default()
        })
    };
    let hit = mat(&mut materials, HIT_RGBA);
    let miss = mat(&mut materials, MISS_RGBA);
    commands.spawn((
        Name::new("range cone"),
        Mesh3d(meshes.add(Cone::new(1.0, 1.0))),
        MeshMaterial3d(hit.clone()),
        Transform::default(),
        Visibility::Hidden,
        NotShadowCaster,
        NotShadowReceiver,
        RangeCone { hit, miss },
    ));
}

fn place_cone(
    link: Res<SimLink>,
    settings: Res<Settings>,
    view: Res<FlightView>,
    state: Res<State<AppState>>,
    mut q: Query<(
        &RangeCone,
        &mut Transform,
        &mut Visibility,
        &mut MeshMaterial3d<StandardMaterial>,
    )>,
) {
    let show = settings.ui.show_range_cone
        && *view == FlightView::Training
        && *state.get() == AppState::Flying;
    for (cone, mut t, mut vis, mut mat) in &mut q {
        let geometry = link.latest.as_ref().filter(|_| show).map(|s| {
            let p = &link.profile.sensors;
            cone_geometry(
                s,
                p.front_range_offset,
                p.range_cone_half_angle,
                p.range_max,
            )
        });
        let Some(g) = geometry.filter(|g| g.length > MIN_LENGTH) else {
            vis.set_if_neq(Visibility::Hidden);
            continue;
        };
        vis.set_if_neq(Visibility::Inherited);
        let axis = frames::position(g.axis).normalize_or(Vec3::X);
        let len = g.length as f32;
        let r = g.radius as f32;
        // the unit cone's tip is at +y: point -y (tip to base) along the axis
        *t = Transform::from_translation(frames::position(g.apex) + axis * (len / 2.0))
            .with_rotation(Quat::from_rotation_arc(Vec3::NEG_Y, axis))
            .with_scale(Vec3::new(r, len, r));
        let want = if g.hit { &cone.hit } else { &cone.miss };
        if mat.0 != *want {
            mat.0 = want.clone();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snapshot() -> Snapshot {
        sim_core::Sim::new(
            &sim_core::Profile::cde_default(),
            sim_core::Environment::ideal(),
            1,
        )
        .snapshot()
    }

    #[test]
    fn the_cone_runs_from_the_sensor_along_the_nose_to_the_reading() {
        let mut s = snapshot();
        s.truth.position = sim_core::Vec3::new(1.0, 0.0, 0.5);
        s.sensors.front_range_m = Some(0.8);
        let g = cone_geometry(&s, 0.07, 10f64.to_radians(), 1.5);
        assert!((g.apex.x - 1.07).abs() < 1e-9 && (g.apex.z - 0.5).abs() < 1e-9);
        assert!((g.axis.x - 1.0).abs() < 1e-9);
        assert!(g.hit && (g.length - 0.8).abs() < 1e-12);
        assert!((g.radius - 0.8 * 10f64.to_radians().tan()).abs() < 1e-12);
    }

    #[test]
    fn a_timeout_draws_the_full_reach_as_a_miss() {
        let mut s = snapshot();
        s.sensors.front_range_m = None;
        let g = cone_geometry(&s, 0.07, 0.2, 1.5);
        assert!(!g.hit && g.length == 1.5);
    }

    #[test]
    fn the_cone_turns_with_the_drone() {
        let mut s = snapshot();
        // yaw 90 deg left: the nose points along +y
        s.truth.attitude = sim_core::Quat::from_euler(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        s.sensors.front_range_m = Some(1.0);
        let g = cone_geometry(&s, 0.07, 0.2, 1.5);
        assert!((g.axis.y - 1.0).abs() < 1e-9, "{:?}", g.axis);
    }
}
