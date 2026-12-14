//! pilot station (default), chase, onboard, top-down, free orbit, mini-map.
//! owner: core (B1)
//!
//! the pilot station camera never moves: its position is the active
//! course's pilot station (the scene file's without a course) at eye height
//! (per pilot from the settings, else the course's, else the scene file's). it only turns, either
//! by itself toward the drone like a head (auto-look) or with the right mouse
//! button. the math is in pure functions below so it can be tested.

use crate::frames;
use crate::pilot_input::Action;
use crate::scene::{ActiveField, SceneLayout};
use crate::settings::Settings;
use crate::shared::AppState;
use crate::sim_link::SimLink;
use bevy::camera::Viewport;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::prelude::*;
use bevy_egui::input::EguiWantsInput;
use serde::{Deserialize, Serialize};

pub struct CameraPlugin;

impl Plugin for CameraPlugin {
    fn build(&self, app: &mut App) {
        let start = app.world().resource::<Settings>().camera.start_camera;
        let start = app
            .world()
            .resource::<crate::args::AppArgs>()
            .camera
            .unwrap_or(start);
        let mut rig = CameraRig::new(start);
        if app.world().resource::<crate::args::AppArgs>().focus_drone {
            rig.kind = CameraKind::Orbit;
            rig.orbit.follow = true;
            rig.orbit.distance = CLOSE_UP_DISTANCE_M;
            rig.orbit.pitch = CLOSE_UP_PITCH;
        }
        app.insert_resource(rig)
            .add_systems(Startup, spawn_cameras)
            .add_systems(
                Update,
                (
                    camera_keys,
                    mouse_controls,
                    place_main_camera,
                    place_mini_map,
                    draw_grid,
                )
                    .chain()
                    .after(crate::drone_view::DroneViewSet),
            );
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, Hash)]
#[serde(rename_all = "kebab-case")]
pub enum CameraKind {
    #[default]
    Pilot,
    Chase,
    Onboard,
    TopDown,
    Orbit,
}

impl CameraKind {
    pub const ALL: [CameraKind; 5] = [
        CameraKind::Pilot,
        CameraKind::Chase,
        CameraKind::Onboard,
        CameraKind::TopDown,
        CameraKind::Orbit,
    ];

    pub fn from_name(s: &str) -> Option<CameraKind> {
        CameraKind::ALL.into_iter().find(|k| k.name() == s)
    }

    pub fn name(self) -> &'static str {
        match self {
            CameraKind::Pilot => "pilot",
            CameraKind::Chase => "chase",
            CameraKind::Onboard => "onboard",
            CameraKind::TopDown => "top-down",
            CameraKind::Orbit => "orbit",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            CameraKind::Pilot => "Pilot station",
            CameraKind::Chase => "Chase",
            CameraKind::Onboard => "Onboard",
            CameraKind::TopDown => "Top-down",
            CameraKind::Orbit => "Free orbit",
        }
    }

    pub fn next(self) -> CameraKind {
        let i = CameraKind::ALL.iter().position(|k| *k == self).unwrap_or(0);
        CameraKind::ALL[(i + 1) % CameraKind::ALL.len()]
    }
}

pub const FOV_MIN_DEG: f32 = 50.0;
pub const FOV_MAX_DEG: f32 = 90.0;

/// camera section of the settings file
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CameraSettings {
    /// vertical field of view, 50..=90 deg (spec)
    pub fov_deg: f32,
    /// this pilot's eye height; None = the scene file's default
    #[serde(skip_serializing_if = "Option::is_none")]
    pub eye_height_m: Option<f32>,
    /// the pilot view turns to follow the drone like a head
    pub auto_look: bool,
    /// how quickly auto-look turns: time constant of the head turn, s
    pub auto_look_time_s: f32,
    /// after a mouse look, auto-look waits this long before taking over again, s
    pub manual_hold_s: f32,
    pub start_camera: CameraKind,
    pub mini_map: bool,
    /// share of the window height the mini-map takes
    pub mini_map_size: f32,
    pub grid: bool,
    /// position grid spacing, m
    pub grid_spacing_m: f32,
    /// chase camera: distance behind and height above the drone, m
    pub chase_distance_m: f32,
    pub chase_height_m: f32,
    /// mouse look and orbit speed, rad per pixel
    pub mouse_rad_per_px: f32,
}

impl Default for CameraSettings {
    fn default() -> CameraSettings {
        CameraSettings {
            fov_deg: 70.0,
            eye_height_m: None,
            auto_look: true,
            auto_look_time_s: 0.15,
            manual_hold_s: 2.0,
            start_camera: CameraKind::Pilot,
            mini_map: false,
            mini_map_size: 0.3,
            grid: false,
            grid_spacing_m: 0.5,
            chase_distance_m: 0.9,
            chase_height_m: 0.35,
            mouse_rad_per_px: 0.004,
        }
    }
}

pub fn clamp_fov(deg: f32) -> f32 {
    deg.clamp(FOV_MIN_DEG, FOV_MAX_DEG)
}

/// yaw (about +y, 0 = looking along -z) and pitch (up positive) from `eye`
/// toward `target`, both bevy
pub fn look_angles(eye: Vec3, target: Vec3) -> (f32, f32) {
    let d = target - eye;
    let yaw = (-d.x).atan2(-d.z);
    let pitch = d.y.atan2(d.x.hypot(d.z));
    (yaw, pitch)
}

pub fn rotation_from_angles(yaw: f32, pitch: f32) -> Quat {
    Quat::from_euler(EulerRot::YXZ, yaw, pitch, 0.0)
}

fn wrap(a: f32) -> f32 {
    let t = std::f32::consts::TAU;
    (a + std::f32::consts::PI).rem_euclid(t) - std::f32::consts::PI
}

/// exponential approach of an angle to its target the short way round
pub fn approach_angle(current: f32, target: f32, time_constant: f32, dt: f32) -> f32 {
    if time_constant <= 0.0 {
        return target;
    }
    let k = 1.0 - (-dt / time_constant).exp();
    wrap(current + wrap(target - current) * k)
}

/// a camera at `distance` from `focus`, at `yaw`/`pitch` (pitch positive = above)
pub fn orbit_transform(focus: Vec3, yaw: f32, pitch: f32, distance: f32) -> Transform {
    let rot = rotation_from_angles(yaw, -pitch);
    let eye = focus + rot * Vec3::new(0.0, 0.0, distance);
    Transform::from_translation(eye).looking_at(focus, Vec3::Y)
}

/// behind the drone along its heading (yaw only, so the view doesn't roll)
pub fn chase_transform(drone: Vec3, nose: Vec3, distance: f32, height: f32) -> Transform {
    let flat = Vec3::new(nose.x, 0.0, nose.z);
    let back = if flat.length_squared() > 1e-6 {
        -flat.normalize()
    } else {
        Vec3::Z
    };
    let eye = drone + back * distance + Vec3::Y * height;
    Transform::from_translation(eye).looking_at(drone, Vec3::Y)
}

#[derive(Debug, Clone, PartialEq)]
pub struct Orbit {
    /// keep the focus on the drone (F turns it on, panning turns it off)
    pub follow: bool,
    pub focus: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

/// which camera is live and the state of the movable ones
#[derive(Resource, Debug, Clone)]
pub struct CameraRig {
    pub kind: CameraKind,
    pub pilot_yaw: f32,
    pub pilot_pitch: f32,
    /// seconds left before auto-look takes over after a mouse look
    pub manual_left: f32,
    pub orbit: Orbit,
    /// the chase camera's smoothed heading direction
    pub chase_nose: Vec3,
}

impl CameraRig {
    pub fn new(kind: CameraKind) -> CameraRig {
        CameraRig {
            kind,
            pilot_yaw: 0.0,
            pilot_pitch: 0.0,
            manual_left: 0.0,
            orbit: Orbit {
                follow: false,
                focus: Vec3::new(0.0, 0.5, -2.5),
                yaw: 0.6,
                pitch: 0.5,
                distance: 6.0,
            },
            chase_nose: Vec3::NEG_Z,
        }
    }
}

#[derive(Component)]
pub struct MainCamera;

#[derive(Component)]
pub struct MiniMapCamera;

const NEAR_M: f32 = 0.01;
/// `--focus-drone`: a close-up of the model for screenshots
const CLOSE_UP_DISTANCE_M: f32 = 0.45;
const CLOSE_UP_PITCH: f32 = 0.45;
/// F brings the orbit camera at least this close to the drone, m
pub const FOCUS_DISTANCE_M: f32 = 1.5;
const ORBIT_MIN_M: f32 = 0.3;
const ORBIT_MAX_M: f32 = 30.0;
const ZOOM_PER_LINE: f32 = 0.1;
const PITCH_LIMIT: f32 = 1.5;
const FOV_STEP_DEG: f32 = 5.0;
/// top-down and mini-map cameras hang this share of the ceiling height up
const TOP_DOWN_CEILING_SHARE: f64 = 0.9;
/// the top-down view and the mini-map show this much more than the field
const TOP_DOWN_MARGIN: f64 = 1.1;
const MINI_MAP_MARGIN: f64 = 1.15;

fn spawn_cameras(
    mut commands: Commands,
    settings: Res<Settings>,
    layout: Res<SceneLayout>,
    field: Res<ActiveField>,
) {
    let fov = clamp_fov(settings.camera.fov_deg).to_radians();
    let exposure = bevy::camera::Exposure {
        ev100: layout.0.exposure_ev100 as f32,
    };
    commands.spawn((
        Name::new("main camera"),
        MainCamera,
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            fov,
            near: NEAR_M,
            ..default()
        }),
        exposure,
        Transform::from_translation(pilot_eye(&layout, &field, &settings)),
    ));
    commands.spawn((
        Name::new("mini-map camera"),
        MiniMapCamera,
        Camera3d::default(),
        Camera {
            order: 1,
            is_active: false,
            // a clear would wipe the whole target, not just the viewport;
            // the floor covers the whole mini-map anyway
            clear_color: ClearColorConfig::None,
            ..default()
        },
        Projection::Orthographic(OrthographicProjection {
            scaling_mode: bevy::camera::ScalingMode::FixedVertical {
                viewport_height: (field.extent() * MINI_MAP_MARGIN) as f32,
            },
            ..OrthographicProjection::default_3d()
        }),
        exposure,
        Transform::default(),
    ));
}

pub fn pilot_eye(layout: &SceneLayout, field: &ActiveField, settings: &Settings) -> Vec3 {
    let e = field.pilot_eye(&layout.0, settings.camera.eye_height_m.map(f64::from));
    frames::position(sim_core::Vec3::new(e[0], e[1], e[2]))
}

fn drone_position(link: &SimLink) -> Option<Vec3> {
    link.latest
        .as_ref()
        .map(|s| frames::position(s.truth.position))
}

#[allow(clippy::too_many_arguments)]
fn camera_keys(
    keys: Res<ButtonInput<KeyCode>>,
    state: Res<State<AppState>>,
    egui: Option<Res<EguiWantsInput>>,
    link: Res<SimLink>,
    mut settings: ResMut<Settings>,
    mut rig: ResMut<CameraRig>,
) {
    if *state.get() != AppState::Flying || egui.is_some_and(|e| e.wants_keyboard_input()) {
        return;
    }
    let bindings = settings.keys.clone();
    let hit = |a| bindings.just_pressed(&keys, a);
    if hit(Action::CycleCamera) {
        rig.kind = rig.kind.next();
    }
    if hit(Action::FocusDrone) {
        if let Some(p) = drone_position(&link) {
            rig.orbit.focus = p;
            rig.orbit.distance = rig.orbit.distance.min(FOCUS_DISTANCE_M);
        }
        rig.orbit.follow = true;
        rig.kind = CameraKind::Orbit;
    }
    let mut changed = false;
    if hit(Action::ToggleGrid) {
        settings.camera.grid = !settings.camera.grid;
        changed = true;
    }
    if hit(Action::ToggleMiniMap) {
        settings.camera.mini_map = !settings.camera.mini_map;
        changed = true;
    }
    if hit(Action::ToggleAutoLook) {
        settings.camera.auto_look = !settings.camera.auto_look;
        changed = true;
    }
    if hit(Action::FovNarrower) {
        settings.camera.fov_deg = clamp_fov(settings.camera.fov_deg - FOV_STEP_DEG);
        changed = true;
    }
    if hit(Action::FovWider) {
        settings.camera.fov_deg = clamp_fov(settings.camera.fov_deg + FOV_STEP_DEG);
        changed = true;
    }
    if changed && let Err(e) = settings.save() {
        warn!("couldn't save the settings: {e}");
    }
}

#[allow(clippy::too_many_arguments)]
fn mouse_controls(
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui: Option<Res<EguiWantsInput>>,
    state: Res<State<AppState>>,
    settings: Res<Settings>,
    time: Res<Time>,
    mut rig: ResMut<CameraRig>,
) {
    rig.manual_left = (rig.manual_left - time.delta_secs()).max(0.0);
    if *state.get() != AppState::Flying || egui.is_some_and(|e| e.wants_any_pointer_input()) {
        return;
    }
    let d = motion.delta * settings.camera.mouse_rad_per_px;
    match rig.kind {
        CameraKind::Pilot => {
            if buttons.pressed(MouseButton::Right) && d != Vec2::ZERO {
                rig.pilot_yaw = wrap(rig.pilot_yaw - d.x);
                rig.pilot_pitch = (rig.pilot_pitch - d.y).clamp(-PITCH_LIMIT, PITCH_LIMIT);
                rig.manual_left = settings.camera.manual_hold_s;
            }
        }
        CameraKind::Orbit => {
            let shift = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
            let pan = buttons.pressed(MouseButton::Middle)
                || (buttons.pressed(MouseButton::Left) && shift);
            if pan {
                let rot = rotation_from_angles(rig.orbit.yaw, -rig.orbit.pitch);
                let k = rig.orbit.distance * settings.camera.mouse_rad_per_px;
                let shift_v = rot * Vec3::new(-motion.delta.x * k, motion.delta.y * k, 0.0);
                if shift_v != Vec3::ZERO {
                    rig.orbit.focus += shift_v;
                    rig.orbit.follow = false;
                }
            } else if buttons.pressed(MouseButton::Left) || buttons.pressed(MouseButton::Right) {
                rig.orbit.yaw = wrap(rig.orbit.yaw - d.x);
                rig.orbit.pitch = (rig.orbit.pitch + d.y).clamp(-PITCH_LIMIT, PITCH_LIMIT);
            }
            if scroll.delta.y != 0.0 {
                let f = (1.0 - ZOOM_PER_LINE)
                    .powf(scroll.delta.y.signum() * scroll.delta.y.abs().min(10.0));
                rig.orbit.distance = (rig.orbit.distance * f).clamp(ORBIT_MIN_M, ORBIT_MAX_M);
            }
        }
        _ => {}
    }
}

#[allow(clippy::too_many_arguments)]
fn place_main_camera(
    link: Res<SimLink>,
    layout: Res<SceneLayout>,
    active_field: Res<ActiveField>,
    settings: Res<Settings>,
    time: Res<Time>,
    mut rig: ResMut<CameraRig>,
    mut cams: Query<(&mut Transform, &mut Projection), With<MainCamera>>,
) {
    let Ok((mut t, mut proj)) = cams.single_mut() else {
        return;
    };
    let fov = clamp_fov(settings.camera.fov_deg).to_radians();
    // top-down is orthographic so the picture shows true x / y, the others
    // perspective with the pilot's field of view
    let field = (active_field.extent() * TOP_DOWN_MARGIN) as f32;
    let want_ortho = rig.kind == CameraKind::TopDown;
    let fit = bevy::camera::ScalingMode::AutoMin {
        min_width: field,
        min_height: field,
    };
    match &mut *proj {
        // a new course: the same view, fitted to its field
        Projection::Orthographic(o)
            if want_ortho
                && !matches!(o.scaling_mode, bevy::camera::ScalingMode::AutoMin { min_width, .. }
                    if min_width == field) =>
        {
            o.scaling_mode = fit;
        }
        Projection::Perspective(_) if want_ortho => {
            *proj = Projection::Orthographic(OrthographicProjection {
                scaling_mode: bevy::camera::ScalingMode::AutoMin {
                    min_width: field,
                    min_height: field,
                },
                near: NEAR_M,
                ..OrthographicProjection::default_3d()
            });
        }
        Projection::Orthographic(_) if !want_ortho => {
            *proj = Projection::Perspective(PerspectiveProjection {
                fov,
                near: NEAR_M,
                ..default()
            });
        }
        Projection::Perspective(p) if (p.fov - fov).abs() > 1e-4 => p.fov = fov,
        _ => {}
    }
    let snap = link.latest.as_ref();
    let drone = drone_position(&link).unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    let dt = time.delta_secs();
    let rig = &mut *rig;
    *t = match rig.kind {
        CameraKind::Pilot => {
            let eye = pilot_eye(&layout, &active_field, &settings);
            if settings.camera.auto_look && rig.manual_left <= 0.0 {
                let (yaw, pitch) = look_angles(eye, drone);
                let tc = settings.camera.auto_look_time_s;
                rig.pilot_yaw = approach_angle(rig.pilot_yaw, yaw, tc, dt);
                rig.pilot_pitch = approach_angle(rig.pilot_pitch, pitch, tc, dt);
            }
            Transform::from_translation(eye)
                .with_rotation(rotation_from_angles(rig.pilot_yaw, rig.pilot_pitch))
        }
        CameraKind::Chase => {
            let nose = snap
                .map(|s| frames::rotation(s.truth.attitude) * Vec3::NEG_Z)
                .unwrap_or(Vec3::NEG_Z);
            let flat = Vec3::new(nose.x, 0.0, nose.z);
            if flat.length_squared() > 1e-4 {
                let k = 1.0 - (-dt / settings.camera.auto_look_time_s.max(1e-3)).exp();
                rig.chase_nose = rig
                    .chase_nose
                    .lerp(flat.normalize(), k)
                    .normalize_or(Vec3::NEG_Z);
            }
            chase_transform(
                drone,
                rig.chase_nose,
                settings.camera.chase_distance_m,
                settings.camera.chase_height_m,
            )
        }
        CameraKind::Onboard => {
            let rot = snap
                .map(|s| frames::rotation(s.truth.attitude))
                .unwrap_or_default();
            // just ahead of the nose so the model's own parts don't fill the view
            let ahead = rot * Vec3::new(0.0, 0.01, -0.075);
            Transform::from_translation(drone + ahead).with_rotation(rot)
        }
        CameraKind::TopDown => {
            let s = &layout.0;
            let (cx, cy) = active_field.centre();
            let centre = frames::position(sim_core::Vec3::new(cx, cy, 0.0));
            // orthographic: the height only has to clear the net, under the ceiling
            let h = (s.gym_height * TOP_DOWN_CEILING_SHARE) as f32;
            // looking down with the far side of the field at the top of the screen
            Transform::from_translation(centre + Vec3::Y * h).looking_at(centre, Vec3::NEG_Z)
        }
        CameraKind::Orbit => {
            if rig.orbit.follow {
                rig.orbit.focus = drone;
            }
            orbit_transform(
                rig.orbit.focus,
                rig.orbit.yaw,
                rig.orbit.pitch,
                rig.orbit.distance,
            )
        }
    };
}

#[allow(clippy::too_many_arguments)]
fn place_mini_map(
    settings: Res<Settings>,
    scale: Res<crate::perf::RenderScale>,
    layout: Res<SceneLayout>,
    field: Res<ActiveField>,
    state: Res<State<AppState>>,
    windows: Query<&Window>,
    mut cams: Query<(&mut Camera, &mut Transform, &mut Projection), With<MiniMapCamera>>,
) {
    let Ok((mut cam, mut t, mut proj)) = cams.single_mut() else {
        return;
    };
    let on = settings.camera.mini_map && *state.get() == AppState::Flying;
    if cam.is_active != on {
        cam.is_active = on;
    }
    if !on {
        return;
    }
    let Some(w) = windows.iter().next() else {
        return;
    };
    // viewport in the 3d target's pixels (smaller than the window when scaled)
    let target = crate::perf::scaled_size(w.physical_size(), scale.0);
    let size = (target.y as f32 * settings.camera.mini_map_size.clamp(0.1, 0.6)) as u32;
    let margin = (target.y / 60).max(4);
    let pos = UVec2::new(
        target.x.saturating_sub(size + margin),
        target.y.saturating_sub(size + margin),
    );
    let vp = Viewport {
        physical_position: pos,
        physical_size: UVec2::splat(size.max(1)),
        ..default()
    };
    let same = cam.viewport.as_ref().is_some_and(|c| {
        c.physical_position == vp.physical_position && c.physical_size == vp.physical_size
    });
    if !same {
        cam.viewport = Some(vp);
    }
    if let Projection::Orthographic(o) = &mut *proj {
        let height = (field.extent() * MINI_MAP_MARGIN) as f32;
        let fitted = matches!(o.scaling_mode, bevy::camera::ScalingMode::FixedVertical { viewport_height }
            if viewport_height == height);
        if !fitted {
            o.scaling_mode = bevy::camera::ScalingMode::FixedVertical {
                viewport_height: height,
            };
        }
    }
    let s = &layout.0;
    let (cx, cy) = field.centre();
    let centre = frames::position(sim_core::Vec3::new(cx, cy, 0.0));
    *t = Transform::from_translation(
        centre + Vec3::Y * (s.gym_height * TOP_DOWN_CEILING_SHARE) as f32,
    )
    .looking_at(centre, Vec3::NEG_Z);
}

fn draw_grid(
    settings: Res<Settings>,
    field: Res<ActiveField>,
    state: Res<State<AppState>>,
    link: Res<SimLink>,
    mut gizmos: Gizmos,
) {
    if !settings.camera.grid || *state.get() != AppState::Flying {
        return;
    }
    let ((x0, x1), (y0, y1)) = (field.x, field.y);
    let step = f64::from(settings.camera.grid_spacing_m.max(0.05));
    let lift = 0.004;
    let p = |x: f64, y: f64| frames::position(sim_core::Vec3::new(x, y, lift));
    let line = Color::srgba(0.1, 0.1, 0.1, 0.6);
    let major = Color::srgba(0.0, 0.0, 0.0, 0.9);
    // lines through the origin (the start point), every `step`
    let first = |lo: f64| (lo / step).ceil() as i64;
    for i in first(x0)..=((x1 / step).floor() as i64) {
        let x = i as f64 * step;
        let c = if i == 0 { major } else { line };
        gizmos.line(p(x, y0), p(x, y1), c);
    }
    for j in first(y0)..=((y1 / step).floor() as i64) {
        let y = j as f64 * step;
        let c = if j == 0 { major } else { line };
        gizmos.line(p(x0, y), p(x1, y), c);
    }
    // the start axes: x forward red, y left green
    gizmos.arrow(p(0.0, 0.0), p(0.5, 0.0), Color::srgb(0.9, 0.1, 0.1));
    gizmos.arrow(p(0.0, 0.0), p(0.0, 0.5), Color::srgb(0.1, 0.8, 0.1));
    // a plumb line from the drone to the floor, for height
    if let Some(snap) = &link.latest {
        let d = snap.truth.position;
        gizmos.line(
            frames::position(d),
            frames::position(sim_core::Vec3::new(d.x, d.y, lift)),
            Color::srgb(1.0, 0.85, 0.1),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_names_round_trip_and_cycle_through_all() {
        for k in CameraKind::ALL {
            assert_eq!(CameraKind::from_name(k.name()), Some(k));
        }
        let mut k = CameraKind::Pilot;
        let mut seen = vec![k];
        for _ in 0..4 {
            k = k.next();
            seen.push(k);
        }
        assert_eq!(k.next(), CameraKind::Pilot);
        seen.sort_by_key(|k| k.name());
        seen.dedup();
        assert_eq!(seen.len(), 5);
    }

    #[test]
    fn fov_is_clamped_to_the_spec_range() {
        assert_eq!(clamp_fov(30.0), 50.0);
        assert_eq!(clamp_fov(120.0), 90.0);
        assert_eq!(clamp_fov(70.0), 70.0);
        let d = CameraSettings::default().fov_deg;
        assert!((FOV_MIN_DEG..=FOV_MAX_DEG).contains(&d));
    }

    #[test]
    fn look_angles_point_the_camera_at_the_target() {
        let eye = Vec3::new(1.0, 1.6, 2.0);
        for target in [
            Vec3::new(0.0, 0.0, -3.0),
            Vec3::new(3.0, 2.5, 0.0),
            Vec3::new(-2.0, 0.2, 5.0),
        ] {
            let (yaw, pitch) = look_angles(eye, target);
            let fwd = rotation_from_angles(yaw, pitch) * Vec3::NEG_Z;
            let want = (target - eye).normalize();
            assert!((fwd - want).length() < 1e-5, "{fwd} vs {want}");
        }
    }

    #[test]
    fn approach_angle_converges_the_short_way() {
        let mut a = 3.0;
        for _ in 0..200 {
            a = approach_angle(a, -3.0, 0.15, 1.0 / 60.0);
        }
        assert!((wrap(a + 3.0)).abs() < 1e-3);
        // first step goes up through pi, not down through 0
        let step = approach_angle(3.0, -3.0, 0.15, 1.0 / 60.0);
        assert!(step > 3.0 || step < -3.0);
        assert_eq!(approach_angle(1.0, 2.0, 0.0, 0.01), 2.0);
    }

    #[test]
    fn orbit_keeps_its_distance_and_looks_at_the_focus() {
        let focus = Vec3::new(1.0, 0.5, -2.0);
        let t = orbit_transform(focus, 0.7, 0.4, 5.0);
        assert!((t.translation.distance(focus) - 5.0).abs() < 1e-4);
        assert!(t.translation.y > focus.y, "positive pitch is above");
        let fwd = t.rotation * Vec3::NEG_Z;
        assert!((fwd - (focus - t.translation).normalize()).length() < 1e-4);
    }

    #[test]
    fn chase_sits_behind_and_above() {
        let drone = Vec3::new(0.0, 1.0, -3.0);
        let t = chase_transform(drone, Vec3::NEG_Z, 1.0, 0.3);
        assert!(t.translation.z > drone.z, "behind a drone flying toward -z");
        assert!(t.translation.y > drone.y);
        // a vertical nose (pointing straight down) still gives a valid camera
        let t = chase_transform(drone, Vec3::NEG_Y, 1.0, 0.3);
        assert!(t.translation.is_finite());
    }
}
