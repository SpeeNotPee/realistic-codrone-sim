//! the editor's 3d side: the camera (top-down orthographic or a 3d orbit),
//! picking and dragging on the floor, the element visuals (U1's part
//! meshes, a flat footprint for types without parts) and the gizmos: grid,
//! perimeter, footprints, track connectors, selection, rotate handle,
//! stations and start spots

use super::adapter;
use super::geometry::{Frame2, Shape};
use super::model::{self, EditorDoc, Sel, ops};
use super::{Editor, EditorSettings, Tool, ViewMode};
use crate::camera::{CameraKind, CameraRig, MainCamera};
use crate::frames;
use crate::settings::Settings;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::input::EguiWantsInput;
use courses::{Course, Element, StationKind};

/// gizmos drawn over the scene (outlines stay visible through elements)
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct EditorGizmos;

/// the root of everything the editor spawns
#[derive(Component)]
pub struct EditorScene;

/// one element's visuals, placed at its pose
#[derive(Component)]
pub struct ElementRoot;

/// the placement preview's root
#[derive(Component)]
pub struct GhostRoot;

/// what's spawned for which element
#[derive(Resource, Default)]
pub struct Shown {
    root: Option<Entity>,
    elements: Vec<Option<(Entity, Element)>>,
    generation: u64,
    /// the armed tool's see-through preview under the pointer: its root and type
    ghost: Option<(Entity, String)>,
    ghost_material: Option<Handle<StandardMaterial>>,
}

/// the camera of the editor's two views, in the sim frame
#[derive(Debug, Clone, PartialEq)]
pub struct EditorCam {
    /// what the views look at, floor point (sim, m)
    pub center: [f64; 2],
    /// top-down: the height of the field shown, m
    pub height: f32,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

impl Default for EditorCam {
    fn default() -> EditorCam {
        EditorCam {
            center: [0.0, 0.0],
            height: 8.0,
            yaw: 0.0,
            pitch: 0.75,
            distance: 9.0,
        }
    }
}

/// floor marks sit this far up, m
const LIFT: f64 = 0.004;
/// pick tolerance in screen pixels (handles, start spots)
const PICK_PX: f32 = 10.0;
/// a press becomes a drag once the pointer moves this far, px
const DRAG_PX: f32 = 4.0;
const ZOOM_PER_LINE: f32 = 0.1;
/// a rotate handle sits this far out beyond the footprint, m
const HANDLE_M: f64 = 0.25;
const MIN_HEIGHT_M: f32 = 0.5;
const MAX_HEIGHT_M: f32 = 60.0;

pub fn units_m(course: &Course) -> f64 {
    course.meta.units.length.metres()
}

/// a course point (course units) at a height (m) as a bevy position
pub fn bevy_at(course: &Course, p: [f64; 2], z_m: f64) -> Vec3 {
    let m = units_m(course);
    frames::position(sim_core::Vec3::new(p[0] * m, p[1] * m, z_m))
}

/// a bevy point on the floor as a sim floor point (m); the inverse of
/// `frames::position` for z = 0
fn sim_floor(v: Vec3) -> [f64; 2] {
    [-f64::from(v.z), -f64::from(v.x)]
}

/// the camera's view of the course: centre and size to show it all
pub fn frame_course(course: &Course, cam: &mut EditorCam, aspect: f32) {
    let m = units_m(course);
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    let mut add = |p: [f64; 2]| {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k] * m);
            hi[k] = hi[k].max(p[k] * m);
        }
    };
    if let Some(p) = &course.field.perimeter {
        add([p.center[0] - p.size[0] / 2.0, p.center[1] - p.size[1] / 2.0]);
        add([p.center[0] + p.size[0] / 2.0, p.center[1] + p.size[1] / 2.0]);
    }
    for e in &course.elements {
        add([e.pose.x, e.pose.y]);
    }
    for s in &course.field.stations {
        add([s.center[0] - s.size[0] / 2.0, s.center[1] - s.size[1] / 2.0]);
        add([s.center[0] + s.size[0] / 2.0, s.center[1] + s.size[1] / 2.0]);
    }
    for s in &course.start {
        add([s.pose.x, s.pose.y]);
    }
    if !lo[0].is_finite() {
        lo = [-2.0, -2.0];
        hi = [2.0, 2.0];
    }
    cam.center = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    // x runs up the screen, y across it (to the left)
    let along_x = (hi[0] - lo[0]) as f32;
    let along_y = (hi[1] - lo[1]) as f32;
    cam.height = (along_x.max(along_y / aspect.max(0.1)) * 1.12).clamp(MIN_HEIGHT_M, MAX_HEIGHT_M);
    cam.distance = (along_x.max(along_y) * 1.15).clamp(2.0, 40.0);
}

/// the floor point under the cursor (sim, m)
pub fn cursor_floor(window: &Window, camera: &Camera, gt: &GlobalTransform) -> Option<[f64; 2]> {
    let cursor = window.cursor_position()?;
    let size = window.size();
    let vp = camera.logical_viewport_size()?;
    let ray = camera.viewport_to_world(gt, cursor / size * vp).ok()?;
    if ray.direction.y.abs() < 1e-6 {
        return None;
    }
    let t = -ray.origin.y / ray.direction.y;
    (t > 0.0).then(|| sim_floor(ray.origin + ray.direction * t))
}

/// metres per screen pixel near the view's centre
fn metres_per_px(ed: &Editor, window: &Window) -> f64 {
    let h = window.height().max(1.0);
    match ed.view {
        ViewMode::TopDown => f64::from(ed.cam.height / h),
        ViewMode::Orbit => f64::from(ed.cam.distance * 0.9 / h),
    }
}

/// the snapping in effect for the open course (Alt held: none)
pub fn snap_of(settings: &EditorSettings, doc: &EditorDoc, free: bool) -> model::Snap {
    if free {
        return model::Snap::OFF;
    }
    let units = doc.course.meta.units;
    let m = units.length.metres();
    model::Snap {
        grid: if settings.snap_grid {
            settings.grid_m / m
        } else {
            0.0
        },
        angle: if settings.angle_step_deg > 0.0 {
            settings.angle_step_deg.to_radians() / units.angle.radians()
        } else {
            0.0
        },
        connector: if settings.snap_connectors {
            settings.connector_radius_m / m
        } else {
            0.0
        },
    }
}

/// where the rotate handle of a selection is (course units)
pub fn handle_point(doc: &EditorDoc, sel: Sel) -> Option<[f64; 2]> {
    let (p, yaw) = ops::pose_of(&doc.course, sel)?;
    let units = doc.course.meta.units;
    let reach = match sel {
        Sel::Element(i) => {
            let e = &doc.course.elements[i];
            let outline = model::element_shape(&doc.course, &doc.library, e).outline();
            outline.iter().map(|q| q[0].hypot(q[1])).fold(0.0, f64::max)
        }
        Sel::Station(i) => {
            let s = &doc.course.field.stations[i];
            s.size[0].hypot(s.size[1]) / 2.0
        }
        Sel::Start(_) => 0.0,
    } + HANDLE_M / units.length.metres();
    let a = units.angle_si(yaw);
    Some([p[0] + reach * a.cos(), p[1] + reach * a.sin()])
}

/// keep the main camera's rig in the mode that matches the editor's view,
/// so the camera plugin keeps the right projection kind
pub fn sync_rig(ed: Res<Editor>, mut rig: ResMut<CameraRig>) {
    let want = match ed.view {
        ViewMode::TopDown => CameraKind::TopDown,
        ViewMode::Orbit => CameraKind::Orbit,
    };
    if rig.kind != want {
        rig.kind = want;
    }
    // the orbit rig must not follow the drone while the editor drives it
    rig.orbit.follow = false;
}

/// after the camera plugin: the editor's own view (PostUpdate, before the
/// transforms propagate)
pub fn place_camera(
    ed: Res<Editor>,
    layout: Res<crate::scene::SceneLayout>,
    settings: Res<Settings>,
    mut cams: Query<(&mut Transform, &mut Projection), With<MainCamera>>,
) {
    let Ok((mut t, mut proj)) = cams.single_mut() else {
        return;
    };
    let c = &ed.cam;
    let focus = frames::position(sim_core::Vec3::new(c.center[0], c.center[1], 0.0));
    match ed.view {
        ViewMode::TopDown => {
            // under the ceiling: orthographic, so the height only sets clipping
            let h = (layout.0.gym_height * 0.9) as f32;
            *t = Transform::from_translation(focus + Vec3::Y * h).looking_at(focus, Vec3::NEG_Z);
            *proj = Projection::Orthographic(OrthographicProjection {
                scaling_mode: bevy::camera::ScalingMode::FixedVertical {
                    viewport_height: c.height,
                },
                near: 0.01,
                far: h + 10.0,
                ..OrthographicProjection::default_3d()
            });
        }
        ViewMode::Orbit => {
            *t = crate::camera::orbit_transform(focus, c.yaw, c.pitch, c.distance);
            let fov = crate::camera::clamp_fov(settings.camera.fov_deg).to_radians();
            if !matches!(&*proj, Projection::Perspective(p) if (p.fov - fov).abs() < 1e-4) {
                *proj = Projection::Perspective(PerspectiveProjection {
                    fov,
                    near: 0.01,
                    ..default()
                });
            }
        }
    }
}

/// mouse: wheel zooms, right / middle drag pans (top-down) or orbits and
/// pans (3d); left click selects, places the armed tool, or drags the
/// selection (or its rotate handle) along the floor
#[allow(clippy::too_many_arguments)]
pub fn pointer(
    mut ed: ResMut<Editor>,
    settings: Res<Settings>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui: Option<Res<EguiWantsInput>>,
    windows: Query<&Window, With<PrimaryWindow>>,
    cams: Query<(&Camera, &GlobalTransform), With<MainCamera>>,
) {
    let Ok(window) = windows.single() else {
        return;
    };
    let over_ui = egui.is_some_and(|e| e.wants_any_pointer_input());
    let ed = &mut *ed;
    // a drag ends with the button up (over the ui, outside the window, or a
    // press and release within one frame)
    if !buttons.pressed(MouseButton::Left)
        && ed.drag.take().is_some()
        && let Some(doc) = &mut ed.doc
    {
        doc.end_gesture();
    }
    if over_ui && ed.drag.is_none() {
        return;
    }
    let mpp = metres_per_px(ed, window) as f32;
    // camera navigation
    let d = motion.delta;
    match ed.view {
        ViewMode::TopDown => {
            if (buttons.pressed(MouseButton::Right) || buttons.pressed(MouseButton::Middle))
                && d != Vec2::ZERO
            {
                // screen up is +x, screen right is -y
                ed.cam.center[0] += f64::from(d.y * mpp);
                ed.cam.center[1] += f64::from(d.x * mpp);
            }
            if scroll.delta.y != 0.0 {
                let f = (1.0 - ZOOM_PER_LINE).powf(scroll.delta.y.clamp(-10.0, 10.0));
                ed.cam.height = (ed.cam.height * f).clamp(MIN_HEIGHT_M, MAX_HEIGHT_M);
            }
        }
        ViewMode::Orbit => {
            let k = settings.camera.mouse_rad_per_px;
            if buttons.pressed(MouseButton::Middle) && d != Vec2::ZERO {
                // pan along the floor: the camera's right and forward in the sim frame
                let (s, c) = ed.cam.yaw.sin_cos();
                let right = [f64::from(s), f64::from(-c)];
                let fwd = [f64::from(c), f64::from(s)];
                let (dx, dy) = (f64::from(d.x * mpp), f64::from(d.y * mpp));
                ed.cam.center[0] += -dx * right[0] + dy * fwd[0];
                ed.cam.center[1] += -dx * right[1] + dy * fwd[1];
            } else if buttons.pressed(MouseButton::Right) && d != Vec2::ZERO {
                ed.cam.yaw -= d.x * k;
                ed.cam.pitch = (ed.cam.pitch + d.y * k).clamp(0.05, 1.55);
            }
            if scroll.delta.y != 0.0 {
                let f = (1.0 - ZOOM_PER_LINE).powf(scroll.delta.y.clamp(-10.0, 10.0));
                ed.cam.distance = (ed.cam.distance * f).clamp(0.5, 60.0);
            }
        }
    }
    let Ok((camera, gt)) = cams.single() else {
        return;
    };
    let Some(floor) = cursor_floor(window, camera, gt) else {
        return;
    };
    ed.hover = Some(floor);
    let Some(doc) = ed.doc.as_mut() else {
        return;
    };
    let m = units_m(&doc.course);
    let q = [floor[0] / m, floor[1] / m];
    let alt = keys.pressed(KeyCode::AltLeft) || keys.pressed(KeyCode::AltRight);
    let shift = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
    let snap = snap_of(&settings.editor, doc, alt);
    if buttons.just_pressed(MouseButton::Left) && !over_ui {
        let tol = f64::from(PICK_PX * mpp) / m;
        match ed.tool.clone() {
            Tool::Place(kind) => {
                match doc.edit(|c, l| ops::place(c, l, &kind, q, 0.0, &snap)) {
                    Ok(i) => ed.sel = Some(Sel::Element(i)),
                    Err(e) => ed.status = Some((true, e)),
                }
                if !shift {
                    ed.tool = Tool::Select;
                }
            }
            Tool::Station(kind) => {
                let i = doc
                    .edit(|c, _| Ok(ops::add_station(c, kind, q, &snap)))
                    .unwrap_or(0);
                ed.sel = Some(Sel::Station(i));
                ed.tool = Tool::Select;
            }
            Tool::Start => {
                let i = doc
                    .edit(|c, _| Ok(ops::add_start(c, q, &snap)))
                    .unwrap_or(0);
                ed.sel = Some(Sel::Start(i));
                ed.tool = Tool::Select;
            }
            Tool::Select => {
                let on_handle = ed
                    .sel
                    .and_then(|s| handle_point(doc, s).map(|h| (s, h)))
                    .filter(|(_, h)| super::geometry::dist(*h, q) <= tol);
                if let Some((s, _)) = on_handle {
                    doc.begin_gesture();
                    ed.drag = Some(super::Drag {
                        sel: s,
                        grab: [0.0, 0.0],
                        rotate: true,
                        from: q,
                        live: false,
                    });
                } else {
                    // start spots are small: a few pixels of slack
                    let near_start = doc
                        .course
                        .start
                        .iter()
                        .position(|s| super::geometry::dist([s.pose.x, s.pose.y], q) <= tol)
                        .map(Sel::Start);
                    ed.sel = near_start.or_else(|| model::pick(&doc.course, &doc.library, q));
                    if let Some(s) = ed.sel
                        && let Some((p, _)) = ops::pose_of(&doc.course, s)
                    {
                        doc.begin_gesture();
                        ed.drag = Some(super::Drag {
                            sel: s,
                            grab: [q[0] - p[0], q[1] - p[1]],
                            rotate: false,
                            from: q,
                            live: false,
                        });
                    }
                }
            }
        }
    }
    if let Some(drag) = &mut ed.drag
        && !drag.live
        && super::geometry::dist(drag.from, q) * m > f64::from(DRAG_PX * mpp)
    {
        drag.live = true;
    }
    if buttons.pressed(MouseButton::Left)
        && let Some(drag) = ed.drag.filter(|d| d.live)
    {
        let r = if drag.rotate {
            let (p, _) = ops::pose_of(&doc.course, drag.sel).unwrap_or(([0.0, 0.0], 0.0));
            let a = (q[1] - p[1]).atan2(q[0] - p[0]);
            let yaw = a / doc.course.meta.units.angle.radians();
            let snap = if shift || alt {
                model::Snap { angle: 0.0, ..snap }
            } else {
                snap
            };
            doc.edit(|c, _| ops::rotate_to(c, drag.sel, yaw, &snap))
        } else {
            let to = [q[0] - drag.grab[0], q[1] - drag.grab[1]];
            doc.edit(|c, l| ops::move_to(c, l, drag.sel, to, &snap))
        };
        if let Err(e) = r {
            ed.status = Some((true, e));
        }
    }
}

/// the colour an element is drawn in where it has no visual parts, and
/// its outline: its colour param, else a light grey
pub fn element_color(doc: &EditorDoc, e: &Element) -> Color {
    let t = doc.library.types.get(&e.kind);
    let name = t
        .and_then(super::params::color_param)
        .and_then(|p| super::params::resolved(&doc.course, &doc.library, e, p))
        .and_then(|v| v.as_str().map(str::to_string));
    named_color(name.as_deref().unwrap_or(""))
}

/// field colours by name (look only)
pub fn named_color(name: &str) -> Color {
    let first = name.split('_').next().unwrap_or("");
    match first {
        "red" => Color::srgb(0.85, 0.12, 0.10),
        "blue" => Color::srgb(0.12, 0.30, 0.85),
        "light" => Color::srgb(0.45, 0.75, 0.95),
        "green" => Color::srgb(0.10, 0.70, 0.25),
        "yellow" => Color::srgb(0.95, 0.80, 0.10),
        "white" => Color::srgb(0.95, 0.95, 0.95),
        "black" => Color::srgb(0.15, 0.15, 0.15),
        "purple" => Color::srgb(0.55, 0.25, 0.75),
        _ => Color::srgb(0.80, 0.80, 0.85),
    }
}

/// spawn and update the element visuals to match the open course. an
/// element that only moved has its root moved; anything else is respawned
pub fn sync_visuals(
    mut commands: Commands,
    ed: Res<Editor>,
    mut shown: ResMut<Shown>,
    mut assets: crate::course::scene::PartAssets,
    mut roots: Query<&mut Transform, With<ElementRoot>>,
) {
    let Some(doc) = &ed.doc else {
        clear(&mut commands, &mut shown);
        return;
    };
    if shown.generation != ed.generation {
        clear(&mut commands, &mut shown);
        shown.generation = ed.generation;
    }
    let root = match shown.root {
        Some(r) => r,
        None => {
            let r = commands
                .spawn((
                    Name::new("editor scene"),
                    EditorScene,
                    Transform::default(),
                    Visibility::default(),
                ))
                .id();
            shown.root = Some(r);
            r
        }
    };
    let n = doc.course.elements.len();
    // something referenced by `on` (balls on tracks, bags on switches)
    // moves its riders too: respawn every rider when anything changed
    let mut any_change = shown.elements.len() != n;
    let mut loaded = None;
    for i in 0..n.max(shown.elements.len()) {
        let new = doc.course.elements.get(i);
        let old = shown.elements.get(i).cloned().flatten();
        match (old, new) {
            (Some((e, _)), None) => {
                commands.entity(e).despawn();
                any_change = true;
            }
            (Some((e, was)), Some(now)) if was == *now => {
                let _ = e;
            }
            (Some((e, was)), Some(now)) if same_but_pose(&was, now) => {
                if let Ok(mut t) = roots.get_mut(e) {
                    *t = element_transform(&doc.course, now);
                }
                shown.elements[i] = Some((e, now.clone()));
                any_change = true;
            }
            (old, Some(now)) => {
                if let Some((e, _)) = old {
                    commands.entity(e).despawn();
                }
                let l = loaded.get_or_insert_with(|| doc.loaded());
                let e = spawn_element(&mut commands, &mut assets, doc, l, i, root);
                if shown.elements.len() <= i {
                    shown.elements.resize(i + 1, None);
                }
                shown.elements[i] = Some((e, now.clone()));
                any_change = true;
            }
            (None, None) => {}
        }
    }
    shown.elements.truncate(n);
    if any_change {
        for i in 0..n {
            let e = &doc.course.elements[i];
            let rides = e
                .params
                .get("on")
                .and_then(|v| v.as_str())
                .is_some_and(|s| !s.is_empty());
            if rides && let Some((ent, _)) = shown.elements[i].take() {
                commands.entity(ent).despawn();
                let l = loaded.get_or_insert_with(|| doc.loaded());
                let ent = spawn_element(&mut commands, &mut assets, doc, l, i, root);
                shown.elements[i] = Some((ent, e.clone()));
            }
        }
    }
}

pub fn clear(commands: &mut Commands, shown: &mut Shown) {
    if let Some(r) = shown.root.take() {
        commands.entity(r).despawn();
    }
    if let Some((g, _)) = shown.ghost.take() {
        commands.entity(g).despawn();
    }
    shown.elements.clear();
}

/// a see-through copy of the armed element type under the pointer, where a
/// click would place it (grid snapped)
pub fn sync_ghost(
    mut commands: Commands,
    ed: Res<Editor>,
    settings: Res<Settings>,
    mut shown: ResMut<Shown>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut roots: Query<&mut Transform, With<GhostRoot>>,
) {
    let want = match (&ed.tool, ed.hover, &ed.doc) {
        (Tool::Place(kind), Some(h), Some(doc)) => Some((kind.clone(), h, doc)),
        _ => None,
    };
    let Some((kind, hover, doc)) = want else {
        if let Some((g, _)) = shown.ghost.take() {
            commands.entity(g).despawn();
        }
        return;
    };
    if shown.ghost.as_ref().is_some_and(|(_, k)| *k != kind)
        && let Some((g, _)) = shown.ghost.take()
    {
        commands.entity(g).despawn();
    }
    let m = units_m(&doc.course);
    let snap = snap_of(&settings.editor, doc, false);
    let q = [
        super::geometry::snap(hover[0] / m, snap.grid) * m,
        super::geometry::snap(hover[1] / m, snap.grid) * m,
    ];
    let at = Transform::from_translation(frames::position(sim_core::Vec3::new(q[0], q[1], 0.0)));
    if let Some((g, _)) = &shown.ghost {
        if let Ok(mut t) = roots.get_mut(*g) {
            *t = at;
        }
        return;
    }
    // the element alone at the origin of a copy of the course
    let mut loaded = doc.loaded();
    loaded.course.elements = vec![Element {
        id: "ghost".into(),
        kind: kind.clone(),
        pose: courses::Pose {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
        },
        params: Default::default(),
        source: None,
        cite: Vec::new(),
        note: None,
    }];
    let material = shown
        .ghost_material
        .get_or_insert_with(|| {
            materials.add(StandardMaterial {
                base_color: Color::srgba(0.85, 0.95, 1.0, 0.35),
                alpha_mode: AlphaMode::Blend,
                unlit: true,
                ..default()
            })
        })
        .clone();
    let root = commands
        .spawn((
            Name::new("placement ghost"),
            GhostRoot,
            at,
            Visibility::default(),
        ))
        .id();
    for part in adapter::element_visuals(&loaded, 0) {
        let mesh = meshes.add(adapter::part_mesh(&part));
        commands.spawn((
            Mesh3d(mesh),
            MeshMaterial3d(material.clone()),
            adapter::part_transform(&part),
            bevy::light::NotShadowCaster,
            ChildOf(root),
        ));
    }
    shown.ghost = Some((root, kind));
}

fn same_but_pose(a: &Element, b: &Element) -> bool {
    let mut a = a.clone();
    a.pose = b.pose;
    a == *b
}

fn element_transform(course: &Course, e: &Element) -> Transform {
    let units = course.meta.units;
    let m = units.length.metres();
    let pos = sim_core::Vec3::new(e.pose.x * m, e.pose.y * m, e.pose.z * m);
    let rot = sim_core::Quat::from_euler(0.0, 0.0, units.angle_si(e.pose.yaw));
    Transform::from_translation(frames::position(pos)).with_rotation(frames::rotation(rot))
}

pub fn spawn_element(
    commands: &mut Commands,
    assets: &mut crate::course::scene::PartAssets,
    doc: &EditorDoc,
    loaded: &courses::LoadedCourse,
    i: usize,
    root: Entity,
) -> Entity {
    let e = &doc.course.elements[i];
    let t = element_transform(&doc.course, e);
    let inv = t.to_matrix().inverse();
    let ent = commands
        .spawn((
            Name::new(format!("editor {}", e.id)),
            ElementRoot,
            t,
            Visibility::default(),
            ChildOf(root),
        ))
        .id();
    let parts = adapter::element_visuals(loaded, i);
    let print = e.kind == "programming_mat";
    let mut drawn = 0;
    for part in &parts {
        if let Some(p) = adapter::spawn_part(commands, assets, part, print, ent) {
            let local = Transform::from_matrix(inv * adapter::part_transform(part).to_matrix());
            commands.entity(p).insert(local);
            drawn += 1;
        }
    }
    if drawn == 0 {
        // no parts for this type (yet): a flat footprint in its colour
        let shape = model::element_shape(&doc.course, &doc.library, e);
        let m = units_m(&doc.course) as f32;
        let color = element_color(doc, e).with_alpha(0.55);
        let mat = assets.materials.add(StandardMaterial {
            base_color: color,
            alpha_mode: AlphaMode::Blend,
            perceptual_roughness: 0.8,
            ..default()
        });
        let thick = 0.01;
        let mut add = |mesh: Mesh, at: Transform| {
            let h = assets.meshes.add(mesh);
            commands.spawn((Mesh3d(h), MeshMaterial3d(mat.clone()), at, ChildOf(ent)));
        };
        // the element's local sim frame: x -> bevy -z, y -> bevy -x
        let lift = Transform::from_xyz(0.0, thick / 2.0, 0.0);
        match shape {
            Shape::Rect { hx, hy } => add(
                Cuboid::new(2.0 * hy as f32 * m, thick, 2.0 * hx as f32 * m).into(),
                lift,
            ),
            Shape::Circle { r } => add(Cylinder::new(r as f32 * m, thick).into(), lift),
            Shape::Triangle { r } => add(
                Cylinder::new(r as f32 * m, thick)
                    .mesh()
                    .resolution(3)
                    .build(),
                // the prism's first corner is on bevy +x; turn it to sim +x (bevy -z)
                lift.with_rotation(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)),
            ),
            Shape::Path { points, half_width } => {
                for w in points.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let len = super::geometry::dist(a, b) as f32 * m;
                    let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                    let yaw = (b[1] - a[1]).atan2(b[0] - a[0]) as f32;
                    let at = Transform::from_xyz(
                        -(mid[1] as f32) * m,
                        thick / 2.0,
                        -(mid[0] as f32) * m,
                    )
                    .with_rotation(Quat::from_rotation_y(yaw));
                    add(
                        Cuboid::new(2.0 * half_width as f32 * m, thick, len + 0.002).into(),
                        at,
                    );
                }
            }
        }
    }
    ent
}

fn strip(
    g: &mut Gizmos<EditorGizmos>,
    course: &Course,
    frame: Frame2,
    pts: &[[f64; 2]],
    color: Color,
) {
    g.linestrip(
        pts.iter().map(|p| bevy_at(course, frame.apply(*p), LIFT)),
        color,
    );
}

fn circle_pts(r: f64) -> Vec<[f64; 2]> {
    Shape::Circle { r }.outline()
}

/// grid, perimeter, outlines, connectors, selection, stations, starts
pub fn draw_gizmos(
    ed: Res<Editor>,
    settings: Res<Settings>,
    windows: Query<&Window, With<PrimaryWindow>>,
    mut g: Gizmos<EditorGizmos>,
) {
    let Some(doc) = &ed.doc else {
        return;
    };
    let c = &doc.course;
    let units = c.meta.units;
    let m = units.length.metres();
    let origin = Frame2::new(0.0, 0.0, 0.0);
    // the area the grid covers: the perimeter or the view, course units
    let (lo, hi) = match &c.field.perimeter {
        Some(p) => (
            [p.center[0] - p.size[0] / 2.0, p.center[1] - p.size[1] / 2.0],
            [p.center[0] + p.size[0] / 2.0, p.center[1] + p.size[1] / 2.0],
        ),
        None => {
            let r = f64::from(ed.cam.height) / m;
            let cx = ed.cam.center[0] / m;
            let cy = ed.cam.center[1] / m;
            ([cx - r, cy - r], [cx + r, cy + r])
        }
    };
    let es = &settings.editor;
    if es.show_grid {
        let mut step = es.grid_m / m;
        // lines at least 8 px apart on screen and at most about 160 each
        // way: skip every other line until they are (still on the grid)
        let mpp = windows.single().map_or(0.0, |w| metres_per_px(&ed, w)) / m;
        while step > 0.0 && ((hi[0] - lo[0]) / step > 160.0 || step < 8.0 * mpp) {
            step *= 2.0;
        }
        if step > 0.0 {
            let minor = Color::srgba(1.0, 1.0, 1.0, 0.10);
            let major = Color::srgba(1.0, 1.0, 1.0, 0.28);
            let major_every = es.major_every.max(1) as i64;
            let first = |v: f64| (v / step).ceil() as i64;
            for i in first(lo[0])..=((hi[0] / step).floor() as i64) {
                let x = i as f64 * step;
                let col = if i == 0 {
                    Color::srgba(0.95, 0.25, 0.2, 0.8)
                } else if i % major_every == 0 {
                    major
                } else {
                    minor
                };
                g.line(
                    bevy_at(c, [x, lo[1]], LIFT * 0.5),
                    bevy_at(c, [x, hi[1]], LIFT * 0.5),
                    col,
                );
            }
            for j in first(lo[1])..=((hi[1] / step).floor() as i64) {
                let y = j as f64 * step;
                let col = if j == 0 {
                    Color::srgba(0.2, 0.85, 0.3, 0.8)
                } else if j % major_every == 0 {
                    major
                } else {
                    minor
                };
                g.line(
                    bevy_at(c, [lo[0], y], LIFT * 0.5),
                    bevy_at(c, [hi[0], y], LIFT * 0.5),
                    col,
                );
            }
        }
    }
    // perimeter, and the net's top in the 3d view
    if let Some(p) = &c.field.perimeter {
        let f = Frame2::new(p.center[0], p.center[1], units.angle_si(p.yaw));
        let rect = Shape::Rect {
            hx: p.size[0] / 2.0,
            hy: p.size[1] / 2.0,
        }
        .outline();
        strip(&mut g, c, f, &rect, Color::srgb(0.95, 0.95, 0.95));
        if ed.view == ViewMode::Orbit
            && let Some(net) = &c.field.net
        {
            let h = net.height * m;
            let col = Color::srgba(0.9, 0.9, 0.9, 0.35);
            g.linestrip(rect.iter().map(|q| bevy_at(c, f.apply(*q), h)), col);
            for q in &rect[..4] {
                g.line(
                    bevy_at(c, f.apply(*q), 0.0),
                    bevy_at(c, f.apply(*q), h),
                    col,
                );
            }
        }
    }
    // element outlines and free track connectors
    for (i, e) in c.elements.iter().enumerate() {
        let sel = ed.sel == Some(Sel::Element(i));
        let frame = model::pose_frame(c, &e.pose);
        let shape = model::element_shape(c, &doc.library, e);
        let col = if sel {
            Color::srgb(1.0, 0.85, 0.1)
        } else {
            element_color(doc, e).with_alpha(0.9)
        };
        strip(&mut g, c, frame, &shape.outline(), col);
        if let Some((start, end)) = model::track_ends(c, &doc.library, e) {
            let r = 0.04 / m;
            for (f, color) in [
                (start, Color::srgb(0.2, 0.9, 0.4)),
                (end, Color::srgb(0.95, 0.5, 0.1)),
            ] {
                strip(&mut g, c, Frame2::new(f.x, f.y, 0.0), &circle_pts(r), color);
            }
        }
        if sel {
            // a second, slightly larger outline reads as a thicker line
            let grow = match &shape {
                Shape::Rect { hx, hy } => Shape::Rect {
                    hx: hx + 0.01 / m,
                    hy: hy + 0.01 / m,
                },
                Shape::Circle { r } => Shape::Circle { r: r + 0.01 / m },
                Shape::Triangle { r } => Shape::Triangle { r: r + 0.015 / m },
                other => other.clone(),
            };
            strip(&mut g, c, frame, &grow.outline(), col);
        }
    }
    // stations: outline in their team's colour, facing arrow
    for (i, s) in c.field.stations.iter().enumerate() {
        let sel = ed.sel == Some(Sel::Station(i));
        let f = Frame2::new(s.center[0], s.center[1], units.angle_si(s.yaw));
        let col = if sel {
            Color::srgb(1.0, 0.85, 0.1)
        } else {
            match (s.kind, s.team.as_deref()) {
                (StationKind::Loading, _) => Color::srgb(0.95, 0.65, 0.1),
                (_, Some(t)) => named_color(t),
                (StationKind::Observer, None) => Color::srgb(0.6, 0.6, 0.6),
                (StationKind::Pilot, None) => Color::srgb(0.35, 0.55, 1.0),
            }
        };
        strip(
            &mut g,
            c,
            f,
            &Shape::Rect {
                hx: s.size[0] / 2.0,
                hy: s.size[1] / 2.0,
            }
            .outline(),
            col,
        );
        let a = bevy_at(c, f.apply([0.0, 0.0]), LIFT);
        let b = bevy_at(c, f.apply([s.size[0] / 2.0 + 0.2 / m, 0.0]), LIFT);
        g.arrow(a, b, col);
        if let Some(eye) = s.eye_height {
            g.line(
                a,
                bevy_at(c, [s.center[0], s.center[1]], eye * m),
                col.with_alpha(0.6),
            );
        }
    }
    // start spots: a ring and the heading
    for (i, s) in c.start.iter().enumerate() {
        let sel = ed.sel == Some(Sel::Start(i));
        let col = if sel {
            Color::srgb(1.0, 0.85, 0.1)
        } else {
            Color::srgb(0.0, 0.8, 0.6)
        };
        let f = model::pose_frame(c, &s.pose);
        strip(&mut g, c, f, &circle_pts(0.08 / m), col);
        g.arrow(
            bevy_at(c, f.apply([0.0, 0.0]), LIFT),
            bevy_at(c, f.apply([0.2 / m, 0.0]), LIFT),
            col,
        );
    }
    // the selection's rotate handle
    if let Some(sel) = ed.sel
        && let (Some(h), Some((p, _))) = (handle_point(doc, sel), ops::pose_of(c, sel))
    {
        let col = Color::srgb(1.0, 0.85, 0.1);
        g.line(bevy_at(c, p, LIFT), bevy_at(c, h, LIFT), col);
        strip(
            &mut g,
            c,
            Frame2::new(h[0], h[1], 0.0),
            &circle_pts(0.05 / m),
            col,
        );
    }
    // where a click would place the armed tool
    if ed.tool != Tool::Select
        && let Some(h) = ed.hover
    {
        let snap = snap_of(&settings.editor, doc, false);
        let q = [
            super::geometry::snap(h[0] / m, snap.grid),
            super::geometry::snap(h[1] / m, snap.grid),
        ];
        strip(
            &mut g,
            c,
            Frame2::new(q[0], q[1], 0.0),
            &circle_pts(0.06 / m),
            Color::srgb(1.0, 1.0, 1.0),
        );
    }
    let _ = origin;
}

pub fn configure_gizmos(mut store: ResMut<GizmoConfigStore>) {
    let (config, _) = store.config_mut::<EditorGizmos>();
    config.line.width = 2.0;
    // on top of the element meshes
    config.depth_bias = -1.0;
}

/// a station's kind by its menu label
pub fn station_kinds() -> [(StationKind, &'static str); 3] {
    [
        (StationKind::Pilot, "Pilot station"),
        (StationKind::Observer, "Observer station"),
        (StationKind::Loading, "Loading station"),
    ]
}
