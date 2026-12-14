//! a course in the 3d scene: every element's visual parts (`meshes`), the
//! field's perimeter lines, net and stations, the start spots (training
//! view only), game pieces following the sim, and a glow on elements as
//! they're scored (training view). `spawn_course` and `spawn_part` are
//! public: the editor (U2) builds its scenes with them. owner U1

use super::meshes::{self, Look, PrintKind};
use crate::frames;
use crate::scene::env_visuals::TrainingAid;
use crate::scene::{Scene, textures};
use crate::shared::FlightView;
use bevy::ecs::system::SystemParam;
use bevy::light::NotShadowCaster;
use bevy::math::Affine2;
use bevy::prelude::*;
use courses::visual::{Material as PartMaterial, Rgba, VisualShape};
use courses::{LoadedCourse, StationKind, VisualPart};
use sim_core::pieces::Pieces;
use sim_core::{PieceRef, PiecesSnapshot, Quat as SQuat, Vec3 as SVec3};
use std::collections::HashMap;

/// every visual part of a course, in course order
pub fn course_parts(course: &LoadedCourse) -> Vec<VisualPart> {
    courses::elements::course_visuals(course)
}

/// the root of a spawned course; despawning it removes the course
#[derive(Component)]
pub struct CourseRoot;

/// one drawn part and the element it belongs to
#[derive(Component, Debug, Clone, PartialEq)]
pub struct CoursePart {
    pub element: String,
    pub piece: Option<PieceRef>,
}

/// a piece part's pose in its piece's frame (sim), so it follows the piece
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct PieceOffset {
    pub position: SVec3,
    pub attitude: SQuat,
}

/// a part glowing after a score at its element, back to `original` at `until`
#[derive(Component, Debug, Clone)]
pub struct Glow {
    pub until: f64,
    pub original: Handle<StandardMaterial>,
}

/// part materials and textures made so far, shared by every part with the
/// same look
#[derive(Resource, Default)]
pub struct PartMaterials {
    materials: HashMap<LookKey, Handle<StandardMaterial>>,
    textures: HashMap<PrintKind, Handle<Image>>,
    glow: Option<Handle<StandardMaterial>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct LookKey {
    material: u8,
    color: [u32; 4],
    print: bool,
}

fn material_index(m: PartMaterial) -> u8 {
    match m {
        PartMaterial::Fabric => 0,
        PartMaterial::Plastic => 1,
        PartMaterial::Metal => 2,
        PartMaterial::Foam => 3,
        PartMaterial::Vinyl => 4,
        PartMaterial::Net => 5,
        PartMaterial::Wood => 6,
        PartMaterial::Cloth => 7,
        PartMaterial::Marker => 8,
    }
}

/// what spawning parts needs
#[derive(SystemParam)]
pub struct PartAssets<'w> {
    pub meshes: ResMut<'w, Assets<Mesh>>,
    pub materials: ResMut<'w, Assets<StandardMaterial>>,
    pub images: ResMut<'w, Assets<Image>>,
    pub cache: ResMut<'w, PartMaterials>,
}

/// texture repeats across a net part (one repeat is one mesh cell)
const NET_REPEAT: f32 = 24.0;
const PRINT_SIZE: u32 = 512;
const WEAVE_SIZE: u32 = 64;
const WEAVE_REPEAT: f32 = 8.0;
/// emissive glow of a scored element, linear (training view)
const GLOW: LinearRgba = LinearRgba::rgb(0.2, 2.5, 0.6);
const GLOW_S: f64 = 1.5;
/// floor markings (stations, start spots) sit this far up so they don't z-fight
const MARK_LIFT: f64 = 0.002;
const MARK_THICKNESS: f64 = 0.003;
const START_SPOT_RADIUS: f64 = 0.12;
/// station colours as drawn (look only, assumed): team red and blue, grey
/// observers, yellow loading stations, the M3 blue for a station with no team
const RED_TEAM: Rgba = [0.55, 0.06, 0.05, 1.0];
const BLUE_TEAM: Rgba = [0.05, 0.10, 0.50, 1.0];
const NO_TEAM: Rgba = [0.04, 0.05, 0.36, 1.0];
const OBSERVER: Rgba = [0.25, 0.25, 0.27, 1.0];
const LOADING: Rgba = [0.80, 0.55, 0.02, 1.0];
const START_SPOT: Rgba = [0.0, 0.62, 0.45, 1.0];
const PERIMETER_LINE: [f32; 3] = [0.95, 0.95, 0.95];

impl PartAssets<'_> {
    fn texture(&mut self, kind: PrintKind) -> Handle<Image> {
        if let Some(h) = self.cache.textures.get(&kind) {
            return h.clone();
        }
        let t = match kind {
            PrintKind::MatPrint => textures::mat_print(PRINT_SIZE),
            PrintKind::Net => textures::net(32, 0.08, 1.0),
            PrintKind::Weave => textures::weave(WEAVE_SIZE),
        };
        let h = self.images.add(textures::image(&t, true));
        self.cache.textures.insert(kind, h.clone());
        h
    }

    /// the shared material of a look
    pub fn material(
        &mut self,
        material: PartMaterial,
        color: Rgba,
        print: bool,
    ) -> Handle<StandardMaterial> {
        let key = LookKey {
            material: material_index(material),
            color: color.map(f32::to_bits),
            print,
        };
        if let Some(h) = self.cache.materials.get(&key) {
            return h.clone();
        }
        let look = meshes::look(material, color, print);
        let texture = look.texture.map(|k| self.texture(k));
        let m = standard_material(&look, texture);
        let h = self.materials.add(m);
        self.cache.materials.insert(key, h.clone());
        h
    }

    fn glow(&mut self) -> Handle<StandardMaterial> {
        if let Some(h) = &self.cache.glow {
            return h.clone();
        }
        let h = self.materials.add(StandardMaterial {
            base_color: Color::srgb(0.6, 1.0, 0.7),
            emissive: GLOW,
            ..default()
        });
        self.cache.glow = Some(h.clone());
        h
    }
}

/// a bevy material for a look
pub fn standard_material(look: &Look, texture: Option<Handle<Image>>) -> StandardMaterial {
    let c = look.color;
    let repeat = match look.texture {
        Some(PrintKind::Net) => NET_REPEAT,
        Some(PrintKind::Weave) => WEAVE_REPEAT,
        _ => 1.0,
    };
    let mut m = StandardMaterial {
        base_color: Color::linear_rgba(c[0], c[1], c[2], c[3]),
        base_color_texture: texture,
        perceptual_roughness: look.roughness,
        metallic: look.metallic,
        reflectance: look.reflectance,
        alpha_mode: if look.blend {
            AlphaMode::Blend
        } else {
            AlphaMode::Opaque
        },
        unlit: look.unlit,
        double_sided: look.double_sided,
        uv_transform: Affine2::from_scale(Vec2::splat(repeat)),
        ..default()
    };
    if look.double_sided {
        m.cull_mode = None;
    }
    m
}

/// spawn one part under `parent`. `print` puts the programming mat print on
/// a vinyl part. None for a part without geometry (a path of one point)
pub fn spawn_part(
    commands: &mut Commands,
    assets: &mut PartAssets,
    part: &VisualPart,
    print: bool,
    view: FlightView,
    parent: Entity,
) -> Option<Entity> {
    if meshes::geometry(&part.shape).is_empty() {
        return None;
    }
    let mesh = assets.meshes.add(meshes::part_mesh(part));
    Some(spawn_mesh(
        commands,
        assets,
        mesh,
        part,
        meshes::part_transform(part),
        print,
        view,
        parent,
    ))
}

/// spawn a mesh drawn like `part` (its material, element and piece)
#[allow(clippy::too_many_arguments)]
fn spawn_mesh(
    commands: &mut Commands,
    assets: &mut PartAssets,
    mesh: Handle<Mesh>,
    part: &VisualPart,
    transform: Transform,
    print: bool,
    view: FlightView,
    parent: Entity,
) -> Entity {
    let material = assets.material(part.material, part.color, print);
    let look = meshes::look(part.material, part.color, print);
    let mut e = commands.spawn((
        Name::new(format!("part {}", part.element)),
        CoursePart {
            element: part.element.clone(),
            piece: part.piece,
        },
        Mesh3d(mesh),
        MeshMaterial3d(material),
        transform,
        ChildOf(parent),
    ));
    if look.blend || is_flat(&part.shape) {
        // see-through and flat parts don't shade the floor
        e.insert(NotShadowCaster);
    }
    if look.training_only {
        e.insert((
            TrainingAid,
            if view == FlightView::Training {
                Visibility::Inherited
            } else {
                Visibility::Hidden
            },
        ));
    }
    e.id()
}

fn is_flat(shape: &VisualShape) -> bool {
    matches!(
        shape,
        VisualShape::Disc { .. } | VisualShape::Annulus { .. }
    )
}

/// each piece's pose at the start of a match (where its parts are drawn in
/// the course's visuals)
pub fn start_pieces(course: &LoadedCourse) -> PiecesSnapshot {
    Pieces::new(&courses::pieces::piece_setup(course), 0).snapshot()
}

/// a part's pose in its piece's frame, from both start poses. a piece the
/// start snapshot doesn't know: the part is the piece's own pose
pub fn piece_offset(part: &VisualPart, start: Option<(SVec3, SQuat)>) -> PieceOffset {
    match start {
        Some((p, q)) => PieceOffset {
            position: q.rotate_inv(part.position - p),
            attitude: (q.conjugate() * part.attitude).normalized(),
        },
        None => PieceOffset {
            position: SVec3::new(0.0, 0.0, 0.0),
            attitude: SQuat::IDENTITY,
        },
    }
}

/// where a part of a piece is when the piece is at (p, q)
pub fn follow(offset: &PieceOffset, p: SVec3, q: SQuat) -> (SVec3, SQuat) {
    (
        p + q.rotate(offset.position),
        (q * offset.attitude).normalized(),
    )
}

fn yaw_quat(yaw: f64) -> SQuat {
    SQuat::from_axis_angle(SVec3::new(0.0, 0.0, 1.0), yaw)
}

/// a flat box on the floor as a part (stations, start spot bars)
fn floor_box(
    id: &str,
    centre: [f64; 2],
    size: [f64; 2],
    yaw: f64,
    color: Rgba,
    material: PartMaterial,
) -> VisualPart {
    VisualPart {
        shape: VisualShape::Cuboid {
            half: SVec3::new(size[0] / 2.0, size[1] / 2.0, MARK_THICKNESS / 2.0),
        },
        position: SVec3::new(centre[0], centre[1], MARK_LIFT + MARK_THICKNESS / 2.0),
        attitude: yaw_quat(yaw),
        color,
        material,
        element: id.to_string(),
        piece: None,
    }
}

/// the field's own parts: stations and start spots (sim frame)
pub fn field_parts(course: &LoadedCourse) -> Vec<VisualPart> {
    let c = &course.course;
    let u = c.meta.units;
    let len = |v: f64| u.length_si(v);
    let mut parts = Vec::new();
    for st in &c.field.stations {
        let color = match (st.kind, st.team.as_deref()) {
            (StationKind::Loading, _) => LOADING,
            (StationKind::Observer, _) => OBSERVER,
            (StationKind::Pilot, Some("red")) => RED_TEAM,
            (StationKind::Pilot, Some("blue")) => BLUE_TEAM,
            (StationKind::Pilot, _) => NO_TEAM,
        };
        parts.push(floor_box(
            &st.id,
            [len(st.center[0]), len(st.center[1])],
            [len(st.size[0]), len(st.size[1])],
            u.angle_si(st.yaw),
            color,
            PartMaterial::Vinyl,
        ));
    }
    for (i, st) in c.start.iter().enumerate() {
        let (x, y, yaw) = (len(st.pose.x), len(st.pose.y), u.angle_si(st.pose.yaw));
        let id = format!("start_{}", i + 1);
        parts.push(VisualPart {
            shape: VisualShape::Disc {
                radius: START_SPOT_RADIUS,
            },
            position: SVec3::new(x, y, MARK_LIFT * 2.0),
            attitude: SQuat::IDENTITY,
            color: START_SPOT,
            material: PartMaterial::Marker,
            element: id.clone(),
            piece: None,
        });
        // the heading: a bar from the centre to the rim
        let r = START_SPOT_RADIUS;
        parts.push(floor_box(
            &id,
            [x + yaw.cos() * r / 2.0, y + yaw.sin() * r / 2.0],
            [r, r / 5.0],
            yaw,
            START_SPOT,
            PartMaterial::Marker,
        ));
    }
    parts
}

/// spawn a whole course: its elements, stations, start spots, and its
/// perimeter lines and net (the look of the net from the scene file).
/// returns the root (`CourseRoot`); despawn it to remove everything
pub fn spawn_course(
    commands: &mut Commands,
    assets: &mut PartAssets,
    course: &LoadedCourse,
    scene: &Scene,
    view: FlightView,
) -> Entity {
    let root = commands
        .spawn((
            Name::new(format!("course {}", course.course.meta.name)),
            CourseRoot,
            Transform::default(),
            Visibility::default(),
        ))
        .id();
    let kinds: HashMap<&str, &str> = course
        .course
        .elements
        .iter()
        .map(|e| (e.id.as_str(), e.kind.as_str()))
        .collect();
    let start = start_pieces(course);
    // pieces move on their own; the rest of an element is one mesh per look
    // (fewer draw calls), still per element so a highlight finds it
    let mut groups: Vec<(LookKey, String, VisualPart, meshes::Geometry)> = Vec::new();
    for part in course_parts(course) {
        let print = part.material == PartMaterial::Vinyl
            && kinds.get(part.element.as_str()) == Some(&"programming_mat");
        if let Some(piece) = part.piece {
            if let Some(e) = spawn_part(commands, assets, &part, print, view, root) {
                commands
                    .entity(e)
                    .insert(piece_offset(&part, start.pose(piece)));
            }
            continue;
        }
        let key = LookKey {
            material: material_index(part.material),
            color: part.color.map(f32::to_bits),
            print,
        };
        let g = meshes::geometry(&part.shape).placed(part.position, part.attitude);
        match groups
            .iter_mut()
            .find(|(k, el, _, _)| *k == key && *el == part.element)
        {
            Some((_, _, _, merged)) => merged.append(&g),
            None => groups.push((key, part.element.clone(), part, g)),
        }
    }
    for (key, _, part, g) in &groups {
        if g.is_empty() {
            continue;
        }
        let mesh = assets.meshes.add(meshes::to_mesh(g));
        spawn_mesh(
            commands,
            assets,
            mesh,
            part,
            Transform::IDENTITY,
            key.print,
            view,
            root,
        );
    }
    for part in field_parts(course) {
        spawn_part(commands, assets, &part, false, view, root);
    }
    spawn_perimeter(commands, assets, course, scene, root);
    root
}

/// white lines on the perimeter and the net around it, turned with it
fn spawn_perimeter(
    commands: &mut Commands,
    assets: &mut PartAssets,
    course: &LoadedCourse,
    scene: &Scene,
    root: Entity,
) {
    let c = &course.course;
    let Some(p) = &c.field.perimeter else {
        return;
    };
    let u = c.meta.units;
    let (hx, hy) = (u.length_si(p.size[0]) / 2.0, u.length_si(p.size[1]) / 2.0);
    let centre = SVec3::new(u.length_si(p.center[0]), u.length_si(p.center[1]), 0.0);
    let frame = commands
        .spawn((
            Name::new("perimeter"),
            Transform::from_translation(frames::position(centre))
                .with_rotation(frames::rotation(yaw_quat(u.angle_si(p.yaw)))),
            Visibility::default(),
            ChildOf(root),
        ))
        .id();
    let [r, g, b] = PERIMETER_LINE;
    let white = assets.materials.add(StandardMaterial {
        base_color: Color::srgb(r, g, b),
        perceptual_roughness: 0.8,
        ..default()
    });
    let rect = ((-hx, hx), (-hy, hy));
    crate::scene::spawn_perimeter_lines(
        commands,
        &mut assets.meshes,
        white,
        rect,
        scene.perimeter_line_width,
        frame,
    );
    if let Some(net) = &c.field.net {
        crate::scene::spawn_net(
            commands,
            scene,
            &mut assets.meshes,
            &mut assets.materials,
            &mut assets.images,
            rect,
            u.length_si(net.height),
            frame,
        );
    }
}

/// pieces follow the sim every frame
pub fn follow_pieces(
    link: Res<crate::sim_link::SimLink>,
    mut parts: Query<(&CoursePart, &PieceOffset, &mut Transform)>,
) {
    if parts.is_empty() {
        return;
    }
    let Some(snap) = link.pieces() else {
        return;
    };
    for (part, offset, mut t) in &mut parts {
        let Some(piece) = part.piece else { continue };
        if let Some((p, q)) = snap.pose(piece) {
            let (p, q) = follow(offset, p, q);
            t.translation = frames::position(p);
            t.rotation = frames::rotation(q);
        }
    }
}

/// light up `element`'s parts for a moment (a gate as it's passed)
pub fn start_glow(
    commands: &mut Commands,
    assets: &mut PartAssets,
    element: &str,
    now: f64,
    parts: &Query<(
        Entity,
        &CoursePart,
        &MeshMaterial3d<StandardMaterial>,
        Option<&Glow>,
    )>,
) {
    let glow = assets.glow();
    for (e, part, mat, glowing) in parts {
        if part.element != element || part.piece.is_some() {
            continue;
        }
        let original = glowing.map_or(mat.0.clone(), |g| g.original.clone());
        commands.entity(e).insert((
            Glow {
                until: now + GLOW_S,
                original,
            },
            MeshMaterial3d(glow.clone()),
        ));
    }
}

/// glows end
pub fn end_glows(
    mut commands: Commands,
    time: Res<Time>,
    view: Res<FlightView>,
    glows: Query<(Entity, &Glow)>,
) {
    let now = time.elapsed_secs_f64();
    for (e, g) in &glows {
        if now >= g.until || *view == FlightView::Match {
            commands
                .entity(e)
                .insert(MeshMaterial3d(g.original.clone()))
                .remove::<Glow>();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn course(json: &str) -> LoadedCourse {
        LoadedCourse {
            course: serde_json::from_str(json).unwrap(),
            rules: None,
            library: courses::ElementLibrary::parse(
                r#"{"format":1,"units":{"length":"in","angle":"deg"}}"#,
            )
            .unwrap(),
            path: None,
        }
    }

    const ALLIANCE_LIKE: &str = r#"{
        "format": 1,
        "meta": { "name": "t", "kind": "custom", "version": "1", "units": { "length": "in", "angle": "deg" } },
        "field": {
            "perimeter": { "size": [240, 240] },
            "stations": [
                { "id": "pilot_red", "kind": "pilot", "team": "red", "center": [-140, -60], "size": [36, 60] },
                { "id": "loading_1", "kind": "loading", "center": [0, 130], "size": [24, 24], "yaw": 90 }
            ]
        },
        "start": [ { "drone": 1, "pose": { "x": -100, "y": 0, "yaw": 90 } } ]
    }"#;

    #[test]
    fn stations_and_start_spots_are_drawn_on_the_floor() {
        let parts = field_parts(&course(ALLIANCE_LIKE));
        // two stations, a start spot and its heading bar
        assert_eq!(parts.len(), 4);
        let red = parts.iter().find(|p| p.element == "pilot_red").unwrap();
        assert_eq!(red.color, RED_TEAM);
        assert!((red.position.x + 140.0 * 0.0254).abs() < 1e-9);
        assert!(red.position.z > 0.0 && red.position.z < 0.01);
        let loading = parts.iter().find(|p| p.element == "loading_1").unwrap();
        assert_eq!(loading.color, LOADING);
        // the loading station is turned 90 degrees
        let along = loading.attitude.rotate(SVec3::new(1.0, 0.0, 0.0));
        assert!((along.y - 1.0).abs() < 1e-9);
        // the start spot is a training marker; its bar points along the yaw (+y)
        let start: Vec<_> = parts.iter().filter(|p| p.element == "start_1").collect();
        assert_eq!(start.len(), 2);
        assert!(start.iter().all(|p| p.material == PartMaterial::Marker));
        let bar = start
            .iter()
            .find(|p| matches!(p.shape, VisualShape::Cuboid { .. }))
            .unwrap();
        assert!(bar.position.y > 0.0 && (bar.position.x + 100.0 * 0.0254).abs() < 1e-9);
    }

    #[test]
    fn piece_parts_keep_their_place_on_the_piece() {
        // a plate 0.1 m in front of a switch's pivot, tilted with it
        let part = VisualPart {
            shape: VisualShape::Cuboid {
                half: SVec3::new(0.1, 0.05, 0.01),
            },
            position: SVec3::new(1.1, 2.0, 0.3),
            attitude: SQuat::IDENTITY,
            color: [1.0; 4],
            material: PartMaterial::Plastic,
            element: "low_switch_1".into(),
            piece: Some(PieceRef::Switch(0)),
        };
        let pivot = SVec3::new(1.0, 2.0, 0.3);
        let off = piece_offset(&part, Some((pivot, SQuat::IDENTITY)));
        // at rest the part stays where the course drew it
        let (p, q) = follow(&off, pivot, SQuat::IDENTITY);
        assert!((p - part.position).norm() < 1e-12 && (q.w - 1.0).abs() < 1e-12);
        // the switch turns 90 degrees about z: the plate swings round the pivot
        let turned = SQuat::from_axis_angle(SVec3::new(0.0, 0.0, 1.0), std::f64::consts::FRAC_PI_2);
        let (p, _) = follow(&off, pivot, turned);
        assert!((p - SVec3::new(1.0, 2.1, 0.3)).norm() < 1e-9, "{p:?}");
        // a ball the start snapshot doesn't know is the piece itself
        let off = piece_offset(&part, None);
        let (p, _) = follow(&off, SVec3::new(5.0, 0.0, 0.0), SQuat::IDENTITY);
        assert_eq!(p, SVec3::new(5.0, 0.0, 0.0));
    }

    #[test]
    fn materials_get_the_bevy_settings_of_their_look() {
        let net = standard_material(
            &meshes::look(PartMaterial::Net, [0.1, 0.1, 0.1, 1.0], false),
            None,
        );
        assert!(matches!(net.alpha_mode, AlphaMode::Blend) && net.cull_mode.is_none() && net.unlit);
        let foam = standard_material(
            &meshes::look(PartMaterial::Foam, [0.9, 0.5, 0.1, 1.0], false),
            None,
        );
        assert!(matches!(foam.alpha_mode, AlphaMode::Opaque) && foam.cull_mode.is_some());
    }
}
