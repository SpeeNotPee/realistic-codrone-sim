//! what the app draws for each element: simple parametric parts the app
//! turns into meshes (crates/app/src/course/meshes.rs). world frame, SI.
//! owner C makes them (elements), the app owners only read them

use sim_core::{PieceRef, Quat, Vec3};

/// linear rgba, 0..1
pub type Rgba = [f32; 4];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Material {
    /// printed fabric (arch banners, tunnel, pop-up cubes)
    Fabric,
    /// moulded or corrugated plastic (rings, tracks, switch plates, goals)
    Plastic,
    /// metal poles and stands
    Metal,
    /// foam (pillars)
    Foam,
    /// printed vinyl lying on the floor (mats, landing pads)
    Vinyl,
    /// netting (mostly see-through)
    Net,
    /// wood (blocks)
    Wood,
    /// cloth bean bags
    Cloth,
    /// sim-only markers (zones, start spots), drawn translucent in training view
    Marker,
}

#[derive(Clone, Debug, PartialEq)]
pub enum VisualShape {
    /// box with these half extents
    Cuboid {
        half: Vec3,
    },
    /// cylinder along its own z
    Cylinder {
        radius: f64,
        half_height: f64,
    },
    /// ring in its own x-y plane around z
    Torus {
        major: f64,
        minor: f64,
    },
    /// flat disc in its own x-y plane
    Disc {
        radius: f64,
    },
    /// flat ring in its own x-y plane
    Annulus {
        inner: f64,
        outer: f64,
    },
    Sphere {
        radius: f64,
    },
    /// a flat strip swept along a path (arch banners): `width` across the
    /// path in the path's plane, `thickness` out of it. path in the part's frame
    Band {
        path: Vec<Vec3>,
        width: f64,
        thickness: f64,
    },
    /// a round tube swept along a path (poles, wires, tunnel rims)
    Tube {
        path: Vec<Vec3>,
        radius: f64,
    },
    /// an open u channel swept along a floor path (track pieces)
    Channel {
        path: Vec<Vec3>,
        width: f64,
        depth: f64,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct VisualPart {
    pub shape: VisualShape,
    pub position: Vec3,
    pub attitude: Quat,
    pub color: Rgba,
    pub material: Material,
    /// the element's id in the course
    pub element: String,
    /// Some for parts that move with a game piece: `position` and
    /// `attitude` are the part's pose at the start of a match; the app moves
    /// it rigidly with the piece (`PiecesSnapshot::pose` each frame):
    /// part_now = pose_now * pose_start^-1 * part_start. a piece may have
    /// several parts (a high switch's plate and level plate). numbering: see
    /// `elements::piece_ref`
    pub piece: Option<PieceRef>,
}
