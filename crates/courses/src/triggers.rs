//! scoring triggers: the shapes the scoring engine tests the drone against.
//! types owned by S (scoring); the element library (C) makes them from each
//! element's geometry. world frame, SI

use sim_core::Vec3;

/// an opening's shape in the plane of a gate, in the gate's own frame:
/// x across (left positive), y up, origin at `Gate::center`
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Aperture {
    Circle {
        radius: f64,
    },
    Rect {
        half_width: f64,
        half_height: f64,
    },
    /// half an ellipse standing on its flat side: `half_width` at the base,
    /// `height` at the top (arch gates; the centre is on the floor)
    Arch {
        half_width: f64,
        height: f64,
    },
    /// part of a ring between two clock angles, measured from 12 o'clock
    /// toward 3 o'clock, rad (the 10 to 2 o'clock band over a keyhole)
    Sector {
        inner: f64,
        outer: f64,
        from: f64,
        to: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LandingSurface {
    Pad,
    Bullseye,
    CubeTop,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Area {
    Disc {
        center: Vec3,
        radius: f64,
    },
    /// half sizes along its own x and y, turned yaw rad
    Rect {
        center: Vec3,
        half: [f64; 2],
        yaw: f64,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub enum TriggerKind {
    /// a flat opening passed in one direction. `normal` is the pass
    /// direction, `up` the aperture's up (y). passed once the drone crossed
    /// the plane inside the aperture and no part of it remains in the plane
    Gate {
        center: Vec3,
        normal: Vec3,
        up: Vec3,
        aperture: Aperture,
    },
    /// a box the drone flies through: in by one face, out by another
    Volume { center: Vec3, half: Vec3, yaw: f64 },
    /// where a landing counts: an area at height `z`
    Landing {
        area: Area,
        z: f64,
        surface: LandingSurface,
    },
    /// a box for holds and bounds (drills, out of bounds)
    Zone { center: Vec3, half: Vec3, yaw: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Trigger {
    /// "<element id>.<name>", e.g. "arch_red.under", "spiral.mini_1"
    pub id: String,
    /// the element's id in the course
    pub element: String,
    pub kind: TriggerKind,
}
