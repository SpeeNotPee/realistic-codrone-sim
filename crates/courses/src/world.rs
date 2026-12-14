//! a course as the sim sees it: every element's solids and floor patches
//! (element id = the element's index in the course), and the perimeter's
//! net as four `NetPanel`s from the floor up to `field.net.height`, seen by
//! the range sensors with `field.net.ir_hit_probability`. no floor-wide
//! colour: the colour sensors read the patches (pads, mats, cards, tracks).
//! owner C

use crate::course::LoadedCourse;
use crate::elements;
use sim_core::world::NetPanel;
use sim_core::{Quat, Vec3, World};

pub fn build_world(course: &LoadedCourse) -> World {
    let mut w = World::default();
    for (i, e) in course.course.elements.iter().enumerate() {
        if let Ok(g) = elements::geometry(course, e, i as u32) {
            for s in g.solids {
                w.add_solid(s);
            }
            for p in g.patches {
                w.add_patch(p);
            }
        }
    }
    for n in perimeter_nets(course) {
        w.add_net(n);
    }
    w
}

/// the perimeter's four net panels (none without a perimeter and a net)
pub fn perimeter_nets(course: &LoadedCourse) -> Vec<NetPanel> {
    let f = &course.course.field;
    let (Some(p), Some(net)) = (&f.perimeter, &f.net) else {
        return Vec::new();
    };
    let u = course.units();
    let [cx, cy] = u.point_si(p.center);
    let [sx, sy] = u.point_si(p.size);
    let q = Quat::from_axis_angle(Vec3::Z, u.angle_si(p.yaw));
    let c = Vec3::new(cx, cy, 0.0);
    let corners = [
        c + q.rotate(Vec3::new(-sx / 2.0, -sy / 2.0, 0.0)),
        c + q.rotate(Vec3::new(sx / 2.0, -sy / 2.0, 0.0)),
        c + q.rotate(Vec3::new(sx / 2.0, sy / 2.0, 0.0)),
        c + q.rotate(Vec3::new(-sx / 2.0, sy / 2.0, 0.0)),
    ];
    let top = u.length_si(net.height);
    (0..4)
        .map(|i| {
            NetPanel::between(
                corners[i],
                corners[(i + 1) % 4],
                0.0,
                top,
                net.ir_hit_probability,
            )
        })
        .collect()
}
