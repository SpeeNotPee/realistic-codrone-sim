//! the scene's solid geometry for the sim's range sensors: the gym walls and
//! bleachers as boxes and, without a course, the scene file's field net as
//! four net panels (partly see through to infrared, `net.ir_hit_probability`
//! in the scene file). built from the same scene numbers the 3D view uses, so
//! sensors and pictures agree. a course brings its own field (courses::world)
//! and the gym moves with it (`room_world`); the course module hands both to
//! the emulator, which merges them (walls added later through the control
//! port still work).

use super::{WALL_THICKNESS, layout::Scene};
use sim_core::world::{NetPanel, WorldBox};
use sim_core::{Vec3, World};

/// the gym's walls and bleachers, moved by `offset` (sim x, y; see
/// `ActiveField::room_offset`)
pub fn room_world(s: &Scene, offset: [f64; 2]) -> World {
    let mut w = World::default();
    let (gx0, gx1) = s.gym_x_range();
    let (gy0, gy1) = s.gym_y_range();
    let [ox, oy] = offset;
    let (gcx, gcy) = ((gx0 + gx1) / 2.0 + ox, (gy0 + gy1) / 2.0 + oy);
    let (h, t) = (s.gym_height, WALL_THICKNESS);
    // the same four walls the view draws (wall + band as one box)
    for (c, size) in [
        ([gx0 + ox - t / 2.0, gcy], [t, s.gym_width + 2.0 * t]),
        ([gx1 + ox + t / 2.0, gcy], [t, s.gym_width + 2.0 * t]),
        ([gcx, gy0 + oy - t / 2.0], [s.gym_length, t]),
        ([gcx, gy1 + oy + t / 2.0], [s.gym_length, t]),
    ] {
        w.add_box(WorldBox::on_floor(
            c[0],
            c[1],
            Vec3::new(size[0], size[1], h),
        ));
    }
    // bleacher rows along the +y wall, as drawn
    let stand_len = s.gym_length * super::BLEACHER_SHARE;
    for row in 0..s.bleacher_rows {
        let r = f64::from(row);
        let depth = s.bleacher_row_depth;
        let top = (r + 1.0) * s.bleacher_row_rise;
        let y = gy1 + oy - (f64::from(s.bleacher_rows) - r - 0.5) * depth;
        w.add_box(WorldBox::on_floor(gcx, y, Vec3::new(stand_len, depth, top)));
    }
    w
}

/// the world the range sensors see in the scene file's free flight field
/// (no course): the gym and the net on the field perimeter
pub fn sim_world(s: &Scene) -> World {
    let mut w = room_world(s, [0.0, 0.0]);
    // the net on the field perimeter, floor to net height
    let (fx0, fx1) = s.field_x_range();
    let (fy0, fy1) = s.field_y_range();
    let corners = [
        Vec3::new(fx0, fy0, 0.0),
        Vec3::new(fx1, fy0, 0.0),
        Vec3::new(fx1, fy1, 0.0),
        Vec3::new(fx0, fy1, 0.0),
    ];
    for i in 0..corners.len() {
        let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
        w.add_net(NetPanel::between(
            a,
            b,
            0.0,
            s.net_height,
            s.net_ir_hit_probability,
        ));
    }
    w
}

#[cfg(test)]
mod tests {
    use super::super::layout::FREE_FLIGHT_TOML;
    use super::*;

    fn scene() -> Scene {
        Scene::from_toml(FREE_FLIGHT_TOML).unwrap()
    }

    #[test]
    fn the_net_surrounds_the_field_and_the_walls_the_gym() {
        let s = scene();
        let w = sim_world(&s);
        assert_eq!(w.nets().len(), 4);
        assert_eq!(w.boxes().len(), 4 + s.bleacher_rows as usize);
        assert!(
            w.walls().is_empty(),
            "endless walls stay the control port's"
        );
        for n in w.nets() {
            assert_eq!(n.hit_probability, s.net_ir_hit_probability);
            assert!((n.height - s.net_height).abs() < 1e-12);
            assert!((n.width - s.field_length).abs() < 1e-9, "{}", n.width);
        }
        // from the start point, the far net is straight ahead and the near
        // one (by the pilot) behind; geometry only, nets count as solid here
        let start = Vec3::new(0.0, 0.0, 0.5);
        let (fx0, fx1) = s.field_x_range();
        let ahead = w.ray(start, Vec3::X).unwrap();
        assert!((ahead - fx1).abs() < 0.01, "{ahead}");
        let behind = w.ray(start, -Vec3::X).unwrap();
        assert!((behind + fx0).abs() < 0.01, "{behind}");
        let (fy0, _) = s.field_y_range();
        let right = w.ray(start, -Vec3::Y).unwrap();
        assert!((right + fy0).abs() < 0.01, "{right}");
    }

    #[test]
    fn the_room_moves_with_its_offset() {
        let s = scene();
        let here = room_world(&s, [0.0, 0.0]);
        let moved = room_world(&s, [2.0, -1.0]);
        assert_eq!(here.boxes().len(), moved.boxes().len());
        assert!(here.nets().is_empty(), "the room has no field net");
        let (gx0, _) = s.gym_x_range();
        let d = moved.ray(Vec3::new(2.0, -1.0, 1.0), -Vec3::X).unwrap();
        assert!((d - (2.0 - (gx0 + 2.0))).abs() < 0.01, "{d}");
    }

    #[test]
    fn outside_the_net_the_gym_wall_is_what_is_seen() {
        let s = scene();
        let w = sim_world(&s);
        let (gx0, _) = s.gym_x_range();
        let (fx0, _) = s.field_x_range();
        // standing between the near net and the wall behind the pilot
        let x = (gx0 + fx0) / 2.0;
        let d = w.ray(Vec3::new(x, 0.0, 1.0), -Vec3::X).unwrap();
        assert!((d - (x - gx0)).abs() < 0.01, "{d}");
    }
}
