//! A ball falls on a floor and bounces: cargo run --release --example ball
use guc_physics::{math::v2, shape::Shape, world::{Kind, World}};

fn main() {
    let mut world = World::new(v2(0.0, -10.0));
    let floor = Shape::hull(&[v2(-50.0, -1.0), v2(50.0, -1.0), v2(50.0, 0.0), v2(-50.0, 0.0)], 0.0).unwrap();
    world.add(Kind::Static, floor, v2(0.0, 0.0), 0.0, 1.0, 0.6, 0.0);
    // shape, place, angle, density, friction, bounce
    let ball = world.add(Kind::Dynamic, Shape::circle(0.5), v2(0.0, 8.0), 0.0, 1.0, 0.6, 0.6).unwrap();
    for frame in 0..180 {
        world.step(1.0 / 60.0, 4);
        if frame % 10 == 0 {
            let y = world.bodies[ball].x.y;
            println!("{:4.2} s  {:5.2} m  {}o", frame as f32 / 60.0, y, " ".repeat((y * 6.0) as usize));
        }
    }
}
