//! Plain C interface for WebAssembly. Numbers travel through one scratch buffer.
pub mod math; pub mod shape; pub mod world;
use math::*; use shape::*; use std::cell::RefCell; use world::*;
struct Host { w: World, buf: [f32; 64], out: Vec<f32> }
thread_local!(static H: RefCell<Host> = RefCell::new(Host { w: World::new(v2(0.0, -10.0)), buf: [0.0; 64], out: Vec::new() }));
fn with<T>(f: impl FnOnce(&mut Host) -> T) -> T { H.with(|h| f(&mut h.borrow_mut())) }
fn id(i: i32) -> usize { if i < 0 { usize::MAX } else { i as usize } }
fn num(i: Option<usize>) -> i32 { i.map_or(-1, |x| x as i32) }

#[no_mangle] pub extern "C" fn px_buf() -> *mut f32 { with(|h| h.buf.as_mut_ptr()) }
#[no_mangle] pub extern "C" fn px_reset(gx: f32, gy: f32) { with(|h| h.w = World::new(v2(gx, gy))) }
#[no_mangle] pub extern "C" fn px_gravity(x: f32, y: f32) { with(|h| { h.w.gravity = v2(x, y); for i in 0..h.w.bodies.len() { h.w.wake(i); } }) }
#[no_mangle] pub extern "C" fn px_step(dt: f32, sub: u32) { with(|h| h.w.step(dt, sub as usize)) }
/// kind 0 static, 1 kinematic, 2 dynamic. The buffer holds `count` points (x, y).
#[no_mangle] pub extern "C" fn px_body(kind: u32, count: u32, radius: f32, x: f32, y: f32, angle: f32, density: f32, friction: f32, bounce: f32) -> i32 {
    with(|h| { let p: Vec<V2> = (0..(count as usize).min(32)).map(|i| v2(h.buf[i * 2], h.buf[i * 2 + 1])).collect(); let k = match kind { 0 => Kind::Static, 1 => Kind::Kinematic, _ => Kind::Dynamic };
        num(Shape::hull(&p, radius).and_then(|s| h.w.add(k, s, v2(x, y), angle, density, friction, bounce))) })
}
#[no_mangle] pub extern "C" fn px_remove(i: i32) { with(|h| h.w.remove(id(i))) }
/// Writes the centred points to the buffer; returns their count. Slot 60 holds the radius.
#[no_mangle] pub extern "C" fn px_shape(i: i32) -> u32 { with(|h| { let i = id(i); if !h.w.has(i) { return 0; } let s = h.w.bodies[i].shape; for k in 0..s.count { h.buf[k * 2] = s.v[k].x; h.buf[k * 2 + 1] = s.v[k].y; } h.buf[60] = s.r; s.count as u32 }) }
#[no_mangle] pub extern "C" fn px_flags(i: i32, group: i32, bullet: u32, sensor: u32, gravity: f32, damp: f32) { with(|h| { let i = id(i); if h.w.has(i) { let b = &mut h.w.bodies[i]; b.group = group; b.bullet = bullet != 0; b.sensor = sensor != 0; b.gravity = gravity; b.damp = damp.max(0.0); } }) }
#[no_mangle] pub extern "C" fn px_velocity(i: i32, x: f32, y: f32, w: f32) { with(|h| { let i = id(i); if h.w.has(i) && v2(x, y).ok() && w.is_finite() { h.w.wake(i); h.w.st[i].v = v2(x, y); h.w.st[i].w = w; } }) }
#[no_mangle] pub extern "C" fn px_force(i: i32, x: f32, y: f32, t: f32) { with(|h| { let i = id(i); if h.w.has(i) && v2(x, y).ok() && t.is_finite() { h.w.wake(i); h.w.bodies[i].force += v2(x, y); h.w.bodies[i].torque += t; } }) }
#[no_mangle] pub extern "C" fn px_impulse(i: i32, x: f32, y: f32, px: f32, py: f32) { with(|h| h.w.impulse(id(i), v2(x, y), v2(px, py))) }
#[no_mangle] pub extern "C" fn px_explode(x: f32, y: f32, r: f32, p: f32) { with(|h| h.w.explode(v2(x, y), r, p)) }
#[no_mangle] pub extern "C" fn px_at(x: f32, y: f32) -> i32 { with(|h| num(h.w.at(v2(x, y)))) }
/// Returns the body hit; the buffer gets fraction, normal x, normal y.
#[no_mangle] pub extern "C" fn px_ray(x: f32, y: f32, dx: f32, dy: f32, skip: i32) -> i32 { with(|h| match h.w.ray(v2(x, y), v2(dx, dy), id(skip)) { Some((i, t, n)) => { h.buf[0] = t; h.buf[1] = n.x; h.buf[2] = n.y; i as i32 } None => -1 }) }
/// kind: 0 distance, 1 rope, 2 hinge, 3 weld, 4 wheel, 5 drag.
#[no_mangle] pub extern "C" fn px_joint(kind: u32, a: i32, b: i32, ax: f32, ay: f32, bx: f32, by: f32, ux: f32, uy: f32) -> i32 {
    use JointKind::*; let k = [Distance, Rope, Hinge, Weld, Wheel, Drag][kind.min(5) as usize]; with(|h| num(h.w.join(k, id(a), id(b), v2(ax, ay), v2(bx, by), v2(ux, uy))))
}
/// What: 0 spring(hz, damping), 1 limits(low, high), 2 motor(speed, max torque; 0 = off), 3 break force, 4 bodies collide, 5 drag target, 6 length.
#[no_mangle] pub extern "C" fn px_tune(j: i32, what: u32, p: f32, q: f32) { with(|h| {
    let j = id(j); if !h.w.joints.get(j).is_some_and(|x| x.alive) || !p.is_finite() || !q.is_finite() { return; }
    let t = &mut h.w.joints[j]; match what { 0 => { t.hz = p.max(0.0); t.zeta = q.max(0.0); } 1 => t.limit = Some((p.min(q), p.max(q))), 2 => t.motor = if q > 0.0 { Some((p, q)) } else { None }, 3 => t.break_force = p, 4 => t.collide = p != 0.0, 5 => t.target = v2(p, q), 6 => t.len = p.max(SLOP), _ => {} }
    let (a, b) = (t.a, t.b); h.w.wake(a); h.w.wake(b); if what == 4 { h.w.ban_pairs(); }
}) }
#[no_mangle] pub extern "C" fn px_unjoin(j: i32) { with(|h| h.w.remove_joint(id(j))) }
#[no_mangle] pub extern "C" fn px_joined(j: i32) -> u32 { with(|h| h.w.joints.get(id(j)).is_some_and(|x| x.alive) as u32) }
#[no_mangle] pub extern "C" fn px_count() -> u32 { with(|h| h.w.bodies.len() as u32) }
#[no_mangle] pub extern "C" fn px_contacts() -> u32 { with(|h| h.w.contact_count() as u32) }
/// Eight numbers per body: x, y, cos, sin, vx, vy, w, state (0 gone, 1 awake, 2 asleep, 3 static).
#[no_mangle] pub extern "C" fn px_view() -> *const f32 { with(|h| { h.out.clear(); for (b, s) in h.w.bodies.iter().zip(&h.w.st) { h.out.extend([b.x.x, b.x.y, b.q.c, b.q.s, s.v.x, s.v.y, s.w, if !b.alive { 0.0 } else if b.kind == Kind::Static { 3.0 } else if b.awake { 1.0 } else { 2.0 }]); } h.out.as_ptr() }) }
/// Five numbers per new hit: x, y, speed, body a, body b. The buffer slot 0 gets the count.
#[no_mangle] pub extern "C" fn px_events() -> *const f32 { with(|h| { h.out.clear(); h.buf[0] = h.w.events.len() as f32; for e in &h.w.events { h.out.extend([e.p.x, e.p.y, e.speed, e.a as f32, e.b as f32]); } h.out.as_ptr() }) }
