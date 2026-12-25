use guc_physics::{math::*, shape::*, world::*};
fn rect(w: f32, h: f32) -> Shape { Shape::hull(&[v2(-w, -h), v2(w, -h), v2(w, h), v2(-w, h)], 0.0).unwrap() }
fn ground() -> World { let mut w = World::new(v2(0.0, -10.0)); w.add(Kind::Static, rect(100.0, 1.0), v2(0.0, -1.0), 0.0, 1.0, 0.6, 0.0).unwrap(); w }
fn put(w: &mut World, s: Shape, x: f32, y: f32) -> usize { w.add(Kind::Dynamic, s, v2(x, y), 0.0, 1.0, 0.6, 0.0).unwrap() }
fn run(w: &mut World, sec: f32) { for _ in 0..(sec * 60.0) as usize { w.step(1.0 / 60.0, 4); } }

#[test] fn free_fall_matches_the_formula() { let mut w = World::new(v2(0.0, -10.0)); let b = put(&mut w, Shape::circle(0.5), 0.0, 100.0); run(&mut w, 2.0); assert!((w.bodies[b].x.y - 80.0).abs() < 0.1, "{}", w.bodies[b].x.y); }
#[test] fn mass_of_known_shapes() {
    let m = rect(1.0, 0.5).mass(); assert!((m.area - 2.0).abs() < 1e-4 && (m.inertia - 2.0 * (4.0 + 1.0) / 12.0).abs() < 1e-4);
    let c = Shape::hull(&[v2(0.0, 0.0), v2(1e-3, 0.0)], 1.0).unwrap().mass(); let k = Shape::circle(1.0).mass(); assert!((c.inertia - k.inertia).abs() < 0.01, "a very short capsule is a circle");
}
#[test] fn a_tower_of_twenty_boxes_stands_and_sleeps() {
    let mut w = ground(); let ids: Vec<_> = (0..20).map(|i| put(&mut w, rect(0.5, 0.5), 0.0, 0.5 + i as f32 * 1.0)).collect(); run(&mut w, 10.0);
    for (i, &b) in ids.iter().enumerate() { let p = w.bodies[b].x; assert!(p.x.abs() < 0.05 && (p.y - 0.5 - i as f32).abs() < 0.15, "{i} {p:?}"); assert!(!w.bodies[b].awake); }
}
#[test] fn a_pyramid_holds() { let mut w = ground(); let n = 20; let mut top = 0; for r in 0..n { for c in 0..n - r { top = put(&mut w, rect(0.5, 0.5), c as f32 * 1.05 - (n - r) as f32 * 0.525, 0.5 + r as f32); } } run(&mut w, 8.0); assert!((w.bodies[top].x.y - 19.5).abs() < 0.3, "{:?}", w.bodies[top].x); }
#[test] fn friction_holds_below_the_slope_limit_and_slips_above() {
    for (deg, stays) in [(20.0f32, true), (40.0, false)] {
        let a = deg.to_radians(); let mut w = World::new(v2(0.0, -10.0)); w.add(Kind::Static, rect(50.0, 0.5), v2(0.0, 0.0), a, 1.0, 0.6, 0.0); let n = v2(-a.sin(), a.cos());
        let b = w.add(Kind::Dynamic, rect(0.5, 0.25), n * 0.75, a, 1.0, 0.6, 0.0).unwrap(); run(&mut w, 2.0); let moved = (w.bodies[b].x - n * 0.75).len(); assert_eq!(moved < 0.05, stays, "{deg} moved {moved}");
    }
}
#[test] fn bounce_height_follows_restitution() {
    let mut w = ground(); let b = w.add(Kind::Dynamic, Shape::circle(0.5), v2(0.0, 5.5), 0.0, 1.0, 0.0, 0.8).unwrap(); let (mut hit, mut top) = (false, 0.0f32);
    for _ in 0..180 { w.step(1.0 / 60.0, 4); if w.st[b].v.y > 1.0 { hit = true; } if hit { top = top.max(w.bodies[b].x.y - 0.5); if w.st[b].v.y < 0.0 { break; } } } assert!((top - 3.2).abs() < 0.4, "{top}");
}
#[test] fn momentum_and_energy_in_a_perfect_crash() {
    let mut w = World::new(v2(0.0, 0.0)); let a = w.add(Kind::Dynamic, Shape::circle(0.5), v2(-3.0, 0.0), 0.0, 1.0, 0.0, 1.0).unwrap(); let b = w.add(Kind::Dynamic, Shape::circle(0.5), v2(0.0, 0.0), 0.0, 1.0, 0.0, 1.0).unwrap();
    w.st[a].v = v2(5.0, 0.0); run(&mut w, 2.0); assert!(w.st[a].v.x.abs() < 0.05 && (w.st[b].v.x - 5.0).abs() < 0.05, "{:?} {:?}", w.st[a].v, w.st[b].v);
}
#[test] fn nothing_passes_a_thin_wall() {
    for speed in [50.0, 200.0, 900.0] { for s in [Shape::circle(0.1), rect(0.1, 0.1), rect(0.4, 0.05)] {
        let mut w = World::new(v2(0.0, 0.0)); w.add(Kind::Static, rect(0.02, 20.0), v2(10.0, 0.0), 0.0, 1.0, 0.5, 0.0); let b = put(&mut w, s, 0.0, 0.0); w.st[b].v = v2(speed, 3.0); run(&mut w, 1.0); assert!(w.bodies[b].x.x < 10.0, "{speed} {:?}", w.bodies[b].x);
    } }
    let mut w = World::new(v2(0.0, 0.0)); let wall = put(&mut w, rect(0.05, 2.0), 10.0, 0.0); let b = put(&mut w, Shape::circle(0.1), 0.0, 0.0); w.bodies[b].bullet = true; w.st[b].v = v2(400.0, 0.0); run(&mut w, 0.5); assert!(w.st[wall].v.x > 0.5, "a bullet hits a moving thin wall");
}
#[test] fn hinge_chain_keeps_its_length() {
    let mut w = World::new(v2(0.0, -10.0)); let mut prev = w.add(Kind::Static, rect(0.1, 0.1), v2(0.0, 0.0), 0.0, 1.0, 0.5, 0.0).unwrap(); let mut ids = vec![];
    for i in 0..30 { let b = put(&mut w, rect(0.25, 0.08), 0.25 + i as f32 * 0.5, 0.0); let p = v2(i as f32 * 0.5, 0.0); ids.push(w.join(JointKind::Hinge, prev, b, p, p, v2(1.0, 0.0)).unwrap()); prev = b; }
    let mut worst = 0.0f32; for _ in 0..600 { w.step(1.0 / 60.0, 4); for &j in &ids { let j = &w.joints[j]; let p = |b: usize, l: V2| w.bodies[b].x + w.bodies[b].q.mul(l); worst = worst.max((p(j.a, j.la) - p(j.b, j.lb)).len()); } } assert!(worst < 0.1, "gap {worst}");
}
#[test] fn motor_limit_rope_weld_and_break() {
    let mut w = World::new(v2(0.0, 0.0)); let a = w.add(Kind::Static, rect(0.1, 0.1), v2(0.0, 0.0), 0.0, 1.0, 0.5, 0.0).unwrap(); let b = put(&mut w, rect(1.0, 0.1), 1.0, 0.0); let o = v2(0.0, 0.0);
    let j = w.join(JointKind::Hinge, a, b, o, o, v2(1.0, 0.0)).unwrap(); w.joints[j].motor = Some((3.0, 100.0)); run(&mut w, 0.3); assert!((w.st[b].w - 3.0).abs() < 0.1); w.joints[j].limit = Some((-1.0, 1.0)); run(&mut w, 2.0); assert!((w.bodies[b].q.angle() - 1.0).abs() < 0.05, "{}", w.bodies[b].q.angle());
    let mut w = World::new(v2(0.0, -10.0)); let a = w.add(Kind::Static, rect(0.1, 0.1), v2(0.0, 0.0), 0.0, 1.0, 0.5, 0.0).unwrap(); let b = put(&mut w, Shape::circle(0.3), 0.0, -1.0);
    let j = w.join(JointKind::Rope, a, b, o, v2(0.0, -1.0), v2(1.0, 0.0)).unwrap(); w.joints[j].len = 3.0; run(&mut w, 3.0); assert!((w.bodies[b].x.y + 3.0).abs() < 0.05, "{:?}", w.bodies[b].x);
    w.joints[j].break_force = 1.0; w.wake(b); run(&mut w, 1.0); assert!(!w.joints[j].alive && w.bodies[b].x.y < -4.0);
    let c = put(&mut w, rect(0.5, 0.1), 10.6, 0.0); let j = w.join(JointKind::Weld, a, c, v2(10.1, 0.0), v2(10.1, 0.0), v2(1.0, 0.0)).unwrap(); run(&mut w, 2.0); assert!(w.joints[j].alive && w.bodies[c].q.angle().abs() < 0.05 && w.bodies[c].x.y.abs() < 0.1);
}
#[test] fn sleepers_wake_when_hit_or_unsupported() {
    let mut w = ground(); let a = put(&mut w, rect(0.5, 0.5), 0.0, 0.5); let b = put(&mut w, rect(0.5, 0.5), 0.0, 1.5); run(&mut w, 3.0); assert!(!w.bodies[a].awake && !w.bodies[b].awake);
    let c = put(&mut w, Shape::circle(0.3), 0.0, 6.0); let mut woke = false; for _ in 0..120 { w.step(1.0 / 60.0, 4); woke |= w.bodies[a].awake; } assert!(woke); w.remove(c); run(&mut w, 3.0); assert!(!w.bodies[b].awake); w.remove(a); run(&mut w, 2.0); assert!((w.bodies[b].x.y - 0.5).abs() < 0.05, "{:?}", w.bodies[b].x);
}
#[test] fn rays_find_the_nearest_shape() { let mut w = World::new(v2(0.0, 0.0)); put(&mut w, Shape::circle(1.0), 10.0, 0.0); let n = put(&mut w, rect(1.0, 1.0), 5.0, 0.0); let (i, t, m) = w.ray(v2(0.0, 0.0), v2(20.0, 0.0), usize::MAX).unwrap(); assert!(i == n && (t - 0.2).abs() < 1e-3 && m.x < -0.99); let cap = Shape::hull(&[v2(-1.0, 0.0), v2(1.0, 0.0)], 0.5).unwrap(); assert!((cap.cast(v2(0.0, 5.0), v2(0.0, -10.0), 0.0).unwrap().0 - 0.45).abs() < 1e-3); }
fn storm(n: usize) -> (World, f32) {
    let mut w = ground(); for x in [-15.0, 15.0] { w.add(Kind::Static, rect(0.5, 60.0), v2(x, 60.0), 0.0, 1.0, 0.5, 0.0); }
    for i in 0..n { let (x, y) = ((i % 25) as f32 * 1.1 - 13.2 + (i / 25 % 3) as f32 * 0.1, 1.0 + (i / 25) as f32 * 1.1); let s = match i % 4 { 0 => Shape::circle(0.4), 1 => rect(0.45, 0.3), 2 => Shape::hull(&[v2(-0.25, 0.0), v2(0.25, 0.0)], 0.2).unwrap(), _ => Shape::hull(&[v2(0.0, 0.5), v2(-0.45, -0.3), v2(0.45, -0.3)], 0.0).unwrap() }; put(&mut w, s, x, y); }
    let mut worst = 0.0f32; for k in 0..420 { w.step(1.0 / 60.0, 4); if k == 200 { w.explode(v2(0.0, 1.0), 8.0, 30.0); } worst = worst.max(w.st.iter().fold(0.0, |m, s| m.max(s.v.len()))); } (w, worst)
}
#[test] fn a_crowd_stays_in_its_box_and_two_runs_are_identical() {
    let (a, v) = storm(1000); let (b, _) = storm(1000); assert!(v < 200.0, "{v}");
    for (x, y) in a.bodies.iter().zip(&b.bodies) { assert!(x.x.ok() && x.x.x.abs() < 15.1 && x.x.y > -1.1, "{:?}", x.x); assert_eq!(x.x.x.to_bits(), y.x.x.to_bits()); assert_eq!(x.x.y.to_bits(), y.x.y.to_bits()); }
}
#[test] fn bad_input_is_refused() { let mut w = ground(); assert!(Shape::hull(&[v2(0.0, 0.0), v2(1.0, 0.0), v2(2.0, 0.0)], 0.0).is_none()); assert!(Shape::hull(&[v2(f32::NAN, 0.0)], 1.0).is_none()); assert!(w.add(Kind::Dynamic, Shape::circle(1.0), v2(f32::NAN, 0.0), 0.0, 1.0, 0.5, 0.0).is_none()); assert!(w.join(JointKind::Hinge, 0, 99, v2(0.0, 0.0), v2(0.0, 0.0), v2(1.0, 0.0)).is_none()); w.remove(99); w.step(f32::NAN, 4); w.step(-1.0, 0); }
#[test] #[ignore] fn bench() { for n in [1000, 3000, 5000] { let mut w = ground(); for x in [-40.0, 40.0] { w.add(Kind::Static, rect(0.5, 100.0), v2(x, 100.0), 0.0, 1.0, 0.5, 0.0); } for i in 0..n { put(&mut w, if i % 2 == 0 { Shape::circle(0.4) } else { rect(0.4, 0.4) }, (i % 80) as f32 * 0.95 - 37.5, 0.6 + (i / 80) as f32); } w.allow_sleep = false; run(&mut w, 2.0); let t = std::time::Instant::now(); run(&mut w, 2.0); println!("{n} bodies, {} contacts: {:.2} ms per step", w.contact_count(), t.elapsed().as_secs_f32() * 1000.0 / 120.0); } }
#[test] fn a_tower_stands_for_thirty_seconds_without_sleep() { let mut w = ground(); w.allow_sleep = false; let mut top = 0; for i in 0..20 { top = put(&mut w, rect(0.5, 0.5), 0.0, 0.5 + i as f32); } run(&mut w, 30.0); let p = w.bodies[top].x; assert!(p.x.abs() < 0.05 && (p.y - 19.5).abs() < 0.2, "{p:?}"); }
#[test] fn an_overloaded_bridge_breaks_in_one_place_not_everywhere() {
    let mut w = World::new(v2(0.0, -10.0)); let l = w.add(Kind::Static, rect(0.5, 0.5), v2(-0.5, 0.0), 0.0, 1.0, 0.5, 0.0).unwrap(); let r = w.add(Kind::Static, rect(0.5, 0.5), v2(18.5, 0.0), 0.0, 1.0, 0.5, 0.0).unwrap(); let mut prev = l; let mut js = vec![];
    for i in 0..18 { let b = put(&mut w, rect(0.5, 0.11), 0.5 + i as f32, 0.0); js.push(w.join(JointKind::Hinge, prev, b, v2(i as f32, 0.0), v2(i as f32, 0.0), v2(1.0, 0.0)).unwrap()); prev = b; }
    js.push(w.join(JointKind::Hinge, prev, r, v2(18.0, 0.0), v2(18.0, 0.0), v2(1.0, 0.0)).unwrap()); for &j in &js { w.joints[j].break_force = 1500.0; }
    run(&mut w, 2.0); assert!(js.iter().all(|&j| w.joints[j].alive), "the empty bridge holds");
    for i in 0..6 { w.add(Kind::Dynamic, Shape::circle(0.9), v2(9.0, 4.0 + i as f32 * 2.0), 0.0, 20.0, 0.6, 0.0); } run(&mut w, 3.0); let left = js.iter().filter(|&&j| w.joints[j].alive).count(); println!("left {left}"); assert!((12..19).contains(&left), "{left}");
}
