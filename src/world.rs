//! The world: broad phase, soft-step solver with sub-steps, joints, continuous collision, islands and sleep.
use crate::{math::*, shape::*};
use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};
use std::f32::consts::PI;

#[derive(Default)]
pub struct Fx(u64);
impl Hasher for Fx {
    fn finish(&self) -> u64 { self.0 }
    fn write(&mut self, b: &[u8]) { for &x in b { self.write_u64(x as u64); } }
    fn write_u64(&mut self, x: u64) { let h = (self.0.rotate_left(5) ^ x).wrapping_mul(0x517c_c1b7_2722_0a95); self.0 = h ^ (h >> 29); }
}
type Map<V> = HashMap<u64, V, BuildHasherDefault<Fx>>;
type Set = HashSet<u64, BuildHasherDefault<Fx>>;
#[inline] fn key(a: usize, b: usize) -> u64 { ((a.min(b) as u64) << 32) | a.max(b) as u64 }

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Kind { Static, Kinematic, Dynamic }
pub struct Body {
    pub kind: Kind, pub shape: Shape, pub x: V2, pub q: Rot, pub im: f32, pub ii: f32, pub friction: f32, pub bounce: f32,
    pub near: f32, pub far: f32, pub awake: bool, pub calm: f32, pub gravity: f32, pub damp: f32, pub group: i32, pub bullet: bool, pub sensor: bool,
    pub force: V2, pub torque: f32, pub alive: bool, lo: V2, hi: V2, big: bool,
}
/// The part of a body the solver touches, kept small and tight for the cache. dx and dq are the motion since the step began.
#[derive(Clone, Copy, Default)]
pub struct State { pub v: V2, pub w: f32, dx: V2, dq: Rot }

#[derive(Clone, Copy, Default)]
struct Point { ra: V2, rb: V2, adj: f32, vn0: f32, jn: f32, jt: f32, peak: f32, mn: f32, mt: f32, id: u32 }
#[derive(Clone, Copy)]
struct Contact { a: u32, b: u32, n: V2, friction: f32, bounce: f32, pts: [Point; 2], count: u8, sensor: bool, on: bool }

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum JointKind { Distance, Rope, Hinge, Weld, Wheel, Drag }
#[derive(Clone)]
pub struct Joint {
    pub kind: JointKind, pub a: usize, pub b: usize, pub la: V2, pub lb: V2, pub axis: V2, pub len: f32, pub angle: f32,
    pub hz: f32, pub zeta: f32, pub limit: Option<(f32, f32)>, pub motor: Option<(f32, f32)>, pub break_force: f32, pub collide: bool, pub target: V2, pub alive: bool,
    ra: V2, rb: V2, dc: V2, ang0: f32, imp: V2, spring: f32, turn: f32, drive: f32, low: f32, high: f32,
}
#[derive(Clone, Copy)]
struct Soft { bias: f32, mass: f32, imp: f32 }
impl Soft {
    const RIGID: Soft = Soft { bias: 0.0, mass: 1.0, imp: 0.0 };
    fn new(hz: f32, zeta: f32, h: f32) -> Soft {
        if hz <= 0.0 { return Soft::RIGID; }
        let o = 2.0 * PI * hz; let a1 = 2.0 * zeta + h * o; let a2 = h * o * a1; let a3 = 1.0 / (1.0 + a2);
        Soft { bias: o / a1, mass: a2 * a3, imp: a3 }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Event { pub p: V2, pub speed: f32, pub a: usize, pub b: usize }

#[derive(Default)]
pub struct World {
    pub gravity: V2, pub bodies: Vec<Body>, pub st: Vec<State>, pub joints: Vec<Joint>, pub events: Vec<Event>, pub allow_sleep: bool,
    contacts: Vec<Contact>, old: Map<u32>, free: Vec<usize>, free_joints: Vec<usize>, no_pair: Set,
    pairs: Vec<(u32, u32)>, heads: Vec<u32>, cells: Vec<(i32, i32, u32)>, order: Vec<u32>, parent: Vec<u32>,
}
#[inline] fn push(st: &mut [State], b: &[Body], a: usize, c: usize, ra: V2, rb: V2, p: V2) {
    st[a].v -= p * b[a].im; st[a].w -= b[a].ii * ra.cross(p); st[c].v += p * b[c].im; st[c].w += b[c].ii * rb.cross(p);
}
fn wrap(a: f32) -> f32 { let t = (a + PI).rem_euclid(2.0 * PI) - PI; if t.is_finite() { t } else { 0.0 } }

impl World {
    pub fn new(g: V2) -> World { World { gravity: g, allow_sleep: true, ..Default::default() } }
    /// Adds a body. Density counts only for dynamic ones. The shape is re-centred on its centre of mass.
    pub fn add(&mut self, kind: Kind, mut shape: Shape, x: V2, angle: f32, density: f32, friction: f32, bounce: f32) -> Option<usize> {
        if !x.ok() || !angle.is_finite() || !(density > 0.0 && density.is_finite()) || !(friction >= 0.0) || !(bounce >= 0.0) || shape.count == 0 { return None; }
        let m = shape.mass(); let q = Rot::new(angle); shape.shift(-m.center); let (near, far) = shape.extents();
        let (im, ii) = if kind == Kind::Dynamic { (1.0 / (m.area * density), 1.0 / (m.inertia * density)) } else { (0.0, 0.0) };
        if !im.is_finite() || !ii.is_finite() { return None; }
        let zero = v2(0.0, 0.0);
        let mut b = Body { kind, shape, x: x + q.mul(m.center), q, im, ii, friction, bounce: bounce.min(1.0), near, far, awake: true, calm: 0.0, gravity: 1.0, damp: 0.0, group: 0,
            bullet: false, sensor: false, force: zero, torque: 0.0, alive: true, lo: zero, hi: zero, big: false };
        bounds(&mut b);
        Some(if let Some(i) = self.free.pop() { self.bodies[i] = b; self.st[i] = State::default(); i } else { self.bodies.push(b); self.st.push(State::default()); self.bodies.len() - 1 })
    }
    pub fn has(&self, i: usize) -> bool { self.bodies.get(i).is_some_and(|b| b.alive) }
    pub fn remove(&mut self, i: usize) {
        if !self.has(i) { return; }
        for k in 0..self.contacts.len() { let c = self.contacts[k]; if c.a as usize == i { self.wake(c.b as usize); } else if c.b as usize == i { self.wake(c.a as usize); } }
        self.contacts.retain(|c| c.a as usize != i && c.b as usize != i); self.index_contacts();
        for j in 0..self.joints.len() { if self.joints[j].alive && (self.joints[j].a == i || self.joints[j].b == i) { self.remove_joint(j); } }
        self.bodies[i].alive = false; self.free.push(i);
    }
    fn index_contacts(&mut self) { self.old.clear(); for (i, c) in self.contacts.iter().enumerate() { self.old.insert(key(c.a as usize, c.b as usize), i as u32); } }
    pub fn wake(&mut self, i: usize) { if self.has(i) { self.bodies[i].awake = true; self.bodies[i].calm = 0.0; } }
    pub fn impulse(&mut self, i: usize, p: V2, at: V2) {
        if !self.has(i) || !p.ok() || !at.ok() { return; }
        self.wake(i); let b = &self.bodies[i]; self.st[i].v += p * b.im; self.st[i].w += b.ii * (at - b.x).cross(p);
    }
    pub fn local(&self, i: usize, p: V2) -> V2 { self.bodies[i].q.inv(p - self.bodies[i].x) }
    /// Joins two bodies at world points. For Drag, `a` may be any static body and pb the grabbed point.
    pub fn join(&mut self, kind: JointKind, a: usize, b: usize, pa: V2, pb: V2, axis: V2) -> Option<usize> {
        if a == b || !self.has(a) || !self.has(b) || !pa.ok() || !pb.ok() || !axis.ok() { return None; }
        let zero = v2(0.0, 0.0);
        let j = Joint { kind, a, b, la: self.local(a, pa), lb: self.local(b, pb), axis: self.bodies[a].q.inv(axis.norm()), len: (pb - pa).len().max(SLOP),
            angle: wrap(self.bodies[b].q.angle() - self.bodies[a].q.angle()), hz: 0.0, zeta: 1.0, limit: None, motor: None, break_force: f32::MAX, collide: false, target: pb, alive: true,
            ra: zero, rb: zero, dc: zero, ang0: 0.0, imp: zero, spring: 0.0, turn: 0.0, drive: 0.0, low: 0.0, high: 0.0 };
        self.wake(a); self.wake(b);
        let i = if let Some(i) = self.free_joints.pop() { self.joints[i] = j; i } else { self.joints.push(j); self.joints.len() - 1 };
        self.ban_pairs(); Some(i)
    }
    pub fn ban_pairs(&mut self) { self.no_pair.clear(); for j in &self.joints { if j.alive && !j.collide && j.kind != JointKind::Drag { self.no_pair.insert(key(j.a, j.b)); } } }
    pub fn remove_joint(&mut self, j: usize) {
        if !self.joints.get(j).is_some_and(|x| x.alive) { return; }
        self.joints[j].alive = false; self.free_joints.push(j); let (a, b) = (self.joints[j].a, self.joints[j].b); self.wake(a); self.wake(b); self.ban_pairs();
    }

    // ---- questions and effects
    pub fn at(&self, p: V2) -> Option<usize> {
        (0..self.bodies.len()).rev().find(|&i| { let b = &self.bodies[i]; b.alive && b.kind == Kind::Dynamic && b.shape.contains(b.q.inv(p - b.x)) })
    }
    pub fn ray(&self, p: V2, d: V2, skip: usize) -> Option<(usize, f32, V2)> {
        let mut best: Option<(usize, f32, V2)> = None;
        for (i, b) in self.bodies.iter().enumerate() {
            if !b.alive || b.sensor || i == skip || !crosses(b.lo, b.hi, p, d) { continue; }
            if let Some((t, n)) = b.shape.cast(b.q.inv(p - b.x), b.q.inv(d), 0.0) { if best.map_or(true, |x| t < x.1) { best = Some((i, t, b.q.mul(n))); } }
        }
        best
    }
    pub fn explode(&mut self, p: V2, radius: f32, power: f32) {
        if !p.ok() || !(radius > 0.0) || !power.is_finite() { return; }
        for i in 0..self.bodies.len() {
            let b = &self.bodies[i]; if !b.alive || b.kind != Kind::Dynamic { continue; }
            let d = b.x - p; let l = d.len(); let gap = (l - b.near).max(0.0); if gap >= radius { continue; }
            let n = if l > 1e-4 { d * (1.0 / l) } else { v2(0.0, 1.0) }; let j = power * (1.0 - gap / radius) * b.far.min(radius);
            let off = n.left() * (((i * 7919) % 100) as f32 / 100.0 - 0.5) * b.near; self.impulse(i, n * j, b.x + off);
        }
    }

    // ---- one step
    pub fn step(&mut self, dt: f32, sub: usize) {
        self.events.clear();
        if !(dt > 0.0) || !dt.is_finite() { return; }
        let dt = dt.min(0.1); let sub = sub.clamp(1, 32); let h = dt / sub as f32;
        self.broad(); self.narrow();
        for (b, s) in self.bodies.iter_mut().zip(&mut self.st) { s.dx = v2(0.0, 0.0); s.dq = Rot::default(); if b.kind == Kind::Static { s.v = v2(0.0, 0.0); s.w = 0.0; } }
        self.prepare();
        let hz = (0.25 / h).min(60.0); let soft = [Soft::new(hz, 10.0, h), Soft::new(2.0 * hz, 10.0, h)]; let jsoft = Soft::new(0.125 / h, 2.0, h);
        for _ in 0..sub {
            self.velocities(h); self.warm();
            self.solve_joints(h, jsoft, true); self.solve_contacts(h, soft, true);
            self.positions(h);
            self.solve_joints(h, jsoft, false); self.solve_contacts(h, soft, false);
        }
        self.restitution(); self.finish(); self.islands(dt); self.break_joints(1.0 / h);
    }

    fn broad(&mut self) {
        self.pairs.clear(); let n = self.bodies.len();
        let (mut sum, mut cnt) = (0.0f32, 0.0f32); for b in &self.bodies { if b.alive && b.kind == Kind::Dynamic { sum += b.far; cnt += 1.0; } }
        let size = if cnt > 0.0 { (sum / cnt * 2.4).max(0.05) } else { 1.0 }; let inv = 1.0 / size; let cell = |v: f32| (v * inv).floor().clamp(-1e9, 1e9) as i32;
        self.cells.clear(); let mut big = Vec::new();
        for i in 0..n {
            let b = &mut self.bodies[i]; if !b.alive { continue; }
            let (x0, y0, x1, y1) = (cell(b.lo.x), cell(b.lo.y), cell(b.hi.x), cell(b.hi.y));
            b.big = (x1 as i64 - x0 as i64 + 1) * (y1 as i64 - y0 as i64 + 1) > 24;
            if b.big { big.push(i as u32); continue; }
            for y in y0..=y1 { for x in x0..=x1 { self.cells.push((x, y, i as u32)); } }
        }
        // Counting sort by hashed cell: bodies in one bucket sit next to each other.
        let size = (self.cells.len() * 2).next_power_of_two().max(16); let mask = size as u32 - 1;
        let hash = |x: i32, y: i32| ((x as u32).wrapping_mul(73856093) ^ (y as u32).wrapping_mul(19349663)) & mask;
        self.heads.clear(); self.heads.resize(size + 1, 0);
        for &(x, y, _) in &self.cells { self.heads[hash(x, y) as usize + 1] += 1; }
        for i in 0..size { self.heads[i + 1] += self.heads[i]; }
        self.order.clear(); self.order.resize(self.cells.len(), 0); let mut at = self.heads.clone();
        for (k, &(x, y, _)) in self.cells.iter().enumerate() { let s = &mut at[hash(x, y) as usize]; self.order[*s as usize] = k as u32; *s += 1; }
        for w in 0..size {
            let run = &self.order[self.heads[w] as usize..self.heads[w + 1] as usize];
            for (k, &p) in run.iter().enumerate() {
                let (x, y, i) = self.cells[p as usize];
                for &r in &run[k + 1..] {
                    let (x2, y2, j) = self.cells[r as usize]; if x != x2 || y != y2 { continue; }
                    let (a, b) = (&self.bodies[i as usize], &self.bodies[j as usize]);
                    // A pair is reported only from the cell that holds the lower corner of the shared area.
                    if cell(a.lo.x.max(b.lo.x)) == x && cell(a.lo.y.max(b.lo.y)) == y && pairable(a, b) { self.pairs.push((i.min(j), i.max(j))); }
                }
            }
        }
        for (k, &g) in big.iter().enumerate() {
            let a = &self.bodies[g as usize];
            for i in 0..n as u32 { let b = &self.bodies[i as usize]; if b.alive && !b.big && pairable(a, b) { self.pairs.push((g.min(i), g.max(i))); } }
            for &i in &big[k + 1..] { if pairable(a, &self.bodies[i as usize]) { self.pairs.push((g.min(i), g.max(i))); } }
        }
    }

    fn narrow(&mut self) {
        let before = std::mem::take(&mut self.contacts); let mut now: Vec<Contact> = Vec::with_capacity(before.len() + 64);
        // Two sleeping bodies keep their contact as it is.
        let rests = |b: &Body| b.kind != Kind::Dynamic || !b.awake;
        for c in &before { let (a, b) = (&self.bodies[c.a as usize], &self.bodies[c.b as usize]); if rests(a) && rests(b) && !self.no_pair.contains(&key(c.a as usize, c.b as usize)) { now.push(*c); } }
        for k in 0..self.pairs.len() {
            let (i, j) = self.pairs[k]; let (iu, ju) = (i as usize, j as usize); if self.no_pair.contains(&key(iu, ju)) { continue; }
            let (a, b) = (&self.bodies[iu], &self.bodies[ju]); if rests(a) && rests(b) { continue; }
            // Work around body a, so far-away places lose no precision.
            let o = a.x; let m = collide(&a.shape.placed(v2(0.0, 0.0), a.q), &b.shape.placed(b.x - o, b.q)); if m.count == 0 { continue; }
            let was = self.old.get(&key(iu, ju)).map(|&x| before[x as usize]);
            let mut c = Contact { a: i, b: j, n: m.n, friction: (a.friction * b.friction).sqrt(), bounce: a.bounce.max(b.bounce), pts: [Point::default(); 2], count: m.count as u8, sensor: a.sensor || b.sensor, on: true };
            for (p, hit) in c.pts.iter_mut().zip(&m.pts[..m.count]) {
                p.ra = hit.p; p.rb = hit.p + o - b.x; p.id = hit.id; p.adj = hit.sep - (p.rb - p.ra).dot(m.n);
                if let Some(w) = &was { if let Some(q) = w.pts[..w.count as usize].iter().find(|q| q.id == hit.id) { p.jn = q.jn; p.jt = q.jt; } }
            }
            let both = a.kind == Kind::Dynamic && b.kind == Kind::Dynamic;
            if m.pts[..m.count].iter().any(|p| p.sep < SLOP) {
                if was.is_none() {
                    let (p, q) = (&self.st[iu], &self.st[ju]); let k = c.pts[0]; let vn = (q.v + spin(q.w, k.rb) - p.v - spin(p.w, k.ra)).dot(m.n);
                    if (vn < -0.5 || c.sensor) && self.events.len() < 1024 { self.events.push(Event { p: m.pts[0].p + o, speed: -vn, a: iu, b: ju }); }
                }
                if both && !c.sensor { for x in [iu, ju] { if !self.bodies[x].awake { self.wake(x); } } }
            }
            now.push(c);
        }
        self.contacts = now; self.index_contacts();
    }

    fn prepare(&mut self) {
        for c in &mut self.contacts {
            let (ia, ib) = (c.a as usize, c.b as usize); let (a, b) = (&self.bodies[ia], &self.bodies[ib]); let t = c.n.right();
            c.on = !c.sensor && ((a.kind == Kind::Dynamic && a.awake) || (b.kind == Kind::Dynamic && b.awake)); if !c.on { continue; }
            for p in &mut c.pts[..c.count as usize] {
                let (na, nb, ta, tb) = (p.ra.cross(c.n), p.rb.cross(c.n), p.ra.cross(t), p.rb.cross(t)); let m = a.im + b.im;
                p.mn = 1.0 / (m + a.ii * na * na + b.ii * nb * nb).max(1e-12); p.mt = 1.0 / (m + a.ii * ta * ta + b.ii * tb * tb).max(1e-12); p.peak = 0.0;
                p.vn0 = (self.st[ib].v + spin(self.st[ib].w, p.rb) - self.st[ia].v - spin(self.st[ia].w, p.ra)).dot(c.n);
            }
        }
        for j in &mut self.joints { if j.alive {
            let (a, b) = (&self.bodies[j.a], &self.bodies[j.b]); j.ra = a.q.mul(j.la); j.rb = b.q.mul(j.lb); j.dc = b.x - a.x; j.ang0 = wrap(b.q.angle() - a.q.angle() - j.angle);
            if j.kind == JointKind::Drag { j.dc = b.x - j.target; j.ra = v2(0.0, 0.0); }
        } }
    }
    fn velocities(&mut self, h: f32) {
        let g = self.gravity;
        for (b, s) in self.bodies.iter().zip(&mut self.st) { if b.alive && b.awake && b.kind == Kind::Dynamic {
            let k = 1.0 / (1.0 + h * b.damp); s.v = (s.v + (g * b.gravity + b.force * b.im) * h) * k; s.w = (s.w + b.torque * b.ii * h) * k;
            let l = s.v.len(); if l > 1000.0 { s.v = s.v * (1000.0 / l); } s.w = s.w.clamp(-0.8 / h, 0.8 / h);
        } }
    }
    fn positions(&mut self, h: f32) {
        for (b, s) in self.bodies.iter().zip(&mut self.st) { if b.alive && b.kind != Kind::Static && b.awake { s.dx += s.v * h; s.dq = s.dq.turn(s.w * h); } }
    }
    fn warm(&mut self) {
        let (st, bodies) = (&mut self.st[..], &self.bodies[..]);
        for c in &self.contacts { if c.on { let t = c.n.right(); for p in &c.pts[..c.count as usize] { push(st, bodies, c.a as usize, c.b as usize, p.ra, p.rb, c.n * p.jn + t * p.jt); } } }
        for j in &self.joints { if j.alive && (bodies[j.a].awake && bodies[j.a].im > 0.0 || bodies[j.b].awake) {
            let (ra, rb, d) = arms(j, st); let turn = j.turn + j.drive + j.low - j.high;
            match j.kind {
                JointKind::Distance | JointKind::Rope => push(st, bodies, j.a, j.b, ra, rb, d.norm() * j.imp.x),
                JointKind::Wheel => { let ax = st[j.a].dq.mul(bodies[j.a].q.mul(j.axis)); push(st, bodies, j.a, j.b, d + ra, rb, ax.left() * j.imp.x + ax * (j.spring + j.low - j.high)); twist(st, bodies, j, j.drive); }
                JointKind::Drag => { st[j.b].v += j.imp * bodies[j.b].im; st[j.b].w += bodies[j.b].ii * rb.cross(j.imp); }
                _ => { push(st, bodies, j.a, j.b, ra, rb, j.imp); twist(st, bodies, j, turn); }
            }
        } }
    }
    fn solve_contacts(&mut self, h: f32, soft: [Soft; 2], bias: bool) {
        let (st, bodies, inv_h) = (&mut self.st[..], &self.bodies[..], 1.0 / h);
        for c in &mut self.contacts {
            if !c.on { continue; }
            let (ia, ib) = (c.a as usize, c.b as usize); let (ma, ka, mb, kb) = (bodies[ia].im, bodies[ia].ii, bodies[ib].im, bodies[ib].ii);
            let (mut a, mut b) = (st[ia], st[ib]); let (n, t) = (c.n, c.n.right()); let k = if ma == 0.0 || mb == 0.0 { soft[1] } else { soft[0] };
            for p in &mut c.pts[..c.count as usize] {
                let s = (b.dx - a.dx + b.dq.mul(p.rb) - a.dq.mul(p.ra)).dot(n) + p.adj;
                let vn = (b.v + spin(b.w, p.rb) - a.v - spin(a.w, p.ra)).dot(n);
                // A fast hit is stopped fully: the soft contact would let a few percent of the speed through.
                let (extra, ms, is) = if s > 0.0 { (s * inv_h, 1.0, 0.0) } else if !bias { (0.0, 1.0, 0.0) } else {
                    let e = (k.bias * (s + SLOP).min(0.0)).max(-4.0); if vn * h < -SLOP { (e, 1.0, 0.0) } else { (e, k.mass, k.imp) } };
                let new = (p.jn - p.mn * ms * (vn + extra) - is * p.jn).max(0.0); let d = n * (new - p.jn); p.jn = new; p.peak = p.peak.max(new);
                a.v -= d * ma; a.w -= ka * p.ra.cross(d); b.v += d * mb; b.w += kb * p.rb.cross(d);
            }
            for p in &mut c.pts[..c.count as usize] {
                let vt = (b.v + spin(b.w, p.rb) - a.v - spin(a.w, p.ra)).dot(t); let max = c.friction * p.jn;
                let new = (p.jt - p.mt * vt).clamp(-max, max); let d = t * (new - p.jt); p.jt = new;
                a.v -= d * ma; a.w -= ka * p.ra.cross(d); b.v += d * mb; b.w += kb * p.rb.cross(d);
            }
            st[ia] = a; st[ib] = b;
        }
    }
    fn solve_joints(&mut self, h: f32, rigid: Soft, bias: bool) {
        let (st, bodies, inv_h) = (&mut self.st[..], &self.bodies[..], 1.0 / h); let hard = if bias { rigid } else { Soft::RIGID };
        for j in &mut self.joints {
            if !j.alive || !(bodies[j.a].awake && bodies[j.a].im > 0.0 || bodies[j.b].awake) { continue; }
            let (ma, ka, mb, kb) = (bodies[j.a].im, bodies[j.a].ii, bodies[j.b].im, bodies[j.b].ii); let own = if j.hz > 0.0 { Soft::new(j.hz, j.zeta, h) } else { hard };
            let (ra, rb, d) = arms(j, st); let speed = |st: &[State], ra: V2| st[j.b].v + spin(st[j.b].w, rb) - st[j.a].v - spin(st[j.a].w, ra);
            let iw = ka + kb; let mw = if iw > 0.0 { 1.0 / iw } else { 0.0 }; let angle = j.ang0 + st[j.b].dq.angle() - st[j.a].dq.angle();
            // One-sided stop: gap is what is left before the limit; returns the change of the impulse.
            let stop = |gap: f32, rate: f32, m: f32, acc: &mut f32| { let (e, ms, is) = if gap > 0.0 { (gap * inv_h, 1.0, 0.0) } else { (hard.bias * gap, hard.mass, hard.imp) }; let new = (*acc - m * ms * (rate + e) - is * *acc).max(0.0); let d = new - *acc; *acc = new; d };
            match j.kind {
                JointKind::Distance | JointKind::Rope => {
                    let l = d.len(); if l < 1e-6 { continue; } let u = d * (1.0 / l); let (ca, cb) = (ra.cross(u), rb.cross(u));
                    let m = 1.0 / (ma + mb + ka * ca * ca + kb * cb * cb).max(1e-12); let c = l - j.len; let vn = speed(st, ra).dot(u);
                    let new = if j.kind == JointKind::Rope { let mut pull = -j.imp.x; stop(-c, -vn, m, &mut pull); -pull } else { j.imp.x - m * own.mass * (vn + own.bias * c) - own.imp * j.imp.x };
                    let p = u * (new - j.imp.x); j.imp.x = new; push(st, bodies, j.a, j.b, ra, rb, p);
                }
                JointKind::Drag => {
                    let (m, i) = (1.0 / mb.max(1e-12), &mut st[j.b]); let k = Soft::new(5.0, 1.0, h); let v = i.v + spin(i.w, rb) + d * k.bias;
                    let old = j.imp; let mut p = old - inverse(0.0, 0.0, mb, kb, v2(0.0, 0.0), rb, v) * k.mass - old * k.imp; let cap = j.break_force.min(m * 1000.0) * h;
                    if p.len() > cap { p = p.norm() * cap; } j.imp = p; let q = p - old; i.v += q * mb; i.w += kb * rb.cross(q);
                }
                JointKind::Wheel => {
                    let ax = st[j.a].dq.mul(bodies[j.a].q.mul(j.axis)); let side = ax.left(); let arm = d + ra; let c = d.dot(ax);
                    let m = |u: V2| { let (x, y) = (arm.cross(u), rb.cross(u)); 1.0 / (ma + mb + ka * x * x + kb * y * y).max(1e-12) };
                    if let Some((w, max)) = j.motor { let new = (j.drive - mw * (st[j.b].w - st[j.a].w - w)).clamp(-max * h, max * h); let q = new - j.drive; j.drive = new; twist_raw(st, bodies, j.a, j.b, q); }
                    if j.hz > 0.0 { let q = -m(ax) * own.mass * (speed(st, arm).dot(ax) + own.bias * c) - own.imp * j.spring; j.spring += q; push(st, bodies, j.a, j.b, arm, rb, ax * q); }
                    if let Some((lo, hi)) = j.limit {
                        let q = stop(c - lo, speed(st, arm).dot(ax), m(ax), &mut j.low); push(st, bodies, j.a, j.b, arm, rb, ax * q);
                        let q = stop(hi - c, -speed(st, arm).dot(ax), m(ax), &mut j.high); push(st, bodies, j.a, j.b, arm, rb, ax * -q);
                    }
                    let q = -m(side) * hard.mass * (speed(st, arm).dot(side) + hard.bias * d.dot(side)) - hard.imp * j.imp.x; j.imp.x += q; push(st, bodies, j.a, j.b, arm, rb, side * q);
                }
                JointKind::Hinge | JointKind::Weld => {
                    let rate = st[j.b].w - st[j.a].w;
                    if j.kind == JointKind::Weld || j.hz > 0.0 { let q = -mw * own.mass * (rate + own.bias * angle) - own.imp * j.turn; j.turn += q; twist_raw(st, bodies, j.a, j.b, q); }
                    if let Some((w, max)) = j.motor { let new = (j.drive - mw * (st[j.b].w - st[j.a].w - w)).clamp(-max * h, max * h); let q = new - j.drive; j.drive = new; twist_raw(st, bodies, j.a, j.b, q); }
                    if let Some((lo, hi)) = j.limit {
                        let q = stop(angle - lo, st[j.b].w - st[j.a].w, mw, &mut j.low); twist_raw(st, bodies, j.a, j.b, q);
                        let q = stop(hi - angle, st[j.a].w - st[j.b].w, mw, &mut j.high); twist_raw(st, bodies, j.a, j.b, -q);
                    }
                    let q = -(inverse(ma, ka, mb, kb, ra, rb, speed(st, ra) + d * hard.bias) * hard.mass) - j.imp * hard.imp; j.imp += q; push(st, bodies, j.a, j.b, ra, rb, q);
                }
            }
        }
    }
    fn restitution(&mut self) {
        for c in &mut self.contacts { if c.on && c.bounce > 0.0 { for k in 0..c.count as usize {
            let p = &mut c.pts[k]; if p.vn0 > -1.0 || p.peak == 0.0 { continue; }
            let (a, b) = (c.a as usize, c.b as usize); let vn = (self.st[b].v + spin(self.st[b].w, p.rb) - self.st[a].v - spin(self.st[a].w, p.ra)).dot(c.n);
            let new = (p.jn - p.mn * (vn + c.bounce * p.vn0)).max(0.0); let d = c.n * (new - p.jn); p.jn = new; push(&mut self.st, &self.bodies, a, b, p.ra, p.rb, d);
        } } }
    }
    /// Writes the new places back. A body that moved far in one step is swept, so it cannot pass through thin things.
    fn finish(&mut self) {
        let solid: Vec<usize> = (0..self.bodies.len()).filter(|&i| self.bodies[i].alive && self.bodies[i].kind == Kind::Static && !self.bodies[i].sensor).collect();
        for i in 0..self.bodies.len() {
            let s = self.st[i]; let b = &self.bodies[i]; if !b.alive || b.kind == Kind::Static || !b.awake { continue; }
            let mut dx = s.dx;
            if b.kind == Kind::Dynamic && !b.sensor && dx.len() > 0.5 * b.near {
                let (x, pad, group, bullet) = (b.x, 0.5 * b.near, b.group, b.bullet); let mut t = 1.0f32;
                let mut look = |k: usize| {
                    let o = &self.bodies[k]; if k == i || !o.alive || o.sensor || (group < 0 && group == o.group) || self.no_pair.contains(&key(i, k)) { return; }
                    let g = v2(pad, pad); if !crosses(o.lo - g, o.hi + g, x, dx) { return; }
                    let (p, d) = (o.q.inv(x - o.x), o.q.inv(dx));
                    if let Some((f, _)) = o.shape.cast(p, d, pad) { t = t.min(f); }
                    // Already closer than the pad: never let the centre itself cross the surface.
                    else if let Some((f, _)) = o.shape.cast(p, d, 0.0) { t = t.min(f * 0.5); }
                };
                if bullet { (0..self.bodies.len()).for_each(&mut look); } else { solid.iter().copied().for_each(&mut look); }
                dx = dx * t;
            }
            let b = &mut self.bodies[i]; let x = b.x + dx;
            if x.ok() && s.dq.c.is_finite() && s.v.ok() && s.w.is_finite() { b.x = x; b.q = b.q.then(s.dq).turn(0.0); } else { self.st[i] = State::default(); }
            b.force = v2(0.0, 0.0); b.torque = 0.0; bounds(b);
        }
    }
    fn islands(&mut self, dt: f32) {
        let n = self.bodies.len(); self.parent.clear(); self.parent.extend(0..n as u32);
        fn root(p: &mut [u32], mut i: u32) -> u32 { while p[i as usize] != i { p[i as usize] = p[p[i as usize] as usize]; i = p[i as usize]; } i }
        let mut calm = vec![f32::MAX; n];
        for i in 0..n { let (b, s) = (&mut self.bodies[i], &self.st[i]); if b.alive && b.kind == Kind::Dynamic && b.awake { if s.v.len() + s.w.abs() * b.far > 0.05 || !self.allow_sleep { b.calm = 0.0; } else { b.calm += dt; } } }
        let links = self.contacts.iter().filter(|c| !c.sensor).map(|c| (c.a as usize, c.b as usize)).chain(self.joints.iter().filter(|j| j.alive).map(|j| (j.a, j.b)));
        for (a, b) in links {
            match (self.bodies[a].kind, self.bodies[b].kind) {
                (Kind::Dynamic, Kind::Dynamic) => { let (x, y) = (root(&mut self.parent, a as u32), root(&mut self.parent, b as u32)); self.parent[x.max(y) as usize] = x.min(y); }
                (Kind::Kinematic, Kind::Dynamic) if self.st[a].v.len() + self.st[a].w.abs() > 1e-4 => { self.bodies[b].calm = 0.0; self.bodies[b].awake = true; }
                (Kind::Dynamic, Kind::Kinematic) if self.st[b].v.len() + self.st[b].w.abs() > 1e-4 => { self.bodies[a].calm = 0.0; self.bodies[a].awake = true; }
                _ => {}
            }
        }
        for j in &self.joints { if j.alive && j.kind == JointKind::Drag { self.bodies[j.b].calm = 0.0; } }
        for i in 0..n { let b = &self.bodies[i]; if b.alive && b.kind == Kind::Dynamic { let r = root(&mut self.parent, i as u32) as usize; calm[r] = calm[r].min(b.calm); } }
        for i in 0..n { if !self.bodies[i].alive || self.bodies[i].kind != Kind::Dynamic { continue; } let r = root(&mut self.parent, i as u32) as usize; self.bodies[i].awake = calm[r] < 0.5; if calm[r] >= 0.5 { self.st[i].v = v2(0.0, 0.0); self.st[i].w = 0.0; } }
    }
    /// Pull is equal along a chain, so only the most overloaded joint of each connected group breaks in one step.
    fn break_joints(&mut self, inv_h: f32) {
        let load = |j: &Joint| if j.alive && j.kind != JointKind::Drag { j.imp.len() * inv_h / j.break_force } else { 0.0 };
        if !self.joints.iter().any(|j| load(j) > 1.0) { return; }
        let mut group: Vec<u32> = (0..self.bodies.len() as u32).collect();
        fn root(p: &[u32], mut i: u32) -> u32 { while p[i as usize] != i { i = p[i as usize]; } i }
        for j in &self.joints { if j.alive && self.bodies[j.a].im > 0.0 && self.bodies[j.b].im > 0.0 { let (x, y) = (root(&group, j.a as u32), root(&group, j.b as u32)); group[x.max(y) as usize] = x.min(y); } }
        let mut worst: Map<(f32, usize)> = Map::default();
        for (i, j) in self.joints.iter().enumerate() { let l = load(j); if l > 1.0 {
            let g = root(&group, if self.bodies[j.a].im > 0.0 { j.a } else { j.b } as u32) as u64; let w = worst.entry(g).or_insert((l, i)); if l > w.0 { *w = (l, i); }
        } }
        let mut out: Vec<usize> = worst.values().map(|w| w.1).collect(); out.sort(); for i in out { self.remove_joint(i); }
    }
    pub fn contact_count(&self) -> usize { self.contacts.len() }
}
fn bounds(b: &mut Body) { let (lo, hi) = b.shape.placed(b.x, b.q).aabb(); let m = v2(SPECULATIVE, SPECULATIVE); b.lo = lo - m; b.hi = hi + m; }
fn pairable(a: &Body, b: &Body) -> bool {
    a.lo.x <= b.hi.x && b.lo.x <= a.hi.x && a.lo.y <= b.hi.y && b.lo.y <= a.hi.y && (a.kind == Kind::Dynamic || b.kind == Kind::Dynamic)
        && !(a.group < 0 && a.group == b.group) && ((a.kind == Kind::Dynamic && a.awake) || (b.kind == Kind::Dynamic && b.awake))
}
/// Does the segment p -> p+d touch the box?
fn crosses(lo: V2, hi: V2, p: V2, d: V2) -> bool {
    let q = p + d; if p.x.min(q.x) > hi.x || p.x.max(q.x) < lo.x || p.y.min(q.y) > hi.y || p.y.max(q.y) < lo.y { return false; }
    let (c, e) = ((lo + hi) * 0.5, (hi - lo) * 0.5); let n = d.left(); n.dot(p - c).abs() <= n.x.abs() * e.x + n.y.abs() * e.y
}
#[inline] fn arms(j: &Joint, st: &[State]) -> (V2, V2, V2) {
    let rb = st[j.b].dq.mul(j.rb); if j.kind == JointKind::Drag { return (v2(0.0, 0.0), rb, j.dc + st[j.b].dx + rb); }
    let ra = st[j.a].dq.mul(j.ra); (ra, rb, j.dc + st[j.b].dx - st[j.a].dx + rb - ra)
}
#[inline] fn twist_raw(st: &mut [State], b: &[Body], a: usize, c: usize, l: f32) { st[a].w -= b[a].ii * l; st[c].w += b[c].ii * l; }
#[inline] fn twist(st: &mut [State], b: &[Body], j: &Joint, l: f32) { twist_raw(st, b, j.a, j.b, l); }
/// Solves the 2x2 point mass matrix.
#[inline] fn inverse(ma: f32, ka: f32, mb: f32, kb: f32, ra: V2, rb: V2, v: V2) -> V2 {
    let (a, b, d) = (ma + mb + ka * ra.y * ra.y + kb * rb.y * rb.y, -ka * ra.x * ra.y - kb * rb.x * rb.y, ma + mb + ka * ra.x * ra.x + kb * rb.x * rb.x);
    let det = a * d - b * b; if det.abs() < 1e-20 { return v2(0.0, 0.0); } let k = 1.0 / det; v2(k * (d * v.x - b * v.y), k * (a * v.y - b * v.x))
}
