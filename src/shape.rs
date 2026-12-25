//! One shape kind for everything: a convex core of 1 (circle), 2 (capsule) or 3-8 points, with a skin radius.
use crate::math::*;
pub const MAX: usize = 8;
pub const SLOP: f32 = 0.005;
pub const SPECULATIVE: f32 = 4.0 * SLOP;
#[derive(Clone, Copy, Debug, Default)]
pub struct Shape { pub v: [V2; MAX], pub n: [V2; MAX], pub count: usize, pub r: f32 }
pub struct Mass { pub area: f32, pub center: V2, pub inertia: f32 } // inertia per unit density, about the centre

impl Shape {
    pub fn circle(r: f32) -> Shape { Shape { count: 1, r, ..Default::default() } }
    /// Convex hull of up to 8 points. None when the points have no area.
    pub fn hull(points: &[V2], r: f32) -> Option<Shape> {
        if points.iter().any(|p| !p.ok()) || !r.is_finite() || r < 0.0 { return None; }
        let mut p: Vec<V2> = points.to_vec();
        p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
        p.dedup_by(|a, b| (*a - *b).len() < 1e-4);
        let mut s = Shape { r, ..Default::default() };
        if p.len() == 1 { if r <= 0.0 { return None; } s.v[0] = p[0]; s.count = 1; return Some(s); }
        if p.len() == 2 { if r <= 0.0 { return None; } s.v[0] = p[0]; s.v[1] = p[1]; s.count = 2; s.normals(); return Some(s); }
        let mut h: Vec<V2> = Vec::new();
        for pass in 0..2 {
            let base = h.len();
            let it: Box<dyn Iterator<Item = &V2>> = if pass == 0 { Box::new(p.iter()) } else { Box::new(p.iter().rev()) };
            for &q in it {
                while h.len() >= base + 2 && (h[h.len() - 1] - h[h.len() - 2]).cross(q - h[h.len() - 1]) <= 1e-6 { h.pop(); }
                h.push(q);
            }
            h.pop();
        }
        if h.len() < 3 || h.len() > MAX { return None; }
        for (i, q) in h.iter().enumerate() { s.v[i] = *q; }
        s.count = h.len(); s.normals();
        if s.mass().area < 1e-6 { None } else { Some(s) }
    }
    fn normals(&mut self) { for i in 0..self.count { self.n[i] = (self.v[(i + 1) % self.count] - self.v[i]).right().norm(); } }
    pub fn mass(&self) -> Mass {
        let (r, pi) = (self.r, std::f32::consts::PI);
        if self.count == 1 { return Mass { area: pi * r * r, center: self.v[0], inertia: pi * r * r * r * r * 0.5 }; }
        if self.count == 2 {
            let l = (self.v[1] - self.v[0]).len(); let (box_a, cap_a) = (l * 2.0 * r, pi * r * r); let (h, lc) = (l * 0.5, 4.0 * r / (3.0 * pi));
            let i = box_a * (l * l + 4.0 * r * r) / 12.0 + cap_a * (0.5 * r * r + h * h + 2.0 * h * lc);
            return Mass { area: box_a + cap_a, center: (self.v[0] + self.v[1]) * 0.5, inertia: i };
        }
        // Rounded polygons use the polygon pushed out by the radius.
        let mut p = self.v;
        if r > 0.0 { for i in 0..self.count { let (a, b) = (self.n[(i + self.count - 1) % self.count], self.n[i]); p[i] += (a + b) * (r / (1.0 + a.dot(b))); } }
        let o = p[0]; let (mut area, mut c, mut i) = (0.0, v2(0.0, 0.0), 0.0);
        for k in 1..self.count - 1 {
            let (a, b) = (p[k] - o, p[k + 1] - o); let d = a.cross(b); area += d * 0.5; c += (a + b) * (d / 6.0);
            i += d / 12.0 * (a.dot(a) + a.dot(b) + b.dot(b));
        }
        if area <= 0.0 { return Mass { area: 0.0, center: o, inertia: 0.0 }; }
        let c = c * (1.0 / area);
        Mass { area, center: o + c, inertia: i - area * c.dot(c) }
    }
    pub fn shift(&mut self, d: V2) { for v in &mut self.v[..self.count] { *v += d; } }
    pub fn placed(&self, x: V2, q: Rot) -> Shape { let mut s = *self; for i in 0..self.count { s.v[i] = q.mul(self.v[i]) + x; s.n[i] = q.mul(self.n[i]); } s }
    /// Smallest and largest distance from the centre to the skin.
    pub fn extents(&self) -> (f32, f32) {
        let far = self.v[..self.count].iter().fold(0f32, |m, v| m.max(v.len())) + self.r;
        let near = if self.count < 3 { self.r } else { (0..self.count).fold(f32::MAX, |m, i| m.min(self.n[i].dot(self.v[i]))) + self.r };
        (near.max(1e-3), far)
    }
    pub fn aabb(&self) -> (V2, V2) {
        let (mut a, mut b) = (self.v[0], self.v[0]);
        for v in &self.v[1..self.count] { a = v2(a.x.min(v.x), a.y.min(v.y)); b = v2(b.x.max(v.x), b.y.max(v.y)); }
        (a - v2(self.r, self.r), b + v2(self.r, self.r))
    }
    pub fn contains(&self, p: V2) -> bool {
        match self.count {
            1 => (p - self.v[0]).len() <= self.r,
            2 => (p - on_segment(self.v[0], self.v[1], p).0).len() <= self.r,
            _ => (0..self.count).all(|i| self.n[i].dot(p - self.v[i]) <= self.r),
        }
    }
    /// Where the segment p -> p+d enters the shape grown by `pad`. None when it starts inside or misses.
    pub fn cast(&self, p: V2, d: V2, pad: f32) -> Option<(f32, V2)> {
        let r = self.r + pad;
        let circle = |c: V2| -> Option<(f32, V2)> {
            let m = p - c; let (a, b, k) = (d.dot(d), m.dot(d), m.dot(m) - r * r);
            if k < 0.0 || b >= 0.0 || a < 1e-12 { return None; }
            let disc = b * b - a * k; if disc < 0.0 { return None; }
            let t = (-b - disc.sqrt()) / a; if (0.0..=1.0).contains(&t) { Some((t, (m + d * t).norm())) } else { None }
        };
        let planes = |it: &[(V2, f32)]| -> Option<(f32, V2)> {
            let (mut lo, mut hi, mut n) = (-1.0f32, 1.0f32, v2(0.0, 0.0));
            for &(m, off) in it {
                let (num, den) = (off - m.dot(p), m.dot(d));
                if den.abs() < 1e-9 { if num < 0.0 { return None; } } else if den < 0.0 { if num / den > lo { lo = num / den; n = m; } } else { hi = hi.min(num / den); }
                if lo > hi { return None; }
            }
            if lo >= 0.0 { Some((lo, n)) } else { None }
        };
        match self.count {
            1 => circle(self.v[0]),
            2 => {
                if (p - on_segment(self.v[0], self.v[1], p).0).len() < r { return None; }
                let ax = (self.v[1] - self.v[0]).norm();
                let slab = planes(&[(self.n[0], self.n[0].dot(self.v[0]) + r), (self.n[1], self.n[1].dot(self.v[0]) + r), (ax, ax.dot(self.v[1])), (-ax, -ax.dot(self.v[0]))]);
                [slab, circle(self.v[0]), circle(self.v[1])].into_iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0))
            }
            c => { let mut pl = [(v2(0.0, 0.0), 0.0); MAX]; for i in 0..c { pl[i] = (self.n[i], self.n[i].dot(self.v[i]) + r); } planes(&pl[..c]) }
        }
    }
}
fn on_segment(a: V2, b: V2, p: V2) -> (V2, f32) { let e = b - a; let t = ((p - a).dot(e) / e.dot(e).max(1e-12)).clamp(0.0, 1.0); (a + e * t, t) }

#[derive(Clone, Copy, Default, Debug)]
pub struct Hit { pub p: V2, pub sep: f32, pub id: u32 }
#[derive(Clone, Copy, Default, Debug)]
pub struct Manifold { pub n: V2, pub pts: [Hit; 2], pub count: usize }
impl Manifold { fn one(n: V2, p: V2, sep: f32, id: u32) -> Manifold { let mut m = Manifold { n, count: 1, ..Default::default() }; m.pts[0] = Hit { p, sep, id }; m } }

/// Contact points between two placed shapes. The normal points from a to b.
pub fn collide(a: &Shape, b: &Shape) -> Manifold {
    let none = Manifold::default();
    if a.count == 1 && b.count == 1 {
        let d = b.v[0] - a.v[0]; let l = d.len(); let sep = l - a.r - b.r;
        if sep > SPECULATIVE { return none; }
        let n = if l > 1e-6 { d * (1.0 / l) } else { v2(0.0, 1.0) };
        return Manifold::one(n, a.v[0] + n * (a.r + sep * 0.5), sep, 0);
    }
    if b.count == 1 { return round(a, b); }
    if a.count == 1 { let mut m = round(b, a); m.n = -m.n; return m; }
    faces(a, b)
}
fn round(a: &Shape, b: &Shape) -> Manifold {
    let (c, r) = (b.v[0], a.r + b.r); let (mut best, mut i) = (f32::MIN, 0);
    for k in 0..a.count { let s = a.n[k].dot(c - a.v[k]); if s > best { best = s; i = k; } }
    if best > r + SPECULATIVE { return Manifold::default(); }
    let (q, t) = on_segment(a.v[i], a.v[(i + 1) % a.count], c); let d = c - q; let l = d.len();
    let outside = best > 1e-6 || (a.count == 2 && (t <= 0.0 || t >= 1.0));
    let (n, dist) = if outside && l > 1e-6 { (d * (1.0 / l), l) } else { (a.n[i], best) };
    if dist - r > SPECULATIVE { return Manifold::default(); }
    Manifold::one(n, (q + n * a.r + c - n * b.r) * 0.5, dist - r, 0)
}
fn deepest(a: &Shape, b: &Shape) -> (f32, usize) {
    let (mut best, mut edge) = (f32::MIN, 0);
    for i in 0..a.count { let s = (0..b.count).fold(f32::MAX, |m, j| m.min(a.n[i].dot(b.v[j] - a.v[i]))); if s > best { best = s; edge = i; } }
    (best, edge)
}
fn faces(a: &Shape, b: &Shape) -> Manifold {
    let r = a.r + b.r; let (sa, ea) = deepest(a, b); let (sb, eb) = deepest(b, a);
    if sa.max(sb) > r + SPECULATIVE { return Manifold::default(); }
    // Prefer the same reference face from step to step.
    let flip = sb > sa + 0.1 * SLOP; let (p, q, i) = if flip { (b, a, eb) } else { (a, b, ea) };
    let n = p.n[i]; let j = (0..q.count).min_by(|&x, &y| q.n[x].dot(n).total_cmp(&q.n[y].dot(n))).unwrap();
    let (i2, j2) = ((i + 1) % p.count, (j + 1) % q.count); let (a1, a2, b1, b2) = (p.v[i], p.v[i2], q.v[j], q.v[j2]);
    let id = |x: usize, y: usize| ((flip as u32) << 16) | ((x as u32) << 8) | y as u32;
    if sa.max(sb) > 0.1 * SLOP { // cores apart: two corners may be the closest points
        let mut best = (f32::MAX, a1, b1, false, 0);
        for (k, v) in [(i, a1), (i2, a2)] { let (c, t) = on_segment(b1, b2, v); let l = (c - v).len(); if l < best.0 { best = (l, v, c, t <= 0.0 || t >= 1.0, id(k, if t <= 0.0 { j } else { j2 })); } }
        for (k, v) in [(j, b1), (j2, b2)] { let (c, t) = on_segment(a1, a2, v); let l = (c - v).len(); if l < best.0 - 1e-6 { best = (l, c, v, t <= 0.0 || t >= 1.0, id(if t <= 0.0 { i } else { i2 }, k)); } }
        if best.3 && best.0 > 1e-6 {
            let d = (best.2 - best.1) * (1.0 / best.0); let sep = best.0 - r; if sep > SPECULATIVE { return Manifold::default(); }
            return Manifold::one(if flip { -d } else { d }, (best.1 + d * p.r + best.2 - d * q.r) * 0.5, sep, best.4 | 1 << 20);
        }
    }
    // Clip the incident edge to the reference edge.
    let t = n.left(); let (lo, hi) = (0.0, (a2 - a1).dot(t)); let (u1, u2) = ((b1 - a1).dot(t), (b2 - a1).dot(t));
    let mut m = Manifold { n: if flip { -n } else { n }, ..Default::default() };
    if (u1 - u2).abs() < 1e-9 { return m; }
    let at = |u: f32| { let k = ((u - u1) / (u2 - u1)).clamp(0.0, 1.0); b1 + (b2 - b1) * k };
    if u1.min(u2) > hi || u1.max(u2) < lo { return m; }
    for (u, tag) in [(u1.clamp(lo, hi), 0), (u2.clamp(lo, hi), 1)] {
        let v = at(u); let s = n.dot(v - a1); let sep = s - r; if sep > SPECULATIVE { continue; }
        let mid = v + n * ((p.r - q.r - s) * 0.5);
        m.pts[m.count] = Hit { p: mid, sep, id: id(i, j) | tag << 24 }; m.count += 1;
    }
    m
}
