use std::ops::*;
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct V2 { pub x: f32, pub y: f32 }
pub const fn v2(x: f32, y: f32) -> V2 { V2 { x, y } }
impl Add for V2 { type Output = V2; #[inline] fn add(self, o: V2) -> V2 { v2(self.x + o.x, self.y + o.y) } }
impl Sub for V2 { type Output = V2; #[inline] fn sub(self, o: V2) -> V2 { v2(self.x - o.x, self.y - o.y) } }
impl Mul<f32> for V2 { type Output = V2; #[inline] fn mul(self, k: f32) -> V2 { v2(self.x * k, self.y * k) } }
impl Neg for V2 { type Output = V2; #[inline] fn neg(self) -> V2 { v2(-self.x, -self.y) } }
impl AddAssign for V2 { #[inline] fn add_assign(&mut self, o: V2) { self.x += o.x; self.y += o.y; } }
impl SubAssign for V2 { #[inline] fn sub_assign(&mut self, o: V2) { self.x -= o.x; self.y -= o.y; } }
impl V2 {
    #[inline] pub fn dot(self, o: V2) -> f32 { self.x * o.x + self.y * o.y }
    #[inline] pub fn cross(self, o: V2) -> f32 { self.x * o.y - self.y * o.x }
    #[inline] pub fn len(self) -> f32 { self.dot(self).sqrt() }
    #[inline] pub fn right(self) -> V2 { v2(self.y, -self.x) }
    #[inline] pub fn left(self) -> V2 { v2(-self.y, self.x) }
    pub fn norm(self) -> V2 { let l = self.len(); if l > 1e-9 { self * (1.0 / l) } else { v2(0.0, 0.0) } }
    pub fn ok(self) -> bool { self.x.is_finite() && self.y.is_finite() }
}
/// w x r
#[inline] pub fn spin(w: f32, r: V2) -> V2 { v2(-w * r.y, w * r.x) }
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rot { pub c: f32, pub s: f32 }
impl Default for Rot { fn default() -> Rot { Rot { c: 1.0, s: 0.0 } } }
impl Rot {
    pub fn new(a: f32) -> Rot { let (s, c) = a.sin_cos(); Rot { c, s } }
    #[inline] pub fn mul(self, v: V2) -> V2 { v2(self.c * v.x - self.s * v.y, self.s * v.x + self.c * v.y) }
    #[inline] pub fn inv(self, v: V2) -> V2 { v2(self.c * v.x + self.s * v.y, -self.s * v.x + self.c * v.y) }
    #[inline] pub fn then(self, o: Rot) -> Rot { Rot { c: o.c * self.c - o.s * self.s, s: o.s * self.c + o.c * self.s } }
    #[inline] pub fn turn(self, a: f32) -> Rot {
        let c = self.c - a * self.s; let s = self.s + a * self.c; let k = 1.0 / (c * c + s * s).sqrt(); Rot { c: c * k, s: s * k }
    }
    pub fn angle(self) -> f32 { self.s.atan2(self.c) }
}
