//! Plane geometry for the simulated world: vectors, boxes, discs, rays.

use std::ops::{Add, AddAssign, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct V2 {
    pub x: f64,
    pub y: f64,
}

pub const fn v2(x: f64, y: f64) -> V2 {
    V2 { x, y }
}

impl V2 {
    pub const ZERO: V2 = V2 { x: 0.0, y: 0.0 };

    pub fn from_angle(a: f64) -> V2 {
        V2 { x: a.cos(), y: a.sin() }
    }
    pub fn dot(self, o: V2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    pub fn cross(self, o: V2) -> f64 {
        self.x * o.y - self.y * o.x
    }
    pub fn len(self) -> f64 {
        self.x.hypot(self.y)
    }
    pub fn len2(self) -> f64 {
        self.x * self.x + self.y * self.y
    }
    pub fn norm(self) -> V2 {
        let l = self.len();
        if l > 1e-12 {
            V2 { x: self.x / l, y: self.y / l }
        } else {
            V2 { x: 1.0, y: 0.0 }
        }
    }
    /// Rotated a quarter turn counter-clockwise.
    pub fn perp(self) -> V2 {
        V2 { x: -self.y, y: self.x }
    }
    pub fn rot(self, a: f64) -> V2 {
        let (s, c) = a.sin_cos();
        V2 { x: c * self.x - s * self.y, y: s * self.x + c * self.y }
    }
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    pub fn dist(self, o: V2) -> f64 {
        (self - o).len()
    }
    pub fn lerp(self, o: V2, t: f64) -> V2 {
        self + (o - self) * t
    }
}

impl Add for V2 {
    type Output = V2;
    fn add(self, o: V2) -> V2 {
        V2 { x: self.x + o.x, y: self.y + o.y }
    }
}
impl AddAssign for V2 {
    fn add_assign(&mut self, o: V2) {
        self.x += o.x;
        self.y += o.y;
    }
}
impl Sub for V2 {
    type Output = V2;
    fn sub(self, o: V2) -> V2 {
        V2 { x: self.x - o.x, y: self.y - o.y }
    }
}
impl Mul<f64> for V2 {
    type Output = V2;
    fn mul(self, k: f64) -> V2 {
        V2 { x: self.x * k, y: self.y * k }
    }
}
impl Neg for V2 {
    type Output = V2;
    fn neg(self) -> V2 {
        V2 { x: -self.x, y: -self.y }
    }
}

/// Wraps an angle into (-pi, pi].
pub fn wrap(a: f64) -> f64 {
    let mut a = a % std::f64::consts::TAU;
    if a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    } else if a <= -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

/// A rectangle with any heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Obb {
    pub c: V2,
    /// Half length along its own x axis.
    pub hx: f64,
    /// Half width along its own y axis.
    pub hy: f64,
    pub cos: f64,
    pub sin: f64,
}

impl Obb {
    pub fn new(c: V2, hx: f64, hy: f64, heading: f64) -> Obb {
        let (sin, cos) = heading.sin_cos();
        Obb { c, hx, hy, cos, sin }
    }

    /// A box from `a` to `b` with the given full width.
    pub fn along(a: V2, b: V2, width: f64) -> Obb {
        let d = b - a;
        Obb::new((a + b) * 0.5, d.len() * 0.5, width * 0.5, d.angle())
    }

    pub fn heading(&self) -> f64 {
        self.sin.atan2(self.cos)
    }

    pub fn to_local(&self, p: V2) -> V2 {
        let d = p - self.c;
        V2 { x: self.cos * d.x + self.sin * d.y, y: -self.sin * d.x + self.cos * d.y }
    }

    pub fn dir_to_local(&self, d: V2) -> V2 {
        V2 { x: self.cos * d.x + self.sin * d.y, y: -self.sin * d.x + self.cos * d.y }
    }

    pub fn to_world(&self, p: V2) -> V2 {
        V2 { x: self.c.x + self.cos * p.x - self.sin * p.y, y: self.c.y + self.sin * p.x + self.cos * p.y }
    }

    pub fn corners(&self) -> [V2; 4] {
        [
            self.to_world(v2(self.hx, self.hy)),
            self.to_world(v2(-self.hx, self.hy)),
            self.to_world(v2(-self.hx, -self.hy)),
            self.to_world(v2(self.hx, -self.hy)),
        ]
    }

    pub fn contains(&self, p: V2) -> bool {
        let l = self.to_local(p);
        l.x.abs() <= self.hx && l.y.abs() <= self.hy
    }

    /// Radius of the circle around the centre that contains the box.
    pub fn radius(&self) -> f64 {
        self.hx.hypot(self.hy)
    }

    /// Axis-aligned bounds: (min x, min y, max x, max y).
    pub fn aabb(&self) -> (f64, f64, f64, f64) {
        let ex = (self.cos * self.hx).abs() + (self.sin * self.hy).abs();
        let ey = (self.sin * self.hx).abs() + (self.cos * self.hy).abs();
        (self.c.x - ex, self.c.y - ey, self.c.x + ex, self.c.y + ey)
    }

    /// Distances along the ray `o + t*d` (`d` unit length) where it is inside the box, clipped to t >= 0.
    pub fn ray(&self, o: V2, d: V2) -> Option<(f64, f64)> {
        let lo = self.to_local(o);
        let ld = self.dir_to_local(d);
        let mut t0 = f64::NEG_INFINITY;
        let mut t1 = f64::INFINITY;
        for (p, v, h) in [(lo.x, ld.x, self.hx), (lo.y, ld.y, self.hy)] {
            if v.abs() < 1e-12 {
                if p.abs() > h {
                    return None;
                }
            } else {
                let a = (-h - p) / v;
                let b = (h - p) / v;
                let (a, b) = if a < b { (a, b) } else { (b, a) };
                t0 = t0.max(a);
                t1 = t1.min(b);
                if t0 > t1 {
                    return None;
                }
            }
        }
        if t1 < 0.0 {
            return None;
        }
        Some((t0.max(0.0), t1))
    }

    /// Distance from a point to the box, zero inside.
    pub fn dist(&self, p: V2) -> f64 {
        let l = self.to_local(p);
        let dx = (l.x.abs() - self.hx).max(0.0);
        let dy = (l.y.abs() - self.hy).max(0.0);
        dx.hypot(dy)
    }

    pub fn overlaps_disc(&self, c: V2, r: f64) -> bool {
        self.dist(c) <= r
    }

    /// Separating axis test for two boxes.
    pub fn overlaps(&self, o: &Obb) -> bool {
        if self.c.dist(o.c) > self.radius() + o.radius() {
            return false;
        }
        let axes = [v2(self.cos, self.sin), v2(-self.sin, self.cos), v2(o.cos, o.sin), v2(-o.sin, o.cos)];
        let ca = self.corners();
        let cb = o.corners();
        for ax in axes {
            let (mut a0, mut a1) = (f64::INFINITY, f64::NEG_INFINITY);
            let (mut b0, mut b1) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in ca {
                let s = p.dot(ax);
                a0 = a0.min(s);
                a1 = a1.max(s);
            }
            for p in cb {
                let s = p.dot(ax);
                b0 = b0.min(s);
                b1 = b1.max(s);
            }
            if a1 < b0 || b1 < a0 {
                return false;
            }
        }
        true
    }

    pub fn grown(&self, by: f64) -> Obb {
        Obb { hx: self.hx + by, hy: self.hy + by, ..*self }
    }
}

/// Distances along the ray where it is inside the disc, clipped to t >= 0.
pub fn ray_disc(o: V2, d: V2, c: V2, r: f64) -> Option<(f64, f64)> {
    let oc = o - c;
    let b = oc.dot(d);
    let q = oc.len2() - r * r;
    let disc = b * b - q;
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t1 = -b + s;
    if t1 < 0.0 {
        return None;
    }
    Some(((-b - s).max(0.0), t1))
}

/// A flat shape on the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Box(Obb),
    Disc { c: V2, r: f64 },
}

impl Shape {
    pub fn ray(&self, o: V2, d: V2) -> Option<(f64, f64)> {
        match self {
            Shape::Box(b) => b.ray(o, d),
            Shape::Disc { c, r } => ray_disc(o, d, *c, *r),
        }
    }
    pub fn centre(&self) -> V2 {
        match self {
            Shape::Box(b) => b.c,
            Shape::Disc { c, .. } => *c,
        }
    }
    pub fn radius(&self) -> f64 {
        match self {
            Shape::Box(b) => b.radius(),
            Shape::Disc { r, .. } => *r,
        }
    }
    pub fn aabb(&self) -> (f64, f64, f64, f64) {
        match self {
            Shape::Box(b) => b.aabb(),
            Shape::Disc { c, r } => (c.x - r, c.y - r, c.x + r, c.y + r),
        }
    }
    pub fn dist(&self, p: V2) -> f64 {
        match self {
            Shape::Box(b) => b.dist(p),
            Shape::Disc { c, r } => (p.dist(*c) - r).max(0.0),
        }
    }
    pub fn overlaps_box(&self, o: &Obb) -> bool {
        match self {
            Shape::Box(b) => b.overlaps(o),
            Shape::Disc { c, r } => o.overlaps_disc(*c, *r),
        }
    }
}

/// A shape pulled up into a solid between two heights.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Prism {
    pub shape: Shape,
    pub z0: f64,
    pub z1: f64,
}

impl Prism {
    /// Where a ray that starts at height `oz` and climbs `tz` metres per horizontal metre first
    /// touches this solid. `o`, `d` are the horizontal origin and unit direction. Returns the
    /// horizontal distance.
    pub fn hit(&self, o: V2, d: V2, oz: f64, tz: f64) -> Option<f64> {
        let (s_in, s_out) = self.shape.ray(o, d)?;
        let za = oz + tz * s_in;
        if za >= self.z0 && za <= self.z1 {
            return Some(s_in);
        }
        if za > self.z1 && tz < 0.0 {
            let s = (self.z1 - oz) / tz;
            if s <= s_out {
                return Some(s);
            }
        }
        if za < self.z0 && tz > 0.0 {
            let s = (self.z0 - oz) / tz;
            if s <= s_out {
                return Some(s);
            }
        }
        None
    }

    /// True if the horizontal segment from `a` to `b` at height `z` passes through this solid.
    pub fn blocks(&self, a: V2, b: V2, z: f64) -> bool {
        if z < self.z0 || z > self.z1 {
            return false;
        }
        let d = b - a;
        let l = d.len();
        if l < 1e-9 {
            return false;
        }
        match self.shape.ray(a, d * (1.0 / l)) {
            Some((s_in, _)) => s_in < l,
            None => false,
        }
    }
}

/// Where segment a1-a2 crosses segment b1-b2, as the fraction along a.
pub fn seg_seg(a1: V2, a2: V2, b1: V2, b2: V2) -> Option<f64> {
    let r = a2 - a1;
    let s = b2 - b1;
    let den = r.cross(s);
    if den.abs() < 1e-12 {
        return None;
    }
    let t = (b1 - a1).cross(s) / den;
    let u = (b1 - a1).cross(r) / den;
    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
        Some(t)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ray_hits_rotated_box() {
        let b = Obb::new(v2(10.0, 0.0), 2.0, 1.0, std::f64::consts::FRAC_PI_2);
        // The box is 2 wide in x after rotation and 4 tall in y.
        let (t0, t1) = b.ray(v2(0.0, 0.0), v2(1.0, 0.0)).unwrap();
        assert!((t0 - 9.0).abs() < 1e-9 && (t1 - 11.0).abs() < 1e-9);
        assert!(b.ray(v2(0.0, 3.0), v2(1.0, 0.0)).is_none());
        assert!(b.ray(v2(0.0, 0.0), v2(-1.0, 0.0)).is_none());
    }

    #[test]
    fn ray_from_inside_starts_at_zero() {
        let b = Obb::new(v2(0.0, 0.0), 2.0, 1.0, 0.3);
        let (t0, t1) = b.ray(v2(0.1, 0.0), v2(1.0, 0.0)).unwrap();
        assert_eq!(t0, 0.0);
        assert!(t1 > 0.0);
    }

    #[test]
    fn disc_ray() {
        let (a, b) = ray_disc(v2(0.0, 0.0), v2(0.0, 1.0), v2(0.0, 5.0), 1.0).unwrap();
        assert!((a - 4.0).abs() < 1e-9 && (b - 6.0).abs() < 1e-9);
        assert!(ray_disc(v2(0.0, 0.0), v2(1.0, 0.0), v2(0.0, 5.0), 1.0).is_none());
    }

    #[test]
    fn boxes_overlap() {
        let a = Obb::new(v2(0.0, 0.0), 2.0, 1.0, 0.0);
        assert!(a.overlaps(&Obb::new(v2(2.5, 0.0), 1.0, 1.0, 0.7)));
        assert!(!a.overlaps(&Obb::new(v2(4.5, 0.0), 1.0, 1.0, 0.0)));
        // Diagonal neighbours whose bounding boxes overlap but the shapes do not.
        let d = Obb::new(v2(3.6, 2.6), 2.0, 0.3, std::f64::consts::FRAC_PI_4);
        assert!(!a.overlaps(&d));
    }

    #[test]
    fn prism_top_and_side() {
        let slab = Prism { shape: Shape::Box(Obb::new(v2(10.0, 0.0), 2.0, 5.0, 0.0)), z0: 0.0, z1: 0.12 };
        // A beam from 1.5 m up, tilted down so that it would reach the ground at 12 m, lands on the slab top.
        let tz = -1.5 / 12.0;
        let s = slab.hit(v2(0.0, 0.0), v2(1.0, 0.0), 1.5, tz).unwrap();
        assert!((s - (1.5 - 0.12) / (1.5 / 12.0)).abs() < 1e-9);
        // A beam from 0.06 m up, level, hits the kerb face.
        let s = slab.hit(v2(0.0, 0.0), v2(1.0, 0.0), 0.06, 0.0).unwrap();
        assert!((s - 8.0).abs() < 1e-9);
        // A beam above the slab, level, passes over.
        assert!(slab.hit(v2(0.0, 0.0), v2(1.0, 0.0), 0.5, 0.0).is_none());
    }

    #[test]
    fn beam_passes_under_a_car_body() {
        let body = Prism { shape: Shape::Box(Obb::new(v2(10.0, 0.0), 2.0, 0.9, 0.0)), z0: 0.22, z1: 1.5 };
        assert!(body.hit(v2(0.0, 0.0), v2(1.0, 0.0), 0.1, 0.0).is_none());
        assert!(body.hit(v2(0.0, 0.0), v2(1.0, 0.0), 0.5, 0.0).is_some());
    }

    #[test]
    fn segments() {
        let t = seg_seg(v2(0.0, 0.0), v2(2.0, 0.0), v2(1.0, -1.0), v2(1.0, 1.0)).unwrap();
        assert!((t - 0.5).abs() < 1e-12);
        assert!(seg_seg(v2(0.0, 0.0), v2(2.0, 0.0), v2(3.0, -1.0), v2(3.0, 1.0)).is_none());
    }
}
