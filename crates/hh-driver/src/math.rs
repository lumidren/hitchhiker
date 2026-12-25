//! Small maths for the driver: plane vectors, angles, running statistics, tiny least squares.

use std::ops::{Add, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct V2 {
    pub x: f32,
    pub y: f32,
}

pub const fn v2(x: f32, y: f32) -> V2 {
    V2 { x, y }
}

impl V2 {
    pub const ZERO: V2 = V2 { x: 0.0, y: 0.0 };
    pub fn from_angle(a: f32) -> V2 {
        V2 { x: a.cos(), y: a.sin() }
    }
    pub fn dot(self, o: V2) -> f32 {
        self.x * o.x + self.y * o.y
    }
    pub fn cross(self, o: V2) -> f32 {
        self.x * o.y - self.y * o.x
    }
    pub fn len(self) -> f32 {
        self.x.hypot(self.y)
    }
    pub fn len2(self) -> f32 {
        self.x * self.x + self.y * self.y
    }
    pub fn norm(self) -> V2 {
        let l = self.len();
        if l > 1e-9 {
            V2 { x: self.x / l, y: self.y / l }
        } else {
            V2 { x: 1.0, y: 0.0 }
        }
    }
    /// A quarter turn counter-clockwise: the left-hand normal.
    pub fn perp(self) -> V2 {
        V2 { x: -self.y, y: self.x }
    }
    pub fn rot(self, a: f32) -> V2 {
        let (s, c) = a.sin_cos();
        V2 { x: c * self.x - s * self.y, y: s * self.x + c * self.y }
    }
    pub fn angle(self) -> f32 {
        self.y.atan2(self.x)
    }
    pub fn dist(self, o: V2) -> f32 {
        (self - o).len()
    }
    pub fn lerp(self, o: V2, t: f32) -> V2 {
        self + (o - self) * t
    }
}

impl Add for V2 {
    type Output = V2;
    fn add(self, o: V2) -> V2 {
        V2 { x: self.x + o.x, y: self.y + o.y }
    }
}
impl Sub for V2 {
    type Output = V2;
    fn sub(self, o: V2) -> V2 {
        V2 { x: self.x - o.x, y: self.y - o.y }
    }
}
impl Mul<f32> for V2 {
    type Output = V2;
    fn mul(self, k: f32) -> V2 {
        V2 { x: self.x * k, y: self.y * k }
    }
}
impl Neg for V2 {
    type Output = V2;
    fn neg(self) -> V2 {
        V2 { x: -self.x, y: -self.y }
    }
}

pub const PI: f32 = std::f32::consts::PI;
pub const TAU: f32 = std::f32::consts::TAU;

/// Wraps an angle into (-pi, pi].
pub fn wrap(a: f32) -> f32 {
    let mut a = a % TAU;
    if a > PI {
        a -= TAU;
    } else if a <= -PI {
        a += TAU;
    }
    a
}

/// A pose in the plane.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Pose {
    pub p: V2,
    pub th: f32,
}

impl Pose {
    /// A point given in this pose's own frame, expressed in the frame the pose lives in.
    pub fn outward(&self, q: V2) -> V2 {
        self.p + q.rot(self.th)
    }
    /// The reverse: a point of the outer frame, expressed in this pose's own frame.
    pub fn inward(&self, q: V2) -> V2 {
        (q - self.p).rot(-self.th)
    }
}

pub type V3 = [f32; 3];

pub fn dot3(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross3(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn len3(a: V3) -> f32 {
    dot3(a, a).sqrt()
}
pub fn norm3(a: V3) -> V3 {
    let l = len3(a).max(1e-9);
    [a[0] / l, a[1] / l, a[2] / l]
}
pub fn sub3(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn add3(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn scale3(a: V3, k: f32) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

/// A rotation as three rows. `apply` takes a vector from the inner frame to the outer one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct M3(pub [[f32; 3]; 3]);

impl M3 {
    pub const ID: M3 = M3([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);

    /// Yaw about z, then pitch about y (positive tilts x down), then roll about x.
    pub fn from_ypr(yaw: f32, pitch: f32, roll: f32) -> M3 {
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        let z = M3([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]);
        let y = M3([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]);
        let x = M3([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]);
        z.mul(&y.mul(&x))
    }

    /// The rotation whose columns are the given axes.
    pub fn from_cols(x: V3, y: V3, z: V3) -> M3 {
        M3([[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]])
    }

    pub fn mul(&self, o: &M3) -> M3 {
        let mut m = [[0.0f32; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = self.0[i][0] * o.0[0][j] + self.0[i][1] * o.0[1][j] + self.0[i][2] * o.0[2][j];
            }
        }
        M3(m)
    }

    pub fn apply(&self, v: V3) -> V3 {
        [dot3(self.0[0], v), dot3(self.0[1], v), dot3(self.0[2], v)]
    }

    /// The inverse rotation applied to a vector.
    pub fn apply_t(&self, v: V3) -> V3 {
        [
            self.0[0][0] * v[0] + self.0[1][0] * v[1] + self.0[2][0] * v[2],
            self.0[0][1] * v[0] + self.0[1][1] * v[1] + self.0[2][1] * v[2],
            self.0[0][2] * v[0] + self.0[1][2] * v[1] + self.0[2][2] * v[2],
        ]
    }
}

/// Mean and spread of a stream of numbers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stat {
    pub n: f32,
    pub sum: f32,
    pub sq: f32,
}

impl Stat {
    pub fn add(&mut self, x: f32) {
        self.n += 1.0;
        self.sum += x;
        self.sq += x * x;
    }
    pub fn mean(&self) -> f32 {
        if self.n > 0.0 {
            self.sum / self.n
        } else {
            0.0
        }
    }
    pub fn var(&self) -> f32 {
        if self.n > 1.0 {
            ((self.sq - self.sum * self.sum / self.n) / (self.n - 1.0)).max(0.0)
        } else {
            0.0
        }
    }
    pub fn sd(&self) -> f32 {
        self.var().sqrt()
    }
    /// Standard error of the mean.
    pub fn sem(&self) -> f32 {
        if self.n > 1.0 {
            (self.var() / self.n).sqrt()
        } else {
            f32::INFINITY
        }
    }
}

/// Straight-line fit y = a + b*x, accumulated one point at a time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Line {
    pub n: f32,
    sx: f32,
    sy: f32,
    sxx: f32,
    sxy: f32,
    syy: f32,
}

impl Line {
    pub fn add(&mut self, x: f32, y: f32) {
        self.n += 1.0;
        self.sx += x;
        self.sy += y;
        self.sxx += x * x;
        self.sxy += x * y;
        self.syy += y * y;
    }
    /// (intercept, slope), if the points spread enough along x.
    pub fn fit(&self) -> Option<(f32, f32)> {
        let den = self.n * self.sxx - self.sx * self.sx;
        if self.n < 3.0 || den.abs() < 1e-9 {
            return None;
        }
        let b = (self.n * self.sxy - self.sx * self.sy) / den;
        let a = (self.sy - b * self.sx) / self.n;
        Some((a, b))
    }
    /// Root mean square distance of the points from the fitted line.
    pub fn rms(&self) -> f32 {
        match self.fit() {
            Some((a, b)) => {
                let ss = self.syy - 2.0 * a * self.sy - 2.0 * b * self.sxy + self.n * a * a + 2.0 * a * b * self.sx + b * b * self.sxx;
                (ss.max(0.0) / self.n).sqrt()
            }
            None => f32::INFINITY,
        }
    }
    pub fn spread_x(&self) -> f32 {
        if self.n < 2.0 {
            return 0.0;
        }
        ((self.sxx - self.sx * self.sx / self.n) / self.n).max(0.0).sqrt()
    }
}

/// Solves a small symmetric system by Gaussian elimination with pivoting. Returns `None` if singular.
pub fn solve<const N: usize>(mut a: [[f32; N]; N], mut b: [f32; N]) -> Option<[f32; N]> {
    for col in 0..N {
        let mut piv = col;
        for r in col + 1..N {
            if a[r][col].abs() > a[piv][col].abs() {
                piv = r;
            }
        }
        if a[piv][col].abs() < 1e-9 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for r in col + 1..N {
            let f = a[r][col] / a[col][col];
            for c in col..N {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f32; N];
    for r in (0..N).rev() {
        let mut s = b[r];
        for c in r + 1..N {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

/// Median of a small slice. Reorders it.
pub fn median(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let m = v.len() / 2;
    if v.len() % 2 == 1 {
        v[m]
    } else {
        0.5 * (v[m - 1] + v[m])
    }
}

/// A piecewise-linear curve through points with increasing x.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Curve {
    pub xs: Vec<f32>,
    pub ys: Vec<f32>,
}

impl Curve {
    pub fn new(xs: Vec<f32>, ys: Vec<f32>) -> Curve {
        Curve { xs, ys }
    }
    pub fn is_empty(&self) -> bool {
        self.xs.is_empty()
    }
    /// Value at `x`, held flat beyond the ends.
    pub fn at(&self, x: f32) -> f32 {
        if self.xs.is_empty() {
            return 0.0;
        }
        if x <= self.xs[0] {
            return self.ys[0];
        }
        for i in 1..self.xs.len() {
            if x <= self.xs[i] {
                let t = (x - self.xs[i - 1]) / (self.xs[i] - self.xs[i - 1]).max(1e-9);
                return self.ys[i - 1] + t * (self.ys[i] - self.ys[i - 1]);
            }
        }
        *self.ys.last().unwrap()
    }
    /// The x at which a non-decreasing curve reaches `y`, clamped to its ends.
    pub fn inverse(&self, y: f32) -> f32 {
        if self.xs.is_empty() {
            return 0.0;
        }
        if y <= self.ys[0] {
            return self.xs[0];
        }
        for i in 1..self.xs.len() {
            if y <= self.ys[i] {
                let dy = self.ys[i] - self.ys[i - 1];
                if dy.abs() < 1e-9 {
                    return self.xs[i - 1];
                }
                return self.xs[i - 1] + (y - self.ys[i - 1]) / dy * (self.xs[i] - self.xs[i - 1]);
            }
        }
        *self.xs.last().unwrap()
    }
    /// Forces the values to be non-decreasing by pooling neighbours that are out of order.
    pub fn make_monotone(&mut self) {
        let n = self.ys.len();
        let mut i = 0;
        while i + 1 < n {
            if self.ys[i + 1] < self.ys[i] {
                // Pool backwards until order holds.
                let mut lo = i;
                let mut hi = i + 1;
                loop {
                    let mean = self.ys[lo..=hi].iter().sum::<f32>() / (hi - lo + 1) as f32;
                    if lo > 0 && self.ys[lo - 1] > mean {
                        lo -= 1;
                    } else if hi + 1 < n && self.ys[hi + 1] < mean {
                        hi += 1;
                    } else {
                        for y in &mut self.ys[lo..=hi] {
                            *y = mean;
                        }
                        break;
                    }
                }
                i = hi;
            }
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_conventions_match_the_wire() {
        // Positive pitch tilts the sensor's nose down.
        let m = M3::from_ypr(0.0, 0.2, 0.0);
        let d = m.apply([1.0, 0.0, 0.0]);
        assert!(d[2] < -0.19);
        // Yaw a quarter turn: the sensor looks to the vehicle's left.
        let m = M3::from_ypr(PI / 2.0, 0.0, 0.0);
        let d = m.apply([1.0, 0.0, 0.0]);
        assert!(d[1] > 0.999);
        let v = [0.3, -0.7, 0.2];
        let back = m.apply_t(m.apply(v));
        for k in 0..3 {
            assert!((back[k] - v[k]).abs() < 1e-6);
        }
    }

    #[test]
    fn line_fit_recovers_slope() {
        let mut l = Line::default();
        for i in 0..50 {
            let x = i as f32 * 0.1;
            l.add(x, 2.0 - 0.7 * x);
        }
        let (a, b) = l.fit().unwrap();
        assert!((a - 2.0).abs() < 1e-3 && (b + 0.7).abs() < 1e-3);
        assert!(l.rms() < 1e-2);
    }

    #[test]
    fn solve_small_system() {
        let x = solve([[2.0, 1.0, 0.0], [1.0, 3.0, 1.0], [0.0, 1.0, 4.0]], [3.0, 5.0, 5.0]).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-5 && (x[1] - 1.0).abs() < 1e-5 && (x[2] - 1.0).abs() < 1e-5);
        assert!(solve([[1.0, 2.0], [2.0, 4.0]], [1.0, 2.0]).is_none());
    }

    #[test]
    fn curve_and_inverse() {
        let mut c = Curve::new(vec![0.0, 1.0, 2.0, 3.0], vec![0.0, 2.0, 1.5, 4.0]);
        c.make_monotone();
        assert!(c.ys.windows(2).all(|w| w[0] <= w[1]));
        assert!((c.at(3.0) - 4.0).abs() < 1e-6);
        let c = Curve::new(vec![0.0, 1.0, 2.0], vec![0.0, 1.0, 3.0]);
        assert!((c.inverse(2.0) - 1.5).abs() < 1e-6);
        assert!((c.at(c.inverse(0.4)) - 0.4).abs() < 1e-6);
        assert_eq!(c.inverse(9.0), 2.0);
    }

    #[test]
    fn wrap_stays_in_range() {
        for k in -40..40 {
            let a = wrap(k as f32 * 0.7);
            assert!(a > -PI - 1e-6 && a <= PI + 1e-6);
        }
    }
}
