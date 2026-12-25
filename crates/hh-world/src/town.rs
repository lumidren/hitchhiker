//! The static part of the world: solids, an index for fast ray casts, the lanes traffic follows,
//! and the yard where a vehicle is met.

use crate::geom::{Obb, Prism, Shape, V2};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Building,
    Wall,
    /// A raised pavement, 12 cm high.
    Slab,
    Pole,
    /// A parked vehicle's body.
    Parked,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Solid {
    pub prism: Prism,
    pub kind: Kind,
}

pub const KERB: f64 = 0.12;

/// Uniform grid over the solids.
#[derive(Clone, Debug)]
pub struct Index {
    x0: f64,
    y0: f64,
    cell: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}

impl Index {
    pub fn build(solids: &[Solid], bounds: (f64, f64, f64, f64), cell: f64) -> Index {
        let (x0, y0, x1, y1) = bounds;
        let nx = (((x1 - x0) / cell).ceil() as usize).max(1);
        let ny = (((y1 - y0) / cell).ceil() as usize).max(1);
        let mut cells = vec![Vec::new(); nx * ny];
        for (id, s) in solids.iter().enumerate() {
            let (ax, ay, bx, by) = s.prism.shape.aabb();
            let ix0 = (((ax - x0) / cell).floor().max(0.0) as usize).min(nx - 1);
            let iy0 = (((ay - y0) / cell).floor().max(0.0) as usize).min(ny - 1);
            let ix1 = (((bx - x0) / cell).floor().max(0.0) as usize).min(nx - 1);
            let iy1 = (((by - y0) / cell).floor().max(0.0) as usize).min(ny - 1);
            for iy in iy0..=iy1 {
                for ix in ix0..=ix1 {
                    // Skip cells the shape does not really touch (long diagonal boxes).
                    let c = V2 { x: x0 + (ix as f64 + 0.5) * cell, y: y0 + (iy as f64 + 0.5) * cell };
                    if s.prism.shape.dist(c) <= cell * 0.7072 {
                        cells[iy * nx + ix].push(id as u32);
                    }
                }
            }
        }
        Index { x0, y0, cell, nx, ny, cells }
    }

    /// Calls `visit` for each cell along the ray, nearest first, with the distance at which the ray
    /// leaves the cell. Stops when `visit` returns false or the ray leaves the grid or `max` is passed.
    pub fn walk(&self, o: V2, d: V2, max: f64, mut visit: impl FnMut(&[u32], f64) -> bool) {
        let mut ix = ((o.x - self.x0) / self.cell).floor() as i64;
        let mut iy = ((o.y - self.y0) / self.cell).floor() as i64;
        let step_x: i64 = if d.x > 0.0 { 1 } else { -1 };
        let step_y: i64 = if d.y > 0.0 { 1 } else { -1 };
        let next = |i: i64, step: i64, origin: f64, o: f64, d: f64| -> f64 {
            if d.abs() < 1e-12 {
                return f64::INFINITY;
            }
            let edge = origin + (i + if step > 0 { 1 } else { 0 }) as f64 * self.cell;
            (edge - o) / d
        };
        let mut tx = next(ix, step_x, self.x0, o.x, d.x);
        let mut ty = next(iy, step_y, self.y0, o.y, d.y);
        let dx = if d.x.abs() < 1e-12 { f64::INFINITY } else { self.cell / d.x.abs() };
        let dy = if d.y.abs() < 1e-12 { f64::INFINITY } else { self.cell / d.y.abs() };
        let mut guard = 0;
        loop {
            let leave = tx.min(ty);
            if ix >= 0 && iy >= 0 && (ix as usize) < self.nx && (iy as usize) < self.ny {
                if !visit(&self.cells[iy as usize * self.nx + ix as usize], leave) {
                    return;
                }
            } else if (ix < 0 && step_x < 0) || (iy < 0 && step_y < 0) || (ix >= self.nx as i64 && step_x > 0) || (iy >= self.ny as i64 && step_y > 0) {
                return;
            }
            if leave > max {
                return;
            }
            if tx < ty {
                ix += step_x;
                tx += dx;
            } else {
                iy += step_y;
                ty += dy;
            }
            guard += 1;
            if guard > 100_000 {
                return;
            }
        }
    }

    /// Ids of the solids in the cell that contains `p`.
    pub fn at(&self, p: V2) -> &[u32] {
        let ix = ((p.x - self.x0) / self.cell).floor();
        let iy = ((p.y - self.y0) / self.cell).floor();
        if ix < 0.0 || iy < 0.0 || ix as usize >= self.nx || iy as usize >= self.ny {
            return &[];
        }
        &self.cells[iy as usize * self.nx + ix as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turn {
    Left,
    Straight,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LaneKind {
    /// Between two junctions, or between a junction and the edge of the world.
    Street,
    /// Through a junction, from one arm to another.
    Link { junction: usize, from_arm: usize, to_arm: usize, turn: Turn },
}

/// A lane that traffic follows. The driver never sees these.
#[derive(Clone, Debug, PartialEq)]
pub struct Lane {
    pub pts: Vec<V2>,
    /// Distance along the lane at each point.
    pub cum: Vec<f64>,
    pub next: Vec<usize>,
    pub kind: LaneKind,
    /// Junction this lane leads into, if any, and the arm it arrives on.
    pub into: Option<(usize, usize)>,
    /// True if the lane starts at the edge of the world.
    pub source: bool,
}

impl Lane {
    pub fn new(pts: Vec<V2>, kind: LaneKind) -> Lane {
        let mut cum = Vec::with_capacity(pts.len());
        let mut s = 0.0;
        for (i, p) in pts.iter().enumerate() {
            if i > 0 {
                s += p.dist(pts[i - 1]);
            }
            cum.push(s);
        }
        Lane { pts, cum, next: Vec::new(), kind, into: None, source: false }
    }

    pub fn len(&self) -> f64 {
        *self.cum.last().unwrap_or(&0.0)
    }

    pub fn is_empty(&self) -> bool {
        self.pts.len() < 2
    }

    /// Position and heading at distance `s` along the lane.
    pub fn at(&self, s: f64) -> (V2, f64) {
        let s = s.clamp(0.0, self.len());
        let mut i = 1;
        while i < self.cum.len() - 1 && self.cum[i] < s {
            i += 1;
        }
        let a = self.pts[i - 1];
        let b = self.pts[i];
        let seg = (self.cum[i] - self.cum[i - 1]).max(1e-9);
        let t = (s - self.cum[i - 1]) / seg;
        (a.lerp(b, t), (b - a).angle())
    }

    /// Distance along the lane of the point nearest to `p`, and how far `p` is from it.
    pub fn project(&self, p: V2) -> (f64, f64) {
        let mut best = (0.0, f64::INFINITY);
        for i in 1..self.pts.len() {
            let a = self.pts[i - 1];
            let b = self.pts[i];
            let ab = b - a;
            let l2 = ab.len2().max(1e-12);
            let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
            let q = a + ab * t;
            let d = q.dist(p);
            if d < best.1 {
                best = (self.cum[i - 1] + t * ab.len(), d);
            }
        }
        best
    }
}

/// A junction: a box where streets cross. Arm `k` leaves in direction `arm_dir[k]`.
#[derive(Clone, Debug, PartialEq)]
pub struct Junction {
    pub centre: V2,
    pub area: Obb,
    pub arm_dir: Vec<f64>,
}

/// One city block: its pavement and what stands on it. Kept for drawing and for pedestrians.
#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    pub area: Obb,
    pub yard: bool,
}

/// A stretch of kerb where vehicles may be parked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParkSlot {
    pub at: V2,
    pub heading: f64,
    pub kind: crate::traffic::AgentKind,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Yard {
    /// The open paved area inside the walls.
    pub area: Obb,
    /// Middle of the gate, and the direction that leads out of it.
    pub gate: V2,
    pub gate_dir: f64,
    pub gate_width: f64,
    pub start: V2,
    pub start_heading: f64,
}

/// A pavement path that pedestrians follow.
#[derive(Clone, Debug, PartialEq)]
pub struct Walk {
    pub pts: Vec<V2>,
}

#[derive(Clone, Debug)]
pub struct Town {
    pub solids: Vec<Solid>,
    pub index: Index,
    pub lanes: Vec<Lane>,
    pub junctions: Vec<Junction>,
    pub blocks: Vec<Block>,
    pub slots: Vec<ParkSlot>,
    pub walks: Vec<Walk>,
    pub yard: Yard,
    /// (min x, min y, max x, max y)
    pub bounds: (f64, f64, f64, f64),
    pub speed_limit: f64,
    pub lane_width: f64,
    /// Direction of the destination as a world heading (counter-clockwise from +x, which is east).
    pub dest_heading: f64,
    /// Progress along the destination direction, from the yard, that counts as arriving.
    pub goal_progress: f64,
}

impl Town {
    /// Nearest solid a ray touches. Returns the horizontal distance and the solid's id.
    /// The ground is not a solid: the caller handles it.
    pub fn cast(&self, o: V2, d: V2, oz: f64, tz: f64, max: f64) -> Option<(f64, usize)> {
        let mut best: Option<(f64, usize)> = None;
        self.index.walk(o, d, max, |ids, leave| {
            for id in ids {
                if let Some(s) = self.solids[*id as usize].prism.hit(o, d, oz, tz) {
                    if s <= max && best.map_or(true, |b| s < b.0) {
                        best = Some((s, *id as usize));
                    }
                }
            }
            // Anything found inside the cells walked so far cannot be beaten by a later cell.
            best.map_or(true, |b| b.0 > leave)
        });
        best
    }

    /// True if nothing solid at height `z` stands between `a` and `b`.
    pub fn clear(&self, a: V2, b: V2, z: f64) -> bool {
        let d = b - a;
        let l = d.len();
        if l < 1e-6 {
            return true;
        }
        let dir = d * (1.0 / l);
        let mut free = true;
        self.index.walk(a, dir, l, |ids, _| {
            for id in ids {
                if self.solids[*id as usize].prism.blocks(a, b, z) {
                    free = false;
                    return false;
                }
            }
            true
        });
        free
    }

    /// Height of the ground surface at a point: 0 on the road, the kerb height on a pavement.
    pub fn ground(&self, p: V2) -> f64 {
        for id in self.index.at(p) {
            let s = &self.solids[*id as usize];
            if s.kind == Kind::Slab && s.prism.shape.dist(p) <= 0.0 {
                return s.prism.z1;
            }
        }
        0.0
    }

    /// True if a box at ground level touches anything that is not a pavement.
    pub fn box_hits(&self, b: &Obb, z0: f64, z1: f64) -> Option<usize> {
        let (ax, ay, bx, by) = b.aabb();
        let mut seen: Vec<u32> = Vec::new();
        let step = 3.0;
        let mut y = ay;
        loop {
            let mut x = ax;
            loop {
                for id in self.index.at(V2 { x: x.min(bx), y: y.min(by) }) {
                    if seen.contains(id) {
                        continue;
                    }
                    seen.push(*id);
                    let s = &self.solids[*id as usize];
                    if s.kind != Kind::Slab && s.prism.z0 < z1 && s.prism.z1 > z0 && s.prism.shape.overlaps_box(b) {
                        return Some(*id as usize);
                    }
                }
                if x >= bx {
                    break;
                }
                x += step;
            }
            if y >= by {
                break;
            }
            y += step;
        }
        None
    }

    /// Progress of a point along the destination direction, measured from the yard start.
    pub fn progress(&self, p: V2) -> f64 {
        (p - self.yard.start).dot(V2::from_angle(self.dest_heading))
    }

    pub fn inside(&self, p: V2) -> bool {
        p.x >= self.bounds.0 && p.y >= self.bounds.1 && p.x <= self.bounds.2 && p.y <= self.bounds.3
    }
}

/// Convenience for generators.
pub fn solid_box(b: Obb, z0: f64, z1: f64, kind: Kind) -> Solid {
    Solid { prism: Prism { shape: Shape::Box(b), z0, z1 }, kind }
}

pub fn solid_pole(c: V2, r: f64, h: f64) -> Solid {
    Solid { prism: Prism { shape: Shape::Disc { c, r }, z0: 0.0, z1: h }, kind: Kind::Pole }
}
