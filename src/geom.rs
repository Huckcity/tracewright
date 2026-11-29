//! Planar geometry in millimetres (KiCad's y-down convention).
//!
//! Every piece of copper is modelled as a [`Shape`]: a *core* (a point, a
//! segment or a polygon) swollen by a radius. A track is a segment core with
//! radius `width / 2`, a via is a point core with radius `diameter / 2`, a
//! round-rect pad is a rectangle core with the corner radius, and so on.
//! Clearance between two shapes is then the distance between their cores
//! minus both radii, which keeps every DRC test down to a handful of exact
//! primitives.

use std::ops::{Add, Mul, Sub};

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct P {
    pub x: f64,
    pub y: f64,
}

impl P {
    #[inline]
    pub const fn new(x: f64, y: f64) -> P {
        P { x, y }
    }
    #[inline]
    pub fn dot(self, o: P) -> f64 {
        self.x * o.x + self.y * o.y
    }
    #[inline]
    pub fn cross(self, o: P) -> f64 {
        self.x * o.y - self.y * o.x
    }
    #[inline]
    pub fn len2(self) -> f64 {
        self.dot(self)
    }
    #[inline]
    pub fn len(self) -> f64 {
        self.len2().sqrt()
    }
    #[inline]
    pub fn dist(self, o: P) -> f64 {
        (self - o).len()
    }
    /// Rotate by `deg` degrees the way KiCad does (counter-clockwise on a
    /// y-down screen).
    #[inline]
    pub fn rotate_kicad(self, deg: f64) -> P {
        if deg == 0.0 {
            return self;
        }
        let r = deg.to_radians();
        let (s, c) = r.sin_cos();
        // Snap the common angles so 90° rotations stay exact.
        let (s, c) = (snap_unit(s), snap_unit(c));
        P::new(self.x * c + self.y * s, -self.x * s + self.y * c)
    }
}

#[inline]
fn snap_unit(v: f64) -> f64 {
    for t in [-1.0, 0.0, 1.0] {
        if (v - t).abs() < 1e-12 {
            return t;
        }
    }
    v
}

impl Add for P {
    type Output = P;
    #[inline]
    fn add(self, o: P) -> P {
        P::new(self.x + o.x, self.y + o.y)
    }
}
impl Sub for P {
    type Output = P;
    #[inline]
    fn sub(self, o: P) -> P {
        P::new(self.x - o.x, self.y - o.y)
    }
}
impl Mul<f64> for P {
    type Output = P;
    #[inline]
    fn mul(self, k: f64) -> P {
        P::new(self.x * k, self.y * k)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BBox {
    pub min: P,
    pub max: P,
}

impl BBox {
    pub const EMPTY: BBox = BBox {
        min: P { x: f64::INFINITY, y: f64::INFINITY },
        max: P { x: f64::NEG_INFINITY, y: f64::NEG_INFINITY },
    };
    pub fn of_points(pts: &[P]) -> BBox {
        let mut b = BBox::EMPTY;
        for &p in pts {
            b.add(p);
        }
        b
    }
    #[inline]
    pub fn add(&mut self, p: P) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.max.x = self.max.x.max(p.x);
        self.max.y = self.max.y.max(p.y);
    }
    pub fn union(&self, o: &BBox) -> BBox {
        BBox {
            min: P::new(self.min.x.min(o.min.x), self.min.y.min(o.min.y)),
            max: P::new(self.max.x.max(o.max.x), self.max.y.max(o.max.y)),
        }
    }
    #[inline]
    pub fn inflate(&self, r: f64) -> BBox {
        BBox { min: P::new(self.min.x - r, self.min.y - r), max: P::new(self.max.x + r, self.max.y + r) }
    }
    #[inline]
    pub fn overlaps(&self, o: &BBox) -> bool {
        self.min.x <= o.max.x && o.min.x <= self.max.x && self.min.y <= o.max.y && o.min.y <= self.max.y
    }
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x
    }
    pub fn width(&self) -> f64 {
        self.max.x - self.min.x
    }
    pub fn height(&self) -> f64 {
        self.max.y - self.min.y
    }
    pub fn center(&self) -> P {
        (self.min + self.max) * 0.5
    }
    pub fn contains(&self, p: P) -> bool {
        p.x >= self.min.x && p.x <= self.max.x && p.y >= self.min.y && p.y <= self.max.y
    }
}

/// Distance from point `p` to segment `a..b`.
#[inline]
pub fn dist_point_seg(p: P, a: P, b: P) -> f64 {
    let ab = b - a;
    let l2 = ab.len2();
    if l2 <= 0.0 {
        return p.dist(a);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    p.dist(a + ab * t)
}

/// Closest point to `p` on segment `a..b`.
#[inline]
pub fn closest_on_seg(p: P, a: P, b: P) -> P {
    let ab = b - a;
    let l2 = ab.len2();
    if l2 <= 0.0 {
        return a;
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    a + ab * t
}

#[inline]
fn orient(a: P, b: P, c: P) -> f64 {
    (b - a).cross(c - a)
}

/// True if closed segments `a..b` and `c..d` intersect.
pub fn segs_intersect(a: P, b: P, c: P, d: P) -> bool {
    let d1 = orient(c, d, a);
    let d2 = orient(c, d, b);
    let d3 = orient(a, b, c);
    let d4 = orient(a, b, d);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |p: P, q: P, r: P, o: f64| o == 0.0 && r.x >= p.x.min(q.x) && r.x <= p.x.max(q.x) && r.y >= p.y.min(q.y) && r.y <= p.y.max(q.y);
    on(c, d, a, d1) || on(c, d, b, d2) || on(a, b, c, d3) || on(a, b, d, d4)
}

/// Distance between segments `a..b` and `c..d` (0 if they cross).
pub fn dist_seg_seg(a: P, b: P, c: P, d: P) -> f64 {
    if segs_intersect(a, b, c, d) {
        return 0.0;
    }
    dist_point_seg(a, c, d).min(dist_point_seg(b, c, d)).min(dist_point_seg(c, a, b)).min(dist_point_seg(d, a, b))
}

/// Even-odd point in polygon test.
pub fn point_in_poly(p: P, poly: &[P]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (pi, pj) = (poly[i], poly[j]);
        if (pi.y > p.y) != (pj.y > p.y) {
            let x = pj.x + (p.y - pj.y) * (pi.x - pj.x) / (pi.y - pj.y);
            if p.x < x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Signed area (positive for counter-clockwise in a y-up frame).
pub fn poly_area(poly: &[P]) -> f64 {
    let n = poly.len();
    let mut a = 0.0;
    for i in 0..n {
        a += poly[i].cross(poly[(i + 1) % n]);
    }
    a * 0.5
}

/// A point, segment or polygon swollen by `r`.
#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    /// 1 point = disc, 2 points = capsule, 3+ = polygon (closed implicitly).
    pub core: Vec<P>,
    pub r: f64,
}

impl Shape {
    pub fn circle(c: P, r: f64) -> Shape {
        Shape { core: vec![c], r }
    }
    pub fn capsule(a: P, b: P, r: f64) -> Shape {
        if a == b {
            Shape::circle(a, r)
        } else {
            Shape { core: vec![a, b], r }
        }
    }
    pub fn polygon(pts: Vec<P>, r: f64) -> Shape {
        Shape { core: pts, r }
    }
    /// Axis-aligned rectangle of size `w x h` centred at the origin, with
    /// corner radius `cr`, rotated by `deg` (KiCad sense) and moved to `at`.
    pub fn round_rect(at: P, w: f64, h: f64, cr: f64, deg: f64) -> Shape {
        let cr = cr.clamp(0.0, w.min(h) / 2.0);
        let hw = w / 2.0 - cr;
        let hh = h / 2.0 - cr;
        let pts: Vec<P> = if hw <= 1e-9 && hh <= 1e-9 {
            vec![P::new(0.0, 0.0)]
        } else if hw <= 1e-9 {
            vec![P::new(0.0, -hh), P::new(0.0, hh)]
        } else if hh <= 1e-9 {
            vec![P::new(-hw, 0.0), P::new(hw, 0.0)]
        } else {
            vec![P::new(-hw, -hh), P::new(hw, -hh), P::new(hw, hh), P::new(-hw, hh)]
        };
        Shape { core: pts.into_iter().map(|p| p.rotate_kicad(deg) + at).collect(), r: cr }
    }
    /// Stadium/oval pad: the shorter side becomes the radius.
    pub fn oval(at: P, w: f64, h: f64, deg: f64) -> Shape {
        Shape::round_rect(at, w, h, w.min(h) / 2.0, deg)
    }

    pub fn bbox(&self) -> BBox {
        BBox::of_points(&self.core).inflate(self.r)
    }

    pub fn translate(&self, d: P) -> Shape {
        Shape { core: self.core.iter().map(|&p| p + d).collect(), r: self.r }
    }

    /// Distance between the cores of two shapes (ignoring radii).
    pub fn core_dist(&self, o: &Shape) -> f64 {
        core_dist(&self.core, &o.core)
    }

    /// Gap between the copper of two shapes (negative = overlap depth bound,
    /// clamped to >= -r1-r2; 0 when they touch).
    pub fn gap(&self, o: &Shape) -> f64 {
        self.core_dist(o) - self.r - o.r
    }

    /// Distance from a point to the shape's copper (0 if inside).
    pub fn dist_point(&self, p: P) -> f64 {
        (core_dist(&self.core, &[p]) - self.r).max(0.0)
    }

    /// Distance from a point to the shape's core.
    pub fn core_dist_point(&self, p: P) -> f64 {
        core_dist(&self.core, &[p])
    }

    pub fn contains(&self, p: P) -> bool {
        self.core_dist_point(p) <= self.r + 1e-12
    }

    /// Distance from the shape's core to segment `a..b`.
    pub fn core_dist_seg(&self, a: P, b: P) -> f64 {
        core_dist(&self.core, &[a, b])
    }
}

/// Distance between two cores (point / segment / polygon), 0 if they overlap.
pub fn core_dist(a: &[P], b: &[P]) -> f64 {
    if a.len() >= 3 {
        if b.iter().any(|&p| point_in_poly(p, a)) {
            return 0.0;
        }
    }
    if b.len() >= 3 {
        if a.iter().any(|&p| point_in_poly(p, b)) {
            return 0.0;
        }
    }
    let mut best = f64::INFINITY;
    for_edges(a, |p0, p1| {
        for_edges(b, |q0, q1| {
            let d = dist_seg_seg(p0, p1, q0, q1);
            if d < best {
                best = d;
            }
        });
    });
    best
}

/// Call `f` on each edge of a core: a point is a degenerate edge, a segment is
/// one edge, a polygon is closed.
#[inline]
pub fn for_edges(c: &[P], mut f: impl FnMut(P, P)) {
    match c.len() {
        0 => {}
        1 => f(c[0], c[0]),
        2 => f(c[0], c[1]),
        n => {
            for i in 0..n {
                f(c[i], c[(i + 1) % n]);
            }
        }
    }
}

/// Approximate a circular arc through `s`, `m`, `e` with line segments whose
/// sagitta stays under `tol`.
pub fn arc_points(s: P, m: P, e: P, tol: f64) -> Vec<P> {
    // Circumcentre of the three points.
    let d = 2.0 * (s.x * (m.y - e.y) + m.x * (e.y - s.y) + e.x * (s.y - m.y));
    if d.abs() < 1e-12 {
        return vec![s, e];
    }
    let s2 = s.len2();
    let m2 = m.len2();
    let e2 = e.len2();
    let c = P::new(
        (s2 * (m.y - e.y) + m2 * (e.y - s.y) + e2 * (s.y - m.y)) / d,
        (s2 * (e.x - m.x) + m2 * (s.x - e.x) + e2 * (m.x - s.x)) / d,
    );
    let r = c.dist(s);
    let a0 = (s.y - c.y).atan2(s.x - c.x);
    let am = (m.y - c.y).atan2(m.x - c.x);
    let a1 = (e.y - c.y).atan2(e.x - c.x);
    // Pick the sweep direction that passes through the midpoint.
    let norm = |a: f64| {
        let mut a = a;
        while a < 0.0 {
            a += std::f64::consts::TAU;
        }
        while a >= std::f64::consts::TAU {
            a -= std::f64::consts::TAU;
        }
        a
    };
    let ccw_to_end = norm(a1 - a0);
    let ccw_to_mid = norm(am - a0);
    let sweep = if ccw_to_mid <= ccw_to_end { ccw_to_end } else { ccw_to_end - std::f64::consts::TAU };
    arc_from_center(c, r, a0, sweep, tol)
}

/// Points along an arc of radius `r` about `c`, starting at angle `a0`
/// (radians, atan2 sense) and sweeping `sweep` radians.
pub fn arc_from_center(c: P, r: f64, a0: f64, sweep: f64, tol: f64) -> Vec<P> {
    let tol = tol.max(1e-4).min(r.max(1e-9));
    let step = 2.0 * (1.0 - tol / r.max(1e-9)).clamp(-1.0, 1.0).acos();
    let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(2, 720);
    (0..=n)
        .map(|i| {
            let a = a0 + sweep * i as f64 / n as f64;
            P::new(c.x + r * a.cos(), c.y + r * a.sin())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_matches_kicad() {
        // KiCad: a pad at (1,0) on a footprint rotated 90° ends up at (0,-1)
        // (y down, counter-clockwise on screen).
        let p = P::new(1.0, 0.0).rotate_kicad(90.0);
        assert!((p.x - 0.0).abs() < 1e-12 && (p.y + 1.0).abs() < 1e-12, "{p:?}");
    }

    #[test]
    fn seg_seg() {
        let d = dist_seg_seg(P::new(0.0, 0.0), P::new(10.0, 0.0), P::new(0.0, 1.0), P::new(10.0, 1.0));
        assert!((d - 1.0).abs() < 1e-12);
        assert_eq!(dist_seg_seg(P::new(0.0, 0.0), P::new(2.0, 2.0), P::new(0.0, 2.0), P::new(2.0, 0.0)), 0.0);
    }

    #[test]
    fn shape_gap() {
        let a = Shape::capsule(P::new(0.0, 0.0), P::new(10.0, 0.0), 0.125);
        let b = Shape::round_rect(P::new(5.0, 1.0), 1.0, 1.0, 0.0, 0.0);
        assert!((a.gap(&b) - (0.5 - 0.125)).abs() < 1e-12);
        let c = Shape::circle(P::new(5.0, 0.0), 0.2);
        assert!(a.gap(&c) < 0.0);
    }

    #[test]
    fn arc_through_three_points() {
        let pts = arc_points(P::new(1.0, 0.0), P::new(0.0, 1.0), P::new(-1.0, 0.0), 0.001);
        assert!(pts.len() > 10);
        for p in &pts {
            assert!((p.len() - 1.0).abs() < 1e-9);
            assert!(p.y >= -1e-9);
        }
    }
}
