//! Routing grid geometry and rasterisation helpers.

use crate::geom::{dist_point_seg, BBox, Shape, P};

#[derive(Clone, Debug)]
pub struct Grid {
    pub origin: P,
    pub pitch: f64,
    pub nx: usize,
    pub ny: usize,
    /// Number of routing layers.
    pub nl: usize,
}

impl Grid {
    #[inline]
    pub fn plane(&self) -> usize {
        self.nx * self.ny
    }
    #[inline]
    pub fn nodes(&self) -> usize {
        self.plane() * self.nl
    }
    #[inline]
    pub fn pt(&self, x: usize, y: usize) -> P {
        P::new(self.origin.x + x as f64 * self.pitch, self.origin.y + y as f64 * self.pitch)
    }
    #[inline]
    pub fn cell_pt(&self, cell: usize) -> P {
        self.pt(cell % self.nx, cell / self.nx)
    }
    #[inline]
    pub fn node(&self, l: usize, x: usize, y: usize) -> usize {
        l * self.plane() + y * self.nx + x
    }
    #[inline]
    pub fn split(&self, node: usize) -> (usize, usize, usize) {
        let pl = self.plane();
        let l = node / pl;
        let c = node % pl;
        (l, c % self.nx, c / self.nx)
    }
    /// Cell coordinate range covering `bb` (clamped to the grid).
    pub fn range(&self, bb: &BBox) -> Option<(usize, usize, usize, usize)> {
        let x0 = ((bb.min.x - self.origin.x) / self.pitch).ceil().max(0.0);
        let y0 = ((bb.min.y - self.origin.y) / self.pitch).ceil().max(0.0);
        let x1 = ((bb.max.x - self.origin.x) / self.pitch).floor().min(self.nx as f64 - 1.0);
        let y1 = ((bb.max.y - self.origin.y) / self.pitch).floor().min(self.ny as f64 - 1.0);
        if x1 < x0 || y1 < y0 {
            return None;
        }
        Some((x0 as usize, y0 as usize, x1 as usize, y1 as usize))
    }
    /// Nearest cell to `p` (clamped).
    pub fn nearest(&self, p: P) -> (usize, usize) {
        let x = ((p.x - self.origin.x) / self.pitch).round().clamp(0.0, self.nx as f64 - 1.0);
        let y = ((p.y - self.origin.y) / self.pitch).round().clamp(0.0, self.ny as f64 - 1.0);
        (x as usize, y as usize)
    }

    /// Visit every cell whose centre lies within `r` of the shape's copper
    /// (i.e. core distance <= shape.r + r).
    pub fn for_shape(&self, s: &Shape, r: f64, mut f: impl FnMut(usize)) {
        let reach = s.r + r;
        let bb = BBox::of_points(&s.core).inflate(reach);
        let Some((x0, y0, x1, y1)) = self.range(&bb) else { return };
        match s.core.len() {
            1 => {
                let c = s.core[0];
                let r2 = reach * reach;
                for y in y0..=y1 {
                    let py = self.origin.y + y as f64 * self.pitch - c.y;
                    for x in x0..=x1 {
                        let px = self.origin.x + x as f64 * self.pitch - c.x;
                        if px * px + py * py <= r2 {
                            f(y * self.nx + x);
                        }
                    }
                }
            }
            2 => {
                let (a, b) = (s.core[0], s.core[1]);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        if dist_point_seg(self.pt(x, y), a, b) <= reach {
                            f(y * self.nx + x);
                        }
                    }
                }
            }
            _ => {
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        if s.core_dist_point(self.pt(x, y)) <= reach {
                            f(y * self.nx + x);
                        }
                    }
                }
            }
        }
    }

    /// Visit every cell within `r` of segment `a..b`.
    #[inline]
    pub fn for_capsule(&self, a: P, b: P, r: f64, mut f: impl FnMut(usize)) {
        let mut bb = BBox::of_points(&[a, b]);
        bb = bb.inflate(r);
        let Some((x0, y0, x1, y1)) = self.range(&bb) else { return };
        let ab = b - a;
        let l2 = ab.len2();
        let r2 = r * r;
        for y in y0..=y1 {
            let py = self.origin.y + y as f64 * self.pitch;
            for x in x0..=x1 {
                let p = P::new(self.origin.x + x as f64 * self.pitch, py);
                let ap = p - a;
                let t = if l2 > 0.0 { (ap.dot(ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
                let d = ap - ab * t;
                if d.len2() <= r2 {
                    f(y * self.nx + x);
                }
            }
        }
    }

    /// Visit cells whose centres lie inside polygon `poly` (even-odd),
    /// using a scanline fill.
    pub fn for_polygon_fill(&self, polys: &[&[P]], mut f: impl FnMut(usize)) {
        let mut xs: Vec<f64> = Vec::new();
        for y in 0..self.ny {
            let py = self.origin.y + y as f64 * self.pitch;
            xs.clear();
            for poly in polys {
                let n = poly.len();
                for i in 0..n {
                    let (p, q) = (poly[i], poly[(i + 1) % n]);
                    if (p.y > py) != (q.y > py) {
                        xs.push(p.x + (py - p.y) * (q.x - p.x) / (q.y - p.y));
                    }
                }
            }
            if xs.len() < 2 {
                continue;
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            for pair in xs.chunks(2) {
                if pair.len() < 2 {
                    break;
                }
                let x0 = ((pair[0] - self.origin.x) / self.pitch).ceil().max(0.0) as i64;
                let x1 = ((pair[1] - self.origin.x) / self.pitch).floor().min(self.nx as f64 - 1.0) as i64;
                for x in x0..=x1 {
                    f(y * self.nx + x as usize);
                }
            }
        }
    }
}
