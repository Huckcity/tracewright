//! Format-neutral board model the router works on.

use crate::geom::{BBox, Shape, P};

pub type LayerMask = u64;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LayerKind {
    Signal,
    Power,
    Mixed,
    Jumper,
}

#[derive(Clone, Debug)]
pub struct Layer {
    pub name: String,
    pub kind: LayerKind,
}

#[derive(Clone, Debug)]
pub struct NetClass {
    pub name: String,
    pub clearance: f64,
    pub track_width: f64,
    pub via_diameter: f64,
    pub via_drill: f64,
}

#[derive(Clone, Debug)]
pub struct Net {
    pub name: String,
    /// File-level net number (KiCad ≤ 9); 0 when the file names nets only.
    pub code: i64,
    pub class: usize,
}

#[derive(Clone, Debug)]
pub struct Pad {
    pub net: usize,
    pub reference: String,
    pub number: String,
    pub pos: P,
    /// Copper outline(s) of the pad (custom pads have several).
    pub shapes: Vec<Shape>,
    pub layers: LayerMask,
    /// Drill hole outline (round or slot), if plated or not.
    pub hole: Option<Shape>,
    pub plated: bool,
    /// Local clearance override.
    pub clearance: Option<f64>,
}

impl Pad {
    pub fn bbox(&self) -> BBox {
        let mut b = BBox::EMPTY;
        for s in &self.shapes {
            b = b.union(&s.bbox());
        }
        if let Some(h) = &self.hole {
            b = b.union(&h.bbox());
        }
        b
    }
    pub fn is_smd(&self) -> bool {
        self.hole.is_none()
    }
    /// True if the pad has copper on `layer`.
    pub fn on(&self, layer: usize) -> bool {
        self.layers & (1 << layer) != 0 && !self.shapes.is_empty()
    }
    /// Distance from `p` to the pad copper's core (0 inside the core).
    pub fn copper_contains(&self, p: P, margin: f64) -> bool {
        self.shapes.iter().any(|s| s.core_dist_point(p) <= s.r - margin)
    }
}

#[derive(Clone, Debug)]
pub struct Track {
    pub a: P,
    pub b: P,
    pub width: f64,
    pub layer: usize,
    pub net: usize,
}

impl Track {
    pub fn shape(&self) -> Shape {
        Shape::capsule(self.a, self.b, self.width / 2.0)
    }
}

#[derive(Clone, Debug)]
pub struct Via {
    pub at: P,
    pub diameter: f64,
    pub drill: f64,
    pub net: usize,
    /// Copper layers the via connects (through vias: all).
    pub layers: LayerMask,
}

impl Via {
    pub fn shape(&self) -> Shape {
        Shape::circle(self.at, self.diameter / 2.0)
    }
}

/// Graphic copper with no net (logos, copper text boxes, net ties).
#[derive(Clone, Debug)]
pub struct CopperGraphic {
    pub shape: Shape,
    pub layer: usize,
    pub net: usize,
}

#[derive(Clone, Debug)]
pub struct Keepout {
    pub poly: Vec<P>,
    pub layers: LayerMask,
    pub no_tracks: bool,
    pub no_vias: bool,
    pub no_pour: bool,
}

#[derive(Clone, Debug)]
pub struct Zone {
    pub net: usize,
    pub layers: LayerMask,
    pub poly: Vec<P>,
    /// Clearance from the fill to other nets.
    pub clearance: f64,
    pub min_thickness: f64,
    pub priority: i64,
    /// How pads join the fill: 0 = not at all, 1 = thermal, through-hole
    /// pads only, 2 = thermal relief, 3 = solid.
    pub pad_connect: u8,
    pub thermal_gap: f64,
    pub thermal_spoke: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Rules {
    pub min_clearance: f64,
    pub min_track_width: f64,
    pub min_via_diameter: f64,
    pub min_via_drill: f64,
    pub min_annular: f64,
    pub edge_clearance: f64,
    pub hole_clearance: f64,
    pub hole_to_hole: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Board {
    pub layers: Vec<Layer>,
    pub nets: Vec<Net>,
    pub classes: Vec<NetClass>,
    pub pads: Vec<Pad>,
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    pub graphics: Vec<CopperGraphic>,
    pub keepouts: Vec<Keepout>,
    pub zones: Vec<Zone>,
    /// Closed outline loops from Edge.Cuts (outer boundary and cutouts).
    pub outline: Vec<Vec<P>>,
    pub rules: Rules,
    pub warnings: Vec<String>,
}

impl Board {
    pub fn layer_index(&self, name: &str) -> Option<usize> {
        self.layers.iter().position(|l| l.name == name)
    }
    pub fn all_layers(&self) -> LayerMask {
        if self.layers.len() >= 64 {
            !0
        } else {
            (1u64 << self.layers.len()) - 1
        }
    }
    pub fn net_index(&self, name: &str) -> Option<usize> {
        self.nets.iter().position(|n| n.name == name)
    }
    pub fn class_of(&self, net: usize) -> &NetClass {
        &self.classes[self.nets[net].class]
    }
    /// Clearance required between copper of nets `a` and `b`.
    pub fn clearance(&self, a: usize, b: usize) -> f64 {
        let ca = self.class_of(a).clearance;
        let cb = self.class_of(b).clearance;
        ca.max(cb).max(self.rules.min_clearance)
    }
    /// Clearance between copper of `net` and an item of `other` whose own
    /// clearance may be overridden locally (KiCad: a local clearance replaces
    /// the item's net-class value; a pair needs the larger of the two).
    pub fn clearance_local(&self, net: usize, other: usize, other_local: Option<f64>) -> f64 {
        let mine = self.class_of(net).clearance;
        let theirs = other_local.unwrap_or_else(|| self.class_of(other).clearance);
        mine.max(theirs).max(self.rules.min_clearance)
    }
    pub fn max_clearance(&self) -> f64 {
        self.classes.iter().map(|c| c.clearance).fold(self.rules.min_clearance, f64::max)
    }
    pub fn bbox(&self) -> BBox {
        let mut b = BBox::EMPTY;
        for l in &self.outline {
            for &p in l {
                b.add(p);
            }
        }
        if b.is_empty() {
            for p in &self.pads {
                b = b.union(&p.bbox());
            }
        }
        b
    }
    /// True if `p` lies inside the board outline (even-odd over all loops).
    pub fn inside_outline(&self, p: P) -> bool {
        if self.outline.is_empty() {
            return true;
        }
        let mut inside = false;
        for l in &self.outline {
            if crate::geom::point_in_poly(p, l) {
                inside = !inside;
            }
        }
        inside
    }
    /// Distance from `p` to the nearest board edge.
    pub fn edge_dist(&self, p: P) -> f64 {
        let mut d = f64::INFINITY;
        for l in &self.outline {
            let n = l.len();
            for i in 0..n {
                d = d.min(crate::geom::dist_point_seg(p, l[i], l[(i + 1) % n]));
            }
        }
        d
    }
    /// Layers that the router may use by default: the outer layers (they
    /// carry the pads, whatever their type) and inner signal/mixed layers.
    /// Inner "power" layers are left to their planes.
    pub fn routable_layers(&self) -> LayerMask {
        let mut m = 0;
        let n = self.layers.len();
        for (i, l) in self.layers.iter().enumerate() {
            let outer = i == 0 || i + 1 == n;
            if outer || matches!(l.kind, LayerKind::Signal | LayerKind::Mixed) {
                m |= 1 << i;
            }
        }
        if m == 0 {
            self.all_layers()
        } else {
            m
        }
    }
}
