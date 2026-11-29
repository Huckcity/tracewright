//! Exact geometric design-rule check for routed copper.
//!
//! Checks new tracks and vias against every other piece of copper, every
//! drill hole, keepouts and the board edge using exact distances (no grid).

use std::collections::HashMap;

use crate::board::*;
use crate::geom::{point_in_poly, BBox, Shape};

/// Tolerance (mm) absorbed by KiCad's nanometre rounding of our output.
pub const EPS: f64 = 0.0005;

#[derive(Clone, Debug, serde::Serialize)]
pub struct Violation {
    pub kind: &'static str,
    pub at: (f64, f64),
    pub net: String,
    pub other: String,
    pub required: f64,
    pub actual: f64,
    /// Index into the new items (tracks first, then vias).
    #[serde(skip)]
    pub item: usize,
}

#[derive(Clone)]
struct Item {
    shape: Shape,
    layers: LayerMask,
    net: usize,
    /// Drill hole (pads, vias).
    hole: Option<Shape>,
    plated: bool,
    local_clear: Option<f64>,
    /// Index of a new item, if this is one.
    new: Option<usize>,
}

struct Index {
    cell: f64,
    map: HashMap<(i32, i32), Vec<usize>>,
}

impl Index {
    fn new(cell: f64) -> Index {
        Index { cell, map: HashMap::new() }
    }
    fn keys(&self, bb: &BBox) -> impl Iterator<Item = (i32, i32)> {
        let c = self.cell;
        let x0 = (bb.min.x / c).floor() as i32;
        let x1 = (bb.max.x / c).floor() as i32;
        let y0 = (bb.min.y / c).floor() as i32;
        let y1 = (bb.max.y / c).floor() as i32;
        (x0..=x1).flat_map(move |x| (y0..=y1).map(move |y| (x, y)))
    }
    fn insert(&mut self, bb: &BBox, id: usize) {
        let keys: Vec<_> = self.keys(bb).collect();
        for k in keys {
            self.map.entry(k).or_default().push(id);
        }
    }
    fn query(&self, bb: &BBox, out: &mut Vec<usize>) {
        out.clear();
        for k in self.keys(bb) {
            if let Some(v) = self.map.get(&k) {
                out.extend_from_slice(v);
            }
        }
        out.sort_unstable();
        out.dedup();
    }
}

/// Check `tracks` and `vias` (new routing) against the board.
pub fn check(b: &Board, tracks: &[Track], vias: &[Via]) -> Vec<Violation> {
    let mut items: Vec<Item> = Vec::new();
    for p in &b.pads {
        for s in &p.shapes {
            items.push(Item { shape: s.clone(), layers: p.layers, net: p.net, hole: p.hole.clone(), plated: p.plated, local_clear: p.clearance, new: None });
        }
        if p.shapes.is_empty() {
            if let Some(h) = &p.hole {
                items.push(Item {
                    shape: Shape::circle(h.core[0], 0.0),
                    layers: 0,
                    net: p.net,
                    hole: Some(h.clone()),
                    plated: p.plated,
                    local_clear: p.clearance,
                    new: None,
                });
            }
        }
    }
    for t in &b.tracks {
        items.push(Item { shape: t.shape(), layers: 1 << t.layer, net: t.net, hole: None, plated: true, local_clear: None, new: None });
    }
    for v in &b.vias {
        items.push(Item {
            shape: v.shape(),
            layers: v.layers,
            net: v.net,
            hole: Some(Shape::circle(v.at, v.drill / 2.0)),
            plated: true,
            local_clear: None,
            new: None,
        });
    }
    for gr in &b.graphics {
        items.push(Item { shape: gr.shape.clone(), layers: 1 << gr.layer, net: gr.net, hole: None, plated: true, local_clear: None, new: None });
    }
    let first_new = items.len();
    for (i, t) in tracks.iter().enumerate() {
        items.push(Item { shape: t.shape(), layers: 1 << t.layer, net: t.net, hole: None, plated: true, local_clear: None, new: Some(i) });
    }
    for (i, v) in vias.iter().enumerate() {
        items.push(Item {
            shape: v.shape(),
            layers: v.layers,
            net: v.net,
            hole: Some(Shape::circle(v.at, v.drill / 2.0)),
            plated: true,
            local_clear: None,
            new: Some(tracks.len() + i),
        });
    }
    let max_c = b.max_clearance().max(b.rules.hole_to_hole).max(b.rules.hole_clearance) + 1.0;
    let mut idx = Index::new(2.0);
    for (i, it) in items.iter().enumerate() {
        let mut bb = it.shape.bbox();
        if let Some(h) = &it.hole {
            bb = bb.union(&h.bbox());
        }
        idx.insert(&bb, i);
    }
    let mut out = Vec::new();
    let mut cand = Vec::new();
    let name = |n: usize| b.nets[n].name.clone();
    for i in first_new..items.len() {
        let a = &items[i];
        let ni = a.new.unwrap();
        let bb = a.shape.bbox().inflate(max_c);
        idx.query(&bb, &mut cand);
        for &j in &cand {
            if j == i {
                continue;
            }
            let o = &items[j];
            // Avoid reporting new-vs-new twice.
            if o.new.is_some() && j < i {
                continue;
            }
            let at = a.shape.core[0];
            // Copper to copper on shared layers.
            if a.net != o.net || a.net == 0 {
                if a.layers & o.layers != 0 {
                    let req = b.clearance_local(a.net, o.net, o.local_clear);
                    let gap = a.shape.gap(&o.shape);
                    if gap < req - EPS {
                        out.push(Violation {
                            kind: if gap <= 0.0 { "short" } else { "clearance" },
                            at: (at.x, at.y),
                            net: name(a.net),
                            other: name(o.net),
                            required: req,
                            actual: gap,
                            item: ni,
                        });
                        continue;
                    }
                }
                // Copper to a foreign drill hole.
                if let Some(h) = &o.hole {
                    let req = if o.plated { b.rules.hole_clearance } else { b.rules.hole_clearance.max(b.clearance(a.net, o.net)) };
                    if req > 0.0 || !o.plated {
                        let gap = a.shape.gap(h);
                        if gap < req - EPS {
                            out.push(Violation {
                                kind: "hole_clearance",
                                at: (at.x, at.y),
                                net: name(a.net),
                                other: name(o.net),
                                required: req,
                                actual: gap,
                                item: ni,
                            });
                            continue;
                        }
                    }
                }
            }
            // Hole to hole, regardless of net.
            if let (Some(h1), Some(h2)) = (&a.hole, &o.hole) {
                let gap = h1.gap(h2);
                if gap < b.rules.hole_to_hole - EPS {
                    out.push(Violation {
                        kind: "hole_to_hole",
                        at: (at.x, at.y),
                        net: name(a.net),
                        other: name(o.net),
                        required: b.rules.hole_to_hole,
                        actual: gap,
                        item: ni,
                    });
                    continue;
                }
            }
        }
        // Board edge.
        if !b.outline.is_empty() {
            let ec = b.rules.edge_clearance;
            let mut dmin = f64::INFINITY;
            for l in &b.outline {
                let n = l.len();
                for k in 0..n {
                    let d = a.shape.core_dist_seg(l[k], l[(k + 1) % n]) - a.shape.r;
                    dmin = dmin.min(d);
                }
            }
            let inside = b.inside_outline(a.shape.core[0]);
            if !inside || dmin < ec - EPS {
                let at = a.shape.core[0];
                out.push(Violation { kind: "edge_clearance", at: (at.x, at.y), net: name(a.net), other: String::new(), required: ec, actual: dmin, item: ni });
            }
        }
        // Keepouts.
        for ko in &b.keepouts {
            if ko.layers & a.layers == 0 {
                continue;
            }
            let is_via = a.hole.is_some();
            if (is_via && !ko.no_vias && !ko.no_tracks) || (!is_via && !ko.no_tracks) {
                continue;
            }
            let poly = Shape::polygon(ko.poly.clone(), 0.0);
            let inside = a.shape.core.iter().any(|&p| point_in_poly(p, &ko.poly));
            if inside || a.shape.gap(&poly) < -EPS {
                let at = a.shape.core[0];
                out.push(Violation { kind: "keepout", at: (at.x, at.y), net: name(a.net), other: String::new(), required: 0.0, actual: 0.0, item: ni });
            }
        }
    }
    out
}

/// Remove copper that violates rules, net by net, until the result is clean.
/// Returns the names of nets whose new routing was discarded.
pub fn legalise(b: &Board, tracks: &mut Vec<Track>, vias: &mut Vec<Via>) -> Vec<String> {
    let mut dropped = Vec::new();
    for _ in 0..50 {
        let v = check(b, tracks, vias);
        if v.is_empty() {
            break;
        }
        let mut bad_nets: Vec<usize> = v.iter().map(|x| if x.item < tracks.len() { tracks[x.item].net } else { vias[x.item - tracks.len()].net }).collect();
        bad_nets.sort_unstable();
        bad_nets.dedup();
        for &n in &bad_nets {
            dropped.push(b.nets[n].name.clone());
        }
        tracks.retain(|t| !bad_nets.contains(&t.net));
        vias.retain(|x| !bad_nets.contains(&x.net));
    }
    dropped
}

/// Total length of tracks.
pub fn length(tracks: &[Track]) -> f64 {
    tracks.iter().map(|t| t.a.dist(t.b)).sum()
}

/// Incremental checker: static board copper plus items added as routing is
/// finalised. Used to validate stubs and smoothing moves exactly.
pub struct Checker<'a> {
    b: &'a Board,
    items: Vec<Item>,
    idx: Index,
    reach: f64,
}

impl<'a> Checker<'a> {
    pub fn new(b: &'a Board) -> Checker<'a> {
        let mut c =
            Checker { b, items: Vec::new(), idx: Index::new(2.0), reach: b.max_clearance().max(b.rules.hole_to_hole).max(b.rules.hole_clearance) + 1.0 };
        for p in &b.pads {
            for s in &p.shapes {
                c.push(Item { shape: s.clone(), layers: p.layers, net: p.net, hole: p.hole.clone(), plated: p.plated, local_clear: p.clearance, new: None });
            }
            if p.shapes.is_empty() {
                if let Some(h) = &p.hole {
                    c.push(Item {
                        shape: Shape::circle(h.core[0], 0.0),
                        layers: 0,
                        net: p.net,
                        hole: Some(h.clone()),
                        plated: p.plated,
                        local_clear: p.clearance,
                        new: None,
                    });
                }
            }
        }
        for t in &b.tracks {
            c.push(Item { shape: t.shape(), layers: 1 << t.layer, net: t.net, hole: None, plated: true, local_clear: None, new: None });
        }
        for v in &b.vias {
            c.push(Item {
                shape: v.shape(),
                layers: v.layers,
                net: v.net,
                hole: Some(Shape::circle(v.at, v.drill / 2.0)),
                plated: true,
                local_clear: None,
                new: None,
            });
        }
        for gr in &b.graphics {
            c.push(Item { shape: gr.shape.clone(), layers: 1 << gr.layer, net: gr.net, hole: None, plated: true, local_clear: None, new: None });
        }
        c
    }
    fn push(&mut self, it: Item) -> usize {
        let mut bb = it.shape.bbox();
        if let Some(h) = &it.hole {
            bb = bb.union(&h.bbox());
        }
        let id = self.items.len();
        self.idx.insert(&bb, id);
        self.items.push(it);
        id
    }
    pub fn add_track(&mut self, t: &Track) -> usize {
        self.push(Item { shape: t.shape(), layers: 1 << t.layer, net: t.net, hole: None, plated: true, local_clear: None, new: Some(0) })
    }
    pub fn add_via(&mut self, v: &Via) -> usize {
        self.push(Item {
            shape: v.shape(),
            layers: v.layers,
            net: v.net,
            hole: Some(Shape::circle(v.at, v.drill / 2.0)),
            plated: true,
            local_clear: None,
            new: Some(0),
        })
    }
    /// Disable an item (it stays in the index but is ignored).
    pub fn remove(&mut self, id: usize) {
        self.items[id].layers = 0;
        self.items[id].hole = None;
    }
    /// Would a track of `net` with this geometry be legal?
    pub fn track_ok(&self, a: P2, b2: P2, width: f64, layer: usize, net: usize) -> bool {
        let shape = Shape::capsule(a, b2, width / 2.0);
        self.shape_ok(&shape, 1 << layer, net, None)
    }
    /// Debug: describe what blocks a shape (or None if it is legal).
    pub fn why(&self, shape: &Shape, layers: LayerMask, net: usize) -> Option<String> {
        let b = self.b;
        let mut cand = Vec::new();
        self.idx.query(&shape.bbox().inflate(self.reach), &mut cand);
        for &j in &cand {
            let o = &self.items[j];
            if (o.net != net || net == 0) && layers & o.layers != 0 {
                let req = b.clearance_local(net, o.net, o.local_clear);
                let gap = shape.gap(&o.shape);
                if gap < req - EPS {
                    return Some(format!(
                        "copper of net {:?} gap {:.4} < {:.4} (local {:?}) core {:?}",
                        b.nets[o.net].name,
                        gap,
                        req,
                        o.local_clear,
                        &o.shape.core[..o.shape.core.len().min(4)]
                    ));
                }
            }
        }
        if !self.shape_ok(shape, layers, net, None) {
            return Some("edge/keepout/hole".into());
        }
        None
    }

    pub fn shape_ok(&self, shape: &Shape, layers: LayerMask, net: usize, hole: Option<&Shape>) -> bool {
        let b = self.b;
        let mut cand = Vec::new();
        self.idx.query(&shape.bbox().inflate(self.reach), &mut cand);
        for &j in &cand {
            let o = &self.items[j];
            if o.net != net || net == 0 {
                if layers & o.layers != 0 {
                    let req = b.clearance_local(net, o.net, o.local_clear);
                    if shape.gap(&o.shape) < req - EPS {
                        return false;
                    }
                }
                if let Some(h) = &o.hole {
                    let req = if o.plated { b.rules.hole_clearance } else { b.rules.hole_clearance.max(b.clearance(net, o.net)) };
                    if (req > 0.0 || !o.plated) && shape.gap(h) < req - EPS {
                        return false;
                    }
                }
            }
            if let (Some(h1), Some(h2)) = (hole, &o.hole) {
                if h1.gap(h2) < b.rules.hole_to_hole - EPS {
                    return false;
                }
            }
        }
        if !b.outline.is_empty() {
            if !b.inside_outline(shape.core[0]) {
                return false;
            }
            let ec = b.rules.edge_clearance;
            for l in &b.outline {
                let n = l.len();
                for k in 0..n {
                    if shape.core_dist_seg(l[k], l[(k + 1) % n]) - shape.r < ec - EPS {
                        return false;
                    }
                }
            }
        }
        for ko in &b.keepouts {
            if ko.layers & layers == 0 || !(ko.no_tracks || (hole.is_some() && ko.no_vias)) {
                continue;
            }
            if shape.core.iter().any(|&p| point_in_poly(p, &ko.poly)) || shape.gap(&Shape::polygon(ko.poly.clone(), 0.0)) < -EPS {
                return false;
            }
        }
        true
    }
}

type P2 = crate::geom::P;
