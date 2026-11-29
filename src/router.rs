//! The routing engine: multi-layer octilinear maze routing with negotiated
//! congestion (PathFinder-style rip-up and reroute).
//!
//! Legality model
//! --------------
//! Every routing class `k` (distinct track width / via / clearance combo)
//! gets its own maps, each answering "may a centreline / via centre of class
//! `k` sit at this grid cell?":
//!
//! * `st_track[k]`, `st_via[k]` — static obstacles (pads, existing copper,
//!   board edge, keepouts). A cell holds `FREE`, `BLOCK`, or `net + 1` for
//!   cells only that net may use (its own pads' clearance halo).
//! * `dy_track[k]`, `dy_via[k]` — counts of *routed* foreign copper whose
//!   clearance zone covers the cell. Routing a net first removes its own
//!   stamps, so any count > 0 is a conflict with another net.
//!
//! All inflation radii include `margin = pitch·√2/2`, so a straight or
//! diagonal move between two legal cells is legal along its whole length
//! (the distance to any obstacle is 1-Lipschitz along the move).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::time::Instant;

use crate::board::*;
use crate::geom::{BBox, Shape, P};
use crate::grid::Grid;

pub const FREE: u32 = 0;
pub const BLOCK: u32 = u32::MAX;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZoneMode {
    /// Estimate each zone's fill; pads join it with short stubs and vias,
    /// and fill islands are stitched together after routing.
    Auto,
    /// Route zone nets with tracks like any other net.
    Ignore,
    /// Leave nets that own a zone to the pour entirely.
    Skip,
}

#[derive(Clone, Debug)]
pub struct Params {
    /// Grid pitch in mm (auto when `None`).
    pub pitch: Option<f64>,
    /// Board layers the router may draw tracks on (auto when `None`).
    pub layers: Option<LayerMask>,
    /// Cost of one via, in millimetres of track.
    pub via_cost: f64,
    /// Cost multiplier for running against a layer's preferred direction.
    pub wrong_way: f64,
    /// Cost multiplier for diagonal runs.
    pub diagonal: f64,
    /// Maximum negotiated-congestion iterations.
    pub max_iters: usize,
    /// Wall-clock budget in seconds.
    pub time_limit: f64,
    /// Nets never to route (by name).
    pub skip_nets: Vec<String>,
    /// Only route these nets (by name) when non-empty.
    pub only_nets: Vec<String>,
    /// How copper zones (pours, planes) take part in routing.
    pub zones: ZoneMode,
    pub verbose: bool,
    /// A* heuristic weight (1.0 = optimal paths, larger = faster).
    pub astar_weight: f64,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            pitch: None,
            layers: None,
            via_cost: 2.0,
            wrong_way: 1.6,
            diagonal: 1.15,
            max_iters: 60,
            time_limit: 600.0,
            skip_nets: vec![],
            only_nets: vec![],
            zones: ZoneMode::Auto,
            verbose: false,
            astar_weight: 1.25,
        }
    }
}

/// A distinct combination of routing dimensions.
#[derive(Clone, Debug, PartialEq)]
pub struct RClass {
    pub width: f64,
    pub via_d: f64,
    pub via_drill: f64,
    pub clearance: f64,
}

#[derive(Clone, Debug)]
pub struct Terminal {
    /// Grid nodes that touch this terminal's copper.
    pub nodes: Vec<u32>,
    pub center: P,
    pub label: String,
    /// Copper of the terminal: (shapes, layers, is_zone).
    pub raw: Vec<(Vec<Shape>, LayerMask, bool)>,
    /// Extra grid nodes (zone fill islands, routed copper).
    pub fixed: Vec<u32>,
}

#[derive(Clone, Debug)]
pub struct Job {
    pub net: usize,
    pub class: usize,
    pub terminals: Vec<Terminal>,
    pub bbox: BBox,
    /// Terminals found statically unreachable (never retried).
    pub dead: Vec<bool>,
    pub dead_before: Vec<bool>,
    /// Neck-down already attempted.
    pub necked: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Geo {
    /// (a, b, routing layer)
    pub segs: Vec<(P, P, usize)>,
    pub vias: Vec<P>,
}

#[derive(Clone, Debug, Default)]
pub struct NetState {
    pub paths: Vec<Vec<u32>>,
    pub geo: Geo,
    /// Indices of terminals that could not be connected.
    pub failed: Vec<usize>,
    pub stamped: bool,
    pub conflict_nodes: usize,
    pub start: Option<usize>,
}

#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct Stats {
    pub nets_total: usize,
    pub connections_total: usize,
    pub connections_routed: usize,
    pub iterations: usize,
    pub vias: usize,
    pub track_length_mm: f64,
    pub seconds: f64,
    pub pitch: f64,
    pub grid: (usize, usize, usize),
    pub unrouted: Vec<String>,
}

pub struct Engine<'a> {
    pub b: &'a Board,
    pub p: Params,
    pub g: Grid,
    /// Routing layer index → board layer index.
    pub rl: Vec<usize>,
    pub classes: Vec<RClass>,
    /// Board net → routing class.
    pub net_class: Vec<usize>,
    /// Routing class → its neck-down variant.
    pub neck_of: Vec<Option<usize>>,
    /// Zone → class used to estimate its fill.
    pub zone_class: Vec<usize>,
    /// Grid layer may carry tracks (false: via-only plane layer).
    pub planar: Vec<bool>,
    /// Preferred direction per layer (true = horizontal).
    pub hpref: Vec<bool>,
    pub n_planar: usize,
    pub margin: f64,
    pub st_track: Vec<Vec<u32>>,
    pub st_via: Vec<Vec<u32>>,
    pub dy_track: Vec<Vec<u16>>,
    pub dy_via: Vec<Vec<u16>>,
    pub hist: Vec<f32>,
    pub hist_via: Vec<f32>,
    pub jobs: Vec<Job>,
    pub state: Vec<NetState>,
    // search scratch
    gcost: Vec<f32>,
    gen: Vec<u32>,
    closed: Vec<u32>,
    parent: Vec<u32>,
    tmark: Vec<u32>,
    cur_gen: u32,
    cur_tgen: u32,
    pub pres_fac: f32,
    pub strict: bool,
    /// (searches, failed searches, pops, pops in failed searches)
    pub prof: (usize, usize, usize, usize),
}

fn mark(cell: &mut u32, net: usize) {
    let v = net as u32 + 1;
    if net == 0 {
        *cell = BLOCK;
    } else if *cell == FREE {
        *cell = v;
    } else if *cell != v {
        *cell = BLOCK;
    }
}

/// Choose a grid pitch and origin that suit the board's features.
pub fn choose_grid(b: &Board, classes: &[RClass], nl: usize, pitch: Option<f64>) -> Grid {
    let bb = {
        let mut bb = b.bbox();
        for p in &b.pads {
            bb = bb.union(&p.bbox());
        }
        bb.inflate(0.5)
    };
    let target = classes.iter().map(|c| (c.width + c.clearance) / 4.0).fold(f64::INFINITY, f64::min).clamp(0.025, 0.25);
    let cands = [0.25, 0.2, 0.127, 0.1, 0.0635, 0.05, 0.03175, 0.025];
    let area = bb.width() * bb.height();
    let max_nodes = 80e6;
    let mut best: Option<(f64, f64, P)> = None;
    let pick: Vec<f64> = match pitch {
        Some(p) => vec![p],
        None => cands.iter().copied().filter(|&c| c <= target + 1e-9).take(3).collect(),
    };
    let pick = if pick.is_empty() { vec![0.025] } else { pick };
    for &pt in &pick {
        // memory guard
        if pitch.is_none() && area / (pt * pt) * nl as f64 > max_nodes && pt != pick[0] {
            continue;
        }
        let (ox, oy, score) = align(b, pt);
        let s = score - (pick.iter().position(|&q| q == pt).unwrap() as f64) * 0.02;
        if best.map(|(bs, _, _)| s > bs).unwrap_or(true) {
            best = Some((s, pt, P::new(ox, oy)));
        }
    }
    let (_, mut pitch, res) = best.unwrap();
    while area / (pitch * pitch) * nl as f64 > max_nodes * 1.5 {
        pitch *= 1.25;
    }
    let ox = bb.min.x - ((bb.min.x - res.x) / pitch).rem_euclid(1.0) * pitch;
    let oy = bb.min.y - ((bb.min.y - res.y) / pitch).rem_euclid(1.0) * pitch;
    let nx = ((bb.max.x - ox) / pitch).ceil() as usize + 1;
    let ny = ((bb.max.y - oy) / pitch).ceil() as usize + 1;
    Grid { origin: P::new(ox, oy), pitch, nx, ny, nl }
}

/// Best grid offset for pitch `p` (by pad-centre alignment) and the aligned fraction.
fn align(b: &Board, p: f64) -> (f64, f64, f64) {
    use std::collections::HashMap;
    let q = |v: f64| ((v.rem_euclid(p)) / p * 1000.0).round() as i64 % 1000;
    let mut hx: HashMap<i64, usize> = HashMap::new();
    let mut hy: HashMap<i64, usize> = HashMap::new();
    let smd: Vec<&Pad> = b.pads.iter().filter(|pd| pd.net != 0).collect();
    for pd in &smd {
        *hx.entry(q(pd.pos.x)).or_default() += 1;
        *hy.entry(q(pd.pos.y)).or_default() += 1;
    }
    let bx = hx.iter().max_by_key(|e| (e.1, -e.0)).map(|e| (*e.0, *e.1)).unwrap_or((0, 0));
    let by = hy.iter().max_by_key(|e| (e.1, -e.0)).map(|e| (*e.0, *e.1)).unwrap_or((0, 0));
    let n = smd.len().max(1) as f64;
    (bx.0 as f64 / 1000.0 * p, by.0 as f64 / 1000.0 * p, (bx.1 + by.1) as f64 / (2.0 * n))
}

impl<'a> Engine<'a> {
    pub fn new(b: &'a Board, p: Params) -> Engine<'a> {
        let route_mask = p.layers.unwrap_or_else(|| b.routable_layers()) & b.all_layers();
        // Every copper layer is in the grid; layers outside the routing set
        // are "via-only" (planes): reachable by vias, no tracks drawn on them.
        let rl: Vec<usize> = (0..b.layers.len()).collect();
        let planar: Vec<bool> = (0..b.layers.len()).map(|i| route_mask & (1 << i) != 0).collect();
        let mut hpref = vec![true; b.layers.len()];
        {
            let mut rank = 0;
            for i in 0..b.layers.len() {
                if planar[i] {
                    hpref[i] = rank % 2 == 0;
                    rank += 1;
                }
            }
        }
        // Routing classes.
        let mut classes: Vec<RClass> = Vec::new();
        let mut net_class = vec![0usize; b.nets.len()];
        for (ni, n) in b.nets.iter().enumerate() {
            let c = &b.classes[n.class];
            let rc = RClass {
                width: c.track_width.max(b.rules.min_track_width),
                via_d: c.via_diameter,
                via_drill: c.via_drill,
                clearance: c.clearance.max(b.rules.min_clearance),
            };
            let idx = match classes.iter().position(|x| *x == rc) {
                Some(i) => i,
                None => {
                    classes.push(rc);
                    classes.len() - 1
                }
            };
            net_class[ni] = idx;
        }
        // Neck-down variants: the same class at the narrowest allowed width.
        let base_n = classes.len();
        let min_w = classes.iter().map(|c| c.width).fold(f64::INFINITY, f64::min);
        let neck_w = if b.rules.min_track_width > 0.0 { b.rules.min_track_width.max(min_w.min(b.rules.min_track_width.max(0.0))) } else { min_w };
        let neck_w = neck_w.max(b.rules.min_track_width);
        let mut neck_of: Vec<Option<usize>> = vec![None; base_n];
        for k in 0..base_n {
            if classes[k].width > neck_w + 1e-9 {
                let rc = RClass { width: neck_w, ..classes[k].clone() };
                let idx = match classes.iter().position(|x| *x == rc) {
                    Some(i) => i,
                    None => {
                        classes.push(rc);
                        classes.len() - 1
                    }
                };
                neck_of[k] = Some(idx);
            }
        }
        neck_of.resize(classes.len(), None);
        // Zone-fill classes: a "track" of the zone's minimum thickness at the
        // zone's clearance approximates where KiCad's fill will land.
        let mut zone_class = vec![usize::MAX; b.zones.len()];
        if p.zones == ZoneMode::Auto {
            for (zi, z) in b.zones.iter().enumerate() {
                if z.net == 0 {
                    continue;
                }
                let base = classes[net_class[z.net]].clone();
                let rc = RClass { width: z.min_thickness.max(0.05), via_d: base.via_d, via_drill: base.via_drill, clearance: z.clearance.max(base.clearance) };
                zone_class[zi] = match classes.iter().position(|x| *x == rc) {
                    Some(i) => i,
                    None => {
                        classes.push(rc);
                        classes.len() - 1
                    }
                };
            }
        }
        neck_of.resize(classes.len(), None);
        let n_route = route_mask.count_ones() as usize;
        let g = choose_grid(b, &classes, rl.len().max(n_route), p.pitch);
        // Discretisation margin. Every forbidden region is a union of discs of
        // radius >= r_min (an inflation by at least half the narrowest track),
        // so a straight move of length L between two legal cells can cut into
        // one by at most the sagitta L²/(8·r_min); the longest move is the
        // diagonal, L = pitch·√2. Plus a little for nanometre rounding.
        let r_min = classes.iter().map(|c| c.width / 2.0).fold(f64::INFINITY, f64::min).max(0.01);
        let margin = (g.pitch * g.pitch / (4.0 * r_min)).min(g.pitch * std::f64::consts::FRAC_1_SQRT_2) + 0.0015;
        let nodes = g.nodes();
        let plane = g.plane();
        let nk = classes.len();
        let mut e = Engine {
            b,
            p,
            rl,
            classes,
            net_class,
            neck_of,
            zone_class,
            n_planar: planar.iter().filter(|&&x| x).count(),
            planar,
            hpref,
            margin,
            st_track: vec![vec![FREE; nodes]; nk],
            st_via: vec![vec![FREE; plane]; nk],
            dy_track: vec![vec![0u16; nodes]; nk],
            dy_via: vec![vec![0u16; plane]; nk],
            hist: vec![0.0; nodes],
            hist_via: vec![0.0; plane],
            jobs: vec![],
            state: vec![],
            gcost: vec![0.0; nodes],
            gen: vec![0; nodes],
            closed: vec![0; nodes],
            parent: vec![0; nodes],
            tmark: vec![0; nodes],
            cur_gen: 0,
            cur_tgen: 0,
            pres_fac: 0.5,
            strict: false,
            prof: (0, 0, 0, 0),
            g,
        };
        e.build_static();
        e
    }

    fn rlayer_of(&self, board_layer: usize) -> Option<usize> {
        self.rl.iter().position(|&l| l == board_layer)
    }

    /// Rasterise every fixed obstacle into the static maps.
    fn build_static(&mut self) {
        let b = self.b;
        let g = self.g.clone();
        let plane = g.plane();
        let m = self.margin;
        let nl_board = b.layers.len();
        let classes = self.classes.clone();
        let hole_clear = b.rules.hole_clearance;
        let h2h = b.rules.hole_to_hole;
        for (k, rc) in classes.iter().enumerate() {
            let w2 = rc.width / 2.0;
            let v2 = rc.via_d / 2.0;
            let clr = |net: usize| -> f64 {
                if net == 0 {
                    rc.clearance.max(b.rules.min_clearance)
                } else {
                    rc.clearance.max(b.class_of(net).clearance).max(b.rules.min_clearance)
                }
            };
            let st = &mut self.st_track[k];
            let sv = &mut self.st_via[k];
            // Pads.
            for pad in &b.pads {
                let c = clr(pad.net).max(pad.clearance.unwrap_or(0.0));
                for bl in 0..nl_board {
                    if pad.layers & (1 << bl) == 0 {
                        continue;
                    }
                    for s in &pad.shapes {
                        if let Some(li) = self.rl.iter().position(|&l| l == bl) {
                            let base = li * plane;
                            g.for_shape(s, w2 + c + m, |cell| mark(&mut st[base + cell], pad.net));
                        }
                        // Vias keep clearance from other nets' pads, may touch
                        // their own net's pads, but never put a drill in a pad.
                        g.for_shape(s, v2 + c + m, |cell| mark(&mut sv[cell], pad.net));
                        g.for_shape(s, rc.via_drill / 2.0 + 0.05 + m, |cell| sv[cell] = BLOCK);
                    }
                }
                if let Some(h) = &pad.hole {
                    // Copper of other nets keeps hole clearance from the drill.
                    let hc = if pad.plated { hole_clear } else { hole_clear.max(c) };
                    for li in 0..self.rl.len() {
                        let base = li * plane;
                        g.for_shape(h, w2 + hc + m, |cell| mark(&mut st[base + cell], if pad.plated { pad.net } else { 0 }));
                    }
                    g.for_shape(h, rc.via_drill / 2.0 + h2h + m, |cell| sv[cell] = BLOCK);
                    g.for_shape(h, v2 + hc + m, |cell| sv[cell] = BLOCK);
                }
            }
            // Existing tracks, vias, copper graphics.
            for t in &b.tracks {
                let c = clr(t.net);
                let s = t.shape();
                if let Some(li) = self.rl.iter().position(|&l| l == t.layer) {
                    let base = li * plane;
                    g.for_shape(&s, w2 + c + m, |cell| mark(&mut st[base + cell], t.net));
                }
                g.for_shape(&s, v2 + c + m, |cell| mark(&mut sv[cell], t.net));
            }
            for v in &b.vias {
                let c = clr(v.net);
                let s = v.shape();
                for li in 0..self.rl.len() {
                    if v.layers & (1 << self.rl[li]) != 0 {
                        let base = li * plane;
                        g.for_shape(&s, w2 + c + m, |cell| mark(&mut st[base + cell], v.net));
                    }
                }
                g.for_shape(&s, v2 + c + m, |cell| mark(&mut sv[cell], v.net));
                let hs = Shape::circle(v.at, v.drill / 2.0);
                g.for_shape(&hs, rc.via_drill / 2.0 + h2h + m, |cell| sv[cell] = BLOCK);
            }
            for gr in &b.graphics {
                let c = clr(gr.net);
                if let Some(li) = self.rl.iter().position(|&l| l == gr.layer) {
                    let base = li * plane;
                    g.for_shape(&gr.shape, w2 + c + m, |cell| mark(&mut st[base + cell], gr.net));
                }
                g.for_shape(&gr.shape, v2 + c + m, |cell| mark(&mut sv[cell], gr.net));
            }
            // Keepouts.
            for ko in &b.keepouts {
                let poly: &[P] = &ko.poly;
                for li in 0..self.rl.len() {
                    if ko.no_tracks && ko.layers & (1 << self.rl[li]) != 0 {
                        let base = li * plane;
                        g.for_polygon_fill(&[poly], |cell| st[base + cell] = BLOCK);
                        let n = poly.len();
                        for i in 0..n {
                            g.for_capsule(poly[i], poly[(i + 1) % n], w2 + m, |cell| st[base + cell] = BLOCK);
                        }
                    }
                }
                if ko.no_vias || (ko.no_tracks && ko.layers & self.b.all_layers() != 0) {
                    g.for_polygon_fill(&[poly], |cell| sv[cell] = BLOCK);
                    let n = poly.len();
                    for i in 0..n {
                        g.for_capsule(poly[i], poly[(i + 1) % n], v2 + m, |cell| sv[cell] = BLOCK);
                    }
                }
            }
            // Board outline: everything outside, and an edge-clearance band.
            if !b.outline.is_empty() {
                let mut inside = vec![false; plane];
                let polys: Vec<&[P]> = b.outline.iter().map(|l| l.as_slice()).collect();
                g.for_polygon_fill(&polys, |cell| inside[cell] = !inside[cell]);
                // for_polygon_fill already applies even-odd across loops per row,
                // so a single toggle is correct.
                let ec = b.rules.edge_clearance.max(0.0);
                for cell in 0..plane {
                    if !inside[cell] {
                        sv[cell] = BLOCK;
                        for li in 0..self.rl.len() {
                            st[li * plane + cell] = BLOCK;
                        }
                    }
                }
                for l in &b.outline {
                    let n = l.len();
                    for i in 0..n {
                        let (a, c) = (l[i], l[(i + 1) % n]);
                        for li in 0..self.rl.len() {
                            let base = li * plane;
                            g.for_capsule(a, c, w2 + ec + m, |cell| st[base + cell] = BLOCK);
                        }
                        g.for_capsule(a, c, v2 + ec + m, |cell| sv[cell] = BLOCK);
                    }
                }
            }
            // Grid border cells are never usable (keeps neighbour math simple).
            for x in 0..g.nx {
                for y in [0, g.ny - 1] {
                    sv[y * g.nx + x] = BLOCK;
                    for li in 0..self.rl.len() {
                        st[li * plane + y * g.nx + x] = BLOCK;
                    }
                }
            }
            for y in 0..g.ny {
                for x in [0, g.nx - 1] {
                    sv[y * g.nx + x] = BLOCK;
                    for li in 0..self.rl.len() {
                        st[li * plane + y * g.nx + x] = BLOCK;
                    }
                }
            }
        }
    }

    #[inline]
    fn track_ok_static(&self, k: usize, node: usize, net: usize) -> bool {
        let v = self.st_track[k][node];
        v == FREE || v == net as u32 + 1
    }
    #[inline]
    fn via_ok_static(&self, k: usize, cell: usize, net: usize) -> bool {
        let v = self.st_via[k][cell];
        (v == FREE || v == net as u32 + 1) && (0..self.g.nl).all(|l| self.track_ok_static(k, l * self.g.plane() + cell, net))
    }

    // ---- terminals ----------------------------------------------------------

    /// Build routing jobs: one per net with two or more unconnected islands.
    pub fn build_jobs(&mut self) {
        let b = self.b;
        let g = self.g.clone();
        let plane = g.plane();
        let nets = b.nets.len();
        let mut pads_of: Vec<Vec<usize>> = vec![vec![]; nets];
        for (i, p) in b.pads.iter().enumerate() {
            if p.net != 0 && !p.shapes.is_empty() {
                pads_of[p.net].push(i);
            }
        }
        let mut tracks_of: Vec<Vec<usize>> = vec![vec![]; nets];
        for (i, t) in b.tracks.iter().enumerate() {
            tracks_of[t.net].push(i);
        }
        let mut vias_of: Vec<Vec<usize>> = vec![vec![]; nets];
        for (i, v) in b.vias.iter().enumerate() {
            vias_of[v.net].push(i);
        }
        let mut zones_of: Vec<Vec<usize>> = vec![vec![]; nets];
        for (i, z) in b.zones.iter().enumerate() {
            zones_of[z.net].push(i);
        }
        let mut jobs = Vec::new();
        for net in 1..nets {
            let name = &b.nets[net].name;
            if self.p.skip_nets.iter().any(|s| s == name) {
                continue;
            }
            if !self.p.only_nets.is_empty() && !self.p.only_nets.iter().any(|s| s == name) {
                continue;
            }
            if self.p.zones == ZoneMode::Skip && !zones_of[net].is_empty() {
                continue;
            }
            let zone_items = if self.p.zones == ZoneMode::Auto { zones_of[net].len() } else { 0 };
            if pads_of[net].len() + tracks_of[net].len() + vias_of[net].len() + zone_items < 2 {
                continue;
            }
            let k = self.net_class[net];
            let terminals = self.make_terminals(net, k, &[]);
            // Zone nets stay in play even when their pour joins everything up
            // front: other nets may split it later.
            let zone_net = self.is_zone_net(net);
            if terminals.len() < 2 && !(zone_net && !terminals.is_empty()) {
                continue;
            }
            let mut bbox = BBox::EMPTY;
            for t in &terminals {
                bbox.add(t.center);
            }
            let nt = terminals.len();
            jobs.push(Job { net, class: k, terminals, bbox, dead: vec![false; nt], dead_before: vec![false; nt], necked: false });
        }
        // Short nets first.
        jobs.sort_by(|a, c| (a.bbox.width() + a.bbox.height()).partial_cmp(&(c.bbox.width() + c.bbox.height())).unwrap());
        self.state = vec![NetState::default(); jobs.len()];
        self.jobs = jobs;
    }

    /// All usable nodes of a terminal for class `k`.
    pub fn term_nodes(&self, k: usize, net: usize, t: &Terminal) -> Vec<u32> {
        let mut nodes = self.terminal_nodes(k, net, &t.raw);
        for &n in &t.fixed {
            if self.track_ok_static(k, n as usize, net) && (!self.strict || self.dy_track[k][n as usize] == 0) {
                nodes.push(n);
            }
        }
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    }

    /// Fill islands of `net`'s zones as they would be poured around the
    /// copper currently in the maps (the net's own stamps must be removed).
    /// Returns (nodes, pad-connect mode) per island.
    pub fn zone_islands(&self, net: usize) -> Vec<(Vec<u32>, u8)> {
        let b = self.b;
        let g = &self.g;
        let plane = g.plane();
        let mut out = Vec::new();
        let zs: Vec<usize> = (0..b.zones.len()).filter(|&i| b.zones[i].net == net && self.zone_class[i] != usize::MAX).collect();
        if zs.is_empty() {
            return out;
        }
        let own = net as u32 + 1;
        let mut cand = vec![0u8; plane];
        for l in 0..g.nl {
            let mut any = false;
            let mut mode = 2u8;
            for &zi in &zs {
                let z = &b.zones[zi];
                if z.layers & (1 << self.rl[l]) == 0 {
                    continue;
                }
                any = true;
                mode = mode.min(z.pad_connect);
                let kz = self.zone_class[zi];
                let base = l * plane;
                let st = &self.st_track[kz];
                let dt = &self.dy_track[kz];
                let poly: &[P] = &z.poly;
                g.for_polygon_fill(&[poly], |c| {
                    let v = st[base + c];
                    if (v == FREE || v == own) && dt[base + c] == 0 {
                        cand[c] = 1;
                    }
                });
            }
            if !any {
                continue;
            }
            // Thermal relief rings around the net's own pads hold no fill
            // (the spokes are checked separately when joining pads).
            for &zi in &zs {
                let z = &b.zones[zi];
                if z.layers & (1 << self.rl[l]) == 0 || z.pad_connect == 3 {
                    continue;
                }
                for pad in b.pads.iter().filter(|p| p.net == net && p.on(self.rl[l])) {
                    let thermal = z.pad_connect == 2 || (z.pad_connect == 1 && pad.hole.is_some());
                    let ring = if thermal { z.thermal_gap } else { z.clearance };
                    for sh in &pad.shapes {
                        g.for_shape(sh, ring + z.min_thickness / 2.0, |c| cand[c] = 0);
                    }
                }
            }
            // 4-connected components.
            let mut stack = Vec::new();
            for c0 in 0..plane {
                if cand[c0] != 1 {
                    continue;
                }
                cand[c0] = 2;
                stack.push(c0);
                let mut isl = Vec::new();
                while let Some(c) = stack.pop() {
                    isl.push((l * plane + c) as u32);
                    let (x, y) = (c % g.nx, c / g.nx);
                    let mut try_push = |n: usize| {
                        if cand[n] == 1 {
                            cand[n] = 2;
                            stack.push(n);
                        }
                    };
                    if x > 0 {
                        try_push(c - 1);
                    }
                    if x + 1 < g.nx {
                        try_push(c + 1);
                    }
                    if y > 0 {
                        try_push(c - g.nx);
                    }
                    if y + 1 < g.ny {
                        try_push(c + g.nx);
                    }
                }
                if isl.len() >= 4 {
                    out.push((isl, mode));
                }
            }
            cand.iter_mut().for_each(|v| *v = 0);
        }
        out
    }

    /// Group a net's copper into electrically separate terminals: its pads,
    /// existing tracks and vias, the given routed node sets, and (in zone
    /// auto mode) the fill islands of its zones.
    pub fn make_terminals(&self, net: usize, k: usize, routed: &[Vec<u32>]) -> Vec<Terminal> {
        let b = self.b;
        let g = &self.g;
        let plane = g.plane();
        #[derive(Clone)]
        enum It {
            Pad(usize),
            Trk(usize),
            Via(usize),
            Nodes(usize, u8),
        }
        let mut items: Vec<It> = Vec::new();
        let mut geo: Vec<(Vec<Shape>, LayerMask, BBox)> = Vec::new();
        for (i, p) in b.pads.iter().enumerate() {
            if p.net == net && !p.shapes.is_empty() {
                items.push(It::Pad(i));
                geo.push((p.shapes.clone(), p.layers, p.bbox()));
            }
        }
        for (i, t) in b.tracks.iter().enumerate() {
            if t.net == net {
                items.push(It::Trk(i));
                let s = t.shape();
                let bb = s.bbox();
                geo.push((vec![s], 1 << t.layer, bb));
            }
        }
        for (i, v) in b.vias.iter().enumerate() {
            if v.net == net {
                items.push(It::Via(i));
                let s = v.shape();
                let bb = s.bbox();
                geo.push((vec![s], v.layers, bb));
            }
        }
        let n_shape = items.len();
        let mut node_sets: Vec<Vec<u32>> = Vec::new();
        for r in routed {
            items.push(It::Nodes(node_sets.len(), 2));
            node_sets.push(r.clone());
            geo.push((vec![], 0, BBox::EMPTY));
        }
        let n_routed = node_sets.len();
        if self.p.zones == ZoneMode::Auto {
            for (isl, mode) in self.zone_islands(net) {
                items.push(It::Nodes(node_sets.len(), mode));
                node_sets.push(isl);
                geo.push((vec![], 0, BBox::EMPTY));
            }
        }
        let n = items.len();
        let mut uf: Vec<usize> = (0..n).collect();
        fn find(uf: &mut Vec<usize>, x: usize) -> usize {
            let mut r = x;
            while uf[r] != r {
                r = uf[r];
            }
            let mut c = x;
            while uf[c] != r {
                let nx = uf[c];
                uf[c] = r;
                c = nx;
            }
            r
        }
        let mut join = |uf: &mut Vec<usize>, i: usize, j: usize| {
            let (ri, rj) = (find(uf, i), find(uf, j));
            if ri != rj {
                uf[ri] = rj;
            }
        };
        // Shape-shape contacts.
        for i in 0..n_shape {
            for j in i + 1..n_shape {
                if geo[i].1 & geo[j].1 == 0 || !geo[i].2.overlaps(&geo[j].2) {
                    continue;
                }
                if geo[i].0.iter().any(|a| geo[j].0.iter().any(|c| a.gap(c) <= 1e-6)) {
                    join(&mut uf, i, j);
                }
            }
        }
        // Node-set contacts via an owner map.
        if !node_sets.is_empty() {
            let mut owner: std::collections::HashMap<u32, usize> = std::collections::HashMap::new();
            let mut owner_vec: Vec<u32> = Vec::new();
            let total: usize = node_sets.iter().map(|v| v.len()).sum();
            let dense = total > 200_000;
            if dense {
                owner_vec = vec![u32::MAX; g.nodes()];
            }
            for (si, set) in node_sets.iter().enumerate() {
                let it = n_shape + si;
                for &nd in set {
                    let prev = if dense {
                        let p = owner_vec[nd as usize];
                        owner_vec[nd as usize] = it as u32;
                        if p == u32::MAX { None } else { Some(p as usize) }
                    } else {
                        owner.insert(nd, it)
                    };
                    if let Some(p) = prev {
                        if p != it {
                            join(&mut uf, p, it);
                        }
                    }
                }
            }
            let lookup = |nd: u32| -> Option<usize> {
                if dense {
                    let p = owner_vec[nd as usize];
                    if p == u32::MAX { None } else { Some(p as usize) }
                } else {
                    owner.get(&nd).copied()
                }
            };
            // Pads join fill islands through thermal spokes (or solidly).
            for i in 0..n_shape {
                let It::Pad(pi) = items[i] else { continue };
                let pad = &b.pads[pi];
                for l in 0..g.nl {
                    if !pad.on(self.rl[l]) {
                        continue;
                    }
                    let Some(z) = b.zones.iter().find(|z| z.net == net && z.layers & (1 << self.rl[l]) != 0) else { continue };
                    let thermal = z.pad_connect == 2 || (z.pad_connect == 1 && pad.hole.is_some());
                    if !(thermal || z.pad_connect == 3) {
                        continue;
                    }
                    let mut hits = Vec::new();
                    if z.pad_connect == 3 {
                        for sh in &pad.shapes {
                            g.for_shape(sh, z.min_thickness / 2.0 + g.pitch, |c| {
                                if let Some(o) = lookup((l * plane + c) as u32) {
                                    hits.push(o);
                                }
                            });
                        }
                    } else {
                        for q in spoke_ends(pad, z.thermal_gap + z.min_thickness / 2.0 + g.pitch) {
                            let (x, y) = g.nearest(q);
                            if let Some(o) = lookup((l * plane + y * g.nx + x) as u32) {
                                hits.push(o);
                            }
                        }
                    }
                    for o in hits {
                        if let It::Nodes(si, _) = items[o] {
                            if si >= n_routed {
                                join(&mut uf, i, o);
                            }
                        }
                    }
                }
            }
            // Copper touching routed copper or islands directly.
            for i in 0..n_shape {
                let is_pad = matches!(items[i], It::Pad(_));
                for l in 0..g.nl {
                    if geo[i].1 & (1 << self.rl[l]) == 0 {
                        continue;
                    }
                    for s in &geo[i].0 {
                        let mut hits = Vec::new();
                        // Cells touching the copper (a small reach so tiny pads still register).
                        g.for_shape(s, g.pitch * 0.75, |c| {
                            if let Some(o) = lookup((l * plane + c) as u32) {
                                hits.push(o);
                            }
                        });
                        for o in hits {
                            if let It::Nodes(si, _) = items[o] {
                                // Pads meet islands only through spokes (above).
                                if si >= n_routed && is_pad {
                                    continue;
                                }
                            }
                            join(&mut uf, i, o);
                        }
                    }
                }
            }
        }
        let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
        for i in 0..n {
            let r = find(&mut uf, i);
            groups.entry(r).or_default().push(i);
        }
        let mut terminals = Vec::new();
        for (_, members) in groups {
            // Islands that touch nothing are left out: KiCad removes them.
            let has_item = members.iter().any(|&m| m < n_shape + n_routed);
            if !has_item {
                continue;
            }
            let mut label = String::new();
            let mut center = None;
            let mut raw = Vec::new();
            let mut fixed = Vec::new();
            let mut has_zone = false;
            for &mi in &members {
                match &items[mi] {
                    It::Pad(pi) => {
                        if label.is_empty() {
                            label = format!("{}.{}", b.pads[*pi].reference, b.pads[*pi].number);
                            center = Some(b.pads[*pi].pos);
                        }
                        raw.push((geo[mi].0.clone(), geo[mi].1, false));
                    }
                    It::Trk(_) | It::Via(_) => {
                        if center.is_none() {
                            center = Some(geo[mi].2.center());
                        }
                        raw.push((geo[mi].0.clone(), geo[mi].1, false));
                    }
                    It::Nodes(si, _) => {
                        if *si >= n_routed {
                            has_zone = true;
                        }
                        fixed.extend_from_slice(&node_sets[*si]);
                    }
                }
            }
            if center.is_none() {
                let mut bb = BBox::EMPTY;
                for &f in fixed.iter().step_by(fixed.len().max(1) / 64 + 1) {
                    bb.add(g.cell_pt(f as usize % plane));
                }
                center = Some(bb.center());
            }
            let center = center.unwrap_or_default();
            if label.is_empty() {
                label = if has_zone { "zone".to_string() } else { format!("({:.2},{:.2})", center.x, center.y) };
            } else if has_zone {
                label.push_str("+zone");
            }
            let mut t = Terminal { nodes: vec![], center, label, raw, fixed };
            t.nodes = self.term_nodes(k, net, &t);
            terminals.push(t);
        }
        terminals
    }

    /// Grid nodes inside a terminal's copper that class `k` may use for `net`.
    pub fn terminal_nodes(&self, k: usize, net: usize, raw: &[(Vec<Shape>, LayerMask, bool)]) -> Vec<u32> {
        let g = &self.g;
        let plane = g.plane();
        let rc = &self.classes[k];
        let mut nodes: Vec<u32> = Vec::new();
        for (shapes, layers, is_zone) in raw {
            for li in 0..g.nl {
                if layers & (1 << self.rl[li]) == 0 {
                    continue;
                }
                let base = li * plane;
                for s in shapes {
                    let mut add = |cell: usize| {
                        let node = base + cell;
                        if self.track_ok_static(k, node, net) {
                            nodes.push(node as u32);
                        }
                    };
                    if *is_zone {
                        let poly: &[P] = &s.core;
                        let mut cells = Vec::new();
                        g.for_polygon_fill(&[poly], |c| cells.push(c));
                        for c in cells {
                            if poly_inset_ok(poly, g.cell_pt(c), rc.width + rc.clearance) {
                                add(c);
                            }
                        }
                    } else {
                        g.for_shape(s, 0.0, &mut add);
                    }
                }
            }
        }
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    }

    // ---- stamping -----------------------------------------------------------

    /// Add (`d = 1`) or remove (`d = -1`) a net's routed copper from the
    /// dynamic maps of every class.
    fn stamp(&mut self, ji: usize, d: i32) {
        let net = self.jobs[ji].net;
        let m = self.net_class[net];
        let geo = std::mem::take(&mut self.state[ji].geo);
        let g = &self.g;
        let plane = g.plane();
        let mc = self.classes[m].clone();
        let h2h = self.b.rules.hole_to_hole;
        for k in 0..self.classes.len() {
            let kc = &self.classes[k];
            let c = mc.clearance.max(kc.clearance);
            let r_tt = mc.width / 2.0 + kc.width / 2.0 + c + self.margin;
            let r_tv = mc.width / 2.0 + kc.via_d / 2.0 + c + self.margin;
            let r_vt = mc.via_d / 2.0 + kc.width / 2.0 + c + self.margin;
            let r_vv = (mc.via_d / 2.0 + kc.via_d / 2.0 + c).max(mc.via_drill / 2.0 + kc.via_drill / 2.0 + h2h) + self.margin;
            let dt = &mut self.dy_track[k];
            let dv = &mut self.dy_via[k];
            let upd = |v: &mut u16| {
                if d > 0 {
                    *v = v.saturating_add(1);
                } else {
                    *v = v.saturating_sub(1);
                }
            };
            for &(a, bp, li) in &geo.segs {
                let base = li * plane;
                g.for_capsule(a, bp, r_tt, |cell| upd(&mut dt[base + cell]));
                g.for_capsule(a, bp, r_tv, |cell| upd(&mut dv[cell]));
            }
            for &v in &geo.vias {
                for li in 0..g.nl {
                    let base = li * plane;
                    g.for_capsule(v, v, r_vt, |cell| upd(&mut dt[base + cell]));
                }
                g.for_capsule(v, v, r_vv, |cell| upd(&mut dv[cell]));
            }
        }
        self.state[ji].geo = geo;
        self.state[ji].stamped = d > 0;
    }

    /// Convert grid paths into segments and vias.
    fn paths_to_geo(&self, paths: &[Vec<u32>]) -> Geo {
        let g = &self.g;
        let mut geo = Geo::default();
        for path in paths {
            if path.is_empty() {
                continue;
            }
            let mut run_start = g.split(path[0] as usize);
            let mut prev = run_start;
            let mut dir: Option<(i64, i64)> = None;
            for &n in &path[1..] {
                let cur = g.split(n as usize);
                if cur.0 != prev.0 {
                    // Layer change: close the run, drop a via.
                    if (run_start.1, run_start.2) != (prev.1, prev.2) {
                        geo.segs.push((g.pt(run_start.1, run_start.2), g.pt(prev.1, prev.2), prev.0));
                    }
                    geo.vias.push(g.pt(cur.1, cur.2));
                    run_start = cur;
                    dir = None;
                } else {
                    let dxy = (cur.1 as i64 - prev.1 as i64, cur.2 as i64 - prev.2 as i64);
                    if let Some(dd) = dir {
                        if dd != dxy {
                            geo.segs.push((g.pt(run_start.1, run_start.2), g.pt(prev.1, prev.2), prev.0));
                            run_start = prev;
                        }
                    }
                    dir = Some(dxy);
                }
                prev = cur;
            }
            if (run_start.1, run_start.2) != (prev.1, prev.2) {
                geo.segs.push((g.pt(run_start.1, run_start.2), g.pt(prev.1, prev.2), prev.0));
            }
        }
        geo.vias.sort_by(|a, c| (a.x, a.y).partial_cmp(&(c.x, c.y)).unwrap());
        geo.vias.dedup_by(|a, c| a.dist(*c) < 1e-9);
        geo
    }

    // ---- search -------------------------------------------------------------

    /// A* from `sources` to any node marked in the current tree generation.
    fn search(&mut self, ji: usize, sources: &[u32], tbox: &BBox, window: Option<(usize, usize, usize, usize)>) -> (Option<Vec<u32>>, bool) {
        let net = self.jobs[ji].net;
        let k = self.net_class[net];
        let g = self.g.clone();
        let plane = g.plane();
        let nx = g.nx;
        let pitch = g.pitch as f32;
        let (wx0, wy0, wx1, wy1) = window.unwrap_or((1, 1, g.nx - 2, g.ny - 2));
        self.cur_gen = self.cur_gen.wrapping_add(1);
        if self.cur_gen == 0 {
            self.gen.iter_mut().for_each(|v| *v = 0);
            self.closed.iter_mut().for_each(|v| *v = 0);
            self.cur_gen = 1;
        }
        let gen = self.cur_gen;
        let tgen = self.cur_tgen;
        let strict = self.strict;
        let pres = self.pres_fac;
        let wrong = self.p.wrong_way as f32;
        let diag = self.p.diagonal as f32;
        let via_cost = self.p.via_cost as f32;
        let hw = self.p.astar_weight as f32;
        // Heuristic: octile distance to the target bounding box.
        let tb = (
            ((tbox.min.x - g.origin.x) / g.pitch) as f32,
            ((tbox.min.y - g.origin.y) / g.pitch) as f32,
            ((tbox.max.x - g.origin.x) / g.pitch) as f32,
            ((tbox.max.y - g.origin.y) / g.pitch) as f32,
        );
        let h = |x: usize, y: usize| -> f32 {
            let (x, y) = (x as f32, y as f32);
            let dx = (tb.0 - x).max(0.0).max(x - tb.2);
            let dy = (tb.1 - y).max(0.0).max(y - tb.3);
            let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
            (hi + (std::f32::consts::SQRT_2 * diag - 1.0).max(0.0) * lo) * pitch * hw
        };
        let mut heap: BinaryHeap<Reverse<(u32, u32)>> = BinaryHeap::new();
        for &s in sources {
            let s = s as usize;
            let (_, x, y) = g.split(s);
            if x < wx0 || x > wx1 || y < wy0 || y > wy1 {
                continue;
            }
            if self.tmark[s] == tgen {
                return (Some(vec![s as u32]), false);
            }
            self.gen[s] = gen;
            self.gcost[s] = 0.0;
            self.parent[s] = u32::MAX;
            heap.push(Reverse(((h(x, y)).to_bits(), s as u32)));
        }
        const DIRS: [(i64, i64); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)];
        let dt = &self.dy_track[k];
        let dv = &self.dy_via[k];
        let st = &self.st_track[k];
        let sv = &self.st_via[k];
        let own = net as u32 + 1;
        let mut found = None;
        let mut pops = 0usize;
        let mut hit_window = false;
        while let Some(Reverse((fbits, node))) = heap.pop() {
            let node = node as usize;
            let _ = fbits;
            if self.closed[node] == gen {
                continue; // already expanded
            }
            self.closed[node] = gen;
            let gc = self.gcost[node];
            let (l, x, y) = g.split(node);
            pops += 1;
            if self.tmark[node] == tgen {
                found = Some(node);
                break;
            }
            let cell = node - l * plane;
            let horiz_pref = self.hpref[l];
            let planar_l = self.planar[l];
            for (di, &(dx, dy)) in DIRS.iter().enumerate() {
                if !planar_l {
                    break;
                }
                let x2 = x as i64 + dx;
                let y2 = y as i64 + dy;
                if x2 < wx0 as i64 || x2 > wx1 as i64 || y2 < wy0 as i64 || y2 > wy1 as i64 {
                    hit_window = true;
                    continue;
                }
                let n2 = (node as i64 + dy * nx as i64 + dx) as usize;
                let sv2 = st[n2];
                if sv2 != FREE && sv2 != own {
                    continue;
                }
                let occ = dt[n2];
                if strict && occ > 0 {
                    continue;
                }
                let mut step = if di < 4 { pitch } else { pitch * std::f32::consts::SQRT_2 * diag };
                if di < 4 && self.n_planar > 1 && ((dy == 0) != horiz_pref) {
                    step *= wrong;
                }
                let cost = step * (1.0 + self.hist[n2]) * (1.0 + pres * occ.min(32) as f32);
                let ng = gc + cost;
                if self.closed[n2] == gen {
                    continue;
                }
                if self.gen[n2] != gen || ng < self.gcost[n2] {
                    self.gen[n2] = gen;
                    self.gcost[n2] = ng;
                    self.parent[n2] = node as u32;
                    heap.push(Reverse(((ng + h(x2 as usize, y2 as usize)).to_bits(), n2 as u32)));
                }
            }
            // Through via to every other layer.
            if g.nl > 1 {
                let svc = sv[cell];
                if svc == FREE || svc == own {
                    let occ = dv[cell];
                    if !(strict && occ > 0) {
                        let vc = via_cost * (1.0 + self.hist_via[cell]) * (1.0 + pres * occ.min(32) as f32);
                        for l2 in 0..g.nl {
                            if l2 == l {
                                continue;
                            }
                            let n2 = l2 * plane + cell;
                            let s2 = st[n2];
                            if s2 != FREE && s2 != own {
                                continue;
                            }
                            if strict && dt[n2] > 0 {
                                continue;
                            }
                            let ng = gc + vc;
                            if self.closed[n2] == gen {
                                continue;
                            }
                            if self.gen[n2] != gen || ng < self.gcost[n2] {
                                self.gen[n2] = gen;
                                self.gcost[n2] = ng;
                                self.parent[n2] = node as u32;
                                heap.push(Reverse(((ng + h(x, y)).to_bits(), n2 as u32)));
                            }
                        }
                    }
                }
            }
            if pops > 40_000_000 {
                break;
            }
        }
        self.prof.0 += 1;
        self.prof.2 += pops;
        if found.is_none() {
            self.prof.1 += 1;
            self.prof.3 += pops;
        }
        let Some(end) = found else { return (None, hit_window && window.is_some()) };
        let mut path = vec![end as u32];
        let mut c = end;
        while self.parent[c] != u32::MAX {
            c = self.parent[c] as usize;
            path.push(c as u32);
        }
        path.reverse();
        (Some(path), hit_window)
    }

    /// Route one net from scratch (its stamps must already be removed).
    /// Falls back to a narrower "neck-down" width when pins cannot be
    /// reached at the net's own width.
    fn route_net(&mut self, ji: usize) {
        let mut st = self.route_net_once(ji);
        let k = self.jobs[ji].class;
        if !st.failed.is_empty() && !self.strict && !self.jobs[ji].necked {
            if let Some(k2) = self.neck_of[k] {
                // Try the whole net at the neck width; keep it if it connects more.
                let net = self.jobs[ji].net;
                let saved_nodes: Vec<Vec<u32>> = self.jobs[ji].terminals.iter().map(|t| t.nodes.clone()).collect();
                let saved_dead = self.jobs[ji].dead.clone();
                self.set_class(ji, k2);
                self.jobs[ji].dead = vec![false; self.jobs[ji].terminals.len()];
                let st2 = self.route_net_once(ji);
                if st2.failed.len() < st.failed.len() {
                    self.jobs[ji].necked = true;
                    if self.p.verbose {
                        eprintln!("  neck-down: {} routed at {:.3} mm", self.b.nets[net].name, self.classes[k2].width);
                    }
                    st = st2;
                } else {
                    self.net_class[net] = k;
                    self.jobs[ji].class = k;
                    for (t, n) in self.jobs[ji].terminals.iter_mut().zip(saved_nodes) {
                        t.nodes = n;
                    }
                    self.jobs[ji].dead = saved_dead;
                    // Do not try again.
                    self.jobs[ji].necked = true;
                }
            }
        }
        self.state[ji] = st;
    }

    fn set_class(&mut self, ji: usize, k: usize) {
        let net = self.jobs[ji].net;
        self.net_class[net] = k;
        self.jobs[ji].class = k;
        for i in 0..self.jobs[ji].terminals.len() {
            let nodes = self.term_nodes(k, net, &self.jobs[ji].terminals[i]);
            self.jobs[ji].terminals[i].nodes = nodes;
        }
    }

    fn route_net_once(&mut self, ji: usize) -> NetState {
        let nt = self.jobs[ji].terminals.len();
        let mut excluded: Vec<usize> = Vec::new();
        loop {
            let st = self.route_from(ji, &excluded);
            // If nothing joined the start terminal it is probably boxed in:
            // retry from another one (a few times at most).
            let joined = nt - st.failed.len();
            if joined <= 1 && nt > 2 && excluded.len() < 3 && st.paths.is_empty() {
                if let Some(s) = st.start {
                    excluded.push(s);
                    // Undo dead marks set by this attempt.
                    let saved = self.jobs[ji].dead_before.clone();
                    self.jobs[ji].dead = saved;
                    continue;
                }
            }
            return st;
        }
    }

    fn route_from(&mut self, ji: usize, excluded: &[usize]) -> NetState {
        let job = self.jobs[ji].clone();
        self.jobs[ji].dead_before = job.dead.clone();
        let g = self.g.clone();
        let plane = g.plane();
        let nt = job.terminals.len();
        let mut st = NetState::default();
        // Start from the terminal nearest the centroid.
        let cen = job.terminals.iter().fold(P::default(), |a, t| a + t.center) * (1.0 / nt as f64);
        let usable: Vec<bool> = job.terminals.iter().enumerate().map(|(i, t)| !t.nodes.is_empty() && !job.dead[i]).collect();
        let mut connected = vec![false; nt];
        let start = (0..nt)
            .filter(|&i| usable[i] && !excluded.contains(&i))
            .min_by(|&a, &c| job.terminals[a].center.dist(cen).partial_cmp(&job.terminals[c].center.dist(cen)).unwrap());
        let Some(start) = start else {
            st.failed = (0..nt).collect();
            return st;
        };
        st.start = Some(start);
        self.cur_tgen = self.cur_tgen.wrapping_add(1);
        if self.cur_tgen == 0 {
            self.tmark.iter_mut().for_each(|v| *v = 0);
            self.cur_tgen = 1;
        }
        let tgen = self.cur_tgen;
        let mut tree_box = BBox::EMPTY;
        let mut tree_pts: Vec<P> = Vec::new();
        let add_tree = |e: &mut Engine, nodes: &[u32], tb: &mut BBox, tp: &mut Vec<P>| {
            for &n in nodes {
                e.tmark[n as usize] = tgen;
                let p = e.g.cell_pt(n as usize % plane);
                tb.add(p);
            }
            if let (Some(&f), Some(&l)) = (nodes.first(), nodes.last()) {
                tp.push(e.g.cell_pt(f as usize % plane));
                tp.push(e.g.cell_pt(l as usize % plane));
            }
        };
        add_tree(self, &job.terminals[start].nodes, &mut tree_box, &mut tree_pts);
        tree_pts.push(job.terminals[start].center);
        connected[start] = true;
        for i in 0..nt {
            if !usable[i] {
                st.failed.push(i);
                connected[i] = true;
            }
        }
        loop {
            // Next: the unconnected terminal closest to the tree.
            let next = (0..nt).filter(|&i| !connected[i]).min_by(|&a, &c| {
                let da = tree_pts.iter().map(|p| p.dist(job.terminals[a].center)).fold(f64::INFINITY, f64::min);
                let dc = tree_pts.iter().map(|p| p.dist(job.terminals[c].center)).fold(f64::INFINITY, f64::min);
                da.partial_cmp(&dc).unwrap()
            });
            let Some(ti) = next else { break };
            connected[ti] = true;
            let src = job.terminals[ti].nodes.clone();
            let mut sbox = BBox::EMPTY;
            for &n in &src {
                sbox.add(g.cell_pt(n as usize % plane));
            }
            let both = sbox.union(&tree_box);
            let pad = (both.width() + both.height()) * 0.25 + 2.0;
            let win = g.range(&both.inflate(pad)).map(|(a, b, c, d)| (a.max(1), b.max(1), c.min(g.nx - 2), d.min(g.ny - 2)));
            let (mut path, hit) = self.search(ji, &src, &tree_box, win);
            if path.is_none() && hit {
                path = self.search(ji, &src, &tree_box, None).0;
            }
            match path {
                Some(p) => {
                    add_tree(self, &p, &mut tree_box, &mut tree_pts);
                    // A via connects every layer: let later branches tap it anywhere.
                    let mut extra = Vec::new();
                    for w in p.windows(2) {
                        let (l0, _, _) = g.split(w[0] as usize);
                        let (l1, _, _) = g.split(w[1] as usize);
                        if l0 != l1 {
                            let cell = w[1] as usize % plane;
                            for l in 0..g.nl {
                                extra.push((l * plane + cell) as u32);
                            }
                        }
                    }
                    for n in extra {
                        if self.track_ok_static(self.net_class[job.net], n as usize, job.net) {
                            self.tmark[n as usize] = tgen;
                        }
                    }
                    add_tree(self, &job.terminals[ti].nodes, &mut tree_box, &mut tree_pts);
                    tree_pts.push(job.terminals[ti].center);
                    st.paths.push(p);
                }
                None => {
                    st.failed.push(ti);
                    if !self.strict {
                        // Without congestion blocking, failure is static: never retry.
                        self.jobs[ji].dead[ti] = true;
                    }
                }
            }
        }
        st.geo = self.paths_to_geo(&st.paths);
        st
    }

    /// Count a net's nodes that sit in another net's clearance zone; optionally
    /// raise their history cost. The net's own stamps must be removed.
    fn conflicts(&mut self, ji: usize, bump: f32) -> usize {
        let k = self.net_class[self.jobs[ji].net];
        let plane = self.g.plane();
        let mut n = 0;
        let paths = std::mem::take(&mut self.state[ji].paths);
        for p in &paths {
            for w in 0..p.len() {
                let node = p[w] as usize;
                if self.dy_track[k][node] > 0 {
                    n += 1;
                    self.hist[node] += bump;
                }
                if w > 0 && (p[w - 1] as usize) / plane != node / plane {
                    let cell = node % plane;
                    if self.dy_via[k][cell] > 0 {
                        n += 1;
                        self.hist_via[cell] += bump;
                    }
                }
            }
        }
        self.state[ji].paths = paths;
        n
    }

    /// Run negotiated congestion routing to completion or the time budget.
    pub fn run(&mut self) -> Stats {
        let t0 = Instant::now();
        let nj = self.jobs.len();
        let mut to_route: Vec<usize> = (0..nj).collect();
        let mut iter = 0;
        self.pres_fac = 0.6;
        let hist_fac = 0.4f32;
        let budget = self.p.time_limit;
        loop {
            iter += 1;
            for &ji in &to_route {
                if self.state[ji].stamped {
                    self.stamp(ji, -1);
                }
                if self.is_zone_net(self.jobs[ji].net) {
                    self.refresh_zone_terminals(ji);
                }
                self.route_net(ji);
                self.stamp(ji, 1);
            }
            // Find conflicted nets (and zone nets whose pour got split).
            let mut bad = Vec::new();
            let mut total = 0;
            for ji in 0..nj {
                let zone = self.is_zone_net(self.jobs[ji].net);
                if self.state[ji].paths.is_empty() && !zone {
                    continue;
                }
                self.stamp(ji, -1);
                let mut c = self.conflicts(ji, hist_fac);
                if zone && c == 0 {
                    let k = self.net_class[self.jobs[ji].net];
                    let sets = self.routed_sets(ji);
                    let parts = self.make_terminals(self.jobs[ji].net, k, &sets).len();
                    // A dead pad can never join; only count fresh splits.
                    let dead = self.jobs[ji].dead.iter().filter(|&&d| d).count();
                    if parts > 1 + dead {
                        c = parts - 1 - dead;
                    }
                }
                self.stamp(ji, 1);
                self.state[ji].conflict_nodes = c;
                if c > 0 {
                    bad.push(ji);
                    total += c;
                }
            }
            if self.p.verbose {
                eprintln!("iter {iter}: routed {} nets, {} in conflict ({} nodes), pres {:.2}, {:.1}s  searches {:?}", to_route.len(), bad.len(), total, self.pres_fac, t0.elapsed().as_secs_f64(), self.prof);
            }
            if bad.is_empty() || iter >= self.p.max_iters || t0.elapsed().as_secs_f64() > budget * 0.8 {
                break;
            }
            self.pres_fac = (self.pres_fac * 1.6).min(200.0);
            to_route = bad;
        }
        // Legalise: rip up conflicted nets (worst first) until none conflict,
        // then retry each strictly.
        let mut ripped = Vec::new();
        loop {
            let mut worst: Option<(usize, usize)> = None;
            for ji in 0..nj {
                if !self.state[ji].stamped || self.state[ji].paths.is_empty() {
                    continue;
                }
                self.stamp(ji, -1);
                let c = self.conflicts(ji, 0.0);
                self.stamp(ji, 1);
                if c > 0 && worst.map(|w| c > w.1).unwrap_or(true) {
                    worst = Some((ji, c));
                }
            }
            let Some((ji, _)) = worst else { break };
            self.stamp(ji, -1);
            self.state[ji] = NetState::default();
            ripped.push(ji);
        }
        self.strict = true;
        ripped.sort_by(|&a, &c| (self.jobs[a].bbox.width() + self.jobs[a].bbox.height()).partial_cmp(&(self.jobs[c].bbox.width() + self.jobs[c].bbox.height())).unwrap());
        for &ji in &ripped {
            self.route_net(ji);
            self.stamp(ji, 1);
        }
        // Second strict pass for nets with failed terminals (others may have moved).
        for ji in 0..nj {
            if !self.state[ji].failed.is_empty() && t0.elapsed().as_secs_f64() < budget {
                self.stamp(ji, -1);
                let before = self.state[ji].clone();
                self.route_net(ji);
                if self.state[ji].failed.len() > before.failed.len() {
                    self.state[ji] = before;
                }
                self.stamp(ji, 1);
            }
        }
        let (st_total, st_routed, st_unrouted) = self.stitch_zones();
        self.strict = false;
        let mut s = Stats { nets_total: nj, iterations: iter, pitch: self.g.pitch, grid: (self.g.nx, self.g.ny, self.g.nl), ..Default::default() };
        s.connections_total += st_total;
        s.connections_routed += st_routed;
        s.unrouted.extend(st_unrouted);
        for ji in 0..nj {
            let job = &self.jobs[ji];
            let st = &self.state[ji];
            s.connections_total += job.terminals.len() - 1;
            let failed = st.failed.len().min(job.terminals.len() - 1);
            s.connections_routed += job.terminals.len() - 1 - failed;
            for &f in &st.failed {
                s.unrouted.push(format!("{}: {}", self.b.nets[job.net].name, job.terminals[f].label));
            }
        }
        s.seconds = t0.elapsed().as_secs_f64();
        s
    }

    pub fn is_zone_net(&self, net: usize) -> bool {
        self.p.zones == ZoneMode::Auto && self.b.zones.iter().enumerate().any(|(i, z)| z.net == net && self.zone_class[i] != usize::MAX)
    }

    /// Rebuild a zone net's terminals from the pour as it would fill now.
    fn refresh_zone_terminals(&mut self, ji: usize) {
        let net = self.jobs[ji].net;
        let k = self.jobs[ji].class;
        let terms = self.make_terminals(net, k, &[]);
        let n = terms.len();
        self.jobs[ji].terminals = terms;
        self.jobs[ji].dead = vec![false; n];
        self.jobs[ji].dead_before = vec![false; n];
    }

    /// Node sets of a net's routed paths (through vias expanded to every layer).
    fn routed_sets(&self, ji: usize) -> Vec<Vec<u32>> {
        let plane = self.g.plane();
        let mut out = Vec::new();
        for p in &self.state[ji].paths {
            let mut set = p.clone();
            for w in p.windows(2) {
                if (w[0] as usize) / plane != (w[1] as usize) / plane {
                    let cell = w[1] as usize % plane;
                    for l in 0..self.g.nl {
                        set.push((l * plane + cell) as u32);
                    }
                }
            }
            out.push(set);
        }
        out
    }

    /// After routing, re-estimate every zone's fill around the final copper
    /// and connect whatever ended up separated (stray pads, split islands)
    /// with strict routing. Returns (connections needed, made, failures).
    pub fn stitch_zones(&mut self) -> (usize, usize, Vec<String>) {
        let mut total = 0;
        let mut made = 0;
        let mut fails = Vec::new();
        if self.p.zones != ZoneMode::Auto {
            return (0, 0, fails);
        }
        let mut nets: Vec<usize> = self.b.zones.iter().enumerate().filter(|(i, z)| z.net != 0 && self.zone_class[*i] != usize::MAX).map(|(_, z)| z.net).collect();
        nets.sort_unstable();
        nets.dedup();
        nets.retain(|n| !self.p.skip_nets.contains(&self.b.nets[*n].name) && (self.p.only_nets.is_empty() || self.p.only_nets.contains(&self.b.nets[*n].name)));
        let saved_strict = self.strict;
        self.strict = true;
        for pass in 0..2 {
            for &net in &nets {
                let ji = self.jobs.iter().position(|j| j.net == net);
                if let Some(ji) = ji {
                    if self.state[ji].stamped {
                        self.stamp(ji, -1);
                    }
                }
                let k = self.net_class[net];
                let sets = ji.map(|j| self.routed_sets(j)).unwrap_or_default();
                let terms = self.make_terminals(net, k, &sets);
                if terms.len() > 1 {
                    let nt = terms.len();
                    let mut bbox = BBox::EMPTY;
                    for t in &terms {
                        bbox.add(t.center);
                    }
                    let tj = self.jobs.len();
                    self.jobs.push(Job { net, class: k, terminals: terms, bbox, dead: vec![false; nt], dead_before: vec![false; nt], necked: true });
                    self.state.push(NetState::default());
                    let st = self.route_net_once(tj);
                    let failed = st.failed.len().min(nt - 1);
                    if pass == 1 || ji.is_none() {
                        // Only the final pass decides what stays unconnected.
                    }
                    if pass == 1 {
                        total += nt - 1;
                        made += nt - 1 - failed;
                        for &f in &st.failed {
                            fails.push(format!("{}: {} (zone stitch)", self.b.nets[net].name, self.jobs[tj].terminals[f].label));
                        }
                    }
                    let tmp = self.jobs.pop().unwrap();
                    self.state.pop();
                    match ji {
                        Some(ji) => {
                            self.state[ji].paths.extend(st.paths);
                            let geo = self.paths_to_geo(&self.state[ji].paths);
                            self.state[ji].geo = geo;
                        }
                        None => {
                            // The net had no job (its zone joined everything at
                            // the start); keep the stitch routes as its job.
                            let mut job = tmp;
                            job.terminals.truncate(1);
                            self.jobs.push(job);
                            let mut ns = NetState::default();
                            ns.geo = self.paths_to_geo(&st.paths);
                            ns.paths = st.paths;
                            self.state.push(ns);
                        }
                    }
                }
                let ji = self.jobs.iter().position(|j| j.net == net);
                if let Some(ji) = ji {
                    self.stamp(ji, 1);
                }
            }
        }
        self.strict = saved_strict;
        (total, made, fails)
    }

    /// Board-level output: tracks and vias for every routed net.
    pub fn output(&self) -> (Vec<Track>, Vec<Via>) {
        let mut tracks = Vec::new();
        let mut vias = Vec::new();
        let all = self.b.all_layers();
        for (ji, st) in self.state.iter().enumerate() {
            let net = self.jobs[ji].net;
            let rc = &self.classes[self.net_class[net]];
            for &(a, b2, li) in &st.geo.segs {
                tracks.push(Track { a, b: b2, width: rc.width, layer: self.rl[li], net });
            }
            for &v in &st.geo.vias {
                vias.push(Via { at: v, diameter: rc.via_d, drill: rc.via_drill, net, layers: all });
            }
        }
        (tracks, vias)
    }
}

/// True when `p` is at least `d` inside polygon `poly`'s boundary.
fn poly_inset_ok(poly: &[P], p: P, d: f64) -> bool {
    if d <= 0.0 {
        return true;
    }
    let n = poly.len();
    for i in 0..n {
        if crate::geom::dist_point_seg(p, poly[i], poly[(i + 1) % n]) < d {
            return false;
        }
    }
    true
}

/// Where thermal spokes of a pad land in the surrounding fill: four points
/// just beyond `reach` from the pad edge, along the pad's axes (diagonals for
/// round pads, as KiCad draws them).
pub fn spoke_ends(pad: &Pad, reach: f64) -> Vec<P> {
    let Some(sh) = pad.shapes.first() else { return vec![] };
    let base = if sh.core.len() >= 2 {
        let d = sh.core[1] - sh.core[0];
        d.y.atan2(d.x)
    } else {
        std::f64::consts::FRAC_PI_4
    };
    let c = pad.pos;
    let diag = pad.bbox().width() + pad.bbox().height();
    (0..4)
        .map(|i| {
            let a = base + i as f64 * std::f64::consts::FRAC_PI_2;
            let d = P::new(a.cos(), a.sin());
            // Distance from the centre to the pad edge along d.
            let (mut lo, mut hi) = (0.0, diag);
            for _ in 0..30 {
                let mid = (lo + hi) / 2.0;
                if pad.copper_contains(c + d * mid, 0.0) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            c + d * (lo + reach)
        })
        .collect()
}
