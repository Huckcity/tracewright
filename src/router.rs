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
    /// Treat copper zones as already-connected terminals of their net.
    pub zones_connect: bool,
    /// Skip nets that own a zone entirely (they will be connected by pour).
    pub skip_zone_nets: bool,
    pub verbose: bool,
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
            zones_connect: false,
            skip_zone_nets: false,
            verbose: false,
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
}

#[derive(Clone, Debug)]
pub struct Job {
    pub net: usize,
    pub class: usize,
    pub terminals: Vec<Terminal>,
    pub bbox: BBox,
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
    parent: Vec<u32>,
    tmark: Vec<u32>,
    cur_gen: u32,
    cur_tgen: u32,
    pub pres_fac: f32,
    pub strict: bool,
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
        let rl: Vec<usize> = (0..b.layers.len()).filter(|i| route_mask & (1 << i) != 0).collect();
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
        // Only keep classes that nets with pads actually use.
        let g = choose_grid(b, &classes, rl.len(), p.pitch);
        let margin = g.pitch * std::f64::consts::FRAC_1_SQRT_2 + 0.0015;
        let nodes = g.nodes();
        let plane = g.plane();
        let nk = classes.len();
        let mut e = Engine {
            b,
            p,
            rl,
            classes,
            net_class,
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
            parent: vec![0; nodes],
            tmark: vec![0; nodes],
            cur_gen: 0,
            cur_tgen: 0,
            pres_fac: 0.5,
            strict: false,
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
                        // Vias never overlap a pad, even of their own net.
                        g.for_shape(s, v2 + c + m, |cell| sv[cell] = BLOCK);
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
            if self.p.skip_zone_nets && !zones_of[net].is_empty() {
                continue;
            }
            if pads_of[net].len() + tracks_of[net].len() + vias_of[net].len() < 2 {
                continue;
            }
            // Items: pads, tracks, vias (and zones when they count as connected).
            #[derive(Clone)]
            enum It {
                Pad(usize),
                Trk(usize),
                Via(usize),
                Zone(usize),
            }
            let mut items: Vec<It> = pads_of[net].iter().map(|&i| It::Pad(i)).collect();
            items.extend(tracks_of[net].iter().map(|&i| It::Trk(i)));
            items.extend(vias_of[net].iter().map(|&i| It::Via(i)));
            if self.p.zones_connect {
                items.extend(zones_of[net].iter().map(|&i| It::Zone(i)));
            }
            let shapes_layers = |it: &It| -> (Vec<Shape>, LayerMask) {
                match it {
                    It::Pad(i) => (b.pads[*i].shapes.clone(), b.pads[*i].layers),
                    It::Trk(i) => (vec![b.tracks[*i].shape()], 1 << b.tracks[*i].layer),
                    It::Via(i) => (vec![b.vias[*i].shape()], b.vias[*i].layers),
                    It::Zone(i) => (vec![Shape::polygon(b.zones[*i].poly.clone(), 0.0)], b.zones[*i].layers),
                }
            };
            let n = items.len();
            let geo: Vec<(Vec<Shape>, LayerMask, BBox)> = items
                .iter()
                .map(|it| {
                    let (s, l) = shapes_layers(it);
                    let bb = s.iter().fold(BBox::EMPTY, |a, x| a.union(&x.bbox()));
                    (s, l, bb)
                })
                .collect();
            // Union-find of touching copper.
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
            for i in 0..n {
                for j in i + 1..n {
                    if geo[i].1 & geo[j].1 == 0 || !geo[i].2.overlaps(&geo[j].2) {
                        continue;
                    }
                    // Two pads never connect just by overlapping bboxes unless copper touches.
                    let touch = geo[i].0.iter().any(|a| geo[j].0.iter().any(|c| a.gap(c) <= 1e-6));
                    if touch {
                        let (ri, rj) = (find(&mut uf, i), find(&mut uf, j));
                        uf[ri] = rj;
                    }
                }
            }
            let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
            for i in 0..n {
                let r = find(&mut uf, i);
                groups.entry(r).or_default().push(i);
            }
            if groups.len() < 2 {
                continue;
            }
            let k = self.net_class[net];
            let rc = &self.classes[k];
            let mut terminals = Vec::new();
            let mut bbox = BBox::EMPTY;
            for (_, members) in groups {
                let mut nodes: Vec<u32> = Vec::new();
                let mut label = String::new();
                let mut center = None;
                for &mi in &members {
                    let it = &items[mi];
                    let (shapes, layers) = (&geo[mi].0, geo[mi].1);
                    if let It::Pad(pi) = it {
                        if label.is_empty() {
                            label = format!("{}.{}", b.pads[*pi].reference, b.pads[*pi].number);
                            center = Some(b.pads[*pi].pos);
                        }
                    }
                    if center.is_none() {
                        center = Some(geo[mi].2.center());
                    }
                    for li in 0..g.nl {
                        if layers & (1 << self.rl[li]) == 0 {
                            continue;
                        }
                        let base = li * plane;
                        for s in shapes {
                            // Cells whose centre is inside the copper (for
                            // tracks: within the track width; zones: inside).
                            let inset = match it {
                                It::Zone(_) => -(rc.width + rc.clearance),
                                _ => 0.0,
                            };
                            let mut add = |cell: usize| {
                                let node = base + cell;
                                if self.track_ok_static(k, node, net) {
                                    nodes.push(node as u32);
                                }
                            };
                            if let It::Zone(_) = it {
                                let poly: &[P] = &s.core;
                                let mut cells = Vec::new();
                                g.for_polygon_fill(&[poly], |c| cells.push(c));
                                for c in cells {
                                    if s.core_dist_point(g.cell_pt(c)) >= 0.0 && poly_inset_ok(poly, g.cell_pt(c), -inset) {
                                        add(c);
                                    }
                                }
                            } else {
                                g.for_shape(s, inset, &mut add);
                            }
                        }
                    }
                }
                nodes.sort_unstable();
                nodes.dedup();
                let center = center.unwrap_or_default();
                bbox.add(center);
                if label.is_empty() {
                    label = format!("({:.2},{:.2})", center.x, center.y);
                }
                terminals.push(Terminal { nodes, center, label });
            }
            jobs.push(Job { net, class: k, terminals, bbox });
        }
        // Short nets first.
        jobs.sort_by(|a, c| (a.bbox.width() + a.bbox.height()).partial_cmp(&(c.bbox.width() + c.bbox.height())).unwrap());
        self.state = vec![NetState::default(); jobs.len()];
        self.jobs = jobs;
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
    fn search(&mut self, ji: usize, sources: &[u32], tbox: &BBox, window: Option<(usize, usize, usize, usize)>) -> Option<Vec<u32>> {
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
            self.cur_gen = 1;
        }
        let gen = self.cur_gen;
        let tgen = self.cur_tgen;
        let strict = self.strict;
        let pres = self.pres_fac;
        let wrong = self.p.wrong_way as f32;
        let diag = self.p.diagonal as f32;
        let via_cost = self.p.via_cost as f32;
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
            (hi + (std::f32::consts::SQRT_2 - 1.0) * lo) * pitch
        };
        let mut heap: BinaryHeap<Reverse<(u32, u32)>> = BinaryHeap::new();
        for &s in sources {
            let s = s as usize;
            let (_, x, y) = g.split(s);
            if x < wx0 || x > wx1 || y < wy0 || y > wy1 {
                continue;
            }
            if self.tmark[s] == tgen {
                return Some(vec![s as u32]);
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
        while let Some(Reverse((fbits, node))) = heap.pop() {
            let node = node as usize;
            let f = f32::from_bits(fbits);
            let gc = self.gcost[node];
            let (l, x, y) = g.split(node);
            if f > gc + h(x, y) + 1e-4 {
                continue; // stale entry
            }
            pops += 1;
            if self.tmark[node] == tgen {
                found = Some(node);
                break;
            }
            let cell = node - l * plane;
            let horiz_pref = l % 2 == 0;
            for (di, &(dx, dy)) in DIRS.iter().enumerate() {
                let x2 = x as i64 + dx;
                let y2 = y as i64 + dy;
                if x2 < wx0 as i64 || x2 > wx1 as i64 || y2 < wy0 as i64 || y2 > wy1 as i64 {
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
                if di < 4 && self.rl.len() > 1 && ((dy == 0) != horiz_pref) {
                    step *= wrong;
                }
                let cost = step * (1.0 + self.hist[n2]) * (1.0 + pres * occ.min(32) as f32);
                let ng = gc + cost;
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
        let end = found?;
        let mut path = vec![end as u32];
        let mut c = end;
        while self.parent[c] != u32::MAX {
            c = self.parent[c] as usize;
            path.push(c as u32);
        }
        path.reverse();
        Some(path)
    }

    /// Route one net from scratch (its stamps must already be removed).
    fn route_net(&mut self, ji: usize) {
        let job = self.jobs[ji].clone();
        let g = self.g.clone();
        let plane = g.plane();
        let nt = job.terminals.len();
        let mut st = NetState::default();
        // Start from the terminal nearest the centroid.
        let cen = job.terminals.iter().fold(P::default(), |a, t| a + t.center) * (1.0 / nt as f64);
        let usable: Vec<bool> = job.terminals.iter().map(|t| !t.nodes.is_empty()).collect();
        let mut connected = vec![false; nt];
        let start = (0..nt).filter(|&i| usable[i]).min_by(|&a, &c| job.terminals[a].center.dist(cen).partial_cmp(&job.terminals[c].center.dist(cen)).unwrap());
        let Some(start) = start else {
            st.failed = (0..nt).collect();
            self.state[ji] = st;
            return;
        };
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
            let mut path = self.search(ji, &src, &tree_box, win);
            if path.is_none() {
                path = self.search(ji, &src, &tree_box, None);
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
                None => st.failed.push(ti),
            }
        }
        st.geo = self.paths_to_geo(&st.paths);
        self.state[ji] = st;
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
                self.route_net(ji);
                self.stamp(ji, 1);
            }
            // Find conflicted nets.
            let mut bad = Vec::new();
            let mut total = 0;
            for ji in 0..nj {
                if self.state[ji].paths.is_empty() {
                    continue;
                }
                self.stamp(ji, -1);
                let c = self.conflicts(ji, hist_fac);
                self.stamp(ji, 1);
                self.state[ji].conflict_nodes = c;
                if c > 0 {
                    bad.push(ji);
                    total += c;
                }
            }
            if self.p.verbose {
                eprintln!("iter {iter}: routed {} nets, {} in conflict ({} nodes), pres {:.2}, {:.1}s", to_route.len(), bad.len(), total, self.pres_fac, t0.elapsed().as_secs_f64());
            }
            if bad.is_empty() || iter >= self.p.max_iters || t0.elapsed().as_secs_f64() > budget * 0.8 {
                break;
            }
            self.pres_fac *= 1.6;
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
        self.strict = false;
        let mut s = Stats { nets_total: nj, iterations: iter, pitch: self.g.pitch, grid: (self.g.nx, self.g.ny, self.g.nl), ..Default::default() };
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
