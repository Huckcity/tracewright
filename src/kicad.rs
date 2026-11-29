//! KiCad `.kicad_pcb` (v5 – v10) reader and routing writer.
//!
//! Reading builds a [`Board`]; writing splices new `segment`/`via` items into
//! the original file text just before its closing parenthesis, so everything
//! the router does not understand survives byte-for-byte.

use std::collections::HashMap;
use std::path::Path;

use anyhow::{anyhow, bail, Context, Result};

use crate::board::*;
use crate::geom::{arc_points, BBox, Shape, P};
use crate::sexpr::{fmt_mm, kq, parse, Sx};

/// Everything needed to write routing back into the same file.
pub struct KicadFile {
    pub text: String,
    pub version: i64,
    /// True when the file refers to nets by name only (KiCad 10+).
    pub named_nets: bool,
    /// Byte offset of the closing parenthesis of `(kicad_pcb ...)`.
    pub close_at: usize,
}

const ARC_TOL: f64 = 0.005;

pub fn load(path: &Path) -> Result<(Board, KicadFile)> {
    let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    let pro = path.with_extension("kicad_pro");
    let pro_json = if pro.exists() { std::fs::read_to_string(&pro).ok() } else { None };
    load_str(&text, pro_json.as_deref())
}

pub fn load_str(text: &str, pro_json: Option<&str>) -> Result<(Board, KicadFile)> {
    let top = parse(text)?;
    let root = top.into_iter().find(|t| t.head() == Some("kicad_pcb")).ok_or_else(|| anyhow!("not a KiCad board file"))?;
    let version = root.child_num("version").unwrap_or(0.0) as i64;
    let span = root.span();
    let close_at = span.end - 1;

    let mut b = Board::default();

    // ---- layers -------------------------------------------------------
    let mut copper: Vec<(i64, String, LayerKind)> = Vec::new();
    if let Some(ls) = root.child("layers") {
        for l in ls.args() {
            let it = l.items();
            if it.len() < 3 {
                continue;
            }
            let name = it[1].text().unwrap_or("").to_string();
            if !name.ends_with(".Cu") {
                continue;
            }
            let kind = match it[2].text().unwrap_or("signal") {
                "power" => LayerKind::Power,
                "mixed" => LayerKind::Mixed,
                "jumper" => LayerKind::Jumper,
                _ => LayerKind::Signal,
            };
            let order = if name == "F.Cu" {
                0
            } else if name == "B.Cu" {
                10_000
            } else {
                name.strip_prefix("In").and_then(|s| s.strip_suffix(".Cu")).and_then(|s| s.parse::<i64>().ok()).unwrap_or(5_000)
            };
            copper.push((order, name, kind));
        }
    }
    if copper.is_empty() {
        copper.push((0, "F.Cu".into(), LayerKind::Signal));
        copper.push((10_000, "B.Cu".into(), LayerKind::Signal));
    }
    copper.sort_by_key(|c| c.0);
    b.layers = copper.into_iter().map(|(_, name, kind)| Layer { name, kind }).collect();
    let nl = b.layers.len();
    let all = b.all_layers();
    let layer_idx: HashMap<String, usize> = b.layers.iter().enumerate().map(|(i, l)| (l.name.clone(), i)).collect();
    let mask_of = |names: &[&str]| -> LayerMask {
        let mut m = 0u64;
        for n in names {
            match *n {
                "*.Cu" => m |= all,
                "F&B.Cu" => m |= 1 | (1 << (nl - 1)),
                n => {
                    if let Some(&i) = layer_idx.get(n) {
                        m |= 1 << i;
                    }
                }
            }
        }
        m
    };

    // ---- nets -----------------------------------------------------------
    b.nets.push(Net { name: String::new(), code: 0, class: 0 });
    let mut by_code: HashMap<i64, usize> = HashMap::new();
    let mut by_name: HashMap<String, usize> = HashMap::new();
    by_code.insert(0, 0);
    by_name.insert(String::new(), 0);
    for n in root.children("net") {
        let a = n.args();
        if a.len() >= 2 {
            let code = a[0].num().unwrap_or(0.0) as i64;
            let name = a[1].text().unwrap_or("").to_string();
            if code == 0 {
                continue;
            }
            let idx = b.nets.len();
            b.nets.push(Net { name: name.clone(), code, class: 0 });
            by_code.insert(code, idx);
            by_name.insert(name, idx);
        }
    }
    let named_nets = b.nets.len() == 1;
    // Resolve a `(net ...)` child of an item to a net index, creating nets
    // on the fly for name-only files.
    let mut resolve_net = |item: &Sx, nets: &mut Vec<Net>| -> usize {
        let Some(n) = item.child("net") else { return 0 };
        let a = n.args();
        match a.first() {
            Some(Sx::Atom(x)) if x.parse::<i64>().is_ok() && !named_nets => {
                let code = x.parse::<i64>().unwrap();
                *by_code.get(&code).unwrap_or(&0)
            }
            Some(first) => {
                // (net "name") in v10, or (net 5 "name") in older pads.
                let name = if a.len() >= 2 { a[1].text().unwrap_or("") } else { first.text().unwrap_or("") };
                if name.is_empty() {
                    return 0;
                }
                if let Some(&i) = by_name.get(name) {
                    return i;
                }
                let idx = nets.len();
                nets.push(Net { name: name.to_string(), code: 0, class: 0 });
                by_name.insert(name.to_string(), idx);
                idx
            }
            None => 0,
        }
    };

    // ---- footprints -----------------------------------------------------
    let mut edge_segs: Vec<(P, P)> = Vec::new();
    for fp in root.items().iter().filter(|c| matches!(c.head(), Some("footprint") | Some("module"))) {
        let at = fp.child_nums("at");
        let fpos = P::new(at.first().copied().unwrap_or(0.0), at.get(1).copied().unwrap_or(0.0));
        let fang = at.get(2).copied().unwrap_or(0.0);
        let reference = fp
            .children("property")
            .find(|p| p.args().first().and_then(|a| a.text()) == Some("Reference"))
            .and_then(|p| p.args().get(1).and_then(|a| a.text()))
            .or_else(|| {
                fp.children("fp_text")
                    .find(|t| t.args().first().and_then(|a| a.text()) == Some("reference"))
                    .and_then(|t| t.args().get(1).and_then(|a| a.text()))
            })
            .unwrap_or("?")
            .to_string();
        let fp_clear = fp.child_num("clearance").or_else(|| fp.child_num("local_clearance"));
        let to_board = |p: P| p.rotate_kicad(fang) + fpos;

        for pad in fp.children("pad") {
            let a = pad.args();
            let number = a.first().and_then(|x| x.text()).unwrap_or("").to_string();
            let ptype = a.get(1).and_then(|x| x.text()).unwrap_or("smd");
            let pshape = a.get(2).and_then(|x| x.text()).unwrap_or("rect");
            let pat = pad.child_nums("at");
            let local = P::new(pat.first().copied().unwrap_or(0.0), pat.get(1).copied().unwrap_or(0.0));
            let pang = pat.get(2).copied().unwrap_or(0.0);
            let pos = to_board(local);
            let size = pad.child_nums("size");
            let (w, h) = (size.first().copied().unwrap_or(0.0), size.get(1).copied().unwrap_or(size.first().copied().unwrap_or(0.0)));
            // Drill and shape offset.
            let mut hole = None;
            let mut offset = P::default();
            if let Some(d) = pad.child("drill") {
                let mut nums = Vec::new();
                let mut oval = false;
                for x in d.args() {
                    match x {
                        Sx::Atom(t) if t == "oval" => oval = true,
                        Sx::List(..) if x.head() == Some("offset") => {
                            let o: Vec<f64> = x.args().iter().filter_map(|v| v.num()).collect();
                            if o.len() >= 2 {
                                offset = P::new(o[0], o[1]);
                            }
                        }
                        _ => {
                            if let Some(v) = x.num() {
                                nums.push(v);
                            }
                        }
                    }
                }
                if let Some(&dx) = nums.first() {
                    if dx > 0.0 {
                        let dy = if oval { nums.get(1).copied().unwrap_or(dx) } else { dx };
                        hole = Some(Shape::oval(pos, dx, dy, pang));
                    }
                }
            }
            let center = pos + offset.rotate_kicad(pang);
            let layers = mask_of(&pad.child_texts("layers"));
            let mut shapes = Vec::new();
            if w > 0.0 && h > 0.0 {
                match pshape {
                    "circle" => shapes.push(Shape::circle(center, w / 2.0)),
                    "oval" => shapes.push(Shape::oval(center, w, h, pang)),
                    "roundrect" => {
                        let rr = pad.child_num("roundrect_rratio").unwrap_or(0.25);
                        shapes.push(Shape::round_rect(center, w, h, rr * w.min(h), pang));
                    }
                    "trapezoid" => {
                        let d = pad.child_nums("rect_delta");
                        let (dx, dy) = (d.first().copied().unwrap_or(0.0).abs(), d.get(1).copied().unwrap_or(0.0).abs());
                        shapes.push(Shape::round_rect(center, w + dy, h + dx, 0.0, pang));
                    }
                    "custom" => {
                        let anchor = pad.child("options").and_then(|o| o.child_text("anchor")).unwrap_or("rect");
                        if anchor == "circle" {
                            shapes.push(Shape::circle(center, w / 2.0));
                        } else {
                            shapes.push(Shape::round_rect(center, w, h, 0.0, pang));
                        }
                        if let Some(prims) = pad.child("primitives") {
                            let pl = |p: P| p.rotate_kicad(pang) + center;
                            for g in prims.args() {
                                let width = g.child_num("width").unwrap_or(0.0);
                                match g.head() {
                                    Some("gr_poly") => {
                                        let pts: Vec<P> = pts_of(g).into_iter().map(pl).collect();
                                        if pts.len() >= 3 {
                                            shapes.push(Shape::polygon(pts, width / 2.0));
                                        }
                                    }
                                    Some("gr_circle") => {
                                        let c = xy(g.child_nums("center"));
                                        let e = xy(g.child_nums("end"));
                                        let r = c.dist(e);
                                        let filled = g.child_text("fill").map(|f| f == "yes" || f == "solid").unwrap_or(width == 0.0);
                                        if filled {
                                            shapes.push(Shape::circle(pl(c), r + width / 2.0));
                                        } else {
                                            let pts = crate::geom::arc_from_center(c, r, 0.0, std::f64::consts::TAU, ARC_TOL);
                                            for s in pts.windows(2) {
                                                shapes.push(Shape::capsule(pl(s[0]), pl(s[1]), width / 2.0));
                                            }
                                        }
                                    }
                                    Some("gr_line") => {
                                        let s = xy(g.child_nums("start"));
                                        let e = xy(g.child_nums("end"));
                                        shapes.push(Shape::capsule(pl(s), pl(e), width / 2.0));
                                    }
                                    Some("gr_rect") => {
                                        let s = xy(g.child_nums("start"));
                                        let e = xy(g.child_nums("end"));
                                        let pts = vec![s, P::new(e.x, s.y), e, P::new(s.x, e.y)].into_iter().map(pl).collect();
                                        shapes.push(Shape::polygon(pts, width / 2.0));
                                    }
                                    Some("gr_arc") => {
                                        let s = xy(g.child_nums("start"));
                                        let m = xy(g.child_nums("mid"));
                                        let e = xy(g.child_nums("end"));
                                        let pts = arc_points(s, m, e, ARC_TOL);
                                        for seg in pts.windows(2) {
                                            shapes.push(Shape::capsule(pl(seg[0]), pl(seg[1]), width / 2.0));
                                        }
                                    }
                                    _ => {}
                                }
                            }
                        }
                    }
                    // rect, chamfered rect (conservatively the full rect)
                    _ => {
                        shapes.push(Shape::round_rect(center, w, h, 0.0, pang));
                    }
                }
            }
            let net = resolve_net(pad, &mut b.nets);
            let plated = ptype != "np_thru_hole";
            // A non-plated hole whose pad is no larger than its drill has no copper.
            let mut layers = layers & all;
            if !plated {
                if let (Some(hs), Some(s)) = (&hole, shapes.first()) {
                    if s.bbox().width() <= hs.bbox().width() + 1e-6 && s.bbox().height() <= hs.bbox().height() + 1e-6 {
                        shapes.clear();
                        layers = 0;
                    }
                }
            }
            if ptype == "connect" || ptype == "smd" {
                // Plating-free pads: no hole.
                hole = None;
            }
            let clearance = pad.child_num("clearance").or_else(|| pad.child_num("local_clearance")).or(fp_clear);
            b.pads.push(Pad { net, reference: reference.clone(), number, pos: center, shapes, layers, hole, plated, clearance });
        }

        // Footprint graphics: copper shapes and Edge.Cuts cutouts.
        for g in fp.items() {
            let Some(head) = g.head() else { continue };
            if matches!(head, "fp_text" | "property" | "fp_text_box") {
                if let Some(&li) = g.child_text("layer").and_then(|l| layer_idx.get(l)) {
                    let hidden = g.has_atom("hide")
                        || g.child_text("hide") == Some("yes")
                        || g.child("effects").map(|e| e.has_atom("hide") || e.child_text("hide") == Some("yes")).unwrap_or(false);
                    if !hidden {
                        if let Some(s) = text_shape(g, &to_board, fang) {
                            b.graphics.push(CopperGraphic { shape: s, layer: li, net: 0 });
                        }
                    }
                }
                continue;
            }
            if !head.starts_with("fp_") || head == "fp_text" {
                continue;
            }
            let lname = g.child_text("layer").unwrap_or("");
            if lname == "Edge.Cuts" {
                for (p, q) in graphic_segments(g, &to_board) {
                    edge_segs.push((p, q));
                }
            } else if let Some(&li) = layer_idx.get(lname) {
                let net = resolve_net(g, &mut b.nets);
                for s in graphic_copper(g, &to_board) {
                    b.graphics.push(CopperGraphic { shape: s, layer: li, net });
                }
            }
        }
        // Zones inside footprints (keepouts mostly).
        for z in fp.children("zone") {
            read_zone(z, &mask_of, &mut resolve_net, &mut b);
        }
    }

    // ---- board graphics ---------------------------------------------------
    let ident = |p: P| p;
    for g in root.items() {
        let Some(head) = g.head() else { continue };
        if head == "gr_text" || head == "gr_text_box" {
            if let Some(&li) = g.child_text("layer").and_then(|l| layer_idx.get(l)) {
                if let Some(s) = text_shape(g, &ident, 0.0) {
                    b.graphics.push(CopperGraphic { shape: s, layer: li, net: 0 });
                }
            }
            continue;
        }
        if !head.starts_with("gr_") {
            continue;
        }
        let lname = g.child_text("layer").unwrap_or("");
        if lname == "Edge.Cuts" {
            for (p, q) in graphic_segments(g, &ident) {
                edge_segs.push((p, q));
            }
        } else if let Some(&li) = layer_idx.get(lname) {
            let net = resolve_net(g, &mut b.nets);
            for s in graphic_copper(g, &ident) {
                b.graphics.push(CopperGraphic { shape: s, layer: li, net });
            }
        }
    }

    // ---- existing routing -------------------------------------------------
    for t in root.items() {
        match t.head() {
            Some("segment") => {
                let Some(&li) = t.child_text("layer").and_then(|l| layer_idx.get(l)) else { continue };
                let net = resolve_net(t, &mut b.nets);
                b.tracks.push(Track { a: xy(t.child_nums("start")), b: xy(t.child_nums("end")), width: t.child_num("width").unwrap_or(0.25), layer: li, net });
            }
            Some("arc") => {
                let Some(&li) = t.child_text("layer").and_then(|l| layer_idx.get(l)) else { continue };
                let net = resolve_net(t, &mut b.nets);
                let w = t.child_num("width").unwrap_or(0.25);
                let pts = arc_points(xy(t.child_nums("start")), xy(t.child_nums("mid")), xy(t.child_nums("end")), ARC_TOL);
                for s in pts.windows(2) {
                    b.tracks.push(Track { a: s[0], b: s[1], width: w, layer: li, net });
                }
            }
            Some("via") => {
                let net = resolve_net(t, &mut b.nets);
                let ls = t.child_texts("layers");
                let mut layers = all;
                if ls.len() == 2 {
                    if let (Some(&i0), Some(&i1)) = (layer_idx.get(ls[0]), layer_idx.get(ls[1])) {
                        let (lo, hi) = (i0.min(i1), i0.max(i1));
                        layers = 0;
                        for i in lo..=hi {
                            layers |= 1 << i;
                        }
                    }
                }
                b.vias.push(Via {
                    at: xy(t.child_nums("at")),
                    diameter: t.child_num("size").unwrap_or(0.8),
                    drill: t.child_num("drill").unwrap_or(0.4),
                    net,
                    layers,
                });
            }
            Some("zone") => read_zone(t, &mask_of, &mut resolve_net, &mut b),
            _ => {}
        }
    }

    b.outline = chain_loops(&edge_segs);
    if b.outline.is_empty() && !edge_segs.is_empty() {
        b.warnings.push("Edge.Cuts outline is not closed; board edge ignored".into());
    }

    // ---- net classes and rules ---------------------------------------------
    apply_rules(&mut b, &root, pro_json)?;

    Ok((b, KicadFile { text: text.to_string(), version, named_nets, close_at }))
}

/// Conservative rectangle around a copper text item.
fn text_shape(g: &Sx, tf: &dyn Fn(P) -> P, parent_angle: f64) -> Option<Shape> {
    let head = g.head().unwrap_or("");
    if head.ends_with("text_box") {
        let mut pts = pts_of(g);
        if pts.is_empty() {
            let s = xy(g.child_nums("start"));
            let e = xy(g.child_nums("end"));
            pts = vec![s, P::new(e.x, s.y), e, P::new(s.x, e.y)];
        }
        let pts: Vec<P> = pts.into_iter().map(tf).collect();
        return if pts.len() >= 3 { Some(Shape::polygon(pts, 0.1)) } else { None };
    }
    // (gr_text "TEXT" ...) / (fp_text kind "TEXT" ...) / (property "Name" "TEXT" ...)
    let a = g.args();
    let text = match head {
        "gr_text" => a.first().and_then(|x| x.text()),
        _ => a.get(1).and_then(|x| x.text()),
    }?;
    if text.trim().is_empty() {
        return None;
    }
    let at = g.child_nums("at");
    let local = P::new(at.first().copied().unwrap_or(0.0), at.get(1).copied().unwrap_or(0.0));
    let ang = at.get(2).copied().unwrap_or(0.0);
    let _ = parent_angle;
    let eff = g.child("effects");
    let font = eff.and_then(|e| e.child("font"));
    let size = font.map(|f| f.child_nums("size")).unwrap_or_default();
    let (h, w) = (size.first().copied().unwrap_or(1.0), size.get(1).copied().unwrap_or(1.0));
    let th = font.and_then(|f| f.child_num("thickness")).unwrap_or(0.15);
    let lines: Vec<&str> = text.split('\n').collect();
    let maxc = lines.iter().map(|l| l.chars().count()).max().unwrap_or(1) as f64;
    let bw = maxc * w * 1.1 + th;
    let bh = lines.len() as f64 * h * 1.5 + th;
    let just =
        eff.and_then(|e| e.child("justify")).map(|j| j.args().iter().filter_map(|x| x.text()).map(|s| s.to_string()).collect::<Vec<_>>()).unwrap_or_default();
    let mut ox = 0.0;
    let mut oy = 0.0;
    if just.iter().any(|j| j == "left") {
        ox = bw / 2.0;
    }
    if just.iter().any(|j| j == "right") {
        ox = -bw / 2.0;
    }
    if just.iter().any(|j| j == "top") {
        oy = bh / 2.0;
    }
    if just.iter().any(|j| j == "bottom") {
        oy = -bh / 2.0;
    }
    let c = tf(local);
    let r = Shape::round_rect(P::default(), bw, bh, 0.0, 0.0);
    // Text angle in files is absolute; rotate the offset box about the anchor.
    let pts: Vec<P> = r.core.iter().map(|&p| (p + P::new(ox, oy)).rotate_kicad(ang) + c).collect();
    Some(Shape::polygon(pts, 0.0))
}

fn xy(v: Vec<f64>) -> P {
    P::new(v.first().copied().unwrap_or(0.0), v.get(1).copied().unwrap_or(0.0))
}

fn pts_of(g: &Sx) -> Vec<P> {
    let mut out = Vec::new();
    if let Some(pts) = g.child("pts") {
        for p in pts.args() {
            match p.head() {
                Some("xy") => out.push(xy(p.args().iter().filter_map(|a| a.num()).collect())),
                Some("arc") => {
                    let s = xy(p.child_nums("start"));
                    let m = xy(p.child_nums("mid"));
                    let e = xy(p.child_nums("end"));
                    let a = arc_points(s, m, e, ARC_TOL);
                    out.extend(a);
                }
                _ => {}
            }
        }
    }
    out
}

/// Outline segments of a graphic item (for Edge.Cuts).
fn graphic_segments(g: &Sx, tf: &dyn Fn(P) -> P) -> Vec<(P, P)> {
    let head = g.head().unwrap_or("");
    let kind = head.trim_start_matches("gr_").trim_start_matches("fp_");
    let mut out = Vec::new();
    let poly = |pts: Vec<P>, out: &mut Vec<(P, P)>| {
        let n = pts.len();
        for i in 0..n {
            out.push((tf(pts[i]), tf(pts[(i + 1) % n])));
        }
    };
    match kind {
        "line" => out.push((tf(xy(g.child_nums("start"))), tf(xy(g.child_nums("end"))))),
        "rect" => {
            let s = xy(g.child_nums("start"));
            let e = xy(g.child_nums("end"));
            poly(vec![s, P::new(e.x, s.y), e, P::new(s.x, e.y)], &mut out);
        }
        "circle" => {
            let c = xy(g.child_nums("center"));
            let e = xy(g.child_nums("end"));
            let pts = crate::geom::arc_from_center(c, c.dist(e), 0.0, std::f64::consts::TAU, ARC_TOL);
            let mut pts = pts;
            pts.pop();
            poly(pts, &mut out);
        }
        "arc" => {
            let pts = if g.child("mid").is_some() {
                arc_points(xy(g.child_nums("start")), xy(g.child_nums("mid")), xy(g.child_nums("end")), ARC_TOL)
            } else {
                // KiCad 5: (start = centre) (end = arc start) (angle deg)
                let c = xy(g.child_nums("start"));
                let s = xy(g.child_nums("end"));
                let ang = g.child_num("angle").unwrap_or(0.0);
                let a0 = (s.y - c.y).atan2(s.x - c.x);
                crate::geom::arc_from_center(c, c.dist(s), a0, ang.to_radians(), ARC_TOL)
            };
            for s in pts.windows(2) {
                out.push((tf(s[0]), tf(s[1])));
            }
        }
        "poly" => poly(pts_of(g), &mut out),
        "curve" => {
            let p = pts_of(g);
            if p.len() == 4 {
                let n = 32;
                let mut prev = p[0];
                for i in 1..=n {
                    let t = i as f64 / n as f64;
                    let u = 1.0 - t;
                    let q = p[0] * (u * u * u) + p[1] * (3.0 * u * u * t) + p[2] * (3.0 * u * t * t) + p[3] * (t * t * t);
                    out.push((tf(prev), tf(q)));
                    prev = q;
                }
            }
        }
        _ => {}
    }
    out
}

/// Copper shapes of a graphic item on a copper layer.
fn graphic_copper(g: &Sx, tf: &dyn Fn(P) -> P) -> Vec<Shape> {
    let head = g.head().unwrap_or("");
    let kind = head.trim_start_matches("gr_").trim_start_matches("fp_");
    let width = g.child("stroke").and_then(|s| s.child_num("width")).or_else(|| g.child_num("width")).unwrap_or(0.0);
    let filled = g.child_text("fill").map(|f| f == "yes" || f == "solid").unwrap_or(false) || (kind == "poly" && g.child("fill").is_none() && width == 0.0);
    let mut out = Vec::new();
    match kind {
        "poly" | "rect" if filled => {
            let pts: Vec<P> = if kind == "rect" {
                let s = xy(g.child_nums("start"));
                let e = xy(g.child_nums("end"));
                vec![s, P::new(e.x, s.y), e, P::new(s.x, e.y)]
            } else {
                pts_of(g)
            };
            let pts: Vec<P> = pts.into_iter().map(tf).collect();
            if pts.len() >= 3 {
                out.push(Shape::polygon(pts, width / 2.0));
            }
        }
        "circle" if filled => {
            let c = xy(g.child_nums("center"));
            let e = xy(g.child_nums("end"));
            out.push(Shape::circle(tf(c), c.dist(e) + width / 2.0));
        }
        _ => {
            for (p, q) in graphic_segments(g, tf) {
                out.push(Shape::capsule(p, q, width.max(0.01) / 2.0));
            }
        }
    }
    out
}

fn read_zone(z: &Sx, mask_of: &dyn Fn(&[&str]) -> LayerMask, resolve_net: &mut dyn FnMut(&Sx, &mut Vec<Net>) -> usize, b: &mut Board) {
    let mut names = z.child_texts("layers");
    if names.is_empty() {
        if let Some(l) = z.child_text("layer") {
            names.push(l);
        }
    }
    let layers = mask_of(&names);
    // Teardrops are generated with routing; they are not real zones.
    if z.child("attr").and_then(|a| a.child("teardrop")).is_some() {
        return;
    }
    let poly = z.child("polygon").map(pts_of).unwrap_or_default();
    if poly.len() < 3 || layers == 0 {
        return;
    }
    if let Some(k) = z.child("keepout") {
        let no = |what: &str| k.child_text(what) == Some("not_allowed");
        if no("tracks") || no("vias") || no("copperpour") {
            b.keepouts.push(Keepout { poly, layers, no_tracks: no("tracks"), no_vias: no("vias"), no_pour: no("copperpour") });
        }
        return;
    }
    let net = resolve_net(z, &mut b.nets);
    let cp = z.child("connect_pads");
    let clearance = cp.and_then(|c| c.child_num("clearance")).unwrap_or(0.5);
    let pad_connect = match cp.and_then(|c| c.args().first()).and_then(|a| a.text()) {
        Some("no") => 0,
        Some("thru_hole_only") => 1,
        Some("yes") => 3,
        _ => 2,
    };
    let fill = z.child("fill");
    b.zones.push(Zone {
        net,
        layers,
        poly,
        clearance,
        min_thickness: z.child_num("min_thickness").unwrap_or(0.25),
        priority: z.child_num("priority").unwrap_or(0.0) as i64,
        pad_connect,
        thermal_gap: fill.and_then(|f| f.child_num("thermal_gap")).unwrap_or(0.5),
        thermal_spoke: fill.and_then(|f| f.child_num("thermal_bridge_width")).unwrap_or(0.5),
    });
}

/// Join loose outline segments into closed loops.
pub fn chain_loops(segs: &[(P, P)]) -> Vec<Vec<P>> {
    const EPS: f64 = 0.002;
    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    // Grid hash of endpoints for speed.
    let key = |p: P| ((p.x / 0.01).round() as i64, (p.y / 0.01).round() as i64);
    let mut idx: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, (a, b)) in segs.iter().enumerate() {
        idx.entry(key(*a)).or_default().push(i);
        idx.entry(key(*b)).or_default().push(i);
    }
    let find = |p: P, used: &Vec<bool>| -> Option<(usize, bool)> {
        let (kx, ky) = key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(v) = idx.get(&(kx + dx, ky + dy)) {
                    for &i in v {
                        if used[i] {
                            continue;
                        }
                        if segs[i].0.dist(p) < EPS {
                            return Some((i, false));
                        }
                        if segs[i].1.dist(p) < EPS {
                            return Some((i, true));
                        }
                    }
                }
            }
        }
        None
    };
    for s in 0..segs.len() {
        if used[s] || segs[s].0.dist(segs[s].1) < 1e-9 {
            used[s] = true;
            continue;
        }
        used[s] = true;
        let start = segs[s].0;
        let mut pts = vec![segs[s].0, segs[s].1];
        let mut cur = segs[s].1;
        let mut closed = false;
        for _ in 0..segs.len() {
            if cur.dist(start) < EPS && pts.len() > 2 {
                closed = true;
                break;
            }
            match find(cur, &used) {
                Some((i, rev)) => {
                    used[i] = true;
                    let next = if rev { segs[i].0 } else { segs[i].1 };
                    pts.push(next);
                    cur = next;
                }
                None => break,
            }
        }
        if !closed && cur.dist(start) < EPS && pts.len() > 2 {
            closed = true;
        }
        if closed {
            pts.pop();
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }
    }
    loops
}

// ---- rules ----------------------------------------------------------------

fn wildcard(pat: &str, s: &str) -> bool {
    // '*' and '?' wildcards; KiCad also accepts regexes, which we treat as
    // literal unless they are plain wildcards.
    let p: Vec<char> = pat.chars().collect();
    let t: Vec<char> = s.chars().collect();
    let (mut i, mut j, mut star, mut mark) = (0usize, 0usize, None::<usize>, 0usize);
    while j < t.len() {
        if i < p.len() && (p[i] == '?' || p[i] == t[j]) {
            i += 1;
            j += 1;
        } else if i < p.len() && p[i] == '*' {
            star = Some(i);
            mark = j;
            i += 1;
        } else if let Some(si) = star {
            i = si + 1;
            mark += 1;
            j = mark;
        } else {
            return false;
        }
    }
    while i < p.len() && p[i] == '*' {
        i += 1;
    }
    i == p.len()
}

fn apply_rules(b: &mut Board, root: &Sx, pro_json: Option<&str>) -> Result<()> {
    let mut classes: Vec<NetClass> = vec![NetClass { name: "Default".into(), clearance: 0.2, track_width: 0.25, via_diameter: 0.8, via_drill: 0.4 }];
    let mut assign: HashMap<String, String> = HashMap::new();
    let mut patterns: Vec<(String, String)> = Vec::new();
    let mut r = Rules {
        min_clearance: 0.0,
        min_track_width: 0.0,
        min_via_diameter: 0.0,
        min_via_drill: 0.0,
        min_annular: 0.0,
        edge_clearance: 0.0,
        hole_clearance: 0.0,
        hole_to_hole: 0.25,
    };

    // KiCad 5 stores net classes inside the board file.
    for nc in root.children("net_class") {
        let a = nc.args();
        let name = a.first().and_then(|x| x.text()).unwrap_or("Default").to_string();
        let c = NetClass {
            name: name.clone(),
            clearance: nc.child_num("clearance").unwrap_or(0.2),
            track_width: nc.child_num("trace_width").unwrap_or(0.25),
            via_diameter: nc.child_num("via_dia").unwrap_or(0.8),
            via_drill: nc.child_num("via_drill").unwrap_or(0.4),
        };
        for n in nc.children("add_net") {
            if let Some(t) = n.args().first().and_then(|x| x.text()) {
                assign.insert(t.to_string(), name.clone());
            }
        }
        if name == "Default" {
            classes[0] = c;
        } else {
            classes.push(c);
        }
    }
    if let Some(setup) = root.child("setup") {
        if let Some(v) = setup.child_num("copper_edge_clearance").or_else(|| setup.child_num("edge_clearance")) {
            r.edge_clearance = v;
        }
    }

    if let Some(js) = pro_json {
        let v: serde_json::Value = serde_json::from_str(js).context("parsing .kicad_pro")?;
        let rules = &v["board"]["design_settings"]["rules"];
        let g = |k: &str| rules[k].as_f64();
        r.min_clearance = g("min_clearance").unwrap_or(0.0);
        r.min_track_width = g("min_track_width").unwrap_or(0.0);
        r.min_via_diameter = g("min_via_diameter").unwrap_or(0.0);
        r.min_via_drill = g("min_through_hole_diameter").unwrap_or(0.0);
        r.min_annular = g("min_via_annular_width").or(g("min_via_annulus")).unwrap_or(0.0);
        r.edge_clearance = g("min_copper_edge_clearance").unwrap_or(r.edge_clearance);
        r.hole_clearance = g("min_hole_clearance").unwrap_or(0.0);
        r.hole_to_hole = g("min_hole_to_hole").unwrap_or(0.25);
        let ns = &v["net_settings"];
        if let Some(cl) = ns["classes"].as_array() {
            // Default first so others can inherit unset (null) fields.
            let mut def = classes[0].clone();
            for c in cl {
                if c["name"].as_str() == Some("Default") {
                    def = NetClass {
                        name: "Default".into(),
                        clearance: c["clearance"].as_f64().unwrap_or(def.clearance),
                        track_width: c["track_width"].as_f64().unwrap_or(def.track_width),
                        via_diameter: c["via_diameter"].as_f64().unwrap_or(def.via_diameter),
                        via_drill: c["via_drill"].as_f64().unwrap_or(def.via_drill),
                    };
                }
            }
            classes = vec![def.clone()];
            for c in cl {
                let name = c["name"].as_str().unwrap_or("").to_string();
                if name == "Default" || name.is_empty() {
                    continue;
                }
                classes.push(NetClass {
                    name: name.clone(),
                    clearance: c["clearance"].as_f64().unwrap_or(def.clearance),
                    track_width: c["track_width"].as_f64().unwrap_or(def.track_width),
                    via_diameter: c["via_diameter"].as_f64().unwrap_or(def.via_diameter),
                    via_drill: c["via_drill"].as_f64().unwrap_or(def.via_drill),
                });
                // KiCad 6 lists member nets in the class.
                if let Some(nets) = c["nets"].as_array() {
                    for n in nets {
                        if let Some(n) = n.as_str() {
                            assign.insert(n.to_string(), name.clone());
                        }
                    }
                }
            }
        }
        if let Some(a) = ns["netclass_assignments"].as_object() {
            for (net, cls) in a {
                let cls = match cls {
                    serde_json::Value::String(s) => s.clone(),
                    serde_json::Value::Array(v) => v.first().and_then(|x| x.as_str()).unwrap_or("Default").to_string(),
                    _ => continue,
                };
                assign.insert(net.clone(), cls);
            }
        }
        if let Some(p) = ns["netclass_patterns"].as_array() {
            for e in p {
                if let (Some(c), Some(pat)) = (e["netclass"].as_str(), e["pattern"].as_str()) {
                    patterns.push((pat.to_string(), c.to_string()));
                }
            }
        }
    }

    // Enforce board minimums on the classes themselves.
    for c in &mut classes {
        c.clearance = c.clearance.max(r.min_clearance);
        c.track_width = c.track_width.max(r.min_track_width);
        c.via_drill = c.via_drill.max(r.min_via_drill);
        c.via_diameter = c.via_diameter.max(r.min_via_diameter).max(c.via_drill + 2.0 * r.min_annular);
    }
    let class_idx: HashMap<String, usize> = classes.iter().enumerate().map(|(i, c)| (c.name.clone(), i)).collect();
    for n in b.nets.iter_mut() {
        let mut ci = 0;
        if let Some(c) = assign.get(&n.name).and_then(|c| class_idx.get(c)) {
            ci = *c;
        } else {
            for (pat, c) in &patterns {
                let short = n.name.rsplit('/').next().unwrap_or(&n.name);
                if wildcard(pat, &n.name) || wildcard(pat, short) {
                    if let Some(&i) = class_idx.get(c) {
                        ci = i;
                        break;
                    }
                }
            }
        }
        n.class = ci;
    }
    b.classes = classes;
    b.rules = r;
    Ok(())
}

// ---- writer -----------------------------------------------------------------

/// Stable pseudo-UUID derived from the item's content.
fn uuid_for(seed: u64) -> String {
    let mut x = seed ^ 0x9E37_79B9_7F4A_7C15;
    let mut next = || {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        x
    };
    let a = next();
    let b2 = next();
    format!(
        "{:08x}-{:04x}-4{:03x}-{:04x}-{:012x}",
        (a >> 32) as u32,
        (a >> 16) as u16,
        (a & 0xfff) as u16,
        (((b2 >> 48) as u16) & 0x3fff) | 0x8000,
        b2 & 0xffff_ffff_ffff
    )
}

fn hash_str(s: &str) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in s.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

/// Render new tracks and vias as KiCad items, in the file's own style.
pub fn render_items(f: &KicadFile, b: &Board, tracks: &[Track], vias: &[Via]) -> String {
    let mut out = String::new();
    let net_ref = |n: usize| -> String {
        if f.named_nets {
            kq(&b.nets[n].name)
        } else {
            b.nets[n].code.to_string()
        }
    };
    let mut seq: u64 = hash_str(&f.text[..f.text.len().min(4096)]);
    for t in tracks {
        let body = format!(
            "\t(segment\n\t\t(start {} {})\n\t\t(end {} {})\n\t\t(width {})\n\t\t(layer {})\n\t\t(net {})\n",
            fmt_mm(t.a.x),
            fmt_mm(t.a.y),
            fmt_mm(t.b.x),
            fmt_mm(t.b.y),
            fmt_mm(t.width),
            kq(&b.layers[t.layer].name),
            net_ref(t.net)
        );
        seq = seq.wrapping_add(hash_str(&body)).wrapping_add(1);
        out.push_str(&body);
        out.push_str(&format!("\t\t(uuid {})\n\t)\n", kq(&uuid_for(seq))));
    }
    for v in vias {
        let lo = v.layers.trailing_zeros() as usize;
        let hi = 63 - v.layers.leading_zeros() as usize;
        let body = format!(
            "\t(via\n\t\t(at {} {})\n\t\t(size {})\n\t\t(drill {})\n\t\t(layers {} {})\n\t\t(net {})\n",
            fmt_mm(v.at.x),
            fmt_mm(v.at.y),
            fmt_mm(v.diameter),
            fmt_mm(v.drill),
            kq(&b.layers[lo].name),
            kq(&b.layers[hi.min(b.layers.len() - 1)].name),
            net_ref(v.net)
        );
        seq = seq.wrapping_add(hash_str(&body)).wrapping_add(1);
        out.push_str(&body);
        out.push_str(&format!("\t\t(uuid {})\n\t)\n", kq(&uuid_for(seq))));
    }
    out
}

/// Original file text with the new items spliced in before the final `)`.
pub fn write_routed(f: &KicadFile, b: &Board, tracks: &[Track], vias: &[Via]) -> Result<String> {
    if f.close_at >= f.text.len() || f.text.as_bytes()[f.close_at] != b')' {
        bail!("internal: closing parenthesis not found");
    }
    let items = render_items(f, b, tracks, vias);
    let mut s = String::with_capacity(f.text.len() + items.len() + 2);
    let head = &f.text[..f.close_at];
    s.push_str(head);
    if !head.ends_with('\n') {
        s.push('\n');
    }
    s.push_str(&items);
    s.push_str(&f.text[f.close_at..]);
    Ok(s)
}

/// Text of the board with every existing segment, arc and via removed
/// (used to make benchmark inputs and for `--rip-up-all`).
pub fn strip_routing(text: &str) -> Result<String> {
    let top = parse(text)?;
    let root = top.into_iter().find(|t| t.head() == Some("kicad_pcb")).ok_or_else(|| anyhow!("not a KiCad board"))?;
    let mut cut: Vec<(usize, usize)> = root
        .items()
        .iter()
        .filter(|c| {
            matches!(c.head(), Some("segment") | Some("arc") | Some("via"))
                || (c.head() == Some("zone") && c.child("attr").and_then(|a| a.child("teardrop")).is_some())
        })
        .map(|c| (c.span().start, c.span().end))
        .collect();
    cut.sort();
    let mut out = String::with_capacity(text.len());
    let mut pos = 0;
    for (s, e) in cut {
        // Also drop the indentation before the item and the newline after it.
        let mut s2 = s;
        while s2 > pos && matches!(text.as_bytes()[s2 - 1], b'\t' | b' ') {
            s2 -= 1;
        }
        out.push_str(&text[pos..s2]);
        let mut e2 = e;
        if text.as_bytes().get(e2) == Some(&b'\n') {
            e2 += 1;
        }
        pos = e2;
    }
    out.push_str(&text[pos..]);
    Ok(out)
}

/// Bounding box of all pads (used when there is no outline).
pub fn pads_bbox(b: &Board) -> BBox {
    let mut bb = BBox::EMPTY;
    for p in &b.pads {
        bb = bb.union(&p.bbox());
    }
    bb
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wildcards() {
        assert!(wildcard("GND", "GND"));
        assert!(wildcard("+*V", "+3.3V"));
        assert!(wildcard("D?", "D1"));
        assert!(!wildcard("D?", "D10"));
        assert!(wildcard("*", ""));
    }
    #[test]
    fn chains_rectangle() {
        let a = P::new(0.0, 0.0);
        let b = P::new(10.0, 0.0);
        let c = P::new(10.0, 5.0);
        let d = P::new(0.0, 5.0);
        let loops = chain_loops(&[(a, b), (c, b), (c, d), (d, a)]);
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].len(), 4);
    }
}
