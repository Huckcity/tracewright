//! Specctra DSN reader and SES writer, so tracewright can stand in for
//! Freerouting in any tool that speaks Specctra (KiCad, EasyEDA, …).
//!
//! DSN coordinates are y-up; the board model is y-down (KiCad's frame), so
//! y is negated on the way in and again on the way out.

use std::collections::HashMap;
use std::path::Path;

use anyhow::{anyhow, Context, Result};

use crate::board::*;
use crate::geom::{Shape, P};
use crate::sexpr::{parse_opts, Sx};

pub struct DsnFile {
    /// Board name from `(pcb NAME ...)`.
    pub name: String,
    /// Millimetres per DSN coordinate unit.
    pub mm_per_unit: f64,
    /// Layer names as written in the DSN, by board layer index.
    pub layer_names: Vec<String>,
    /// Via padstack name per net class index, and the default.
    pub class_via: Vec<String>,
    /// Via padstack shapes (name → diameter in mm).
    pub via_dia: HashMap<String, f64>,
}

fn unit_mm(u: &str) -> f64 {
    match u.to_ascii_lowercase().as_str() {
        "inch" => 25.4,
        "mil" => 0.0254,
        "cm" => 10.0,
        "mm" => 1.0,
        "um" => 0.001,
        _ => 0.001,
    }
}

fn nums(items: &[Sx]) -> Vec<f64> {
    items.iter().filter_map(|x| x.num()).collect()
}

/// `Via[0-1]_800:400_um` → (0.8, 0.4) mm.
fn via_dims_from_name(name: &str) -> Option<(f64, f64)> {
    let tail = name.rsplit('_').nth(1)?;
    let unit = name.rsplit('_').next()?;
    let (d, h) = tail.split_once(':')?;
    let k = unit_mm(unit);
    Some((d.parse::<f64>().ok()? * k, h.parse::<f64>().ok()? * k))
}

pub fn load(path: &Path) -> Result<(Board, DsnFile)> {
    let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    load_str(&text)
}

pub fn load_str(text: &str) -> Result<(Board, DsnFile)> {
    let top = parse_opts(text, true)?;
    let pcb = top.into_iter().find(|t| t.head() == Some("pcb")).ok_or_else(|| anyhow!("not a Specctra DSN file"))?;
    let name = pcb.args().first().and_then(|a| a.text()).unwrap_or("board").to_string();
    let unit = pcb.child_text("unit").or_else(|| pcb.child("resolution").and_then(|r| r.args().first()).and_then(|a| a.text())).unwrap_or("um");
    let k = unit_mm(unit);
    let tp = |x: f64, y: f64| P::new(x * k, -y * k);
    let mut b = Board::default();

    // ---- layers ----
    let structure = pcb.child("structure").ok_or_else(|| anyhow!("DSN has no structure section"))?;
    let mut layer_names = Vec::new();
    for l in structure.children("layer") {
        let n = l.args().first().and_then(|a| a.text()).unwrap_or("").to_string();
        let kind = match l.child_text("type") {
            Some("power") => LayerKind::Power,
            Some("mixed") => LayerKind::Mixed,
            Some("jumper") => LayerKind::Jumper,
            _ => LayerKind::Signal,
        };
        layer_names.push(n.clone());
        b.layers.push(Layer { name: n, kind });
    }
    let nl = b.layers.len();
    let all = b.all_layers();
    let lidx: HashMap<&str, usize> = layer_names.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
    let layer_mask = |n: &str| -> LayerMask {
        match n {
            "signal" | "power" | "*" => all,
            _ => lidx.get(n).map(|&i| 1u64 << i).unwrap_or(0),
        }
    };

    // ---- rules ----
    let rule_of = |s: &Sx| -> (Option<f64>, Option<f64>) {
        let r = s.child("rule");
        let w = r.and_then(|r| r.child_num("width")).map(|v| v * k);
        // The plain (clearance x) without a (type ...) qualifier.
        let c = r.and_then(|r| r.children("clearance").find(|c| c.child("type").is_none()).and_then(|c| c.args().first()).and_then(|a| a.num())).map(|v| v * k);
        (w, c)
    };
    let (gw, gc) = rule_of(structure);
    let default_via = structure.child("via").and_then(|v| v.args().first()).and_then(|a| a.text()).unwrap_or("").to_string();

    // ---- library: padstacks and images ----
    let library = pcb.child("library");
    let mut padstacks: HashMap<String, Vec<(LayerMask, Shape)>> = HashMap::new();
    let mut via_dia: HashMap<String, f64> = HashMap::new();
    let mut images: HashMap<String, &Sx> = HashMap::new();
    if let Some(lib) = library {
        for ps in lib.children("padstack") {
            let pname = ps.args().first().and_then(|a| a.text()).unwrap_or("").to_string();
            let mut shapes = Vec::new();
            for sh in ps.children("shape") {
                let Some(s) = sh.args().first() else { continue };
                let a = s.args();
                let lname = a.first().and_then(|x| x.text()).unwrap_or("signal");
                let m = layer_mask(lname);
                let v = nums(a.get(1..).unwrap_or(&[]));
                let shape = match s.head() {
                    Some("circle") => {
                        let d = v.first().copied().unwrap_or(0.0);
                        let c = if v.len() >= 3 { P::new(v[1], v[2]) } else { P::default() };
                        Shape::circle(c, d / 2.0)
                    }
                    Some("rect") if v.len() >= 4 => Shape::polygon(vec![P::new(v[0], v[1]), P::new(v[2], v[1]), P::new(v[2], v[3]), P::new(v[0], v[3])], 0.0),
                    Some("path") if v.len() >= 3 => {
                        let w = v[0];
                        let pts: Vec<P> = v[1..].chunks(2).filter(|c| c.len() == 2).map(|c| P::new(c[0], c[1])).collect();
                        if pts.len() >= 2 {
                            Shape::capsule(pts[0], pts[pts.len() - 1], w / 2.0)
                        } else {
                            Shape::circle(pts[0], w / 2.0)
                        }
                    }
                    Some("polygon") if v.len() >= 7 => {
                        let w = v[0];
                        let pts: Vec<P> = v[1..].chunks(2).filter(|c| c.len() == 2).map(|c| P::new(c[0], c[1])).collect();
                        Shape::polygon(pts, w / 2.0)
                    }
                    _ => continue,
                };
                if let Some("circle") = s.head() {
                    via_dia.entry(pname.clone()).or_insert(shape.r * 2.0 * k);
                }
                shapes.push((m, shape));
            }
            padstacks.insert(pname, shapes);
        }
        for im in lib.children("image") {
            if let Some(n) = im.args().first().and_then(|a| a.text()) {
                images.insert(n.to_string(), im);
            }
        }
    }

    // ---- network: nets and classes ----
    let network = pcb.child("network");
    b.nets.push(Net { name: String::new(), code: 0, class: 0 });
    let mut pin_net: HashMap<String, usize> = HashMap::new();
    let mut net_idx: HashMap<String, usize> = HashMap::new();
    if let Some(nw) = network {
        for n in nw.children("net") {
            let nname = n.args().first().and_then(|a| a.text()).unwrap_or("").to_string();
            let idx = b.nets.len();
            b.nets.push(Net { name: nname.clone(), code: idx as i64, class: 0 });
            net_idx.insert(nname, idx);
            if let Some(pins) = n.child("pins") {
                for p in pins.args() {
                    if let Some(t) = p.text() {
                        pin_net.insert(t.to_string(), idx);
                    }
                }
            }
        }
    }
    let (dw, dd) = via_dims_from_name(&default_via).unwrap_or((0.8, 0.4));
    let dvd = via_dia.get(&default_via).copied().unwrap_or(dw);
    b.classes.push(NetClass { name: "Default".into(), clearance: gc.unwrap_or(0.2), track_width: gw.unwrap_or(0.25), via_diameter: dvd, via_drill: dd });
    let mut class_via = vec![default_via.clone()];
    if let Some(nw) = network {
        for c in nw.children("class") {
            let cname = c.args().first().and_then(|a| a.text()).unwrap_or("").to_string();
            let (w, cl) = rule_of(c);
            let via =
                c.child("circuit").and_then(|ci| ci.child("use_via")).and_then(|u| u.args().first()).and_then(|a| a.text()).unwrap_or(&default_via).to_string();
            let (vd, vh) = via_dims_from_name(&via).unwrap_or((dw, dd));
            let vd = via_dia.get(&via).copied().unwrap_or(vd);
            let ci = b.classes.len();
            b.classes.push(NetClass {
                name: cname,
                clearance: cl.or(gc).unwrap_or(0.2),
                track_width: w.or(gw).unwrap_or(0.25),
                via_diameter: vd,
                via_drill: vh,
            });
            class_via.push(via);
            for n in c.args().iter().skip(1) {
                if let Some(t) = n.text() {
                    if let Some(&ni) = net_idx.get(t) {
                        b.nets[ni].class = ci;
                    }
                }
            }
        }
    }

    // ---- placement → pads ----
    if let Some(pl) = pcb.child("placement") {
        for comp in pl.children("component") {
            let iname = comp.args().first().and_then(|a| a.text()).unwrap_or("");
            let Some(img) = images.get(iname) else { continue };
            for place in comp.children("place") {
                let a = place.args();
                let reference = a.first().and_then(|x| x.text()).unwrap_or("?").to_string();
                let v = nums(a.get(1..).unwrap_or(&[]));
                let (px, py) = (v.first().copied().unwrap_or(0.0), v.get(1).copied().unwrap_or(0.0));
                let back = a.iter().any(|x| x.text() == Some("back"));
                let rot = a.iter().filter_map(|x| x.num()).nth(2).unwrap_or(0.0);
                for pin in img.children("pin") {
                    let pa = pin.args();
                    let psname = pa.first().and_then(|x| x.text()).unwrap_or("");
                    let mut rest: Vec<&Sx> = pa.iter().skip(1).collect();
                    let mut prot = 0.0;
                    if let Some(pos) = rest.iter().position(|x| x.head() == Some("rotate")) {
                        prot = rest[pos].args().first().and_then(|x| x.num()).unwrap_or(0.0);
                        rest.remove(pos);
                    }
                    let pnum = rest.first().and_then(|x| x.text()).unwrap_or("").to_string();
                    let pv: Vec<f64> = rest.iter().skip(1).filter_map(|x| x.num()).collect();
                    let (lx, ly) = (pv.first().copied().unwrap_or(0.0), pv.get(1).copied().unwrap_or(0.0));
                    // Local (y-up) → board (y-up DSN units).
                    let xf = |q: P| -> P {
                        // pin rotation (ccw), then pin offset
                        let r = prot.to_radians();
                        let q = P::new(q.x * r.cos() - q.y * r.sin(), q.x * r.sin() + q.y * r.cos()) + P::new(lx, ly);
                        // back side mirrors the image about its y axis
                        let q = if back { P::new(-q.x, q.y) } else { q };
                        let r = rot.to_radians();
                        let q = P::new(q.x * r.cos() - q.y * r.sin(), q.x * r.sin() + q.y * r.cos());
                        q + P::new(px, py)
                    };
                    let Some(stack) = padstacks.get(psname) else { continue };
                    let net = *pin_net.get(&format!("{reference}-{pnum}")).unwrap_or(&0);
                    // Group identical shapes across layers into one pad.
                    let mut groups: Vec<(LayerMask, Shape)> = Vec::new();
                    for (m, sh) in stack {
                        let mut m = *m;
                        if back {
                            // Flip the layer stack.
                            let mut fm = 0u64;
                            for i in 0..nl {
                                if m & (1 << i) != 0 {
                                    fm |= 1 << (nl - 1 - i);
                                }
                            }
                            m = fm;
                        }
                        let core: Vec<P> = sh
                            .core
                            .iter()
                            .map(|&q| {
                                let w = xf(q);
                                tp(w.x, w.y)
                            })
                            .collect();
                        let s2 = Shape { core, r: sh.r * k };
                        match groups.iter_mut().find(|g| g.1 == s2) {
                            Some(g) => g.0 |= m,
                            None => groups.push((m, s2)),
                        }
                    }
                    let c = xf(P::default());
                    let pos = tp(c.x, c.y);
                    for (m, sh) in groups {
                        let center = if sh.core.len() == 1 { sh.core[0] } else { pos };
                        b.pads.push(Pad {
                            net,
                            reference: reference.clone(),
                            number: pnum.clone(),
                            pos: center,
                            shapes: vec![sh],
                            layers: m,
                            hole: None,
                            plated: true,
                            clearance: None,
                        });
                    }
                }
            }
        }
    }

    // ---- outline, keepouts, planes ----
    let poly_of = |s: &Sx| -> Option<(LayerMask, Vec<P>)> {
        let a = s.args();
        let lname = a.first().and_then(|x| x.text()).unwrap_or("signal");
        let v = nums(a.get(1..).unwrap_or(&[]));
        match s.head() {
            Some("rect") if v.len() >= 4 => Some((layer_mask(lname), vec![tp(v[0], v[1]), tp(v[2], v[1]), tp(v[2], v[3]), tp(v[0], v[3])])),
            Some("polygon") | Some("path") if v.len() >= 5 => {
                let mut pts: Vec<P> = v[1..].chunks(2).filter(|c| c.len() == 2).map(|c| tp(c[0], c[1])).collect();
                if pts.len() > 2 && pts[0].dist(*pts.last().unwrap()) < 1e-9 {
                    pts.pop();
                }
                Some((layer_mask(lname), pts))
            }
            Some("circle") if !v.is_empty() => {
                let c = if v.len() >= 3 { tp(v[1], v[2]) } else { P::default() };
                let pts = crate::geom::arc_from_center(c, v[0] * k / 2.0, 0.0, std::f64::consts::TAU, 0.005);
                Some((layer_mask(lname), pts))
            }
            _ => None,
        }
    };
    for bd in structure.children("boundary") {
        for s in bd.args() {
            if let Some((_, pts)) = poly_of(s) {
                if pts.len() >= 3 {
                    b.outline.push(pts);
                }
            }
        }
    }
    for (head, tracks, vias) in [("keepout", true, true), ("via_keepout", false, true), ("wire_keepout", true, false)] {
        for ko in structure.children(head) {
            for s in ko.args() {
                if let Some((m, pts)) = poly_of(s) {
                    if pts.len() >= 3 {
                        b.keepouts.push(Keepout { poly: pts, layers: m, no_tracks: tracks, no_vias: vias, no_pour: false });
                    }
                }
            }
        }
    }
    // KiCad writes every rule area as a keepout, including placement-only
    // areas around whole circuits. An area with pads inside cannot really be
    // closed to copper, so such keepouts are dropped (with a warning).
    let before = b.keepouts.len();
    let pads_pos: Vec<P> = b.pads.iter().map(|p| p.pos).collect();
    b.keepouts.retain(|k| !pads_pos.iter().any(|&p| crate::geom::point_in_poly(p, &k.poly)));
    if b.keepouts.len() < before {
        b.warnings.push(format!("ignored {} DSN keepout(s) that enclose pads (exported placement rule areas)", before - b.keepouts.len()));
    }
    for pl in structure.children("plane") {
        let nname = pl.args().first().and_then(|a| a.text()).unwrap_or("");
        let net = *net_idx.get(nname).unwrap_or(&0);
        for s in pl.args().iter().skip(1) {
            if let Some((m, pts)) = poly_of(s) {
                if pts.len() >= 3 {
                    let clr = b.classes[b.nets[net].class].clearance;
                    b.zones.push(Zone {
                        net,
                        layers: m,
                        poly: pts,
                        clearance: clr,
                        min_thickness: 0.25,
                        priority: 0,
                        pad_connect: 2,
                        thermal_gap: 0.5,
                        thermal_spoke: 0.5,
                    });
                }
            }
        }
    }

    // ---- existing wiring ----
    if let Some(w) = pcb.child("wiring") {
        for wire in w.children("wire") {
            let net = wire.child_text("net").and_then(|n| net_idx.get(n)).copied().unwrap_or(0);
            if let Some(path) = wire.child("path") {
                let a = path.args();
                let Some(&li) = a.first().and_then(|x| x.text()).and_then(|n| lidx.get(n)) else { continue };
                let v = nums(a.get(1..).unwrap_or(&[]));
                let width = v.first().copied().unwrap_or(0.0) * k;
                let pts: Vec<P> = v.get(1..).unwrap_or(&[]).chunks(2).filter(|c| c.len() == 2).map(|c| tp(c[0], c[1])).collect();
                for s in pts.windows(2) {
                    b.tracks.push(Track { a: s[0], b: s[1], width, layer: li, net });
                }
            }
        }
        for via in w.children("via") {
            let a = via.args();
            let ps = a.first().and_then(|x| x.text()).unwrap_or("");
            let v = nums(a.get(1..).unwrap_or(&[]));
            if v.len() < 2 {
                continue;
            }
            let net = via.child_text("net").and_then(|n| net_idx.get(n)).copied().unwrap_or(0);
            let (d, h) = via_dims_from_name(ps).unwrap_or((dw, dd));
            let d = via_dia.get(ps).copied().unwrap_or(d);
            b.vias.push(Via { at: tp(v[0], v[1]), diameter: d, drill: h, net, layers: all });
        }
    }
    // DSN carries no edge clearance; keep copper a default clearance away.
    let edge = b.classes.first().map(|c| c.clearance).unwrap_or(0.2);
    b.rules = Rules { hole_to_hole: 0.25, edge_clearance: edge, ..Default::default() };
    Ok((b, DsnFile { name, mm_per_unit: k, layer_names, class_via, via_dia }))
}

fn q(s: &str) -> String {
    if s.is_empty() || s.chars().any(|c| c.is_whitespace() || c == '(' || c == ')' || c == '"') {
        format!("\"{}\"", s.replace('"', "'"))
    } else {
        s.to_string()
    }
}

/// Write a Specctra session (SES) holding the new routing.
pub fn write_ses(f: &DsnFile, b: &Board, tracks: &[Track], vias: &[Via]) -> String {
    // Resolution: 0.1 µm, as KiCad and Freerouting use.
    let res = 10.0;
    let c = |mm: f64| -> i64 { (mm * 1000.0 * res).round() as i64 };
    let mut by_net: std::collections::BTreeMap<usize, (Vec<&Track>, Vec<&Via>)> = Default::default();
    for t in tracks {
        by_net.entry(t.net).or_default().0.push(t);
    }
    for v in vias {
        by_net.entry(v.net).or_default().1.push(v);
    }
    let mut o = String::new();
    o.push_str(&format!("(session {}\n  (base_design {})\n", q(&format!("{}.ses", f.name)), q(&f.name)));
    o.push_str("  (was_is\n  )\n  (routes\n    (resolution um 10)\n    (parser\n      (host_cad \"tracewright\")\n      (host_version \"");
    o.push_str(env!("CARGO_PKG_VERSION"));
    o.push_str("\")\n    )\n    (library_out\n");
    let mut used: Vec<String> = Vec::new();
    for v in vias {
        let name = &f.class_via[b.nets[v.net].class.min(f.class_via.len() - 1)];
        if !used.contains(name) {
            used.push(name.clone());
            let d = f.via_dia.get(name).copied().unwrap_or(v.diameter);
            o.push_str(&format!("      (padstack {}\n", q(name)));
            for ln in &f.layer_names {
                o.push_str(&format!("        (shape\n          (circle {} {} 0 0)\n        )\n", q(ln), c(d)));
            }
            o.push_str("        (attach off)\n      )\n");
        }
    }
    o.push_str("    )\n    (network_out\n");
    for (net, (ts, vs)) in by_net {
        o.push_str(&format!("      (net {}\n", q(&b.nets[net].name)));
        for t in ts {
            o.push_str(&format!(
                "        (wire\n          (path {} {}\n            {} {}\n            {} {}\n          )\n        )\n",
                q(&f.layer_names[t.layer]),
                c(t.width),
                c(t.a.x),
                c(-t.a.y),
                c(t.b.x),
                c(-t.b.y)
            ));
        }
        for v in vs {
            let name = &f.class_via[b.nets[v.net].class.min(f.class_via.len() - 1)];
            o.push_str(&format!("        (via\n          {} {} {}\n        )\n", q(name), c(v.at.x), c(-v.at.y)));
        }
        o.push_str("      )\n");
    }
    o.push_str("    )\n  )\n)\n");
    o
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn via_names() {
        assert_eq!(via_dims_from_name("Via[0-1]_800:400_um"), Some((0.8, 0.4)));
        assert_eq!(via_dims_from_name("Via[0-3]_24:12_mil"), Some((24.0 * 0.0254, 12.0 * 0.0254)));
        assert_eq!(via_dims_from_name("MyVia"), None);
    }
}
