//! SVG rendering of a board and its routing, for previews and reports.

use std::fmt::Write;

use crate::board::*;
use crate::geom::{Shape, P};

const LAYER_COLORS: [&str; 8] = ["#d64541", "#2e86de", "#e1a91a", "#27ae60", "#8e44ad", "#16a085", "#d35400", "#7f8c8d"];

fn layer_color(b: &Board, l: usize) -> &'static str {
    if l + 1 == b.layers.len() && l > 0 {
        LAYER_COLORS[1]
    } else if l == 0 {
        LAYER_COLORS[0]
    } else {
        LAYER_COLORS[(l + 1) % LAYER_COLORS.len()]
    }
}

fn shape_path(s: &Shape, out: &mut String, fill: &str, opacity: f64) {
    match s.core.len() {
        1 => {
            let _ = write!(out, r#"<circle cx="{:.4}" cy="{:.4}" r="{:.4}" fill="{fill}" fill-opacity="{opacity}"/>"#, s.core[0].x, s.core[0].y, s.r.max(0.01));
        }
        2 => {
            let _ = write!(
                out,
                r#"<line x1="{:.4}" y1="{:.4}" x2="{:.4}" y2="{:.4}" stroke="{fill}" stroke-opacity="{opacity}" stroke-width="{:.4}" stroke-linecap="round"/>"#,
                s.core[0].x,
                s.core[0].y,
                s.core[1].x,
                s.core[1].y,
                (2.0 * s.r).max(0.02)
            );
        }
        _ => {
            let pts: Vec<String> = s.core.iter().map(|p| format!("{:.4},{:.4}", p.x, p.y)).collect();
            let sw = if s.r > 0.0 {
                format!(r#" stroke="{fill}" stroke-opacity="{opacity}" stroke-width="{:.4}" stroke-linejoin="round""#, 2.0 * s.r)
            } else {
                String::new()
            };
            let _ = write!(out, r#"<polygon points="{}" fill="{fill}" fill-opacity="{opacity}"{sw}/>"#, pts.join(" "));
        }
    }
}

/// Render to an SVG string. `new_tracks`/`new_vias` are drawn on top.
pub fn render(b: &Board, new_tracks: &[Track], new_vias: &[Via], unrouted: &[(P, P)]) -> String {
    let mut bb = b.bbox();
    for p in &b.pads {
        bb = bb.union(&p.bbox());
    }
    let bb = bb.inflate(1.0);
    let mut s = String::new();
    let _ = write!(
        s,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="{:.3} {:.3} {:.3} {:.3}" width="{:.0}" height="{:.0}"><rect x="{:.3}" y="{:.3}" width="{:.3}" height="{:.3}" fill="#0f1a14"/>"##,
        bb.min.x,
        bb.min.y,
        bb.width(),
        bb.height(),
        (bb.width() * 12.0).min(4000.0),
        (bb.height() * 12.0 * (bb.width() * 12.0).min(4000.0) / (bb.width() * 12.0)),
        bb.min.x,
        bb.min.y,
        bb.width(),
        bb.height()
    );
    for l in &b.outline {
        let pts: Vec<String> = l.iter().map(|p| format!("{:.4},{:.4}", p.x, p.y)).collect();
        let _ = write!(s, r##"<polygon points="{}" fill="#16301f" stroke="#c8c8a0" stroke-width="0.15"/>"##, pts.join(" "));
    }
    // Draw from the bottom layer up so the top is visible.
    for l in (0..b.layers.len()).rev() {
        let c = layer_color(b, l);
        let _ = write!(s, r#"<g id="{}">"#, b.layers[l].name);
        for t in b.tracks.iter().filter(|t| t.layer == l) {
            shape_path(&t.shape(), &mut s, c, 0.55);
        }
        for t in new_tracks.iter().filter(|t| t.layer == l) {
            shape_path(&t.shape(), &mut s, c, 0.85);
        }
        s.push_str("</g>");
    }
    for p in &b.pads {
        for sh in &p.shapes {
            shape_path(sh, &mut s, if p.is_smd() && p.layers & 1 == 0 { "#5b8fd0" } else { "#c9a34a" }, 0.9);
        }
        if let Some(h) = &p.hole {
            shape_path(h, &mut s, "#0f1a14", 1.0);
        }
    }
    for v in b.vias.iter().chain(new_vias.iter()) {
        let _ = write!(
            s,
            r##"<circle cx="{:.4}" cy="{:.4}" r="{:.4}" fill="#d0d0d0"/><circle cx="{:.4}" cy="{:.4}" r="{:.4}" fill="#0f1a14"/>"##,
            v.at.x,
            v.at.y,
            v.diameter / 2.0,
            v.at.x,
            v.at.y,
            v.drill / 2.0
        );
    }
    for (a, c) in unrouted {
        let _ = write!(
            s,
            r##"<line x1="{:.4}" y1="{:.4}" x2="{:.4}" y2="{:.4}" stroke="#ffffff" stroke-width="0.08" stroke-dasharray="0.3 0.2"/>"##,
            a.x, a.y, c.x, c.y
        );
    }
    s.push_str("</svg>");
    s
}
