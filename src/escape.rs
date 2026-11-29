//! Escape (fan-out) routing for fine-pitch pads.
//!
//! On a fine-pitch package (0.4 mm QFN, WLCSP…) the legal band for a track
//! centre over a pad can be a few micrometres wide, narrower than the grid's
//! offset from the pad. Such pads get an exact escape segment: straight out
//! of the pad centre along one of its axes, as short as possible, checked
//! with the exact DRC, ending where a track of the net's width fits with room
//! to spare for the grid. The escapes are then treated as existing copper.

use crate::board::*;
use crate::drc::Checker;
use crate::geom::P;

/// Escape segments for pads the grid cannot enter.
pub fn escapes(b: &Board, grid_tol: f64) -> Vec<Track> {
    escapes_for(b, grid_tol, None)
}

/// Escapes for the pads in `only` (indices into `b.pads`), or for every pad
/// that fails the geometric test when `only` is `None`.
pub fn escapes_for(b: &Board, grid_tol: f64, only: Option<&[usize]>) -> Vec<Track> {
    let mut chk = Checker::new(b);
    let mut out = Vec::new();
    // Package centres: escapes head away from them.
    let mut centre: std::collections::HashMap<&str, (P, usize)> = std::collections::HashMap::new();
    for p in &b.pads {
        let e = centre.entry(p.reference.as_str()).or_insert((P::default(), 0));
        e.0 = e.0 + p.pos;
        e.1 += 1;
    }
    for (pi, pad) in b.pads.iter().enumerate() {
        if pad.net == 0 || pad.hole.is_some() || pad.shapes.len() != 1 {
            continue;
        }
        if let Some(o) = only {
            if !o.contains(&pi) {
                continue;
            }
        }
        let Some(layer) = (0..b.layers.len()).find(|&l| pad.on(l)) else { continue };
        let cls = b.class_of(pad.net);
        let w_class = cls.track_width.max(b.rules.min_track_width);
        let w_min = if b.rules.min_track_width > 0.0 { b.rules.min_track_width.min(w_class) } else { w_class };
        let c = pad.pos;
        // Does a track of class width, wiggled by the grid tolerance, fit at
        // the centre? Then the grid can reach this pad on its own.
        if only.is_none() && chk.track_ok(c, c, w_class + 2.0 * grid_tol, layer, pad.net) {
            continue;
        }
        let sh = &pad.shapes[0];
        let axis = if sh.core.len() >= 2 {
            let d = sh.core[1] - sh.core[0];
            let l = d.len();
            if l > 0.0 {
                P::new(d.x / l, d.y / l)
            } else {
                P::new(1.0, 0.0)
            }
        } else {
            P::new(1.0, 0.0)
        };
        let (sum, n) = centre[pad.reference.as_str()];
        let out_dir = c - sum * (1.0 / n as f64);
        let mut dirs: Vec<P> = [axis, axis * -1.0, P::new(-axis.y, axis.x), P::new(axis.y, -axis.x)]
            .into_iter()
            .filter(|d| d.dot(out_dir) > 1e-9 || out_dir.len() < 1e-9)
            .collect();
        dirs.sort_by(|a, b2| b2.dot(out_dir).partial_cmp(&a.dot(out_dir)).unwrap());
        let mut best: Option<(f64, Track)> = None;
        let dbg = std::env::var("TW_ESC_DEBUG").map(|v| v == format!("{}.{}", pad.reference, pad.number)).unwrap_or(false);
        for &w in &[w_min] {
            if !chk.track_ok(c, c, w, layer, pad.net) {
                if dbg {
                    eprintln!("centre blocked at width {w}");
                }
                continue;
            }
            for &d in &dirs {
                let mut len = grid_tol;
                while len <= 2.5 {
                    let e = c + d * len;
                    if !chk.track_ok(c, e, w, layer, pad.net) {
                        if dbg {
                            eprintln!("dir {d:?}: blocked at len {len:.3}");
                        }
                        break;
                    }
                    // Room at the end for a class-width track off-grid.
                    if !pad.copper_contains(e, 0.0) && chk.track_ok(e, e, w_class + 2.0 * grid_tol, layer, pad.net) {
                        if best.as_ref().map(|bb| len < bb.0).unwrap_or(true) {
                            best = Some((len, Track { a: c, b: e, width: w, layer, net: pad.net }));
                        }
                        break;
                    }
                    len += grid_tol;
                }
            }
            if best.is_some() {
                break;
            }
        }
        if let Some((_, t)) = best {
            chk.add_track(&t);
            out.push(t);
        }
    }
    out
}

#[cfg(test)]
mod tests {}
