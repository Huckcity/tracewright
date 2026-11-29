//! Post-processing of grid routes into final copper:
//!
//! 1. **Pull-tight**: each run of track between fixed points (path ends,
//!    T-junctions, vias) is greedily replaced by the shortest octilinear
//!    (0°/45°/90°) two-segment connection that passes an exact DRC check.
//! 2. **Pad stubs**: routes that end inside a pad are extended to its centre.
//! 3. **Via centring**: track ends that land inside a via of their own net
//!    are joined to the via centre.
//!
//! Every change is validated against all other copper with the exact checker,
//! so post-processing never introduces a violation.

use std::collections::HashSet;

use crate::board::*;
use crate::drc::Checker;
use crate::geom::P;
use crate::router::Engine;

struct Run {
    job: usize,
    net: usize,
    layer: usize,
    width: f64,
    pts: Vec<P>,
    ids: Vec<usize>,
}

/// Octilinear connections from `a` to `b`: one segment if aligned, else the
/// two bends (straight-then-diagonal and diagonal-then-straight).
fn octi(a: P, b: P) -> Vec<Vec<P>> {
    let d = b - a;
    let (ax, ay) = (d.x.abs(), d.y.abs());
    let eps = 1e-9;
    if ax < eps || ay < eps || (ax - ay).abs() < eps {
        return vec![vec![a, b]];
    }
    let m = ax.min(ay);
    let sx = d.x.signum();
    let sy = d.y.signum();
    let straight = if ax > ay { P::new(sx * (ax - m), 0.0) } else { P::new(0.0, sy * (ay - m)) };
    let m1 = a + straight;
    let m2 = b - straight;
    vec![vec![a, m1, b], vec![a, m2, b]]
}

fn polyline_len(p: &[P]) -> f64 {
    p.windows(2).map(|w| w[0].dist(w[1])).sum()
}

fn simplify_collinear(pts: &mut Vec<P>) {
    let mut out: Vec<P> = Vec::with_capacity(pts.len());
    for &p in pts.iter() {
        if let Some(&last) = out.last() {
            if last.dist(p) < 1e-9 {
                continue;
            }
        }
        while out.len() >= 2 {
            let a = out[out.len() - 2];
            let b = out[out.len() - 1];
            if ((b - a).cross(p - b)).abs() < 1e-9 && (b - a).dot(p - b) >= 0.0 {
                out.pop();
            } else {
                break;
            }
        }
        out.push(p);
    }
    *pts = out;
}

/// Result of post-processing.
pub struct Finished {
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    /// Zone connections needed / made by the final stitch, and failures.
    pub zone_need: usize,
    pub zone_made: usize,
    pub zone_fails: Vec<String>,
}

/// Turn the engine's grid paths into final tracks and vias.
pub fn finish(b: &Board, eng: &mut Engine) -> Finished {
    let g = &eng.g;
    let plane = g.plane();
    let all = b.all_layers();
    let mut runs: Vec<Run> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    for (ji, st) in eng.state.iter().enumerate() {
        let net = eng.jobs[ji].net;
        let rc = &eng.classes[eng.net_class[net]];
        // Fixed nodes: every path end (other branches attach there).
        let mut fixed: HashSet<u32> = HashSet::new();
        for p in &st.paths {
            if let (Some(&f), Some(&l)) = (p.first(), p.last()) {
                fixed.insert(f);
                fixed.insert(l);
                // An end at a via cell fixes that cell on every layer.
                for &e in &[f, l] {
                    let cell = e as usize % plane;
                    for l2 in 0..g.nl {
                        fixed.insert((l2 * plane + cell) as u32);
                    }
                }
            }
        }
        for &v in &st.geo.vias {
            vias.push(Via { at: v, diameter: rc.via_d, drill: rc.via_drill, net, layers: all });
        }
        for p in &st.paths {
            let mut cur: Vec<P> = Vec::new();
            let mut cur_layer = usize::MAX;
            for (i, &n) in p.iter().enumerate() {
                let (l, x, y) = g.split(n as usize);
                let pt = g.pt(x, y);
                if l != cur_layer {
                    if cur.len() >= 2 {
                        runs.push(Run { job: ji, net, layer: eng.rl[cur_layer], width: rc.width, pts: std::mem::take(&mut cur), ids: vec![] });
                    }
                    cur.clear();
                    cur_layer = l;
                }
                cur.push(pt);
                if i > 0 && i + 1 < p.len() && fixed.contains(&n) && cur.len() >= 2 {
                    runs.push(Run { job: ji, net, layer: eng.rl[cur_layer], width: rc.width, pts: std::mem::take(&mut cur), ids: vec![] });
                    cur.push(pt);
                }
            }
            if cur.len() >= 2 {
                runs.push(Run { job: ji, net, layer: eng.rl[cur_layer], width: rc.width, pts: cur, ids: vec![] });
            }
        }
    }
    for r in runs.iter_mut() {
        simplify_collinear(&mut r.pts);
    }

    // Exact checker holding everything as it stands.
    let mut chk = Checker::new(b);
    for r in runs.iter_mut() {
        for w in r.pts.windows(2) {
            r.ids.push(chk.add_track(&Track { a: w[0], b: w[1], width: r.width, layer: r.layer, net: r.net }));
        }
    }
    for v in &vias {
        chk.add_via(v);
    }

    // Pull-tight.
    let mut pads_by_net: Vec<Vec<usize>> = vec![vec![]; b.nets.len()];
    for (i, p) in b.pads.iter().enumerate() {
        pads_by_net[p.net].push(i);
    }
    let vias_ref = &vias;
    // Same-net pads a polyline's copper touches (connections it makes in
    // passing, which a rerouted run must keep).
    let touched = |pts: &[P], r: &Run| -> Vec<usize> {
        let mut out = Vec::new();
        for &pi in &pads_by_net[r.net] {
            let pad = &b.pads[pi];
            if !pad.on(r.layer) {
                continue;
            }
            let hit = pts.windows(2).any(|w| {
                let seg = crate::geom::Shape::capsule(w[0], w[1], r.width / 2.0);
                pad.shapes.iter().any(|s| seg.gap(s) <= 1e-6)
            });
            if hit {
                out.push(pi);
            }
        }
        // Same-net vias count too (index offset past the pads).
        for (vi, v) in vias_ref.iter().enumerate() {
            if v.net != r.net {
                continue;
            }
            let hit = pts.windows(2).any(|w| crate::geom::dist_point_seg(v.at, w[0], w[1]) <= v.diameter / 2.0 + r.width / 2.0 + 1e-6);
            if hit {
                out.push(b.pads.len() + vi);
            }
        }
        out
    };
    let smooth = std::env::var_os("TRACEWRIGHT_NO_SMOOTH").is_none();
    for r in runs.iter_mut() {
        if r.pts.len() < 3 || !smooth {
            continue;
        }
        let pts = r.pts.clone();
        let n = pts.len();
        let mut out = vec![pts[0]];
        let mut i = 0;
        while i < n - 1 {
            let mut best: Option<(usize, Vec<P>)> = None;
            // Farthest reachable vertex first.
            let mut j = n - 1;
            while j > i + 1 {
                let orig = polyline_len(&pts[i..=j]);
                let need = touched(&pts[i..=j], r);
                for cand in octi(pts[i], pts[j]) {
                    if polyline_len(&cand) > orig + 1e-9 {
                        continue;
                    }
                    if cand.windows(2).all(|w| chk.track_ok(w[0], w[1], r.width, r.layer, r.net)) && {
                        let have = touched(&cand, r);
                        need.iter().all(|p| have.contains(p))
                    } {
                        best = Some((j, cand));
                        break;
                    }
                }
                if best.is_some() {
                    break;
                }
                j -= 1;
            }
            match best {
                Some((j, cand)) => {
                    out.extend_from_slice(&cand[1..]);
                    i = j;
                }
                None => {
                    out.push(pts[i + 1]);
                    i += 1;
                }
            }
        }
        simplify_collinear(&mut out);
        if out != r.pts {
            for &id in &r.ids {
                chk.remove(id);
            }
            r.ids.clear();
            for w in out.windows(2) {
                r.ids.push(chk.add_track(&Track { a: w[0], b: w[1], width: r.width, layer: r.layer, net: r.net }));
            }
            r.pts = out;
        }
    }

    let mut tracks: Vec<Track> = Vec::new();
    for r in &runs {
        for w in r.pts.windows(2) {
            tracks.push(Track { a: w[0], b: w[1], width: r.width, layer: r.layer, net: r.net });
        }
    }

    // Pad stubs and via centring on run ends.
    let mut extra: Vec<(usize, Track)> = Vec::new();
    for r in &runs {
        for &end in &[r.pts[0], *r.pts.last().unwrap()] {
            let mut target = None;
            for &pi in &pads_by_net[r.net] {
                let pad = &b.pads[pi];
                if pad.on(r.layer) && pad.copper_contains(end, 0.0) {
                    if end.dist(pad.pos) > 1e-6 && pad.copper_contains(pad.pos, 0.0) {
                        target = Some(pad.pos);
                    }
                    break;
                }
            }
            if target.is_none() {
                for v in vias.iter().filter(|v| v.net == r.net) {
                    let d = end.dist(v.at);
                    if d > 1e-6 && d < v.diameter / 2.0 {
                        target = Some(v.at);
                        break;
                    }
                }
            }
            if let Some(t) = target {
                if chk.track_ok(end, t, r.width, r.layer, r.net) {
                    let tr = Track { a: end, b: t, width: r.width, layer: r.layer, net: r.net };
                    chk.add_track(&tr);
                    extra.push((r.job, tr));
                }
            }
        }
    }
    tracks.extend(extra.iter().map(|e| e.1.clone()));

    // Hand the final copper back to the engine and let it repair any pour
    // that the clean-up split.
    let nj = eng.jobs.len();
    let mut per_job: Vec<crate::router::Geo> = vec![Default::default(); nj];
    for r in &runs {
        for w in r.pts.windows(2) {
            per_job[r.job].segs.push((w[0], w[1], r.layer));
        }
    }
    for (j, t) in &extra {
        per_job[*j].segs.push((t.a, t.b, t.layer));
    }
    for (ji, geo) in per_job.into_iter().enumerate() {
        let mut geo = geo;
        geo.vias = eng.state[ji].geo.vias.clone();
        eng.replace_geometry(ji, geo);
    }
    let (added, zone_need, zone_made, zone_fails) = eng.final_stitch();
    for (net, geo) in added {
        let rc = &eng.classes[eng.net_class[net]];
        for (a, c, l) in geo.segs {
            tracks.push(Track { a, b: c, width: rc.width, layer: l, net });
        }
        for v in geo.vias {
            vias.push(Via { at: v, diameter: rc.via_d, drill: rc.via_drill, net, layers: all });
        }
    }
    Finished { tracks, vias, zone_need, zone_made, zone_fails }
}

/// Lines from each unconnected terminal to its nearest net-mate, for previews.
pub fn unrouted_lines(eng: &Engine, dropped: &[String]) -> Vec<(P, P)> {
    let mut out = Vec::new();
    for (ji, st) in eng.state.iter().enumerate() {
        let job = &eng.jobs[ji];
        let all_dropped = dropped.contains(&eng.b.nets[job.net].name);
        for (ti, t) in job.terminals.iter().enumerate() {
            if !all_dropped && !st.failed.contains(&ti) {
                continue;
            }
            if all_dropped && ti == 0 {
                continue;
            }
            let other = job
                .terminals
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != ti)
                .map(|(_, o)| o.center)
                .min_by(|a, c| a.dist(t.center).partial_cmp(&c.dist(t.center)).unwrap());
            if let Some(o) = other {
                out.push((t.center, o));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn octilinear_options() {
        let c = octi(P::new(0.0, 0.0), P::new(3.0, 1.0));
        assert_eq!(c.len(), 2);
        assert_eq!(c[0], vec![P::new(0.0, 0.0), P::new(2.0, 0.0), P::new(3.0, 1.0)]);
        assert_eq!(c[1], vec![P::new(0.0, 0.0), P::new(1.0, 1.0), P::new(3.0, 1.0)]);
        assert_eq!(octi(P::new(0.0, 0.0), P::new(2.0, 2.0)).len(), 1);
    }
    #[test]
    fn collinear() {
        let mut v = vec![P::new(0.0, 0.0), P::new(1.0, 0.0), P::new(2.0, 0.0), P::new(2.0, 1.0)];
        simplify_collinear(&mut v);
        assert_eq!(v.len(), 3);
    }
}
