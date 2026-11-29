//! Post-processing of grid routes: pad-centre stubs and geometric clean-up.

use crate::board::*;
use crate::drc::Checker;
use crate::geom::P;
use crate::router::Engine;

/// Final touches on the router's output, each change verified exactly.
pub fn finish(b: &Board, eng: &Engine, tracks: &mut Vec<Track>, vias: &mut Vec<Via>) {
    let mut chk = Checker::new(b);
    for t in tracks.iter() {
        chk.add_track(t);
    }
    for v in vias.iter() {
        chk.add_via(v);
    }
    // Pad stubs: where a route ends inside a pad but off its centre, extend
    // it to the centre so the joint looks deliberate.
    let mut pads_by_net: Vec<Vec<usize>> = vec![vec![]; b.nets.len()];
    for (i, p) in b.pads.iter().enumerate() {
        pads_by_net[p.net].push(i);
    }
    let mut stubs = Vec::new();
    for (ji, st) in eng.state.iter().enumerate() {
        let net = eng.jobs[ji].net;
        let width = eng.classes[eng.net_class[net]].width;
        for path in &st.paths {
            for &end in [path.first(), path.last()].iter().flatten() {
                let (li, x, y) = eng.g.split(*end as usize);
                let layer = eng.rl[li];
                let pt = eng.g.pt(x, y);
                for &pi in &pads_by_net[net] {
                    let pad = &b.pads[pi];
                    if !pad.on(layer) || !pad.copper_contains(pt, 0.0) {
                        continue;
                    }
                    let c = pad.pos;
                    if c.dist(pt) < 1e-6 || !pad.copper_contains(c, 0.0) {
                        break;
                    }
                    let t = Track { a: pt, b: c, width, layer, net };
                    if chk.track_ok(t.a, t.b, width, layer, net) {
                        chk.add_track(&t);
                        stubs.push(t);
                    }
                    break;
                }
            }
        }
    }
    tracks.extend(stubs);
    let _ = vias;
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
            let other = job.terminals.iter().enumerate().filter(|(i, _)| *i != ti).map(|(_, o)| o.center).min_by(|a, c| a.dist(t.center).partial_cmp(&c.dist(t.center)).unwrap());
            if let Some(o) = other {
                out.push((t.center, o));
            }
        }
    }
    out
}
