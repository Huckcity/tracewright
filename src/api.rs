//! One-call routing pipeline used by the CLI, the DSN front end and tests.

use crate::board::{Board, Track, Via};
use crate::geom::P;
use crate::router::{Engine, Params, Stats};
use crate::{drc, post};

/// Everything a routing run produces.
pub struct Routed {
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    pub stats: Stats,
    /// Nets whose routing failed the final exact DRC and was discarded
    /// (should be empty; kept as a safety net).
    pub dropped: Vec<String>,
    /// Ratsnest lines for connections left unrouted (for previews).
    pub unrouted_lines: Vec<(P, P)>,
}

/// Route `b` with parameters `p`: negotiated-congestion routing, clean-up,
/// zone stitching and a final exact DRC that guarantees a violation-free
/// result.
pub fn route(b: &Board, p: Params) -> Routed {
    let t0 = crate::clock::Instant::now();
    let verbose = p.verbose;
    let mut eng = Engine::new(b, p);
    if verbose {
        eprintln!(
            "grid {}x{}x{} at {:.4} mm, {} routing classes, built in {:.2}s",
            eng.g.nx,
            eng.g.ny,
            eng.g.nl,
            eng.g.pitch,
            eng.classes.len(),
            t0.elapsed().as_secs_f64()
        );
    }
    eng.build_jobs();
    let mut stats = eng.run();
    let fin = post::finish(b, &mut eng);
    let (mut tracks, mut vias) = (fin.tracks, fin.vias);
    stats.connections_total += fin.zone_need;
    stats.connections_routed += fin.zone_made;
    stats.unrouted.extend(fin.zone_fails);
    let dropped = drc::legalise(b, &mut tracks, &mut vias);
    if !dropped.is_empty() {
        for ji in 0..eng.jobs.len() {
            let job = &eng.jobs[ji];
            if dropped.contains(&b.nets[job.net].name) {
                let need = job.terminals.len().saturating_sub(1);
                let routed = need - eng.state[ji].failed.len().min(need);
                stats.connections_routed = stats.connections_routed.saturating_sub(routed);
                stats.unrouted.push(format!("{}: discarded by final DRC", b.nets[job.net].name));
            }
        }
    }
    stats.vias = vias.len();
    stats.track_length_mm = drc::length(&tracks);
    stats.seconds = t0.elapsed().as_secs_f64();
    let unrouted_lines = post::unrouted_lines(&eng, &dropped);
    Routed { tracks, vias, stats, dropped, unrouted_lines }
}
