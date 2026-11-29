use std::path::PathBuf;
use std::time::Instant;

use anyhow::{bail, Context, Result};
use tracewright::{drc, kicad, router, svg};

const USAGE: &str = "tracewright — open-source PCB autorouter

USAGE:
  tracewright route <board.kicad_pcb> [options]
  tracewright strip <in.kicad_pcb> <out.kicad_pcb>   remove all tracks and vias
  tracewright info  <board.kicad_pcb>                summary of nets, layers, rules
  tracewright render <board.kicad_pcb> -o <out.svg>

ROUTE OPTIONS:
  -o, --output <file>     routed board (default: <board>.routed.kicad_pcb)
  --in-place              overwrite the input board
  --rip-up                discard existing tracks and vias first
  --layers <A,B,..>       copper layers to route on (default: signal layers)
  --pitch <mm>            grid pitch (default: automatic)
  --via-cost <mm>         cost of a via in mm of track (default 2.0)
  --time <s>              time budget in seconds (default 600)
  --iters <n>             max rip-up/reroute iterations (default 60)
  -j, --threads <n>       worker threads (default: CPU count, max 12)
  --skip-net <name>       never route this net (repeatable)
  --only-net <name>       route only these nets (repeatable)
  --zones <mode>          auto | ignore | skip   (default auto)
                            auto:   predict each pour's fill; pads join it with stubs and
                                    vias, and split fill islands are stitched together
                            ignore: route zone nets with tracks like any other net
                            skip:   leave nets that own a zone entirely to the pour
  --svg <file>            write an SVG preview
  --json <file>           write statistics as JSON
  -v, --verbose
";

fn main() {
    if let Err(e) = real_main() {
        eprintln!("error: {e:#}");
        std::process::exit(1);
    }
}

fn real_main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first() else {
        print!("{USAGE}");
        return Ok(());
    };
    match cmd.as_str() {
        "route" => route(&args[1..]),
        "strip" => {
            let (i, o) = (args.get(1).context("input?")?, args.get(2).context("output?")?);
            let t = std::fs::read_to_string(i)?;
            std::fs::write(o, kicad::strip_routing(&t)?)?;
            let pro = PathBuf::from(i).with_extension("kicad_pro");
            if pro.exists() {
                let _ = std::fs::copy(&pro, PathBuf::from(o).with_extension("kicad_pro"));
            }
            Ok(())
        }
        "info" => {
            let (b, f) = kicad::load(&PathBuf::from(args.get(1).context("board?")?))?;
            println!("format version {} ({})", f.version, if f.named_nets { "named nets" } else { "numbered nets" });
            println!("copper layers: {}", b.layers.iter().map(|l| format!("{} ({:?})", l.name, l.kind)).collect::<Vec<_>>().join(", "));
            println!("nets: {}  pads: {}  tracks: {}  vias: {}  zones: {}  keepouts: {}", b.nets.len() - 1, b.pads.len(), b.tracks.len(), b.vias.len(), b.zones.len(), b.keepouts.len());
            for c in &b.classes {
                println!("class {:<12} clearance {:.3}  width {:.3}  via {:.3}/{:.3}", c.name, c.clearance, c.track_width, c.via_diameter, c.via_drill);
            }
            println!("rules: {:?}", b.rules);
            for w in &b.warnings {
                println!("warning: {w}");
            }
            Ok(())
        }
        "render" => {
            let inp = PathBuf::from(args.get(1).context("board?")?);
            let out = args.iter().position(|a| a == "-o").and_then(|i| args.get(i + 1)).context("-o <out.svg>")?;
            let (b, _) = kicad::load(&inp)?;
            std::fs::write(out, svg::render(&b, &[], &[], &[]))?;
            Ok(())
        }
        "-h" | "--help" | "help" => {
            print!("{USAGE}");
            Ok(())
        }
        "--version" | "-V" => {
            println!("tracewright {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        other => bail!("unknown command '{other}'\n\n{USAGE}"),
    }
}

fn route(args: &[String]) -> Result<()> {
    let mut input: Option<PathBuf> = None;
    let mut output: Option<PathBuf> = None;
    let mut in_place = false;
    let mut rip = false;
    let mut svg_out: Option<PathBuf> = None;
    let mut json_out: Option<PathBuf> = None;
    let mut layers: Option<String> = None;
    let mut p = router::Params::default();
    let mut i = 0;
    let next = |i: &mut usize| -> Result<String> {
        *i += 1;
        args.get(*i).cloned().context("missing option value")
    };
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--output" => output = Some(next(&mut i)?.into()),
            "--in-place" => in_place = true,
            "--rip-up" => rip = true,
            "--layers" => layers = Some(next(&mut i)?),
            "--pitch" => p.pitch = Some(next(&mut i)?.parse()?),
            "--via-cost" => p.via_cost = next(&mut i)?.parse()?,
            "--wrong-way" => p.wrong_way = next(&mut i)?.parse()?,
            "--astar-weight" => p.astar_weight = next(&mut i)?.parse()?,
            "-j" | "--threads" => p.threads = next(&mut i)?.parse()?,
            "--time" => p.time_limit = next(&mut i)?.parse()?,
            "--iters" => p.max_iters = next(&mut i)?.parse()?,
            "--skip-net" => p.skip_nets.push(next(&mut i)?),
            "--only-net" => p.only_nets.push(next(&mut i)?),
            "--zones" => {
                p.zones = match next(&mut i)?.as_str() {
                    "auto" => router::ZoneMode::Auto,
                    "ignore" => router::ZoneMode::Ignore,
                    "skip" => router::ZoneMode::Skip,
                    o => bail!("--zones: unknown mode '{o}'"),
                }
            }
            "--svg" => svg_out = Some(next(&mut i)?.into()),
            "--json" => json_out = Some(next(&mut i)?.into()),
            "-v" | "--verbose" => p.verbose = true,
            a if a.starts_with('-') => bail!("unknown option {a}"),
            a => input = Some(a.into()),
        }
        i += 1;
    }
    let input = input.context("no input board given")?;
    let t0 = Instant::now();
    let text = std::fs::read_to_string(&input).with_context(|| format!("reading {}", input.display()))?;
    let text = if rip { kicad::strip_routing(&text)? } else { text };
    let pro = input.with_extension("kicad_pro");
    let pro_json = if pro.exists() { Some(std::fs::read_to_string(&pro)?) } else { None };
    let (b, kf) = kicad::load_str(&text, pro_json.as_deref())?;
    for w in &b.warnings {
        eprintln!("warning: {w}");
    }
    if pro_json.is_none() {
        eprintln!("warning: no {} found; using default net class rules", pro.display());
    }
    if let Some(ls) = &layers {
        let mut m = 0u64;
        for n in ls.split(',') {
            let n = n.trim();
            let li = b.layer_index(n).with_context(|| format!("no copper layer named {n}"))?;
            m |= 1 << li;
        }
        p.layers = Some(m);
    }
    let verbose = p.verbose;
    let mut eng = router::Engine::new(&b, p);
    if verbose {
        eprintln!("grid {}x{}x{} at {:.4} mm, {} routing classes, built in {:.2}s", eng.g.nx, eng.g.ny, eng.g.nl, eng.g.pitch, eng.classes.len(), t0.elapsed().as_secs_f64());
    }
    if verbose {
        for k in 0..eng.classes.len() {
            let fv = eng.st_via[k].iter().filter(|&&v| v != router::BLOCK).count() as f64 / eng.st_via[k].len() as f64;
            let ft = eng.st_track[k].iter().filter(|&&v| v != router::BLOCK).count() as f64 / eng.st_track[k].len() as f64;
            eprintln!("class {k}: {:?}  track cells usable {:.0}%  via cells usable {:.0}%", eng.classes[k], ft * 100.0, fv * 100.0);
        }
    }
    eng.build_jobs();
    let mut stats = eng.run();
    let fin = tracewright::post::finish(&b, &mut eng);
    let (mut tracks, mut vias) = (fin.tracks, fin.vias);
    stats.connections_total += fin.zone_need;
    stats.connections_routed += fin.zone_made;
    stats.unrouted.extend(fin.zone_fails);
    let dropped = drc::legalise(&b, &mut tracks, &mut vias);
    if !dropped.is_empty() {
        eprintln!("warning: discarded routing of {} net(s) that failed the final DRC: {}", dropped.len(), dropped.join(", "));
        // Recount: those nets' connections are now unrouted.
        for ji in 0..eng.jobs.len() {
            let job = &eng.jobs[ji];
            if dropped.contains(&b.nets[job.net].name) {
                let routed = job.terminals.len() - 1 - eng.state[ji].failed.len().min(job.terminals.len() - 1);
                stats.connections_routed -= routed;
                stats.unrouted.push(format!("{}: discarded by DRC", b.nets[job.net].name));
            }
        }
    }
    stats.vias = vias.len();
    stats.track_length_mm = drc::length(&tracks);
    stats.seconds = t0.elapsed().as_secs_f64();
    let out_path = if in_place { input.clone() } else { output.unwrap_or_else(|| input.with_extension("routed.kicad_pcb")) };
    std::fs::write(&out_path, kicad::write_routed(&kf, &b, &tracks, &vias)?)?;
    if !in_place {
        if let Some(pj) = &pro_json {
            let _ = std::fs::write(out_path.with_extension("kicad_pro"), pj);
        }
    }
    if let Some(sp) = svg_out {
        let lines = tracewright::post::unrouted_lines(&eng, &dropped);
        std::fs::write(sp, svg::render(&b, &tracks, &vias, &lines))?;
    }
    if let Some(jp) = json_out {
        std::fs::write(jp, serde_json::to_string_pretty(&stats)?)?;
    }
    let pct = if stats.connections_total > 0 { 100.0 * stats.connections_routed as f64 / stats.connections_total as f64 } else { 100.0 };
    println!(
        "routed {}/{} connections ({:.1}%) on {} nets · {} vias · {:.0} mm of track · {:.1}s · {} iterations",
        stats.connections_routed, stats.connections_total, pct, stats.nets_total, stats.vias, stats.track_length_mm, stats.seconds, stats.iterations
    );
    if !stats.unrouted.is_empty() {
        println!("unrouted ({}):", stats.unrouted.len());
        for u in stats.unrouted.iter().take(40) {
            println!("  {u}");
        }
        if stats.unrouted.len() > 40 {
            println!("  … and {} more", stats.unrouted.len() - 40);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}
