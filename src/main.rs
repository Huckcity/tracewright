use std::path::PathBuf;
use std::time::Instant;

use anyhow::{bail, Context, Result};
use tracewright::{dsn, kicad, router, svg};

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
  --no-escapes            do not pre-route escapes for fine-pitch pads
  --skip-net <name>       never route this net (repeatable)
  --only-net <name>       route only these nets (repeatable)
  --zones <mode>          auto | ignore | skip   (default auto)
                            auto:   predict each pour's fill; pads join it with stubs and
                                    vias, and split fill islands are stitched together
                            ignore: route zone nets with tracks like any other net
                            skip:   leave nets that own a zone entirely to the pour
  --svg <file>            write an SVG preview
  --json <file>           write statistics as JSON
  --items-json <file>     write the new tracks and vias as JSON (for plugins)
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
    // Freerouting-compatible invocation: tracewright -de in.dsn -do out.ses [...]
    if args.iter().any(|a| a == "-de") {
        let mut v = vec![];
        let mut i = 0;
        while i < args.len() {
            match args[i].as_str() {
                "-de" => {
                    v.push(args[i + 1].clone());
                    i += 1;
                }
                "-do" => {
                    v.push("-o".into());
                    v.push(args[i + 1].clone());
                    i += 1;
                }
                "-mt" => {
                    v.push("--threads".into());
                    v.push(args[i + 1].clone());
                    i += 1;
                }
                "-mp" | "-l" | "-dct" | "-oit" | "-us" | "-im" | "-ll" | "-host" => i += 1,
                a if a.starts_with("--") && a.contains('=') => {}
                a => v.push(a.to_string()),
            }
            i += 1;
        }
        return route(&v);
    }
    match cmd.as_str() {
        "route" => route(&args[1..]),
        "dump-pads" => {
            let pth = PathBuf::from(args.get(1).context("board?")?);
            let b = if pth.extension().map(|e| e == "dsn").unwrap_or(false) { dsn::load(&pth)?.0 } else { kicad::load(&pth)?.0 };
            for p in &b.pads {
                let bb = p.shapes.iter().fold(tracewright::geom::BBox::EMPTY, |a, s| a.union(&s.bbox()));
                println!(
                    "{}\t{}\t{}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:x}",
                    p.reference, p.number, b.nets[p.net].name, p.pos.x, p.pos.y, bb.min.x, bb.min.y, bb.max.x, bb.max.y, p.layers
                );
            }
            Ok(())
        }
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
            let pth = PathBuf::from(args.get(1).context("board?")?);
            let b = if pth.extension().map(|e| e.eq_ignore_ascii_case("dsn")).unwrap_or(false) {
                println!("Specctra DSN");
                dsn::load(&pth)?.0
            } else {
                let (b, f) = kicad::load(&pth)?;
                println!("format version {} ({})", f.version, if f.named_nets { "named nets" } else { "numbered nets" });
                b
            };
            println!("copper layers: {}", b.layers.iter().map(|l| format!("{} ({:?})", l.name, l.kind)).collect::<Vec<_>>().join(", "));
            println!(
                "nets: {}  pads: {}  tracks: {}  vias: {}  zones: {}  keepouts: {}",
                b.nets.len() - 1,
                b.pads.len(),
                b.tracks.len(),
                b.vias.len(),
                b.zones.len(),
                b.keepouts.len()
            );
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
    let mut items_out: Option<PathBuf> = None;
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
            "--no-escapes" => p.escapes = false,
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
            "--items-json" => items_out = Some(next(&mut i)?.into()),
            "-v" | "--verbose" => p.verbose = true,
            a if a.starts_with('-') => bail!("unknown option {a}"),
            a => input = Some(a.into()),
        }
        i += 1;
    }
    let input = input.context("no input board given")?;
    if input.extension().map(|e| e.eq_ignore_ascii_case("dsn")).unwrap_or(false) {
        return route_dsn(&input, output, p, layers, svg_out, json_out);
    }
    let _t0 = Instant::now();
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
    if verbose_flag(&p) {
        for w in &b.warnings {
            eprintln!("note: {w}");
        }
    }
    let r = tracewright::route(&b, p);
    let (tracks, vias, stats, dropped) = (r.tracks, r.vias, r.stats, r.dropped);
    if !dropped.is_empty() {
        eprintln!("warning: discarded routing of {} net(s) that failed the final DRC: {}", dropped.len(), dropped.join(", "));
    }
    let out_path = if in_place { input.clone() } else { output.unwrap_or_else(|| input.with_extension("routed.kicad_pcb")) };
    std::fs::write(&out_path, kicad::write_routed(&kf, &b, &tracks, &vias)?)?;
    if !in_place {
        if let Some(pj) = &pro_json {
            let _ = std::fs::write(out_path.with_extension("kicad_pro"), pj);
        }
    }
    if let Some(sp) = svg_out {
        std::fs::write(sp, svg::render(&b, &tracks, &vias, &r.unrouted_lines))?;
    }
    if let Some(ip) = items_out {
        let lname = |l: usize| b.layers[l].name.clone();
        let t: Vec<serde_json::Value> = tracks
            .iter()
            .map(|t| serde_json::json!({"net": b.nets[t.net].name, "layer": lname(t.layer), "x1": t.a.x, "y1": t.a.y, "x2": t.b.x, "y2": t.b.y, "width": t.width}))
            .collect();
        let v: Vec<serde_json::Value> = vias
            .iter()
            .map(|v| {
                let lo = v.layers.trailing_zeros() as usize;
                let hi = (63 - v.layers.leading_zeros() as usize).min(b.layers.len() - 1);
                serde_json::json!({"net": b.nets[v.net].name, "x": v.at.x, "y": v.at.y, "size": v.diameter, "drill": v.drill, "from": lname(lo), "to": lname(hi)})
            })
            .collect();
        std::fs::write(ip, serde_json::to_string(&serde_json::json!({"tracks": t, "vias": v}))?)?;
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

fn route_dsn(
    input: &std::path::Path,
    output: Option<PathBuf>,
    mut p: router::Params,
    layers: Option<String>,
    svg_out: Option<PathBuf>,
    json_out: Option<PathBuf>,
) -> Result<()> {
    let t0 = Instant::now();
    let (b, f) = dsn::load(input)?;
    for w in &b.warnings {
        eprintln!("warning: {w}");
    }
    if let Some(ls) = &layers {
        let mut m = 0u64;
        for n in ls.split(',') {
            let li = f.layer_names.iter().position(|x| x == n.trim()).with_context(|| format!("no layer named {n}"))?;
            m |= 1 << li;
        }
        p.layers = Some(m);
    }
    let r = tracewright::route(&b, p);
    let (tracks, vias, mut stats, dropped) = (r.tracks, r.vias, r.stats, r.dropped);
    if !dropped.is_empty() {
        eprintln!("warning: discarded routing of {} net(s) that failed the final DRC: {}", dropped.len(), dropped.join(", "));
    }
    stats.seconds = t0.elapsed().as_secs_f64();
    let out = output.unwrap_or_else(|| input.with_extension("ses"));
    std::fs::write(&out, dsn::write_ses(&f, &b, &tracks, &vias))?;
    if let Some(sp) = svg_out {
        std::fs::write(sp, svg::render(&b, &tracks, &vias, &r.unrouted_lines))?;
    }
    if let Some(jp) = json_out {
        std::fs::write(jp, serde_json::to_string_pretty(&stats)?)?;
    }
    let pct = if stats.connections_total > 0 { 100.0 * stats.connections_routed as f64 / stats.connections_total as f64 } else { 100.0 };
    println!(
        "routed {}/{} connections ({:.1}%) · {} vias · {:.0} mm · {:.1}s",
        stats.connections_routed, stats.connections_total, pct, stats.vias, stats.track_length_mm, stats.seconds
    );
    println!("wrote {}", out.display());
    Ok(())
}

fn verbose_flag(p: &router::Params) -> bool {
    p.verbose
}
