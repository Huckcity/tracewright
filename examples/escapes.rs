//! Debug helper: list fine-pitch escapes for one footprint's pads.
//! cargo run --release --example escapes -- board.kicad_pcb U6
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (b, _) = tracewright::kicad::load(std::path::Path::new(&a[1])).unwrap();
    let esc = tracewright::escape::escapes(&b, 0.05);
    let filt = a.get(2).cloned().unwrap_or_default();
    if let Some(pn) = a.get(3) {
        let chk = tracewright::drc::Checker::new(&b);
        let p = b.pads.iter().find(|p| p.reference == filt && &p.number == pn).unwrap();
        let sh = tracewright::geom::Shape::circle(p.pos, 0.08);
        println!("why: {:?}", chk.why(&sh, 1, p.net));
    }
    for p in b.pads.iter().filter(|p| p.reference == filt) {
        let e = esc.iter().find(|e| e.a.dist(p.pos) < 1e-6);
        println!(
            "{}.{} net={} pos=({:.3},{:.3}) escape={:?}",
            p.reference,
            p.number,
            b.nets[p.net].name,
            p.pos.x,
            p.pos.y,
            e.map(|e| ((e.b.x * 1000.0).round() / 1000.0, (e.b.y * 1000.0).round() / 1000.0, e.width))
        );
    }
}
