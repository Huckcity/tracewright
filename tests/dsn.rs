//! Specctra DSN → route → SES on a small hand-written design.

const DSN: &str = r#"(pcb test.dsn
  (parser (string_quote ") (space_in_quoted_tokens on) (host_cad "test") (host_version "1"))
  (resolution um 10)
  (unit um)
  (structure
    (layer F.Cu (type signal) (property (index 0)))
    (layer B.Cu (type signal) (property (index 1)))
    (boundary (path pcb 0  0 0  30000 0  30000 -20000  0 -20000  0 0))
    (keepout "" (polygon signal 0  14000 -2000  16000 -2000  16000 -12000  14000 -12000))
    (via "Via[0-1]_800:400_um")
    (rule (width 250) (clearance 200) (clearance 50 (type smd_smd)))
    (snap_angle)
  )
  (placement
    (component R0603 (place R1 5000 -5000 front 0) (place R2 25000 -15000 back 90))
    (component HDR (place J1 5000 -15000 front 0))
  )
  (library
    (image R0603 (pin Rect[T]Pad_900x950_um 1 -800 0) (pin Rect[T]Pad_900x950_um 2 800 0))
    (image HDR (pin Round[A]Pad_1700_um 1 0 0) (pin Round[A]Pad_1700_um 2 2540 0))
    (padstack Rect[T]Pad_900x950_um (shape (rect F.Cu -450 -475 450 475)) (attach off))
    (padstack Round[A]Pad_1700_um (shape (circle F.Cu 1700)) (shape (circle B.Cu 1700)) (attach off))
    (padstack "Via[0-1]_800:400_um" (shape (circle F.Cu 800)) (shape (circle B.Cu 800)) (attach off))
  )
  (network
    (net A (pins R1-2 R2-1))
    (net B (pins R1-1 J1-1))
    (net C (pins J1-2 R2-2))
    (class kicad_default "" A B C (circuit (use_via "Via[0-1]_800:400_um")) (rule (width 250) (clearance 200)))
  )
  (wiring)
)
"#;

#[test]
fn dsn_routes_to_ses() {
    let (b, f) = tracewright::dsn::load_str(DSN).expect("parse");
    assert_eq!(b.layers.len(), 2);
    assert_eq!(b.pads.len(), 6);
    // R2 is on the back: its SMD pads must land on B.Cu.
    let r2: Vec<_> = b.pads.iter().filter(|p| p.reference == "R2").collect();
    assert!(r2.iter().all(|p| p.layers == 0b10), "{:?}", r2.iter().map(|p| p.layers).collect::<Vec<_>>());
    assert_eq!(b.keepouts.len(), 1);
    let r = tracewright::route(&b, tracewright::router::Params { time_limit: 30.0, ..Default::default() });
    assert_eq!(r.stats.connections_routed, r.stats.connections_total, "{:?}", r.stats.unrouted);
    assert!(tracewright::drc::check(&b, &r.tracks, &r.vias).is_empty());
    let ses = tracewright::dsn::write_ses(&f, &b, &r.tracks, &r.vias);
    let parsed = tracewright::sexpr::parse_opts(&ses, true).expect("SES parses");
    let routes = parsed[0].child("routes").expect("routes");
    assert_eq!(routes.child("network_out").unwrap().children("net").count(), 3);
}
