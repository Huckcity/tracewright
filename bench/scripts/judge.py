#!/usr/bin/env python3
"""Judge a routed board with KiCad's own DRC.

usage: judge.py <routed.kicad_pcb> [--baseline <unrouted.kicad_pcb>] [--json out.json]

Runs `kicad-cli pcb drc` (zones refilled, schematic parity off) and reports
unconnected items and violations by type. With --baseline, violations that
already exist on the unrouted board (footprint-level issues the router did
not cause) are subtracted by type+description+position.
"""
import json, os, subprocess, sys, tempfile, collections

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = os.path.join(HERE, "kicad.sh")
IGNORE = {
    # Not the router's business.
    "silk_overlap", "silk_over_copper", "silk_edge_clearance", "text_height", "text_thickness",
    "courtyards_overlap", "lib_footprint_issues", "lib_footprint_mismatch", "footprint_symbol_mismatch",
    "missing_courtyard", "solder_mask_bridge", "starved_thermal", "isolated_copper", "footprint_type_mismatch",
    "text_on_edge_cuts", "malformed_courtyard", "nonmirrored_text_on_back_layer",
    "silk_overlap", "invalid_outline", "padstack", "padstack_invalid", "mirrored_text_on_front_layer", "footprint_filters_mismatch",
}

def drc(board):
    os.makedirs(os.path.join(HERE, "..", "work", "tmp"), exist_ok=True)
    with tempfile.TemporaryDirectory(dir=os.path.join(HERE, "..", "work", "tmp")) as td:
        out = os.path.join(td, "drc.json")
        cmd = [KICAD, "cli", "pcb", "drc", "--format", "json", "--severity-all", "--refill-zones", "--units", "mm", "-o", out, os.path.abspath(board)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if not os.path.exists(out):
            raise SystemExit(f"kicad-cli drc failed: {r.stdout}\n{r.stderr}")
        return json.load(open(out))

def key(v):
    items = v.get("items", [])
    pos = tuple((round(i.get("pos", {}).get("x", 0), 2), round(i.get("pos", {}).get("y", 0), 2)) for i in items)
    return (v.get("type"), pos)

def summarise(rep, base=None):
    viol = [v for v in rep.get("violations", []) if v.get("type") not in IGNORE]
    if base is not None:
        bk = collections.Counter(key(v) for v in base.get("violations", []))
        kept = []
        for v in viol:
            k = key(v)
            if bk[k] > 0:
                bk[k] -= 1
            else:
                kept.append(v)
        viol = kept
    by = collections.Counter(v["type"] for v in viol)
    return {
        "unconnected": len(rep.get("unconnected_items", [])),
        "violations": sum(by.values()),
        "by_type": dict(by),
        "examples": [{"type": v["type"], "desc": v.get("description"), "items": [i.get("description") for i in v.get("items", [])][:2], "pos": [(i.get("pos") or {}) for i in v.get("items", [])][:1]} for v in viol[:12]],
    }

def main():
    a = sys.argv[1:]
    board = a[0]
    base = None
    jout = None
    if "--baseline" in a:
        base = drc(a[a.index("--baseline") + 1])
    if "--json" in a:
        jout = a[a.index("--json") + 1]
    rep = drc(board)
    s = summarise(rep, base)
    if base is not None:
        s["baseline_unconnected"] = len(base.get("unconnected_items", []))
    print(json.dumps(s, indent=1))
    if jout:
        json.dump(s, open(jout, "w"), indent=1)

if __name__ == "__main__":
    main()
