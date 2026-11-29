#!/usr/bin/env python3
"""Benchmark tracewright on the corpus and judge every result with KiCad's DRC.

usage: bench/run.py [board ...] [--args "<extra tracewright route args>"] [--tag name]

For each board: strip the human routing (bench/work/u/), route it with
tracewright, then run KiCad's DRC (zones refilled) on the result. The human
original is judged too as a reference. Results: bench/results/<tag>.json/.md
"""
import json, os, re, subprocess, sys, time, shlex

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BENCH = os.path.join(ROOT, "bench")
TW = os.environ.get("TW") or os.path.join(ROOT, "target", "release", "tracewright")
sys.path.insert(0, os.path.join(BENCH, "scripts"))
import judge  # noqa: E402

def human_metrics(pcb):
    txt = open(pcb).read()
    segs = re.findall(r"\(segment\s*\(start ([-\d.]+) ([-\d.]+)\)\s*\(end ([-\d.]+) ([-\d.]+)\)", txt)
    length = sum(((float(a) - float(c)) ** 2 + (float(b) - float(d)) ** 2) ** 0.5 for a, b, c, d in segs)
    vias = len(re.findall(r"^\s*\(via\b", txt, re.M))
    return {"vias": vias, "length_mm": round(length)}

def main():
    a = sys.argv[1:]
    extra, tag = [], "tracewright"
    if "--args" in a:
        i = a.index("--args"); extra = shlex.split(a[i + 1]); del a[i:i + 2]
    if "--tag" in a:
        i = a.index("--tag"); tag = a[i + 1]; del a[i:i + 2]
    boards = a or sorted(os.listdir(os.path.join(BENCH, "corpus")))
    os.makedirs(os.path.join(BENCH, "work", "u"), exist_ok=True)
    os.makedirs(os.path.join(BENCH, "results"), exist_ok=True)
    rows = []
    for b in boards:
        orig = os.path.join(BENCH, "corpus", b, b + ".kicad_pcb")
        unr = os.path.join(BENCH, "work", "u", b + ".kicad_pcb")
        out = os.path.join(BENCH, "work", b + "." + tag + ".kicad_pcb")
        if not os.path.exists(unr):
            subprocess.run([TW, "strip", orig, unr], check=True)
        js = out + ".json"
        t0 = time.time()
        r = subprocess.run([TW, "route", unr, "-o", out, "--json", js, "--svg", out + ".svg"] + extra, capture_output=True, text=True)
        dt = time.time() - t0
        if r.returncode != 0:
            print(b, "FAILED", r.stderr[-500:]); continue
        st = json.load(open(js))
        base = judge.drc(unr)
        rep = judge.drc(out)
        s = judge.summarise(rep, base)
        human = human_metrics(orig)
        row = {
            "board": b, "layers": st["grid"][2], "nets": st["nets_total"],
            "connections": st["connections_total"], "routed": st["connections_routed"],
            "kicad_unconnected": s["unconnected"], "kicad_unconnected_before": len(base.get("unconnected_items", [])),
            "violations": s["violations"], "violation_types": s["by_type"],
            "vias": st["vias"], "length_mm": round(st["track_length_mm"]), "seconds": round(dt, 1),
            "human_vias": human["vias"], "human_length_mm": human["length_mm"],
        }
        rows.append(row)
        print(f"{b:18s} {row['routed']}/{row['connections']} routed · KiCad unconnected {row['kicad_unconnected']}/{row['kicad_unconnected_before']} · "
              f"violations {row['violations']} {row['violation_types'] or ''} · vias {row['vias']} (human {row['human_vias']}) · "
              f"{row['length_mm']} mm (human {row['human_length_mm']}) · {row['seconds']}s", flush=True)
    json.dump(rows, open(os.path.join(BENCH, "results", tag + ".json"), "w"), indent=1)
    with open(os.path.join(BENCH, "results", tag + ".md"), "w") as f:
        f.write("| Board | Layers | Nets | Routed | KiCad unconnected (before → after) | DRC violations | Vias (human) | Track mm (human) | Time |\n")
        f.write("|---|---|---|---|---|---|---|---|---|\n")
        for r in rows:
            pct = 100.0 * r["routed"] / max(1, r["connections"])
            f.write(f"| {r['board']} | {r['layers']} | {r['nets']} | {r['routed']}/{r['connections']} ({pct:.1f}%) | {r['kicad_unconnected_before']} → {r['kicad_unconnected']} | {r['violations']} | {r['vias']} ({r['human_vias']}) | {r['length_mm']} ({r['human_length_mm']}) | {r['seconds']}s |\n")

if __name__ == "__main__":
    main()
