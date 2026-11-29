#!/usr/bin/env python3
"""Insert the benchmark table from bench/results/<tag>.json into README.md."""
import json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
tag = sys.argv[1] if len(sys.argv) > 1 else "full2"
rows = json.load(open(os.path.join(ROOT, "bench", "results", tag + ".json")))
NAMES = {
    "ecc83": "ecc83 (tube amp)", "sonde": "sonde xilinx", "complex_hierarchy": "complex_hierarchy",
    "pic_programmer": "pic_programmer", "interf_u": "interf_u", "multichannel": "multichannel_mixer",
    "stickhub": "StickHub (dense, both sides)", "openair": "One-Air-Max", "coldfire": "kit-dev-coldfire",
    "tinytapeout": "tinytapeout-demo", "cm5_minima": "CM5 Minima", "video": "video",
    "royalblue54l": "RoyalBlue54L Feather",
}
rows.sort(key=lambda r: (r["layers"], r["connections"]))
tot_c = sum(r["kicad_unconnected_before"] for r in rows)
tot_u = sum(r["kicad_unconnected"] for r in rows)
tot_v = sum(r["violations"] for r in rows)
clean = sum(1 for r in rows if r["kicad_unconnected"] == 0 and r["violations"] == 0)
lines = [
    "## Benchmark",
    "",
    f"The {len(rows)} demo boards that ship with KiCad, with their human routing stripped, routed by Tracewright "
    f"and judged by `kicad-cli pcb drc` (zones refilled). **{clean} of {len(rows)} boards come back fully connected "
    f"with zero DRC violations; across all boards {tot_c - tot_u} of {tot_c} unrouted connections were made "
    f"({100.0 * (tot_c - tot_u) / tot_c:.1f}%) with {tot_v} violations.**",
    "",
    "| Board | Layers | Nets | KiCad unconnected before → after | DRC violations | Vias (human) | Track mm (human) | Time |",
    "|---|---:|---:|---:|---:|---:|---:|---:|",
]
for r in rows:
    lines.append(f"| {NAMES.get(r['board'], r['board'])} | {r['layers']} | {r['nets']} | {r['kicad_unconnected_before']} → **{r['kicad_unconnected']}** | "
                 f"{r['violations']} | {r['vias']} ({r['human_vias']}) | {r['length_mm']:,} ({r['human_length_mm']:,}) | {r['seconds']:.0f} s |")
lines += ["", "Times are wall-clock on a desktop Ryzen 7 5800X. \"Nets\" counts nets with something to route.", ""]
readme = os.path.join(ROOT, "README.md")
s = open(readme).read()
a = s.index("<!-- BENCHMARK:START -->") + len("<!-- BENCHMARK:START -->")
b = s.index("<!-- BENCHMARK:END -->")
s = s[:a] + "\n" + "\n".join(lines) + s[b:]
open(readme, "w").write(s)
print("\n".join(lines))
