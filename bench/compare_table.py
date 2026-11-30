#!/usr/bin/env python3
"""Insert the Freerouting comparison from bench/results/compare.json into README.md."""
import json, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
cmp_rows = {r["board"]: r for r in json.load(open(os.path.join(ROOT, "bench", "results", "compare.json")))}
native = {r["board"]: r for r in json.load(open(os.path.join(ROOT, "bench", "results", "full4.json")))}
order = sorted(cmp_rows, key=lambda b: (native[b]["layers"], native[b]["connections"]))

def cell(r):
    if "error" in r and "unconnected" not in r:
        return f"no result ({r.get('status', 'error')}, {r['seconds']:.0f} s)"
    return f"{r['unconnected']} / {r['violations']} · {r['seconds']:.0f} s"

fr_done = sum(1 for b in order if "unconnected" in cmp_rows[b]["freerouting"])
fr_left = sum(cmp_rows[b]["freerouting"].get("unconnected", 0) for b in order)
tw_left = sum(cmp_rows[b]["tracewright_dsn"].get("unconnected", 0) for b in order)
fr_time = sum(cmp_rows[b]["freerouting"]["seconds"] for b in order)
tw_time = sum(cmp_rows[b]["tracewright_dsn"]["seconds"] for b in order)
lines = [
    "### Against Freerouting",
    "",
    "Freerouting 2.6.0 and Tracewright given the same Specctra DSN (exported by KiCad from the stripped "
    "board), the same 15-minute budget per board, and judged the same way: KiCad imports each session and "
    f"`kicad-cli` runs DRC. Freerouting returned a result on {fr_done} of {len(order)} boards; on the large "
    "ones it ran out of time without saving anything. Cells are *unconnected / DRC violations · time*.",
    "",
    "| Board | Layers | Unconnected before | Freerouting | Tracewright (DSN) | Tracewright (native) |",
    "|---|---:|---:|---|---|---|",
]
for b in order:
    c, n = cmp_rows[b], native[b]
    nat = f"{n['kicad_unconnected']} / {n['violations']} · {n['seconds']:.0f} s"
    lines.append(f"| {b} | {n['layers']} | {c['before']} | {cell(c['freerouting'])} | {cell(c['tracewright_dsn'])} | **{nat}** |")
lines += [
    "",
    f"Totals: Freerouting left {fr_left} connections unrouted on the boards it finished and took "
    f"{fr_time / 60:.0f} min in all; Tracewright on the same DSNs left {tw_left} on all {len(order)} boards in "
    f"{tw_time / 60:.0f} min. Freerouting's optimiser usually produces shorter track and fewer vias on the "
    "small boards it completes. Violations in the DSN columns are largely information DSN does not carry "
    "(drill sizes, copper text, KiCad 6+ board minimums): the native column is what Tracewright does with "
    "the real board.",
    "",
]
readme = os.path.join(ROOT, "README.md")
s = open(readme).read()
start, end = "<!-- COMPARE:START -->", "<!-- COMPARE:END -->"
if start not in s:
    s = s.replace("<!-- BENCHMARK:END -->", "<!-- BENCHMARK:END -->\n\n" + start + "\n" + end)
a = s.index(start) + len(start)
s = s[:a] + "\n" + "\n".join(lines) + s[s.index(end):]
open(readme, "w").write(s)
print("\n".join(lines))
