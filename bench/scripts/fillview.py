#!/usr/bin/env python3
"""Render KiCad's real zone fill for one net around a point (debugging aid).

usage: fillview.py routed.kicad_pcb NET X Y [radius_mm] -o out.png
"""
import os, re, shutil, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
a = sys.argv[1:]
out = a[a.index("-o") + 1]; del a[a.index("-o"):a.index("-o") + 2]
board, net, cx, cy = a[0], a[1], float(a[2]), float(a[3])
R = float(a[4]) if len(a) > 4 else 6.0
LAYER = a[5] if len(a) > 5 else None
tmp = os.path.join(HERE, "..", "work", "tmp", "fillview.kicad_pcb")
os.makedirs(os.path.dirname(tmp), exist_ok=True)
shutil.copy(board, tmp)
pro = board[:-len(".kicad_pcb")] + ".kicad_pro"
if os.path.exists(pro):
    shutil.copy(pro, tmp[:-len(".kicad_pcb")] + ".kicad_pro")
subprocess.run([os.path.join(HERE, "kicad.sh"), "cli", "pcb", "drc", "--refill-zones", "--save-board", "-o", tmp + ".rpt", tmp], capture_output=True)
t = open(tmp).read()
nets = dict((m.group(1), m.group(2)) for m in re.finditer(r'^\t\(net (\d+) "([^"]*)"\)', t, re.M))
def netname(s):
    m = re.search(r'\(net (?:(\d+)|"([^"]*)")', s)
    if not m: return ""
    return m.group(2) if m.group(2) is not None else nets.get(m.group(1), "")
x0, y0 = cx - R, cy - R
svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{x0} {y0} {2*R} {2*R}" width="900" height="900"><rect x="{x0}" y="{y0}" width="{2*R}" height="{2*R}" fill="#111"/>']
LC = {"F.Cu": "#d64541", "B.Cu": "#2e86de"}
for m in re.finditer(r'\n\t\(zone\n(.*?)\n\t\)', t, re.S):
    z = m.group(1)
    zn = netname(z)
    for fp in re.finditer(r'\(filled_polygon\s*\(layer "([^"]+)"\)\s*\(pts(.*?)\)\s*\)', z, re.S):
        pts = re.findall(r'\(xy ([-\d.]+) ([-\d.]+)\)', fp.group(2))
        if LAYER and fp.group(1) != LAYER: continue
        col = "#3a7" if zn == net else "#555"
        if fp.group(1) not in ("F.Cu", "B.Cu") and zn == net: col = "#7a3"
        svg.append(f'<polygon points="{" ".join(x+","+y for x,y in pts)}" fill="{col}" fill-opacity="0.45" stroke="{col}" stroke-width="0.02"/>')
for m in re.finditer(r'\(segment\s*\(start ([-\d.]+) ([-\d.]+)\)\s*\(end ([-\d.]+) ([-\d.]+)\)\s*\(width ([\d.]+)\)\s*\(layer "([^"]+)"\)\s*(\(net[^)]*\))', t):
    x1, y1, x2, y2, w = m.groups()[:5]
    if LAYER and m.group(6) != LAYER: continue
    col = LC.get(m.group(6), "#e1a91a")
    op = 1.0 if netname(m.group(7)) == net else 0.5
    svg.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{col}" stroke-opacity="{op}" stroke-width="{w}" stroke-linecap="round"/>')
for m in re.finditer(r'\(via\s*\(at ([-\d.]+) ([-\d.]+)\)\s*\(size ([\d.]+)\)', t):
    svg.append(f'<circle cx="{m.group(1)}" cy="{m.group(2)}" r="{float(m.group(3))/2}" fill="#ddd"/>')
svg.append(f'<circle cx="{cx}" cy="{cy}" r="0.3" fill="none" stroke="#ff0" stroke-width="0.08"/></svg>')
open(out + ".svg", "w").write("".join(svg))
subprocess.run(["magick", out + ".svg", out])
print("wrote", out)
