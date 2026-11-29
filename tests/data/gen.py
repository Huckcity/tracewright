#!/usr/bin/env python3
"""Generate synthetic KiCad boards for tracewright's tests and README images.

usage: gen.py <out_dir>

Writes boards with a mix of fine-pitch QFN packages, 0603 passives and
2.54 mm headers on a rectangular outline, nets wired between random pins,
in both KiCad 9 (numbered nets) and KiCad 10 (named nets) syntax. Fully
deterministic (fixed seeds) and MIT licensed like the rest of the repo.
"""
import os
import random
import sys
import uuid as _uuid

_rng_uuid = random.Random(1234)


def uid():
    return str(_uuid.UUID(int=_rng_uuid.getrandbits(128), version=4))


def fmt(v):
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s == "-0" else s


class Board:
    def __init__(self, w, h, layers=2, named=False):
        self.w, self.h, self.layers, self.named = w, h, layers, named
        self.fps = []  # (ref, x, y, rot, side, pads[(num, kind, shape, dx, dy, sw, sh, drill)])
        self.nets = ["GND"]
        self.pin_net = {}
        self.zones = []

    def add(self, ref, x, y, rot, pads, side="F"):
        self.fps.append((ref, x, y, rot, side, pads))

    def net(self, name, pins):
        if name not in self.nets:
            self.nets.append(name)
        for p in pins:
            self.pin_net[p] = name

    def netref(self, name):
        if self.named:
            return f'(net "{name}")'
        return f'(net {self.nets.index(name) + 1} "{name}")'

    def text(self):
        L = []
        ver = "20260206" if self.named else "20241229"
        L.append(f'(kicad_pcb\n\t(version {ver})\n\t(generator "tracewright-testgen")\n\t(generator_version "1")')
        L.append('\t(general\n\t\t(thickness 1.6)\n\t)\n\t(paper "A4")')
        L.append("\t(layers")
        if self.layers == 2:
            cu = ['(0 "F.Cu" signal)', '(2 "B.Cu" signal)'] if self.named else ['(0 "F.Cu" signal)', '(31 "B.Cu" signal)']
        else:
            cu = ['(0 "F.Cu" signal)', '(4 "In1.Cu" signal)', '(6 "In2.Cu" signal)', '(2 "B.Cu" signal)'] if self.named else [
                '(0 "F.Cu" signal)', '(1 "In1.Cu" signal)', '(2 "In2.Cu" signal)', '(31 "B.Cu" signal)']
        for c in cu:
            L.append("\t\t" + c)
        L.append('\t\t(25 "Edge.Cuts" user)\n\t)')
        L.append("\t(setup\n\t\t(pad_to_mask_clearance 0)\n\t)")
        if not self.named:
            L.append('\t(net 0 "")')
            for i, n in enumerate(self.nets):
                L.append(f'\t(net {i + 1} "{n}")')
        for ref, x, y, rot, side, pads in self.fps:
            layer = "F.Cu" if side == "F" else "B.Cu"
            L.append(f'\t(footprint "test:{ref[0]}"\n\t\t(layer "{layer}")\n\t\t(uuid "{uid()}")\n\t\t(at {fmt(x)} {fmt(y)} {fmt(rot)})')
            L.append(f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 0 0)\n\t\t\t(layer "{side}.SilkS")\n\t\t\t(hide yes)\n\t\t\t(uuid "{uid()}")\n\t\t)')
            for num, kind, shape, dx, dy, sw, sh, drill in pads:
                lay = '"*.Cu" "*.Mask"' if kind == "thru_hole" else (f'"{side}.Cu" "{side}.Paste" "{side}.Mask"')
                d = f"\n\t\t\t(drill {fmt(drill)})" if drill else ""
                rr = "\n\t\t\t(roundrect_rratio 0.25)" if shape == "roundrect" else ""
                n = self.pin_net.get(f"{ref}.{num}")
                nn = f"\n\t\t\t{self.netref(n)}" if n else ""
                L.append(f'\t\t(pad "{num}" {kind} {shape}\n\t\t\t(at {fmt(dx)} {fmt(dy)} {fmt(rot)})\n\t\t\t(size {fmt(sw)} {fmt(sh)}){d}\n\t\t\t(layers {lay}){rr}{nn}\n\t\t\t(uuid "{uid()}")\n\t\t)')
            L.append("\t)")
        w, h = self.w, self.h
        for (x1, y1, x2, y2) in ((0, 0, w, 0), (w, 0, w, h), (w, h, 0, h), (0, h, 0, 0)):
            L.append(f'\t(gr_line\n\t\t(start {fmt(x1 + 100)} {fmt(y1 + 50)})\n\t\t(end {fmt(x2 + 100)} {fmt(y2 + 50)})\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t\t(type default)\n\t\t)\n\t\t(layer "Edge.Cuts")\n\t\t(uuid "{uid()}")\n\t)')
        for (net, layer) in self.zones:
            nr = f'(net "{net}")' if self.named else f'(net {self.nets.index(net) + 1})\n\t\t(net_name "{net}")'
            L.append(f'\t(zone\n\t\t{nr}\n\t\t(layer "{layer}")\n\t\t(uuid "{uid()}")\n\t\t(hatch edge 0.5)\n\t\t(connect_pads\n\t\t\t(clearance 0.3)\n\t\t)\n\t\t(min_thickness 0.25)\n\t\t(fill yes\n\t\t\t(thermal_gap 0.4)\n\t\t\t(thermal_bridge_width 0.4)\n\t\t)\n\t\t(polygon\n\t\t\t(pts\n\t\t\t\t(xy {fmt(100.5)} {fmt(50.5)}) (xy {fmt(100 + w - 0.5)} {fmt(50.5)}) (xy {fmt(100 + w - 0.5)} {fmt(50 + h - 0.5)}) (xy {fmt(100.5)} {fmt(50 + h - 0.5)})\n\t\t\t)\n\t\t)\n\t)')
        L.append(")")
        return "\n".join(L) + "\n"


def qfn(n_side, pitch=0.5):
    pads = []
    span = (n_side - 1) * pitch
    k = 1
    for side in range(4):
        for i in range(n_side):
            o = -span / 2 + i * pitch
            if side == 0:
                pads.append((str(k), "smd", "roundrect", o, -2.0, 0.25, 0.8, None))
            elif side == 1:
                pads.append((str(k), "smd", "roundrect", 2.0, o, 0.8, 0.25, None))
            elif side == 2:
                pads.append((str(k), "smd", "roundrect", -o, 2.0, 0.25, 0.8, None))
            else:
                pads.append((str(k), "smd", "roundrect", -2.0, -o, 0.8, 0.25, None))
            k += 1
    pads.append((str(k), "smd", "rect", 0, 0, 2.2, 2.2, None))  # exposed pad
    return pads


def r0603():
    return [("1", "smd", "roundrect", -0.8, 0, 0.9, 0.95, None), ("2", "smd", "roundrect", 0.8, 0, 0.9, 0.95, None)]


def header(n):
    return [(str(i + 1), "thru_hole", "rect" if i == 0 else "circle", 0, i * 2.54, 1.7, 1.7, 1.0) for i in range(n)]


def make(seed, w, h, n_qfn, n_r, n_hdr, n_nets, layers=2, named=False, zone=False):
    rnd = random.Random(seed)
    b = Board(w, h, layers, named)
    pins = []
    for i in range(n_qfn):
        x = 100 + w * (i + 1) / (n_qfn + 1)
        y = 50 + h * 0.5
        b.add(f"U{i + 1}", x, y, rnd.choice([0, 90]), qfn(6))
        pins += [f"U{i + 1}.{k}" for k in range(1, 25)]
        b.net("GND", [f"U{i + 1}.25"])
    for i in range(n_hdr):
        x = 100 + 3 + i * (w - 6) / max(1, n_hdr - 1)
        b.add(f"J{i + 1}", x, 50 + 3, 0, header(6))
        pins += [f"J{i + 1}.{k}" for k in range(1, 7)]
    placed = 0
    tries = 0
    spots = []
    while placed < n_r and tries < 10000:
        tries += 1
        x = 100 + rnd.uniform(4, w - 4)
        y = 50 + rnd.uniform(h * 0.62, h - 3) if rnd.random() < 0.5 else 50 + rnd.uniform(20, h * 0.38)
        if any(abs(x - a) < 3.2 and abs(y - c) < 2.2 for a, c in spots):
            continue
        if any(abs(x - (100 + w * (i + 1) / (n_qfn + 1))) < 4 and abs(y - (50 + h / 2)) < 4 for i in range(n_qfn)):
            continue
        spots.append((x, y))
        placed += 1
        side = "B" if (layers > 2 and rnd.random() < 0.3) else "F"
        b.add(f"R{placed}", x, y, rnd.choice([0, 90]), r0603(), side)
        pins += [f"R{placed}.1", f"R{placed}.2"]
    rnd.shuffle(pins)
    for i in range(n_nets):
        k = rnd.choice([2, 2, 2, 3])
        grp = [pins.pop() for _ in range(k) if pins]
        if len(grp) >= 2:
            b.net(f"N{i + 1}", grp)
    gnd = [pins.pop() for _ in range(min(6, len(pins)))]
    b.net("GND", gnd)
    if zone:
        b.zones.append(("GND", "B.Cu"))
    return b


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    os.makedirs(out, exist_ok=True)
    boards = {
        "small_v9": make(1, 40, 30, 1, 6, 1, 10),
        "small_v10": make(1, 40, 30, 1, 6, 1, 10, named=True),
        "medium_zone_v10": make(2, 70, 50, 2, 18, 2, 34, named=True, zone=True),
        "four_layer_v9": make(3, 80, 60, 3, 24, 2, 50, layers=4),
    }
    for name, b in boards.items():
        with open(os.path.join(out, name + ".kicad_pcb"), "w") as f:
            f.write(b.text())
    print("wrote", ", ".join(boards))


if __name__ == "__main__":
    main()
