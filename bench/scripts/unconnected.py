#!/usr/bin/env python3
"""List KiCad's unconnected items for a board: unconnected.py board.kicad_pcb"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge
r = judge.drc(sys.argv[1])
for u in r["unconnected_items"]:
    print(" <-> ".join(f"{i['description'][:55]} @({i['pos']['x']:.2f},{i['pos']['y']:.2f})" for i in u["items"]))
