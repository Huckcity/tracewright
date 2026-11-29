"""Exercise the KiCad plugin core headless: kicad-python headless.py in.kicad_pcb out.kicad_pcb"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "kicad-plugin"))
import pcbnew
from plugins import core
b = pcbnew.LoadBoard(sys.argv[1])
before = len(b.GetTracks())
st = core.route_board(b, {"time": 120}, log=lambda m: None)
print("tracks before", before, "after", len(b.GetTracks()), "added", st["added_tracks"], st["added_vias"], "routed", st["connections_routed"], "/", st["connections_total"])
pcbnew.SaveBoard(sys.argv[2], b, True)
