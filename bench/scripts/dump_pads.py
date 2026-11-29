"""Dump pad geometry as pcbnew sees it (reference for loader tests)."""
import sys, pcbnew
b = pcbnew.LoadBoard(sys.argv[1])
mm = pcbnew.ToMM
for fp in b.GetFootprints():
    for p in fp.Pads():
        pos = p.GetPosition()
        # Copper bounding box on the pad's first copper layer.
        lay = pcbnew.F_Cu if p.IsOnLayer(pcbnew.F_Cu) else (pcbnew.B_Cu if p.IsOnLayer(pcbnew.B_Cu) else p.GetPrincipalLayer())
        poly = p.GetEffectivePolygon(lay, pcbnew.ERROR_INSIDE)
        bb = poly.BBox()
        print("\t".join([fp.GetReference(), p.GetNumber(), p.GetNetname(), "%.4f" % mm(pos.x), "%.4f" % mm(pos.y),
              "%.4f" % mm(bb.GetX()), "%.4f" % mm(bb.GetY()), "%.4f" % mm(bb.GetRight()), "%.4f" % mm(bb.GetBottom())]))
