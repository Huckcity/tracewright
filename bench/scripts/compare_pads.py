"""Compare tracewright's pad dump with pcbnew's: compare_pads.py ours.tsv theirs.tsv"""
import sys
def load(f):
    d = {}
    for line in open(f):
        c = line.rstrip("\n").split("\t")
        d.setdefault((c[0], c[1], c[3], c[4]), c)
    return d
ours, theirs = load(sys.argv[1]), load(sys.argv[2])
# Key on reference+number; pads can repeat (e.g. thermal pads) so match by nearest position.
from collections import defaultdict
o = defaultdict(list); t = defaultdict(list)
for c in ours.values(): o[(c[0], c[1])].append(c)
for c in theirs.values(): t[(c[0], c[1])].append(c)
bad = 0; n = 0; netbad = 0
for k, tl in t.items():
    for tc in tl:
        n += 1
        best = min(o.get(k, []), key=lambda oc: abs(float(oc[3]) - float(tc[3])) + abs(float(oc[4]) - float(tc[4])), default=None)
        if best is None:
            bad += 1; print("missing", k); continue
        dp = abs(float(best[3]) - float(tc[3])) + abs(float(best[4]) - float(tc[4]))
        db = max(abs(float(best[5 + i]) - float(tc[5 + i])) for i in range(4))
        if best[2] != tc[2]:
            netbad += 1
            if netbad < 5: print("net", k, best[2], tc[2])
        if dp > 0.002 or db > 0.02:
            bad += 1
            if bad < 15: print("geom", k, "pos", best[3:5], tc[3:5], "bbox", best[5:9], tc[5:9])
print(f"pads={n} geometry_mismatch={bad} net_mismatch={netbad}")
