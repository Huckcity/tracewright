#!/usr/bin/env python3
"""Freerouting vs Tracewright on the same DSN, judged by KiCad's DRC.

usage: bench/compare.py [board ...] [--timeout 900] [--tag compare]

Per board: KiCad exports a DSN from the stripped board; Freerouting and
Tracewright each route it to an SES within the same time budget; KiCad
imports each SES onto the stripped board and kicad-cli judges the result.
"""
import json, os, re, shutil, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BENCH = os.path.join(ROOT, "bench")
sys.path.insert(0, os.path.join(BENCH, "scripts"))
import judge  # noqa: E402
KPY = [os.path.join(BENCH, "scripts", "kicad.sh"), "py"]
TW = os.environ.get("TW") or os.path.join(ROOT, "target", "release", "tracewright")
FR = os.path.join(BENCH, "tools", "freerouting-2.6.0.jar")

def metrics(pcb):
    t = open(pcb).read()
    segs = re.findall(r"\(segment\s*\(start ([-\d.]+) ([-\d.]+)\)\s*\(end ([-\d.]+) ([-\d.]+)\)", t)
    return sum(((float(a) - float(c)) ** 2 + (float(b) - float(d)) ** 2) ** 0.5 for a, b, c, d in segs), len(re.findall(r"^\s*\(via\b", t, re.M))

def judge_ses(name, unr, ses, tag):
    out = os.path.join(BENCH, "work", f"{name}.{tag}.kicad_pcb")
    r = subprocess.run(KPY + [os.path.join(BENCH, "scripts", "import_ses.py"), unr, ses, out], capture_output=True, text=True)
    if not os.path.exists(out):
        return {"error": "import failed: " + r.stdout[-300:] + r.stderr[-300:]}
    shutil.copy(unr[:-len(".kicad_pcb")] + ".kicad_pro", out[:-len(".kicad_pcb")] + ".kicad_pro")
    s = judge.summarise(judge.drc(out), judge.drc(unr))
    length, vias = metrics(out)
    return {"unconnected": s["unconnected"], "violations": s["violations"], "by_type": s["by_type"], "vias": vias, "length_mm": round(length)}

def main():
    a = sys.argv[1:]
    timeout, tag = 900, "compare"
    if "--timeout" in a:
        i = a.index("--timeout"); timeout = int(a[i + 1]); del a[i:i + 2]
    if "--tag" in a:
        i = a.index("--tag"); tag = a[i + 1]; del a[i:i + 2]
    boards = a or sorted(os.listdir(os.path.join(BENCH, "corpus")))
    rows = []
    for b in boards:
        unr = os.path.join(BENCH, "work", "u", b + ".kicad_pcb")
        dsn = os.path.join(BENCH, "work", b + ".dsn")
        subprocess.run(KPY + [os.path.join(BENCH, "scripts", "export_dsn.py"), unr, dsn], capture_output=True)
        before = len(judge.drc(unr).get("unconnected_items", []))
        row = {"board": b, "before": before}
        # Freerouting
        ses = os.path.join(BENCH, "work", b + ".fr.ses")
        if os.path.exists(ses):
            os.remove(ses)
        t0 = time.time()
        try:
            subprocess.run(["java", "-Djava.awt.headless=true", "-jar", FR, "--gui.enabled=false", "-de", dsn, "-do", ses, "-mp", "200"],
                           capture_output=True, text=True, timeout=timeout)
            fr_status = "ok"
        except subprocess.TimeoutExpired:
            fr_status = "timeout"
        dt = time.time() - t0
        if os.path.exists(ses):
            row["freerouting"] = judge_ses(b, unr, ses, "fr")
        else:
            row["freerouting"] = {"error": "no output (" + fr_status + ")"}
        row["freerouting"]["seconds"] = round(dt, 1)
        row["freerouting"]["status"] = fr_status
        # Tracewright on the same DSN
        ses2 = os.path.join(BENCH, "work", b + ".twdsn.ses")
        t0 = time.time()
        subprocess.run([TW, "-de", dsn, "-do", ses2, "--time", str(timeout)], capture_output=True, text=True, timeout=timeout * 2)
        dt = time.time() - t0
        row["tracewright_dsn"] = judge_ses(b, unr, ses2, "twdsn") if os.path.exists(ses2) else {"error": "no output"}
        row["tracewright_dsn"]["seconds"] = round(dt, 1)
        rows.append(row)
        f, t = row["freerouting"], row["tracewright_dsn"]
        fmt = lambda r: f"unconn {r.get('unconnected', '?')} viol {r.get('violations', '?')} vias {r.get('vias', '?')} {r.get('length_mm', '?')}mm {r.get('seconds')}s {r.get('error', '')}"
        print(f"{b:18s} before {before:4d} | freerouting: {fmt(f)} {f.get('status')} | tracewright(dsn): {fmt(t)}", flush=True)
        json.dump(rows, open(os.path.join(BENCH, "results", tag + ".json"), "w"), indent=1)

if __name__ == "__main__":
    main()
