"""GUI-free core of the Tracewright KiCad plugin (testable headless).

route_board(board, options) saves a copy of the open board, runs the
tracewright binary on it, and adds the resulting tracks and vias to the
board through the pcbnew API, so the result is undoable in the editor.
"""
import json
import os
import platform
import shutil
import subprocess
import tempfile

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))


def find_binary():
    """Locate the tracewright executable."""
    env = os.environ.get("TRACEWRIGHT_BIN")
    if env and os.path.isfile(env):
        return env
    exe = "tracewright.exe" if platform.system() == "Windows" else "tracewright"
    sysname = {"Linux": "linux", "Darwin": "macos", "Windows": "windows"}.get(platform.system(), platform.system().lower())
    arch = platform.machine().lower()
    arch = {"amd64": "x86_64", "arm64": "aarch64"}.get(arch, arch)
    for cand in (
        os.path.join(HERE, "bin", f"{sysname}-{arch}", exe),
        os.path.join(HERE, "bin", exe),
        os.path.expanduser(os.path.join("~", ".cargo", "bin", exe)),
    ):
        if os.path.isfile(cand):
            # Package managers do not always keep the executable bit.
            if platform.system() != "Windows" and not os.access(cand, os.X_OK):
                try:
                    os.chmod(cand, 0o755)
                except OSError:
                    pass
            return cand
    found = shutil.which(exe)
    if found:
        return found
    raise FileNotFoundError(
        "The tracewright router binary was not found. Install it from "
        "https://github.com/Huckcity/tracewright/releases or set TRACEWRIGHT_BIN."
    )


DEFAULTS = {
    "time": 300,
    "via_cost": 2.0,
    "zones": "auto",
    "rip_up": False,
    "layers": "",
    "skip_nets": "",
}


def _mm(v):
    return pcbnew.FromMM(float(v))


def route_board(board, options=None, binary=None, log=None):
    """Route `board` in place. Returns the router's statistics dict."""
    opts = dict(DEFAULTS)
    opts.update(options or {})
    binary = binary or find_binary()
    work = tempfile.mkdtemp(prefix="tracewright-")
    try:
        src = os.path.join(work, "board.kicad_pcb")
        # aSkipSettings=True: never touch the open project's settings.
        pcbnew.SaveBoard(src, board, True)
        pro = os.path.splitext(board.GetFileName())[0] + ".kicad_pro"
        if os.path.isfile(pro):
            shutil.copy(pro, os.path.join(work, "board.kicad_pro"))
        items = os.path.join(work, "items.json")
        stats = os.path.join(work, "stats.json")
        cmd = [binary, "route", src, "-o", os.path.join(work, "out.kicad_pcb"), "--items-json", items, "--json", stats,
               "--time", str(opts["time"]), "--via-cost", str(opts["via_cost"]), "--zones", opts["zones"]]
        if opts["rip_up"]:
            cmd.append("--rip-up")
        if opts["layers"].strip():
            cmd += ["--layers", opts["layers"].replace(" ", "")]
        for n in [x.strip() for x in opts["skip_nets"].split(",") if x.strip()]:
            cmd += ["--skip-net", n]
        if log:
            log("running: " + " ".join(cmd))
        r = subprocess.run(cmd, capture_output=True, text=True)
        if log:
            log(r.stdout + r.stderr)
        if r.returncode != 0:
            raise RuntimeError("tracewright failed:\n" + (r.stderr or r.stdout))
        data = json.load(open(items))
        st = json.load(open(stats))
        if opts["rip_up"]:
            for t in list(board.GetTracks()):
                board.Remove(t)
        added = apply_items(board, data)
        st["added_tracks"], st["added_vias"] = added
        st["report"] = r.stdout
        return st
    finally:
        shutil.rmtree(work, ignore_errors=True)


def apply_items(board, data):
    """Add tracks and vias from the router's items JSON to the board."""
    nets = {}

    def net(name):
        if name not in nets:
            nets[name] = board.FindNet(name)
        return nets[name]

    nt = nv = 0
    for t in data.get("tracks", []):
        tr = pcbnew.PCB_TRACK(board)
        tr.SetStart(pcbnew.VECTOR2I(_mm(t["x1"]), _mm(t["y1"])))
        tr.SetEnd(pcbnew.VECTOR2I(_mm(t["x2"]), _mm(t["y2"])))
        tr.SetWidth(_mm(t["width"]))
        tr.SetLayer(board.GetLayerID(t["layer"]))
        n = net(t["net"])
        if n is not None:
            tr.SetNet(n)
        board.Add(tr)
        nt += 1
    for v in data.get("vias", []):
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pcbnew.VECTOR2I(_mm(v["x"]), _mm(v["y"])))
        via.SetWidth(_mm(v["size"]))
        via.SetDrill(_mm(v["drill"]))
        via.SetLayerPair(board.GetLayerID(v["from"]), board.GetLayerID(v["to"]))
        n = net(v["net"])
        if n is not None:
            via.SetNet(n)
        board.Add(via)
        nv += 1
    return nt, nv
