#!/usr/bin/env python3
"""Generate a KiCad Plugin and Content Manager repository for a release.

usage: scripts/pcm-repo.py <plugin.zip> <version> <download_url> <out_dir> <base_url>

Writes packages.json, resources.zip and repository.json. Users add
<base_url>/repository.json under PCM → Manage repositories.
"""
import hashlib, io, json, os, sys, time, zipfile

zpath, version, url, out, base = sys.argv[1:6]
os.makedirs(out, exist_ok=True)
data = open(zpath, "rb").read()
with zipfile.ZipFile(zpath) as z:
    meta = json.loads(z.read("metadata.json"))
    install = sum(i.file_size for i in z.infolist())
    icon = z.read("resources/icon.png")
sha = lambda b: hashlib.sha256(b).hexdigest()
status = meta.get("versions", [{}])[0].get("status", "stable")
pkg = dict(meta)
pkg["versions"] = [{
    "version": version, "status": status, "kicad_version": "8.0",
    "download_url": url, "download_sha256": sha(data), "download_size": len(data), "install_size": install,
}]
packages = json.dumps({"packages": [pkg]}, indent=2).encode()
open(os.path.join(out, "packages.json"), "wb").write(packages)
buf = io.BytesIO()
with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
    z.writestr(f"{meta['identifier']}/icon.png", icon)
res = buf.getvalue()
open(os.path.join(out, "resources.zip"), "wb").write(res)
now = int(time.time())
stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(now))
repo = {
    "$schema": "https://go.kicad.org/pcm/schemas/v1#/definitions/Repository",
    "name": "Tracewright",
    "maintainer": {"name": "Tracewright authors", "contact": {"web": "https://github.com/Huckcity/tracewright"}},
    "packages": {"url": f"{base}/packages.json", "sha256": sha(packages), "update_time_utc": stamp, "update_timestamp": now},
    "resources": {"url": f"{base}/resources.zip", "sha256": sha(res), "update_time_utc": stamp, "update_timestamp": now},
}
open(os.path.join(out, "repository.json"), "w").write(json.dumps(repo, indent=2))
print("wrote", out)
