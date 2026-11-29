# Submitting Tracewright to KiCad's official plugin index

The official index lives at https://gitlab.com/kicad/addons/metadata. To list Tracewright there:

1. Sign in to GitLab and fork `kicad/addons/metadata`.
2. Copy `packages/com.github.huckcity.tracewright/` from this folder into the fork's `packages/`.
3. Open a merge request. KiCad's CI validates the metadata against the PCM schema and a maintainer
   reviews it.

`metadata.json` here already points at the v0.1.1 release zip with its SHA-256 and sizes. For a new
release, regenerate it with `scripts/pcm-repo.py` (it writes the same package entry into
`web/pcm/packages.json`).

Until then, users can install from Tracewright's own repository: in KiCad, *Plugin and Content
Manager → Manage… → +*, add `https://huckcity.github.io/tracewright/pcm/repository.json`.
