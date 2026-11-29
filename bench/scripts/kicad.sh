#!/usr/bin/env bash
# Run KiCad's tools from the flatpak: kicad.sh cli ... | kicad.sh py script.py ...
set -euo pipefail
case "${1:-}" in
  cli) shift; exec flatpak run --command=kicad-cli org.kicad.KiCad "$@" ;;
  py)  shift; exec flatpak run --command=python3 org.kicad.KiCad "$@" ;;
  *) echo "usage: kicad.sh cli|py ..." >&2; exit 2 ;;
esac
