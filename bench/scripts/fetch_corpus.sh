#!/usr/bin/env bash
# Copy KiCad's bundled demo boards (GPL/CC, so not committed here) into bench/corpus.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
demos="${KICAD_DEMOS:-$HOME/.local/share/flatpak/app/org.kicad.KiCad/current/active/files/share/kicad/demos}"
mkdir -p "$here/corpus"
copy() { # name pcb-relative-path
  local name="$1" pcb="$demos/$2" dir="$here/corpus/$1"
  mkdir -p "$dir"
  cp "$pcb" "$dir/$name.kicad_pcb"
  local pro="${pcb%.kicad_pcb}.kicad_pro"
  [ -f "$pro" ] && cp "$pro" "$dir/$name.kicad_pro" || true
}
copy ecc83 ecc83/ecc83-pp.kicad_pcb
copy sonde "sonde xilinx/sonde xilinx.kicad_pcb"
copy complex_hierarchy complex_hierarchy/complex_hierarchy.kicad_pcb
copy pic_programmer pic_programmer/pic_programmer.kicad_pcb
copy interf_u interf_u/interf_u.kicad_pcb
copy multichannel multichannel/multichannel_mixer.kicad_pcb
copy stickhub stickhub/StickHub.kicad_pcb
copy royalblue54l royalblue54L_feather/RoyalBlue54L-Feather.kicad_pcb
copy openair openair-max/One-Air-Max.kicad_pcb
copy coldfire kit-dev-coldfire-xilinx_5213/kit-dev-coldfire-xilinx_5213.kicad_pcb
copy tinytapeout tiny_tapeout/tinytapeout-demo.kicad_pcb
copy cm5_minima cm5_minima/CM5_MINIMA_3.kicad_pcb
copy video video/video.kicad_pcb
echo "corpus in $here/corpus"
