#!/usr/bin/env bash
# Build the in-browser demo into web/dist (static files, deploy anywhere).
set -euo pipefail
cd "$(dirname "$0")/.."
cargo build --release --target wasm32-unknown-unknown --lib
mkdir -p web/dist
cp web/index.html web/style.css web/app.js web/worker.js web/sitemap.xml web/dist/
cp docs/icon.svg web/dist/icon.svg
cp "${CARGO_TARGET_DIR:-target}/wasm32-unknown-unknown/release/tracewright.wasm" web/dist/
cp tests/data/medium_zone_v10.kicad_pcb web/dist/sample.kicad_pcb
mkdir -p web/dist/pcm && cp web/pcm/* web/dist/pcm/
echo "web/dist ready ($(du -sh web/dist | cut -f1))"
