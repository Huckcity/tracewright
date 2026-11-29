#!/usr/bin/env bash
# Build a KiCad Plugin and Content Manager (PCM) package.
#   scripts/package-plugin.sh [--no-build] [version]
# Without --no-build, the host binary is built and bundled; the release
# workflow instead fills kicad-plugin/plugins/bin/<os>-<arch>/ for all
# platforms first.
set -euo pipefail
cd "$(dirname "$0")/.."
build=1
if [ "${1:-}" = "--no-build" ]; then build=0; shift; fi
version="${1:-$(grep -m1 '^version' Cargo.toml | cut -d'"' -f2)}"
if [ $build = 1 ]; then
  cargo build --release
  os=$(uname -s | tr 'A-Z' 'a-z'); [ "$os" = darwin ] && os=macos
  arch=$(uname -m); [ "$arch" = arm64 ] && arch=aarch64
  mkdir -p "kicad-plugin/plugins/bin/$os-$arch"
  cp target/release/tracewright "kicad-plugin/plugins/bin/$os-$arch/"
fi
stage=$(mktemp -d)
mkdir -p "$stage/plugins" "$stage/resources" dist
cp -r kicad-plugin/plugins/. "$stage/plugins/"
rm -rf "$stage/plugins/__pycache__"
cp kicad-plugin/resources/icon.png "$stage/resources/icon.png"
sed "s/__VERSION__/$version/" kicad-plugin/metadata.json > "$stage/metadata.json"
out="$PWD/dist/tracewright-kicad-plugin-$version.zip"
rm -f "$out"
(cd "$stage" && zip -qr "$out" .)
rm -rf "$stage"
echo "wrote $out"
