#!/usr/bin/env bash
# Downloads the CC0 ambientCG texture sets used by bake-plates.py (2K JPG) into <dir>.
# Usage: bash scripts/plates/fetch-textures.sh <dir>
set -eu
dir=${1:?usage: fetch-textures.sh <dir>}; mkdir -p "$dir"
for id in Concrete034 Asphalt031 PaintedMetal006 Rust009 Metal029 Grass004 Ground037; do
  [ -f "$dir/$id/${id}_2K-JPG_Color.jpg" ] && continue
  mkdir -p "$dir/$id"; curl -sL -o "$dir/$id.zip" "https://ambientcg.com/get?file=${id}_2K-JPG.zip"
  (cd "$dir/$id" && unzip -oq "../$id.zip"); rm -f "$dir/$id.zip"; echo "$id"
done
