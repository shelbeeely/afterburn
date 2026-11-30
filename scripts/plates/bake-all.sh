#!/usr/bin/env bash
# Bakes every plate: each shot in shots.json for each weather preset and each baked camera offset.
# Usage: bash scripts/plates/bake-all.sh <blender> <work dir> [samples] [ppd override]
# Needs: node (export), Blender 4.3 (bake), Python+Pillow (raw sidecars are only for tests).
set -eu
cd "$(dirname "$0")/../.."
blender=${1:?blender binary}; work=${2:?work dir}; samples=${3:-64}
node scripts/plates/export-scene.mjs "$work/world"
bash scripts/plates/fetch-textures.sh "$work/textures"
# Every shot in shots.json, for each weather preset and baked camera offset. ppd argument overrides the shot's.
for shot in $(python3 -c "import json;print(' '.join(k for k in json.load(open('scripts/plates/shots.json')) if not k.startswith('_')))"); do
for preset in 0 1 2 3 4; do for offset in -90 0 90; do
  out=dist/assets/plates/$shot-$preset-$offset
  eval "args=($(python3 scripts/plates/shot_args.py $shot $offset "${4:-}"))"
  "$blender" -b -P scripts/plates/bake-plates.py -- --world "$work/world" --textures "$work/textures" --out "$out" \
    --mode plate --preset $preset --samples $samples "${args[@]}" >"$work/bake-$shot-$preset-$offset.log" 2>&1 \
    && echo "baked $out" || { echo "FAILED $out (see $work/bake-$shot-$preset-$offset.log)"; exit 1; }
  rm -rf "$out/raw"
done; done; done
