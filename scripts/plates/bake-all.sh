#!/usr/bin/env bash
# Bakes every plate: the liftoff shot (dist/app.js shot 0) for each weather preset and each baked
# camera offset. Usage: bash scripts/plates/bake-all.sh <blender> <work dir> [samples] [ppd]
# Needs: node (export), Blender 4.3 (bake), Python+Pillow (raw sidecars are only for tests).
set -eu
cd "$(dirname "$0")/../.."
blender=${1:?blender binary}; work=${2:?work dir}; samples=${3:-64}; ppd=${4:-30}
node scripts/plates/export-scene.mjs "$work/world"
bash scripts/plates/fetch-textures.sh "$work/textures"
for preset in 0 1 2 3 4; do for offset in -90 0 90; do
  x=$(python3 -c "print(180+$offset*.25)")
  out=dist/assets/plates/liftoff-$preset-$offset
  "$blender" -b -P scripts/plates/bake-plates.py -- --world "$work/world" --textures "$work/textures" --out "$out" \
    --mode plate --preset $preset --camera "$x,20,330,0,28,0,40" --samples $samples --ppd $ppd >"$work/bake-$preset-$offset.log" 2>&1 \
    && echo "baked $out" || { echo "FAILED $out (see $work/bake-$preset-$offset.log)"; exit 1; }
  rm -rf "$out/raw"
done; done
