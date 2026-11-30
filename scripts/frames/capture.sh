#!/usr/bin/env bash
# Render every raster validator with frame output into one folder, then convert to PNG.
# Usage: npm run frames -- <outdir>   (needs a Vulkan adapter, e.g. lavapipe; see CLAUDE.md)
# Optional: AFTERBURN_TIMES="2.5 12" and AFTERBURN_VEHICLES="falcon9 shuttle-discovery".
set -u
cd "$(dirname "$0")/../.."
out=${1:?usage: capture.sh <outdir>}; mkdir -p "$out"; status=0
run(){ local name=$1; shift; if ! env "$@" >"$out/$name.log" 2>&1; then echo "FAIL $name (see $out/$name.log)"; status=1; fi; }
# Satellite terrain tiles for the Node raster tests (raw sidecars outside dist/).
python3 scripts/terrain/raw.py "$out/satellite-raw" && export AFTERBURN_SATELLITE_RAW="$out/satellite-raw"
for v in ${AFTERBURN_VEHICLES:-falcon9 shuttle-discovery}; do for t in ${AFTERBURN_TIMES:-2.5 12}; do
  run "cinema-$v-$t" AFTERBURN_VEHICLE=$v AFTERBURN_TIME=$t AFTERBURN_FRAME_OUTPUT="$out/cinema-$v-$t" npm run validate:cinema
done; done
# Pre-rendered plate composite (live rocket/steam over the baked liftoff plate) with its depth check.
if [ -f dist/assets/plates/liftoff-1-0/plate.json ]; then
  rm -rf "$out/plate-src"; cp -r dist/assets/plates/liftoff-1-0 "$out/plate-src"; python3 scripts/plates/raw.py "$out/plate-src"
  run cinema-plate AFTERBURN_PLATE="$out/plate-src" AFTERBURN_VEHICLE=falcon9 AFTERBURN_TIME=2.5 AFTERBURN_FRAME_OUTPUT="$out/cinema-plate" npm run validate:cinema
fi
run cinema-motion AFTERBURN_MOTION=1 AFTERBURN_VEHICLE=falcon9 AFTERBURN_TIME=2.5 AFTERBURN_FRAME_OUTPUT="$out/cinema-motion" npm run validate:cinema
run clouds AFTERBURN_FRAME_OUTPUT="$out/clouds" npm run validate:clouds
run exhaust AFTERBURN_FRAME_OUTPUT="$out/exhaust" npm run validate:exhaust
run exhaust-pad AFTERBURN_PAD_FRAME=1 AFTERBURN_FRAME_OUTPUT="$out/exhaust-pad" npm run validate:exhaust
run pixels npm run validate:pixels
run fluid npm run validate:fluid
for p in pressurization propellant-leak cryo-collapse; do
  run "failure-$p" AFTERBURN_FAILURE_PROFILE=$p AFTERBURN_FRAME_OUTPUT="$out/failure-$p" npm run validate:failure
done
for id in amos-6 dragon-helium-line mk1-bulkhead sn1-thrust-puck sn3-underpressure sn4-umbilical-leak booster7-base-vapor ship36-nose-copv; do
  run "scenario-$id" AFTERBURN_FAILURE_SCENARIO=$id AFTERBURN_FRAME_OUTPUT="$out/scenario-$id" npm run validate:failure
done
python3 scripts/frames/topng.py "$out" >/dev/null
echo "Frames in $out (PNG next to each .rgba). Compare with: python3 scripts/frames/sheet.py out.png a.png b.png ..."
exit $status
