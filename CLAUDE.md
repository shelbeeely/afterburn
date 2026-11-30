# Afterburn: notes for Claude Code

@AGENTS.md

AGENTS.md (imported above) holds the product goal, working rules and validation policy; CODEX_HANDOFF.md and README.md hold current behavior and limits. The notes below are practical details for working in this repository.

## Editing the runtime
- `dist/*.js` is hand-written but dense: most modules are a few very long lines. Use exact string replacement (Edit tool or a small Python replace with a uniqueness assert), never line-number edits or broad regexes. Grep with `-o` and context like `.\{0,120\}pattern.\{0,120\}` to read around a match.
- Shaders come from two places:
  - `dist/gpu/volume.json` and `dist/gpu/exhaust.json` are **generated**. Edit the GLSL inside `dist/atmosphere.js` (clouds/steam volume) or `dist/exhaust.js`, then run `npm run build:wgsl`. Never hand-edit the JSON. The transpiler is `scripts/transpiler/`; `tests/wgsl-build.test.mjs` fails if it emits an untranslated op.
  - `dist/gpu/*.wgsl` (final composite, light cache, failure, bloom, particles, antialias) are edited directly.
- Bind groups are built by name from the shader's bindings (`webgpu-pipeline.js`). If you add or remove a binding, also update hand-built bind groups in `tests/webgpu.pixels.mjs`.
- Uniform structs are packed by field name (`pack()` in `webgpu-pipeline.js`), so a new GLSL uniform only needs a matching `uniforms` entry.

## Validating
- `npm test`: fast CPU/source suite, run after every change.
- `npm run validate:webgpu`: Dawn null backend, pipeline creation only, no image.
- Raster validators (`validate:cinema|clouds|exhaust|pixels|failure|falcon|diagnostics`) need a Vulkan adapter. In a fresh Linux container:
  `apt-get update && apt-get install -y mesa-vulkan-drivers && npm install`
  (lavapipe software Vulkan). Its timings say nothing about Pixel 10 performance.
- Visual review: `npm run frames -- <outdir>` runs every raster validator with frame output and writes PNGs. Compare runs with
  `python3 scripts/frames/sheet.py sheet.png before/x.png after/x.png` and look at the sheet before claiming a visual change.
  `AFTERBURN_TIMES` / `AFTERBURN_VEHICLES` narrow the cinema captures.
- For a new regression, prove it is causal: it should fail against the previous code (`git show HEAD:<file> > <file>`, run, restore).

## Things that are easy to get wrong
- Steam/cloud self-shadow uses a light cache (`dist/gpu/density-light.wgsl`) that must match view-march density. Optical depth is stored as `sqrt(tau/16)`; decode as `r*r*16`.
- The cloud field shows complete solves only and eases between them (`CloudField.advanceBlend`). Don't publish partial slices.
- Staging-fault recontact applies only to the stage just separated, using a 3D overlap check and a momentum-conserving impulse (`RECONTACT` in `dist/failure-sim.js`). Constants are illustrative.
- There is no water or planar reflection any more (removed for performance). Don't reintroduce a second full scene render without profiling on the device.
- Failure fire/smoke is the live solver (`dist/gpu/fluid.wgsl`, `dist/fluid-sim.js`); sources come from `dist/failure-fluid.js`. Raster tests must pass `fluid:` in their shader set or the pipeline silently falls back to the offline bank. Uniform writes all land before a command buffer runs, so each solver sub-step uses its own uniform buffer.
- Event scenarios live in `dist/failure-scenarios.js` (eligibility by load state). Inert proof-test modes (`cryo-collapse`, `bulkhead-blowoff`, `thrust-puck`) must never get fuel or ignition sources. Booster 7 base vapour must not break the load path.
- Minified lines: never add a `//` comment inside a line of runtime code; use `/* */`.
- Launch steam is a second solver (`dist/launch-steam.js`, box grid matching `smokeUV`). Its sources must come from `SteamHistory` by time, never only from the current flight state, or a fresh replay loses the ignition steam. The light cache is keyed by source object: reuse the persistent proxy.
- Auto-exposure (`gpu/exposure.wgsl`) state lives in a GPU buffer; raster tests that need it must render a short frame sequence.
- Performance claims need physical Pixel 10 data: `?diagnostics=1&seed=N&vehicle=<id>&weather=<i>`, then save the report after the flight.

## Pre-rendered plates
- Bake with Blender: `bash scripts/plates/bake-all.sh /opt/blender/blender <workdir>` (setup script installs it; ~4 min/plate on 4 CPU cores). Re-bake whenever the static world changes (pad, tower, terrain, materials), or the plates no longer line up with the live depth.
- `dist/assets/plates/*/raw/` is scratch and is not committed. Node tests need raw sidecars: `python3 scripts/plates/raw.py <copy of a plate dir>` (never write sidecars into dist).
- Plate projection convention lives in `dist/plates.js` (`plateUV`) and is enforced by the bake's ray-cast check and `validate:cinema` with `AFTERBURN_PLATE`.
