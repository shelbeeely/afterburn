# Afterburn: Codex web handoff

## Baseline
Exported from the live Afterburn Site on November 28, 2026. Runtime baseline commit: `7cada8e5c5265a16942289f67c1b96f98418a989`.
Live publication: https://afterburn-cinema.shelbeely.chatgpt.site

This repository contains the runnable static application, tests, vendored Three.js, WGSL shaders, texture/volume data, authoring assets and bake scripts. No separate backend or database is required to run the simulator. This document transfers development context; it is not an automatic import of the chat conversation.

## Setup
Use a current Node.js environment (Node 22 or newer is a reasonable baseline), npm and Python 3. Run `bash .codex/setup.sh` to install development dependencies. Runtime Three.js is already vendored.

Run `python3 -m http.server 8000 --directory dist` and open the preview over localhost or an HTTPS preview. WebGPU requires an available compatible adapter and a secure browser context. Serving plain HTTP from a remote IP is insufficient.

`npm test` runs the CPU/source/asset suite (103 tests after the Claude Code session of November 29, 2026; see CLAUDE.md and the README's live-solver section for its additions). `npm run validate:webgpu` checks native Dawn pipeline creation using its null backend. Native raster tests require a functional Vulkan adapter; software Vulkan can check images, but its timings do not represent a Pixel 10.

## Current behavior and limits
Launches randomize the vehicle and weather and progress through temperature-dependent loading, ignition, flight and staging. The fleet includes Falcon-style rockets, Saturn V, SLS and Shuttle variants. Model fidelity varies: Falcon 9 has authored levels of detail and textured hardware, Shuttle can load the included NASA geometry, and some other vehicles remain procedural.

The latest change replaced the failure renderer's whole-stage detachment/hiding path. Pressure and thermal weakening accumulate reduced-order shell damage. Local panels cut from the actual rocket mesh open first. A connected upper assembly falls only when its load path fails, while surviving lower structure stays attached to intact mounts. Cryogenic proof-test failure deforms a local shell band and releases cold vapor. Propulsion is latched off throughout failure.

The structural model is approximate: wall thickness, strengths and fault ramps are illustrative, upper vent reaction partly authored, and ground contact is simple. There is no validated structural solver or resolved debris/gantry contact. The combustion bank is an offline Blender Mantaflow fluid solve with real-time WebGPU volumetric playback; it is not a live browser combustion simulation. Visual parity with the supplied reference photography and sustained physical-device 30 FPS have not been demonstrated.

## Full-mission simulation roadmap
The project is moving to a full Falcon 9 mission simulation in nine phases (0-8): foundations, vehicle model, GNC to orbit, concurrent bodies and floating origin, ground operations, recovery, causal failures, presentation, analysis. Only Falcon 9 receives the full model; the other vehicles will leave random selection until upgraded.

Phase 0 (landed): `dist/sim/` holds the double-precision core: `geo.js` (WGS84, ECEF/ECI/ENU, LC-39A frame, legacy pad-local mapping), `gravity.js` (point mass + J2), `rigid-body.js` (6-DOF RK4, quaternion attitude, Euler equations), `clock.js` (fixed 1/120 s step with pause, single-step, time scale and per-frame cap; `app.js` now uses it, exposed as `globalThis.afterburnClock`), `world.js` (all bodies advance every step), `recorder.js` (bounded 10 Hz telemetry with CSV/JSON export). `advanceFlight` is now a facade: it steps the legacy 2D pad-local model and records Earth-referenced telemetry for the active vehicle and each dropped body into `flight.telemetry`. The legacy model still produces the trajectory; the 6-DOF World takes over in Phases 1-2. `rngStreams(seed)` in `scenarios.js` provides independent named RNG streams for new consumers. Tests: `tests/sim-core.test.mjs`.

### Exhaust per engine (unit 17)
- `Exhaust.update(engine, camera, clock, twilight, engines?)` takes an optional `EngineView[]`. `packEngines()` maps each view to one of the nine shader slots by body-frame position: the outer ring is slots 0-7 at i*45 degrees and the centre engine is slot 8, the same layout as the lumped plume. Each slot then gets its own weight and gimbal tilt, packed into `vec4` uniforms because `pack()` has no arrays.
- An engine in mode `off`, `chill`, `shutdown` or `failed` packs a weight of 0. The merged far-field plume is scaled by the lit fraction and centred on the thrust-weighted nozzle centroid. A lumped throttle of 0 (failure, or an inactive stage) still gates every lit view.
- Regimes come from the nozzle and flow state only (`plumeRegimes()`), and they never feed back into physics:
  - A vacuum widening as ambient pressure approaches 0 (per-engine mode only).
  - Retro compression from `qbar` and `flowDirection` (body-frame freestream direction; +y means air flowing into the plume).
  - A radiative nozzle-extension glow from `nozzleHeat` (wall temperature in K, glowing above 700 K). It is drawn as an analytic cone-shell layer above the nozzle exit. It is only visible while the engine has power, because the pipeline skips exhausts with zero power.
- All shaping constants are illustrative.
- With no `engines` argument, every legacy uniform and the box size are bit-identical to the old path (checked against recorded goldens in `tests/exhaust-per-engine.test.mjs`).
- `vehicles.js` passes `flight.engines` (filtered as M1D for the booster, MVac for the upper stage) only for the live stage and never after a failure. The coordinator still has to populate `flight.engines` from the FlightView.
- `AFTERBURN_EXHAUST_VIEWS=engine-out|retro npm run validate:exhaust` renders the per-engine modes.

## Immediate priorities
1. Profile the actual Pixel 10 with repeatable seeded launches, recording frame percentiles, resolution and each GPU pass. Target 33.3 ms frame intervals; separate sustained behavior from short bursts and thermal throttling.
2. Improve cloud stability and volumetric self-shadow/detail while preventing layered edges, flicker, hard ray bounds and depth leaks. Check moving cameras as well as still frames.
3. Preserve reliable exhaust from every active nozzle and plausible pressure-driven plume expansion. Test ignition, ascent, cutoff, staging and failure, including cold cases with zero fire.
4. Improve flame/smoke appearance: finer fluid structure and temporal interpolation, local hot cores, orange reaction regions, dark smoke and consistent lighting. Compare video sequences; threshold pixel checks alone are insufficient.
5. Refine joint separation and structural aftermath without reconnecting dropped stages or turning faults into normal staging. Improve local deformation, open edges, component load paths and contact where it matters visually.
6. Refine temperature-dependent propellant density, conditioning, loading and engine behavior using documented inputs and clearly stated approximation boundaries.

## Performance and test guidance
The water and its planar-reflection pass were removed (dry coastal land instead) to save the mirrored second scene render. The existing adaptive pixel budget, bounded volume passes, cached fluid data, LODs, preparation behind the fade and optional diagnostics provide a starting point. Preserve geometry/physics correctness when tuning shaders. Prefer reducing volumetric work selectively, reusing stable lighting and avoiding unnecessary reflections before sacrificing rocket or plume readability. No current per-pass budget is a measured physical-device result.

Relevant commands: `npm run validate:clouds`, `validate:exhaust`, `validate:cinema`, `validate:failure`, `validate:falcon`, `validate:diagnostics`. Read the scripts before invoking hardware-specific checks. `AFTERBURN_FAILURE_PROFILE` selects a loading failure for the failure raster fixture. `AFTERBURN_FRAME_OUTPUT` saves 480 × 720 RGBA images for inspection. Bake scripts require Blender and Python dependencies beyond the ordinary runtime setup; existing banks are committed, so rebaking is not required to launch.

## Hosting and GitHub
The Site remains live independently of this migration. Its Site source remote is not a GitHub repository and contains no Codex GitHub authorization. GitHub publication requires the chosen destination account/repository. Keep the destination private unless Shelbee asks otherwise. Never copy source-access tokens into Git, handoff notes, workflow files or URLs.

In Codex web, connect the chosen GitHub repository and create/select an environment for it. Use `bash .codex/setup.sh` as the setup command. Start with: "Read AGENTS.md and CODEX_HANDOFF.md. Inspect the current simulator, run npm test, and report the highest-impact remaining realism and Pixel 10 performance issues before implementing the next focused fix."
