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

### Unit 4: propulsion (`dist/sim/propulsion.js`)
- Each engine has its own `EngineState`. The API is `createEngineStates`, `commandEngines` and `stepEngines`, which returns the body-frame force, the moment about the CoM, and the draw from each tank.
- Engine modes run off → chill → ignition (TEA-TEB) → spinup → mainstage → shutdown. `failed` is latched.
- A start that misses the chamber-pressure threshold inside its start window becomes `failed` with reason `ignition`.
- Chamber pressure follows a first-order lag toward the throttle command, clamped to the engine's throttle range.
- Nozzle and thrust come from `engineState()` with the count-1 profile, through the inverse of its start ramp.
- Engines starve, with reason `starvation`, when a shared tank runs dry or ullage pressure drops too low. Draw is capped at the tank mass.
- The gimbal has 2 axes, each with a rate limit, a range limit, a lag and `stuck`. Thrust direction is Rx(yaw)·Rz(pitch)·+y, so a +pitch gimbal gives a −z moment.
- All timing and threshold constants are illustrative.
- Test: `tests/propulsion.test.mjs`, a closed loop of 9 engines plus a 550 t rigid body. The causal check is that a zero-rate gimbal gives zero pitch rate.
### Unit 3: tanks
`dist/sim/tanks.js` (`createTankStates`, `stepTanks`) gives each TankSpec its own reduced-order thermodynamics: the chilldown/fill/boil-off model ported from `load()` in flight.js (per tank: wall terms unscaled so each tank follows load()'s wall history, liquid heat and `nominalFillRate` scaled by capacity/435 t; after filling stops, coolant contact follows the wetted fraction, unlike load(); LOX fills only below the 108 K chilldown gate), an ideal-gas ullage of vapour plus helium pressurant (boil-off gas, helium regulator towards `nominalPressure` when `pressurize`, which can be a boolean or a per-tank map; an unpressurized tank with `ventOpen` breathes at ambient), an orifice leak that includes liquid head (`accel`), a relief valve above `ventPressure` (`ventMassFlow`; `reliefFailed` disables it), the leak goes through `leakArea` at `leakY` (`leakMassFlow`), engine draw clamped at zero (`starved`), `fillFraction`, `fillHeight` (liquid height above `bottomY`), `wallTemperature` and `overpressure` above `burstPressure`. Pressures are absolute Pa. All constants are illustrative, not measured vehicle data. Not yet wired into flight.js or structural-failure.js. Tests: `tests/tanks.test.mjs`.
### Unit 1: Falcon 9 vehicle model
`dist/sim/vehicle-f9.js` `createFalcon9({payloadMass})` returns the Falcon 9 part tree and specs (parts, 4 tanks, 9 M1D + MVac with `count:1` engine profiles, 16 joints incl. 4 pad hold-downs and the interstage pusher, booster/upper N2 RCS, 4 grid fins, 4 legs, gas budget) in the body frame (+y to the nose, origin at the booster gimbal plane, 70 m, 3.66 m, split at 45.5 m). `dist/sim/mass.js` `massProperties(parts, tankStates, specs)` gives mass, CoM and inertia about the CoM by parallel-axis sums; propellant is a solid cylinder up to its fill height, so CoM and inertia move as tanks drain. Values are illustrative public approximations (liftoff ~551 t), not measured data. Not yet wired into flight.js. Tests: `tests/f9-vehicle.test.mjs`.
### Unit: joints (`dist/sim/joints.js`)
Joints connect part groups (hold-down, interstage, fairing, payload adapter, leg, grid fin). `createJointStates(specs)` gives `JointState {id, state, load, damage, strengthScale}`. `releaseJoint` is the commanded path and only ever sets `released`; `evaluateJoints(states, specs, loads)` records loads, keeps peak utilization as `damage`, and sets `broken` only when a load exceeds `strength*strengthScale`. A joint with no load entry is untouched, so hold-down clamps keep their own strength when the shell above ruptures. `jointLoads(...)` estimates axial/shear/bending at the cut from the reaction needed to give the groups beyond it the stack's acceleration and rotation, minus external loads on that side. `splitBody(body, groupsA, groupsB, joint)` makes two `createBody` bodies with combined mass properties, conserving linear and angular momentum, then applies the optional pusher impulse (equal and opposite at the joint position). `clearance(bodyA, bodyB, axis)` measures the gap between the two joint faces and replaces `staging.js` `clearance` as the separation gate once wired. Strengths are illustrative. Not yet wired into flight.js/staging.js. Test: `tests/joints.test.mjs` (closed loop with causal no-pusher and raised-strength checks).
### Unit 20: analysis panel
`dist/analysis.js` `createAnalysis({root, clock, recorder, resimulate, meta})` is a hidden-by-default panel. It opens with `?analysis=1`, the `A` key or `attachLongPress(el)`. Controls: Space pauses and resumes the SimClock, `.` single-steps one tick, a ¼×–8× time-scale select, and a timeline scrubber that calls `resimulate(clampedTime, progress)` and shows its progress. Canvas-2D strip charts plot altitude, speed, q-bar, Mach, mass, throttle, pitch, attitude error and propellant for every recorder body, using Okabe-Ito colours plus dash patterns and a legend. Plots redraw only while the panel is open, at 5 Hz, into reused canvases and typed arrays. Export writes one CSV per body (`toCSV`) and a JSON file (`toJSON(meta)`). `clock` and `recorder` may be getters, so a re-simulation can swap them. It is not yet wired into app.js. Test: `tests/analysis.test.mjs`.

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
