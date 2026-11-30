# Afterburn development instructions

## Product goal
Build a photoreal cinematic rocket-launch experience in Three.js and WebGPU, targeting sustained 30 FPS on a physical Pixel 10. Preserve the minimal Launch-first interface, randomized weather and launches, and optional Trigger failure control. Treat the supplied real-launch/failure references as visual targets; do not replace the simulation with a prerecorded launch video.

## Start here
Read CODEX_HANDOFF.md and README.md before changing code. Runtime files are served directly from dist/; there is no application bundler. Keep the vendored Three.js license and asset attribution. The existing .openai/hosting.json identifies the live Site; do not replace that identity or assume a GitHub push deploys it.

## Implementation map
- dist/flight.js, engine.js, staging.js: flight, propulsion, detached-stage poses.
- dist/fleet-data.js, vehicles.js, falcon9-asset.js: fleet definitions and model assets.
- dist/structural-failure.js, fracture-visual.js, failure-sim.js: reduced-order damage and actual source-mesh fracture.
- dist/failure-effects.js, failure-presentation.js, gpu/failure.wgsl: cached fluid fire/smoke, lighting and cinematic placement.
- dist/cloud-field.js, pad-smoke.js, webgpu-pipeline.js, gpu/: atmosphere, smoke and native WebGPU rendering.
- dist/pixel-budget.js, prewarm.js: adaptive quality and preparation behind the transition.
- dist/sim/: Earth-referenced engineering core (WGS84/ECEF/ECI geodesy, J2 gravity, 6-DOF rigid bodies, fixed-step clock, world, telemetry recorder). dist/flight.js is the compatibility facade over it; renderers must not import dist/sim directly.
- sources/ and scripts/: authoring assets, baking and shader tooling.

## Working rules
Fix observed behavior rather than adding cosmetic effects to hide it. Keep stage separation distinct from structural failure: do not detach every intact stage when a fault is triggered. Preserve intact pad hold-downs when the shell above them ruptures. Powered exhaust must remain off after failure even if an old emitter flag becomes nonzero. Keep cold proof-test collapse noncombustive.

Use pressure, temperature and load state to determine modeled failure, not a cinematic countdown. Current structural constants are illustrative; do not describe them as measured vehicle limits, validated FEA, live CFD or an engineering accident reconstruction. Failure fire and smoke come from a live reduced-order GPU fluid solver (gpu/fluid.wgsl), with the offline Mantaflow bank as fallback; neither is validated combustion. Event scenarios are modeled on public accounts of real events and run on the existing fleet; do not present them as reconstructions.

Avoid arbitrary quality reductions. Profile clouds, exhaust, failure volumes, reflection and postprocessing separately. Maintain readable flame detail, dense smoke, stable clouds, correct depth occlusion and plausible separation. Do not claim the 30 FPS target is achieved without physical Pixel 10 measurements.

## Validation
Run npm test for mechanics, geometry, loading, lifecycle and assets. Run npm run validate:webgpu for the Dawn null-backend pipeline check; it does not produce reference images. Raster validation requires a working Vulkan adapter and the webgpu dependency. Use validate:failure with AFTERBURN_FAILURE_PROFILE=pressurization, propellant-leak and cryo-collapse for relevant changes. Run validate:cinema, validate:clouds or validate:exhaust when those systems change. Record GPU/device limitations rather than silently treating unavailable image tests as passing.

Review actual rendered frames when changing visual behavior. Tests that check visible fire, lack of stray exhaust and occlusion do not establish photographic equivalence. Preserve passing regression checks; change expectations only when the intended behavior changes and add a causal regression for the replacement.
