# Afterburn — WebGPU launch cinema

A Three.js launch scene with one **Launch** button. Each launch selects a different vehicle and weather scenario. Loading, camera cuts, stage separation and replay run automatically.

## Pixel 10 target

Open the deployed HTTPS site directly in an up-to-date Chrome browser on the Pixel 10. The application requests a WebGPU adapter, then tries WebGPU compatibility mode if necessary. It reports unavailable adapters / lost devices instead of silently switching to WebGL. Browser / driver availability is determined at runtime; no browser flags or settings are changed.

The presentation target is **30 fps / 33.33 ms**. A deadline-based frame pacer retains its phase on 60, 90 and 120 Hz displays, skips catch-up renders after stalls, and pauses while the tab is hidden. Only one app frame may be outstanding on the GPU queue. The initial profile uses a **1440-pixel drawing-buffer long edge**, half-resolution volumetrics, 56 primary cloud intervals, up to 48 primary smoke intervals and 1024-pixel sun shadows. The quality governor measures CPU frame work through GPU queue completion, excluding deliberate frame-cap idle time. This is completion latency, not a GPU hardware timestamp or measured presentation time.

Sustained work above 28 ms reduces quality in bounded tiers, no faster than every 1.5 seconds. It reduces cloud resolution first, then the drawing-buffer cap, down to 960 pixels / 0.32 volume scale / 40 cloud intervals. Sustained work below 22 ms restores detail slowly (120 fast samples and at least five seconds between increases), up to 1440 pixels / 0.65 volume scale / 72 cloud intervals. Geometry and exhaust use the full drawing buffer; atmospheric upsampling remains depth-aware. These budgets are not measured Pixel 10 performance results.

Native WebGPU does the rendering throughout. Three.js 0.187.0 renders the opaque geometry; native WGSL passes render the exhaust, instanced particle billboards, volumetric clouds / smoke and a depth-aware final composite. A GPU compute pass caches optical depth and skylight visibility. Flight, thermal loading, moisture transport and fallback pad-smoke advection run on the CPU; the preferred pad steam plays back an offline fluid bake. The renderer uses baseline buffers and textures, without requesting optional features or relying on vertex storage buffers.

## Run and validate

Serve `dist/` over HTTP on localhost or deploy it over HTTPS. There is no build step, backend, API key or account integration in the app. All runtime dependencies are served locally.

- `npm test`: numerical, staging, asset, quality-budget and application-lifecycle checks. Lifecycle rendering is mocked.
- `npm run build:wgsl`: rebuild the checked-in `dist/gpu/*.json` shaders from their GLSL source descriptions using the bundled Three.js transpiler and the adaptations in `scripts/build-wgsl.mjs`.
- Optional: `npm install` then `npm run validate:webgpu` uses the Dawn `webgpu` development dependency. It validates actual Three.js WebGPU geometry, WGSL modules, pipelines, bind groups, 3D texture uploads, exhaust / particle draw commands, volume integration and final composition with Dawn's null backend. **The null backend does not produce an image or establish hardware performance.** The dependency is not downloaded or used by the browser.

## Rendering architecture

`webgpu-pipeline.js` owns the native passes and texture uploads. Geometry is rendered to a linear RGBA16F target with a sampled depth texture. Small particle billboards load that target. Exhaust writes a separate HDR emissive target with a radiance-weighted camera distance; cloud and pad-smoke integration writes linear scattering / transmittance to a smaller target. A full-size pass performs depth-aware upsampling, combines the scene and atmosphere, draws the sky, and tone maps the result. It preserves emissive scene contributions over sky pixels, then adds the exhaust with extinction evaluated only from the camera to the plume. Clouds beyond the plume do not dim it. The exhaust ray marcher clips to sampled opaque depth instead of using the bounding-box exit surface for fixed-function depth rejection.

The integration uses Three.js's pinned backend render-target texture interface; an explicit guard detects an incompatible change. Upgrading Three.js requires re-running the native validation. The vendor files and bundled transpiler retain their upstream MIT licenses. Historical GLSL strings / materials in `atmosphere.js`, `exhaust.js` and the particle source are shader descriptions and uniform carriers; those objects are hidden from the WebGPU scene and are not rendered as unsupported ShaderMaterials.

3D detail is a tileable 64³ RGBA fractal / cellular texture with mip levels and distance-aware sampling. The moisture field is 48 × 28 × 48 across a 16 × 4.5 × 16 km domain. The preferred pad plume uses twelve 160 × 60 × 160 Mantaflow / wavelet density snapshots, interpolated across 18 seconds in a 400 × 150 × 400 m domain. The CPU fallback is a 40 × 24 × 40 density / heat field in that same domain, advected at 6 Hz. Sunward extinction, anisotropic scattering, approximate multiple scattering, warm engine lighting and edge erosion supply volume detail. Remaining particles represent small vents, high-altitude condensation and the twilight trail.

## Vehicle fleet

| Vehicle | Geometry | Staging |
| --- | --- | --- |
| Falcon 9 | Authored Blender asset with textured stages, detailed engines and three LODs | Booster / vacuum upper stage |
| Falcon Heavy | Central core and two side cores | Side cores, central core, upper stage |
| Saturn V | Broad black-and-white stack and escape tower | Three serial stages |
| SLS Block 1 | Orange core, twin white boosters and crew stack | Side boosters, core, upper stage |
| Discovery | NASA-derived generic Shuttle geometry with Discovery label | Solid boosters, external tank, orbiter propulsion |
| Atlantis | Same generic NASA geometry with Atlantis label | Solid boosters, external tank, orbiter propulsion |

Launches currently fly **Falcon 9 only** while it receives the full-mission model. The other vehicles above, their definitions and their assets remain in the repository, pending upgrade; they are not picked at random, and `?vehicle=` with any other id falls back to Falcon 9.

The Shuttle source is **NASA / Michael D. Carbajal, Space Shuttle (A)**: https://science.nasa.gov/3d-resources/space-shuttle-a/ . The source GLB is retained under `sources/`; `scripts/prepare-shuttle.py` uses NumPy and DracoPy to decode, orient, scale and split it into local gzip-compressed binary meshes. Materials are authored here because the source had no embedded image textures. Discovery and Atlantis are not individually scanned replicas. Attribution is also in `dist/assets/CREDITS.txt`. Other vehicles are independently authored representations, not CAD or photogrammetry.

## Separation behavior

Detached parts begin at their actual rotated attachment poses, inherit velocity and receive equal-and-opposite spring impulses. Independent world-space positions / velocities replace the former decorative lateral drift. Side boosters leave outward; the Shuttle tank separates away from the orbiter. Parts rotate about modeled centers of mass. Retained-stage origins shift by their physical stack offset, and pitch slews continuously through stage changes. Thrust, model attitude and exhaust use the same pitch state. Upper-stage ignition requires both a minimum coast and at least four meters of projected clearance from the dropped stage.

This is a clearance gate along the modeled separation direction, not a mesh collision / contact solver. Centers of mass and impulses are approximate. Exact staging hardware, angular-momentum exchange, flexible bodies, orbital insertion, booster recovery, reentry and aborts are not simulated.

## Physics and fidelity

Falcon 9 (the only vehicle launches pick) flies the full-mission simulation in `dist/sim/mission-sim.js`. Every body is a 6-DOF rigid body in an Earth-centred inertial World with WGS84 geodesy, point-mass plus J2 gravity and Earth rotation, integrated with RK4 at 120 Hz. Thrust comes from nine Merlin stand-ins and one MVac stand-in. Each engine has its own start sequence, chamber-pressure lag, throttle and two-axis gimbal. Engines draw from four tanks with reduced-order thermodynamics, and mass, centre of mass and inertia are recomputed from the tank fill every step. The model includes ISA air, a seeded wind profile with a jet stream and gusts, and reduced-order aero forces and moments. Attitude control allocates torque to the gimbals, or to cold-gas RCS when no engine is running. Ascent guidance flies a pitch kick and gravity turn on stage 1 and simplified PEG on stage 2, with a seeded LEO target. The countdown commands ignition of the pre-chilled engines 3 s before T-0 and releases the hold-downs only when all nine engines are healthy. The mission sequencer runs max-Q, MECO, interstage release, SES-1, fairing separation, SECO and payload separation. After separation the booster, upper stage, fairing halves and payload are all integrated together. For now the booster flies ballistic with an RCS attitude hold; powered recovery comes later. `dist/flight.js` maps this state onto the legacy pad-local fields: height is geodetic altitude, horizontal position is in the pad tangent frame, and attitude is relative to the local vertical. Loading still uses the oxygen-like lumped thermal balance with accelerated loading time. The other fleet entries keep the earlier planar RK4 model with ideal-gas nozzle thrust and their own illustrative masses and nozzle profiles.

Every constant in the mission simulation is illustrative: masses, engine performance (the sim's rounded public-approximation Merlin/MVac table; the visual nozzle model's MVac stand-in is about 317 s), aero coefficients, gains, thresholds and the 10 t mission payload. None of it is measured vehicle data, validated flight software, FEA or CFD.

These are cinematic family-specific approximations, not validated performance models of the named vehicles. The simulation does not resolve real propulsion chemistry, individual fuel feed systems, nozzle separation, solid-grain internal ballistics, full cloud microphysics or a pressure-projected fluid solver. Far-field local-planar trajectories and the atmosphere extension above 86 km are not suitable for orbital prediction. Photorealism is not established by numerical or shader validation.

## Compatibility and validation limits

The Pixel 10 / PowerVR driver path has documented WebGPU compatibility issues; a working adapter cannot be inferred from the phone name alone. Chromium's driver notes are recorded at https://issuetracker.google.com/issues/520126488 . The app uses capability checks and device-loss / validation-error messages. It has not been benchmarked or visually reviewed on a physical Pixel 10.

The numerical / lifecycle suite passes 103 tests. Native command / shader validation uses Dawn's null backend; the additional exhaust visibility regression described below uses actual Vulkan raster output. Browser visuals, sustained frame rate, heat and battery behavior remain unverified. Earlier Mesa OpenGL ES software previews applied to the previous renderer and are not validation of this WebGPU revision.

## References

- Three.js WebGPU renderer and custom-material constraints: https://threejs.org/manual/pages/webgpurenderer
- Chrome WebGPU compatibility mode: https://developer.chrome.com/blog/new-in-webgpu-146
- NASA atmosphere: https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/earth-atmosphere-equation-metric/
- NASA nozzle / thrust relations: https://www.grc.nasa.gov/www/BGH/rktthsum.html
- NIST oxygen phase data: https://webbook.nist.gov/cgi/cbook.cgi?ID=C7782447&Mask=267&Units=SI
- Vehicle configuration references: https://new.spacex.com/vehicles/falcon-heavy and https://www.nasa.gov/reference/sls-space-launch-system-core-stage/

## Exhaust visibility regression

The WebGPU migration had two composition errors: sky replacement discarded emissive color at pixels without opaque depth, and full-path cloud extinction could hide a nearer exhaust plume. Both are corrected. Exhaust now has a separate HDR layer and a radiance-weighted depth estimate. A short foreground-medium integration supplies its attenuation. The hot core and shock structure have higher HDR radiance, and an offscreen geometry warmup avoids a first-visible-frame lighting flash.

`npm run validate:pixels` exercises actual WebGPU raster output for emissive preservation, an opaque distant-cloud layer, and nearby smoke extinction. `npm run validate:exhaust` renders a Falcon ascent with the real vehicle meshes and native passes, compares engine-off / engine-on pixels, and places opaque geometry in front of the plume to check occlusion. These tests need a rendering WebGPU backend such as Vulkan / Mesa lavapipe. They reject the null backend as evidence of visible output. `AFTERBURN_WEBGPU_BACKEND` selects the native test backend; optional `AFTERBURN_FRAME_OUTPUT` saves raw RGBA diagnostic frames (320 × 480, byte order corrected for BGRA swapchains).

This fix was checked using Mesa lavapipe through Dawn's Vulkan backend, producing actual raster images with no validation errors. The diagnostic Falcon frame contained 627 significantly brighter engine-on pixels, including 365 bright core pixels. These measurements establish exhaust visibility in that test scene, not photorealism, image quality on every camera / weather combination, or performance on a physical Pixel 10. The overall scene is still an approximate cinematic simulation and has not been demonstrated to match real launch footage.

### Cloud banding correction

The old fixed midpoint march placed adjacent pixels on the same sparse depth slices. The launchpad view exposed those slices as horizontal cloud ridges. The volume pass now estimates interval extinction with three-point Gaussian quadrature and refines occupied cloud intervals to 24–100 m steps before evaluating lighting. Empty intervals grow back toward the primary spacing. The march is bounded to three times the primary interval budget and at most 160 iterations, with early transmittance termination; this increases worst-case work compared with the old fixed march. Sampling stays deterministic without animated dither. Far clouds fade between 24 and 60 km rather than ending at a fully opaque range boundary. Foreground exhaust attenuation uses the same distance fade.

`npm run validate:clouds` renders a portrait launchpad view on a real raster backend at 32, 56 and 128 primary intervals. It checks high-frequency scanline error against the reference to catch coherent cloud stripes. The previous shader fails this regression. Optional `AFTERBURN_FRAME_OUTPUT` exports the three diagnostic RGBA frames. This is a numerical rendering regression, not a photorealism or physical Pixel 10 benchmark.

### Launch preparation and frame stability

Before the initial scene and each launch are revealed, preparation waits for the selected vehicle meshes and baked 3D noise, compiles Three.js materials, and actually renders the native exhaust, smoke, particle and final-composite paths behind the opaque transition. All engine groups are exercised, including upper stages and side boosters. Preparation uses temporary smoke / particle inputs, restores them, then renders the real idle scene. It does not advance flight time, consume propellant or inject smoke into the live simulation. Its completion latency is excluded from adaptive quality decisions. This prewarming reduces first-use work; it does not by itself create photoreal assets or eliminate every driver stall.

Cloud and pad-smoke advection now process four and eight depth slices per displayed frame respectively, publishing a texture only after a complete solve. The transport equations remain unchanged. This spreads CPU work across frames instead of solving the whole volume in one update, at the cost of one in-progress solve's display latency. Idle pad shadows are reused; moving flight geometry still requests shadow updates.

The launch mount now has an open center and channel walls. The former solid central box enclosed the engine nozzles and could correctly depth-occlude their entire ignition flame. Exhaust still respects opaque geometry; it is not drawn over the pad.

`AFTERBURN_PAD_FRAME=1 npm run validate:exhaust` renders the ignition camera at 2.5 seconds, with smoke present, and checks visible exhaust against engine-off pixels. A solid-mount comparison reproduces the original obstruction. Both ignition and ascent checks exercise the real prewarm path and verify that it leaves flight state, smoke and particles intact. The pacing tests cover 45 / 60 / 90 / 120 / 144 Hz callback schedules, stalls, hidden tabs, GPU backpressure, quality hysteresis and atomic volume publication. These checks establish behavior, not sustained performance on a physical Pixel 10 or footage-level photorealism.

## Recovered cinematic renderer update

The restored renderer now consumes the saved Blender 4.3.2 fluid bank. `steam-bank.js` fetches a 194,411-byte gzip payload, validates the metadata and expanded byte count, and handles both gzip bytes and responses already decompressed by the server. The R8 texture packs twelve frames into a 2 × 3 × 2 atlas. Each tile is sampled within its interior and adjacent states are interpolated. Smaller adapters downsample the atlas to their 3D texture limit. Loading failures retain the live CPU fallback. Prewarming waits for this bank, exercises an intermediate state, and restores idle opacity without rewriting the bank.

This is **offline CFD density playback with runtime shading**, not a new CFD solve for each launch. Wind shifts it, ambient temperature scales visibility, and it fades after the bake; those are artistic closures. They do not reproduce a newly solved weather-dependent steam flow. The original authoring scene and reconstruction script remain in `sources/` and `scripts/`.

`gpu/density-light.wgsl` caches sun optical depth, engine-light optical depth and five-direction skylight visibility. All baked states are lit once for each weather / wind configuration. Cloud lighting updates only when its atomic moisture texture or the sun changes. The main marcher adds small-scale density erosion and local light response. HDR exhaust has a longer, hotter white core, an entrainment layer and fuel-family color. The NASA mesh's engine exit locations now set its exhaust anchors; Saturn's five engines use four outer nozzles and a center nozzle. These rendering adjustments do not alter thrust or fuel consumption.

The emissive layer feeds a four-level HDR bloom pyramid. Its radiance-weighted distance accompanies the glow, preserving foreground smoke attenuation. A separate final edge-antialias pass operates after tone mapping. The quality governor also considers the 90th percentile of its last twenty work samples, so regularly alternating expensive frames cannot hide behind an inexpensive average.

The shared `scene-world.js` creates a finer coastal terrain patch on dry land, a low-detail far-ground plane that fills the horizon under the fog, instanced gantry beams, procedural material detail, environment lighting and night practical lights. The former lagoon, ocean and `planar-reflection.js` mirrored-scene pass were removed: the reflection re-rendered geometry, exhaust, failure, clouds/steam and composition a second time every second to fourth frame, and every frame while the camera tracked the rocket at low altitude.

`npm run validate:cinema` renders the complete shared world using real Vulkan raster output and the deployed compressed density bank. `AFTERBURN_VEHICLE=shuttle-discovery` selects the actual NASA asset and requires successful mesh loading. The test checks a bright visible plume, and zero GPU errors. Optional `AFTERBURN_TIME` changes the ascent time and `AFTERBURN_FRAME_OUTPUT` writes a 480 × 720 RGBA frame. These captures still look like rendered graphics, particularly in the clouds, materials and environment detail. They do not meet the supplied photographic-reference bar or establish sustained 30 fps on Pixel 10.

## Falcon 9 asset pipeline

The Falcon 9 now uses an independently authored, parameter-driven Blender model in place of the runtime cylinder/cone placeholder. The assembled nominal height is 70 m, core diameter 3.7 m and fairing diameter 5.2 m. Public configuration references: SpaceX, [Falcon Payload User’s Guide](https://www.spacex.com/assets/media/falcon-users-guide-2025-05-09.pdf), and NASA, [Commercial Crew press kit](https://www.nasa.gov/commercial-crew-program-press-kit/). No SpaceX mesh, logo artwork or photographic surface scan is redistributed. Markings are independently typeset approximations. Small fittings, nozzle contours and the 45.5 m stage interface are illustrative modeling choices, not certified vehicle dimensions.

The asset includes nine non-overlapping engine bells with cavities, cooling bands and feed hardware; an octaweb representation; tapered stowed landing legs; perforated stowed grid fins; service raceways and hatches; a hollow interstage, tank dome and separation lip; and a larger vacuum bell with a support skirt and plumbing. The fairing uses a curved profile rather than a cone. There is no fairing-jettison animation or booster-recovery simulation in this revision.

`scripts/bake-falcon-textures.py` authors deterministic 512 × 2048 albedo, tangent-normal and packed occlusion/roughness/metallic maps using NumPy, SciPy and Pillow. The paint includes seams, fasteners, markings, subtle roughness variation and an illustrative reused-booster soot pattern. These are authored textures, not photographic scans. Runtime node shading adds a temperature-controlled frost layer over the lower-stage oxidizer tank area; soot is baked, not newly simulated thermal deposition.

Run the texture script first, then Blender 4.3.2 with `--background --python scripts/build-falcon9.py`. The editable master is `sources/falcon9-master.blend`; the assembled, textured near-detail interchange asset is `sources/falcon9-review.glb`. The script exports exactly the same runtime geometry in material-batched float/index buffers plus `dist/assets/falcon9/model.json`. The pinned runtime uses this narrow binary format, not a general-purpose glTF loader. A future standard GLB/Meshopt/KTX2 loader migration remains separate work.

The three authored levels contain 66,312 / 11,100 / 3,872 triangles, using 10 / 10 / 9 material batches across both stages. Each stage selects its own level from its projected size with hysteresis, including after detachment. Preparation renders all levels before revealing the scene. Shared geometry and textures survive vehicle replacement; each vehicle’s frost material is disposed independently. The model and maps are stored as gzip. Their total transfer size is approximately 1.7 MiB and the runtime textures occupy about 16 MiB including mip levels. Falcon, Shuttle, fire and steam assets use native browser decompression where available and fall back to the bundled fflate decoder. No Meshopt or KTX2 compression is claimed.

The first launch in each page session selects Falcon 9 so this update is visible immediately. Later launches retain varied vehicles and weather. Falcon 9 loading uses a closer assembled-vehicle view; ignition cuts to the established wider pad shot. Its visual stage boundary and vacuum-nozzle anchor are shared with the staging configuration. The flight model remains illustrative and is not retuned to real Falcon 9 performance by these visual changes.

`npm test` now includes asset dimensions, finite unit normals, index validity, matching compressed texture payloads, LOD selection, frost response, shared-resource lifetime and detached-stage hardware. `npm run validate:falcon` renders actual Vulkan views of the assembled vehicle, nine-engine base, paint and vacuum stage with zero GPU errors required. `validate:cinema` requires the detailed Falcon asset to load and checks plume visibility in the complete scene. These tests establish asset integrity and rendering behavior; neither photographic-reference parity nor physical Pixel 10 frame rate is established.

## Triggered catastrophic failures

A secondary **Trigger failure** button appears only during an active launch after loading. It is hidden while idle, during loading, after a trigger and at mission end. Triggering is idempotent and does not require a confirmation dialog. The live status announces a pad fire, ascent engine breakup or staging fault according to the current flight phase. After the effect and transition finish, the ordinary Launch button returns with a fresh scenario.

`failure-sim.js` interrupts normal propulsion immediately and delegates damage to `structural-failure.js`. Internal pressure drives hoop stress, fire raises wall temperature and reduces strength, and loss of pressure removes the reduced shell's axial support. Damage accumulates only when the modeled utilization exceeds one. Local shell panels open first; the upper load path fails when the surviving shell can no longer carry its assigned axial load. There is no countdown-based detachment. Existing separated bodies continue moving; a staging contact is detected from the projected stage-end gap before collision damage is applied.

`fracture-visual.js` clips the vehicle's actual source triangles into a lower stub, an upper section, and twelve circumferential casing regions. Axial cuts interpolate the original geometry attributes. Released casing regions move as their own bodies; lower surviving structure stays visible and attached to intact pad hold-downs. Upper stages remain connected to the severed upper shell rather than separating into intact independent stages. Cryogenic collapse instead deforms a local band with a buckling morph and lowers the connected upper stack. Fracture geometry and shader variants are prepared behind the launch transition.

This is a **reduced-order structural failure model with illustrative parameters**, not validated vehicle strength data, finite-element analysis, fracture mechanics, resolved mesh contact, or a live combustion solver. Wall thickness, strength, fault ramps and shell capacity are scenario approximations. Radial fragment speeds use a bounded pressure-work estimate; the upper assembly has a small authored vent reaction. Gravity, approximate drag and simple ground contact drive the aftermath. Escaped propellant is removed from the stage, component and total vehicle masses without counting aggregate assembly bodies twice. Supplementary instanced debris remains cosmetic.

`scripts/bake-failure-fluid.py` runs a Blender 4.3.2 Mantaflow gas **combustion fluid simulation** with fuel transport, pressure projection, buoyancy, vorticity and wavelet turbulence. Four asymmetric finite fuel inflows stop within the first 32 solver frames. The 80³ base solve runs 96 frames at 24 Hz; a 160³ wavelet pass supplies smoke/flame detail. `scripts/bake-failure.py` exports twelve 80³ snapshots into a 160 × 240 × 160 RGBA8 atlas (23.44 MiB GPU storage, 3.43 MiB gzip transfer). Channels contain simulated smoke/flame extinction, flame, positive heat divided by 3, and fuel divided by 1.8. Heat is the solver’s nondimensional field, not calibrated exhaust or flame temperature in kelvin. The JSON records solver settings, sampled frames, field statistics and the uncompressed SHA-256. The authoring scene is `sources/failure-fluid.blend`.

This is **offline fluid simulation with real-time WebGPU volume playback**, not a live browser fluid solver, calibrated propellant chemistry, compressible detonation simulation or a reconstruction of a particular accident. Four simulated seconds are played over nine cinematic seconds. Runtime interpolation, seeded orientation, event scale and drift vary the presentation. Upper-stage rupture also instantiates the solved flow along a ballistic spill trajectory and starts a ground instance after impact. Those placements are cinematic event logic; their internal fire/smoke fields come from the fluid solve. The former Gaussian-lobe fire and procedural heat patches are removed. If the simulation asset fails to load, preparation shows a retry error instead of silently launching with invisible fire.

`gpu/failure.wgsl` uses forty primary intervals through the bounded effect, with occupied-interval refinement bounded to 128 iterations across failure profiles, with two density taps for approximate sun extinction and separate simulated flame and heat channels. A separate smoke/transmittance target and the existing distance-aware HDR emissive layer feed atmosphere composition and bloom. Opaque depth clips the effect. Inactive frames clear the effect target without marching. Preparation loads the atlas and draws the effect and fragment material behind the transition.

The camera follows the event and pulls back as needed. A short initial lighting flash falls off into orange fire and then smoke; a temporary point light illuminates nearby geometry. Sound is synthesized through Web Audio and scheduled after the precursor plus distance divided by an ambient-temperature-adjusted sound speed. Reset cancels any pending blast sound. Hidden-tab pausing and GPU queue backpressure apply to the failure sequence too.

Validation includes trigger gating, repeated-click idempotence, phase selection, permanent thrust shutdown, finite debris states across the fleet, balanced kicks, evolving fluid atlas frames with fuel/flame decay, and application failure/replay lifecycle. `npm run validate:failure` uses actual Vulkan raster output with the complete world, compares pre-failure and explosion pixels, checks that a foreground wall blocks emission, and captures the later smoke state. The existing 30 fps quality governor remains active; this update has not been benchmarked on a physical Pixel 10 and does not establish photographic realism.

### Pad rupture revision

Pad failures now use a separate catastrophic profile: the short engine-fire precursor has a 24 m volume bound, followed by an immediate 130 m bound with an advanced initial density state. This is a visual effect bound, not a physically calculated blast radius. The main fireball remains anchored near the pad instead of following an airborne plume. A turbulent, radially expanding ground skirt adds fire and smoke across the apron. The pad profile uses a stronger temporary light and 192 instanced fragments; intact stage meshes are hidden once engulfed, while airborne failures retain their stage bodies and 96 fragments. Shader sampling and fragment counts stay bounded. `AFTERBURN_TIME=1 npm run validate:failure` specifically checks that the early pad rupture produces a large visible fireball and remains occluded by foreground geometry. The effect is cinematic and does not model real blast loads or structural damage to the pad.

### Propulsion cutoff and causal pad-failure sequence

The previous baked launch-steam playback advanced with mission time even after thrust stopped. It now freezes at failure onset, discards any pending CPU injection job, and fades its existing density with a 2.2 s exponential timescale. This leaves residual smoke without continuing the powered launch animation. Reset clears the shutdown state before the next mission.

A fleet-level propulsion-failure latch immediately zeros every engine plume and hides its mesh. The native renderer independently skips all powered-engine draw commands whenever that latch is set, and overrides engine illumination to zero. The app also clears the hot trail pool, prevents further normal exhaust emission, shuts off the engine point light and fades the engine audio. Explosion fire uses its own volume/emission pass and remains visible independently of powered exhaust.

The generic pad scenario now has an explicit engine-system-fire cause, immediate loss of thrust, a brief fire/damage phase and tank rupture. A vehicle already lifting off may fall back and rupture on ground contact; a vehicle still on its mount reaches rupture after the short fire progression. Sound is scheduled at the actual rupture transition plus propagation delay. This is a cinematic causal state machine, not a validated fault-tree or structural/thermochemical model of Falcon 9. A historical behavior reference is NASA's [Orb-3 investigation executive summary](https://www.nasa.gov/wp-content/uploads/2015/01/orb3_irt_execsumm_0.pdf), which describes an Antares engine-system explosion, loss of thrust and fallback near the launchpad; it is not evidence of the same defect in other vehicles.

The actual-raster failure regression disables only the explosion volume and deliberately sets stale engine powers back to one after rupture. The powered HDR layer must still contain **zero emitting pixels**. Separate checks retain the visible explosion, verify foreground occlusion, and exercise normal launch exhaust. The tests also cover residual-steam freeze/fade and the engine-fire → tank-rupture state progression.

## Distinct prelaunch failure families

The failure button is now available during the chilled portion of loading as well as flight. Warm initial loading is gated until tank temperature falls below 180 K. Before meaningful reactive propellant fill, the scenario is treated as an inert-cryogen proof-test collapse. Once fill exceeds 5%, eligible loading faults are upper-stage pressurization failure and a propellant leak/ground fire. The family is chosen from the scenario seed; the UI retains one failure button. These thresholds select cinematic scenes and are not real launch safety limits or fault probabilities.

- **Upper-stage pressurization:** rupture begins near the upper-stage tank rather than the engine bay. Upper hardware is lost first, followed by lower-vehicle destruction and falling debris. Engines have never ignited.
- **Propellant leak:** a low ground fire precedes the larger pad rupture. It is a generic leaking-propellant scenario, without a simulated quick-disconnect mechanism or a mandatory static-fire cycle.
- **Inert proof-test collapse:** the lower shell shortens/widens, the upper stack drops, then the compressed stack remains supported through a cold vapor release. The temperature/emissive channel, flash light and hot fragment emission are disabled. It produces no orange fireball and no powered exhaust. Buckling is an authored deformation, not a finite-element pressure-vessel calculation.

The supplied historical examples inform the differences between categories, but these are not exact reconstructions. Starship and Crew Dragon ground-test hardware are not added to the fleet by this update. Nitrogen-vessel mechanical rupture and subsequent ignition of mixed reactive propellants are separate processes; inert proofing failure is not automatically a fuel explosion.

Verified reference distinctions:

- SpaceX's [AMOS-6 anomaly update](https://www.spacex.com/updates?s=04) describes oxygen trapped between the COPV liner and overwrap as a **likely** mechanism and solid oxygen as an exacerbating condition; the finding should not be reduced to a uniquely established solid-oxygen ignition cause.
- NASA's [Crew Dragon discussion with SpaceX](https://www.nasa.gov/podcasts/houston-we-have-a-podcast/the-spacex-crew-dragon/) explains oxidizer entering a helium-system line and being driven into a valve during pressurization.
- SpaceX's [Ship 36 investigation update](https://www.spacex.com/updates/starship-mars-2025) identifies damaged nitrogen COPV hardware as the most probable cause, followed by structural failure, propellant mixing and ignition. These details are not asserted as defects in the simulator's other named vehicles.

`AFTERBURN_FAILURE_PROFILE=pressurization`, `propellant-leak`, or `cryo-collapse` selects a loading case for `npm run validate:failure`. The native test must find zero HDR fire pixels in the inert case, must retain visible fire in combustible cases, and still checks stale powered-exhaust suppression and foreground occlusion. Numerical tests cover prelaunch eligibility, unignited engines, distinct origins and noncombustive state transitions. Pixel 10 performance and photographic fidelity remain unverified.

## Upper-stage rupture visual reference revision

The supplied launchpad-failure frames now guide the pressurization profile's sequence: a localized upper burst, a falling recognizable fairing/payload section, a ragged downward spill of burning material, and a later ground fire under a darker smoke column. The camera holds a longer-lens view of the pad so the falling body and ground remain in frame.

For the authored Falcon 9, the fairing section is extracted from a copy of the actual upper-stage mesh. It receives a separate mass-balanced body state; its mass is removed from the remaining upper-stage piece. It inherits the vehicle's velocity without a large artificial vertical ejection kick, falls under gravity and rotates independently. Shared asset geometry remains unchanged, and the extra geometry is prepared before revealing the launch. Other vehicle families retain their existing debris behavior; this does not claim an exact reconstruction of the reference accident.

The same density atlas is sampled as a smaller upper cloud and a delayed ground cloud, with an irregular descending combustion field between them. The descent/secondary timing is an artistic gravity-based closure, not solved liquid breakup or combustion. Pressure-failure smoke has darker shading and reduced bloom, and the later temporary light moves to the apron. This profile uses 128 small instanced fragments. Powered engine emission stays disabled throughout. Shader steps, texture sizes and fragment counts remain bounded; sustained Pixel 10 performance remains unverified.

The native pressurization test captures the initial burst, falling section, later ground fire and smoke, and checks emission occlusion and stale engine-power suppression. Unit coverage includes payload mass accounting, downward motion, fairing geometry bounds and unchanged source geometry. These checks establish behavior, not photographic equivalence to the supplied footage.

### Increased flame coverage and duration

Combustible failure profiles now retain a density-dependent fuel-heat term as their smoke volume expands. This is an artistic combustion closure: it adds flame emission over a larger part of the actual volume, rather than raising bloom or exposure. The lower heat threshold, broader falling spill and wider ground-fire volume keep visible orange flame around bright cores. Upper-stage spill flames persist through the ground-fire phase; the secondary ground source retains heat for several seconds after arrival before cooling into smoke. Inert proof-test scenarios still force the heat channel to zero. The native failure test reports actual HDR-emitting pixels separately from the final image and requires the secondary ground fire to remain emissive at its captured mid-event phase. This revision is not a fuel chemistry solver or a measured real-world burn duration.


To reproduce the failure asset (use the official Blender 4.3.2 binary):

```sh
OMP_NUM_THREADS=6 blender -b -t 6 --python scripts/bake-failure-fluid.py -- /absolute/fire-cache
python scripts/bake-failure.py /absolute/fire-cache
cp /absolute/fire-cache/failure-fluid.blend sources/failure-fluid.blend
```

The exported 3D texture fits WebGPU’s baseline 256-texel 3D dimension limit. It is preloaded and its actual rendering pipeline warmed behind the launch transition. The mobile frame budget still targets 30 FPS; software Vulkan checks validate rendering and do not establish Pixel 10 performance.


### Failure supports

A grounded vehicle (`height < 0.001 m` with no upward velocity) records intact pad attachments at the trigger. The precursor cannot add tilt, horizontal drift or downward velocity. Upper pressurization ruptures local casing regions; loss of their load capacity releases the connected upper shell and payload while lower structure remains supported. Base-shell rupture releases the upper load path above the hold-downs and emits `failure-supports-lost` with cause `ruptured-shell-load-path`. It does not destroy the mounts automatically. Cold proof-test buckling retains pad and compressed-stack supports, deforms the local shell, and emits cold vapor without fire or decorative explosive debris.

The current local-shell model supersedes the earlier authored whole-stage release path described in this development history. Pad mounts remain intact when the shell above them loses its load path. Tests cover pressure/heating causality, healthy structure remaining intact beyond the former timer, source-triangle area and attribute preservation, component/fuel mass balance, anchored lower structure, linked upper assemblies, cold buckling and permanent powered-emitter shutdown.

### Roadmap implementation: measurement and rendering correctness

Falcon 9 renders every simulated body (stack/upper stage, booster, both fairing halves, payload) from the mission simulation's FlightView, with a floating render origin that re-centres on the followed body beyond 5 km from the pad (the static world and plates are unchanged near the pad). `?analysis=1`, the `A` key or a long-press on the HUD opens the analysis panel (pause, single step, time scale, plots, export, and a seek that re-simulates from the same seed).

Opt-in performance/replay mode is available with `?diagnostics=1&seed=42&vehicle=falcon9&weather=1`. Without these parameters, the normal Launch-first interface and randomized launches remain. `seed` is an unsigned 32-bit integer; `vehicle` uses a fleet ID (any ID other than `falcon9` currently falls back to Falcon 9) and `weather` a preset index. `fault` (lowercase id), `mission` (`leo`/`gto`), `recovery` (`rtls`/`asds`/`expend`) and `analysis=1` are parsed and validated for the full-mission simulation; invalid values are ignored. Fixed controls reproduce initial weather/vehicle/flight inputs; failure trigger time and frame-dependent particle placement are not a full deterministic replay of every rendered pixel.

The diagnostic panel saves a local JSON report. No telemetry is transmitted. The bounded rolling window contains 7,200 presented frames (a complete launch at 30 fps); the last completed launch is preserved with p90 cadence and quality-level changes, phase/stage/time and quality context, CPU update/encoding costs, queue-completion latency, cadence percentiles, queried device features/limits, and optional GPU timestamps. GPU query readback uses a three-slot ring and never waits in the frame loop; unavailable timestamp support is reported explicitly. `frame` GPU measurements bracket the queue interval including geometry and potential queue gaps, not pure GPU active time. Native pass timings isolate exhaust, failure, light updates, clouds/steam, particles, bloom, composition and antialiasing. Cadence uses rAF/submission boundaries, not display scanout.

The allocation ledger covers tracked native textures and profiling buffers. It deliberately excludes Three.js-owned geometry/material/shadow allocations and driver overhead, and is not a complete device-memory measurement or an established 256 MiB compliance result. Reports reset their frame window on scenario changes and exclude hidden-tab/warm-up gaps from cadence; pending samples retain unique frame IDs so they cannot contaminate a replacement scenario.

Cloud quadrature now reserves enough distance for remaining loop iterations: fine near-cloud steps cannot silently exhaust the budget and omit the rest of a long ray. The regression's dilute homogeneous cloud returned transmittance approximately 0.357 with the previous shader and approximately 0.0078 after the fix. This demonstrates a traversal defect; it does not prove every cloud artifact or the user's earlier screenshot has the same cause. Existing low-step coherent-stripe metrics still pass.

Foreground attenuation now intersects cloud and steam domains separately instead of scattering 24 samples over the entire distance to an engine. A distant emitter no longer skips shallow steam next to the camera. The new distant-emitter occlusion regression fails with the previous shader and passes with the corrected shader. Steam atlas half-texel clamping follows actual adapter-fitted density/light texture dimensions. Native 3D texture caching invalidates on changes to width, height, depth, format or mipmapping.

The first adaptive downgrade preserves 1440-pixel geometry while trimming volume resolution and steps. Subsequent downgrades reduce volumes before the main long-edge cap, with a 1080-pixel floor. Quality restoration requires ten seconds of sustained headroom. Adaptation still uses conservatively labelled queue-completion latency; optional timestamp capture is diagnostic-only and no Pixel 10 performance result is inferred from software Vulkan.

Validation commands include `npm test`, `npm run validate:webgpu`, `validate:clouds`, `validate:pixels`, `validate:exhaust`, `validate:failure`, and `validate:diagnostics`. Set `AFTERBURN_DIAGNOSTICS=1` for `validate:cinema` to exercise timestamp instrumentation with the actual geometry/volume pipeline. Reference shader overrides `AFTERBURN_VOLUME_JSON` and `AFTERBURN_FINAL_WGSL` support reproducing the new regressions against prior shader versions.

Remaining roadmap work includes cloud temporal reconstruction and broader weather/camera reference coverage, richer smoke transport/interpolation, improved stage inertia/contact torques, separate-propellant thermal/ullage accounting, calibrated thermal reference cases, and a sustained Pixel 10 session. This milestone does not claim photoreal completion or measured 30 FPS. The preview browser in this environment exposed no WebGPU adapter, so browser visual/diagnostic-panel verification could not be completed; native WebGPU raster and timestamp tests provide the available graphics verification.


### Fireball appearance revision

The existing Mantaflow caches are resampled at source frames 3, 6, 10, 14, 19, 25, 32, 40, 52, 66, 81 and 96. Seven snapshots cover the reaction phase, with later frames retained for smoke. `failure.wgsl` maps the uniform cinematic clock to these nonuniform source-frame knots so the change does not arbitrarily speed up or slow down the event. Storage remains 23.44 MiB GPU payload; compressed transfer is about 3.43 MiB. This is a new export from the existing fluid solve, not a newly validated combustion model.

Fire emission now uses its own hot-gas opacity, while a density/flame-based soot proxy absorbs and shadows it. The proxy, emission response and temperature-to-color mapping are visual closures, not measured soot concentration or calibrated kelvin. Denser smoke occludes the interior; lower-density reaction fronts remain luminous. Two directional density samples supply local shadow/relief variation. Occupied intervals refine across both pad and upper-stage effects, with a remaining-distance reserve so iteration limits do not cut off the back of the effect. Stable screen-space stratification offsets the ray samples without animated sampling noise.

The initial emission flash decays on a 40 ms time constant instead of holding elevated output for half a second. Point lighting is less intense, broad failure bloom is reduced for all active failure profiles, and fewer casing fragments glow for a shorter time. After its brief initial rupture expansion, the upper-stage effect holds a fixed domain scale so the later baked fluid expansion is not doubled. The original 25% near-white cap has been replaced by the reference-aware core/rim criteria below, retaining visible-fire, cold-release, stale-exhaust and foreground-occlusion gates. This is a clipping regression, not a metric that proves photographic realism.


### Reference-driven rupture sequence

The supplied footage distinguishes a localized upper-stage white-hot rupture, falling burning propellant, and a broad ground fire. `failure-presentation.js` computes a fixed world release height (including the 5 m launch-platform offset), ballistic spill-front height, and ground arrival time using gravity. The GPU receives that fixed height independently of the rising smoke origin. Ground emission and point lighting start at calculated arrival instead of a fixed 3.3 s delay. A continuous stretched instance of the fluid bake spans the descending fuel trail; a separately rotated 280 × 200 × 280 m ground instance follows impact. This is cinematic placement of solved fluid fields, not a newly coupled fuel-release CFD solve.

The expanded ground instance normalizes extinction by 96/280 relative to the source presentation scale; simply stretching the old optical density hid the entire reaction region. Overlapping instances add extinction and flame with flame-weighted heat, rather than selecting whichever sample has the greatest density and discarding the other fire. Ray intersections use conservative world boxes, including the rotated ground footprint and ground-plane clipping, instead of clipping the larger secondary fire to the original rupture sphere.

The core emission and heat-to-color response now permit locally clipped white/yellow regions, with an orange reaction rim and dark smoke retained around them. The reference regression requires at least 1% near-white coverage in the sampled upper rupture and ground-fire emission masks, no more than 75%, and at least 15% colored-rim coverage. These thresholds describe two fixed camera/lighting fixtures; they are not universal exposure rules or a claim of photographic equivalence. The earlier 25% universal clipping cap was too restrictive for the supplied references.

The cinematic pressure-failure camera gradually reframes from the upper rupture toward the ground-fire phase. The current structural renderer owns the actual clipped upper shell and attached payload; it suppresses the older separate fairing visual. A small vent reaction and gentle rotation apply to the released upper assembly, followed by gravity. Supported lower stages retain their constraints and permanent powered-emitter shutdown. Event point lights remain limited relative to scene illumination.


### Local structural failure validation

The current failure system removes whole-stage mesh hiding and stage-group detachment from the failure renderer. Exact axial clipping preserves surface area and UVs; local casing regions leave visible openings. Pressure ruptures and thermally weakened shells eject those regions before the upper structure is released. Cold proof-test collapse uses a local deforming band with zero combustion emission.

Run `npm test` for mechanics and geometry checks, `npm run validate:webgpu` for pipeline validation, and `AFTERBURN_FAILURE_PROFILE=pressurization npm run validate:failure` (also `propellant-leak`, `cryo-collapse`) on a rendering Vulkan adapter. The native raster fixture waits for the modeled rupture rather than a prescribed delay, captures an effects-disabled geometry view, and checks hot fire, no stale powered exhaust, foreground occlusion and cold non-emission. Software Vulkan timings do not establish 30 FPS on a physical Pixel 10. Geometry preparation increases memory and preparation work; physical-device profiling remains necessary.

## Live fluid solver and event scenarios (Claude Code session, November 29, 2026)

### Live GPU fluid solver
Failure fire, smoke and cryogenic vapour now come from a live Eulerian solver on the GPU (`dist/gpu/fluid.wgsl`, driven by `dist/fluid-sim.js`). Each step runs semi-Lagrangian advection, Boussinesq buoyancy (hot gas rises; cold, dense vapour sinks and spreads along the ground), vorticity confinement, a mixing-limited fuel/air combustion closure, turbulent flame propagation through fuel-laden cells, and a 22-iteration Jacobi pressure projection. An advected oxidizer field (the velocity texture's fourth channel) represents released LOX, entrained air in leaked vapour, or NTO; hypergolic pairs ignite on contact. The scalar output keeps the offline bank's layout (smoke, flame, heat, fuel), so `gpu/failure.wgsl` samples either source. The offline Mantaflow bank remains the fallback when the solver is unavailable.

The grid follows the adaptive volume quality (48³ / 64³ / 80³) and runs only while a failure is active. Each frame takes one 1/20 s sub-step at 30 fps; long gaps are bounded, and a freshly configured event replays its own history once. No physical Pixel 10 cost has been measured: profile the `fluid-*` GPU passes before relying on it.

`dist/failure-fluid.js` turns the modeled failure into sources: a premixed burst at the rupture height, a falling spill and a pool fire for upper-stage ruptures; unlit vapour, then ignition and tank rupture, for leaks; and cold vapour only for inert proof tests. Release rates and flame speeds are illustrative scalings. This is a reduced-order solver, not validated combustion or cryogenic-flow modeling.

### Propellant-scaled fireballs
Fireball size, duration and lift-off follow the empirical Project PYRO correlations for LO2/RP-1 and LO2/LH2 tank explosions (`dist/fireball.js`): D = 3.86 W^0.32 m and t = 0.299 W^0.32 s, with W the liquid propellant aboard. Solid propellant is excluded from W. The fuel mix sets soot, smoke albedo, flame radiance and smoke tint (kerosene: sooty; hydrogen: pale, steam-like; solid: white alumina; hypergolic: orange-brown NO2). The failure shader uses an emission-absorption model: soot inside the reaction zone is incandescent, cold soot outside absorbs, so brightness does not grow with fireball size. The rupture camera frames the growing fireball.

### Event scenarios
A loading failure is drawn at random from scenarios modeled on publicly reported pad and test-stand events (`dist/failure-scenarios.js`), filtered by load state. They run on the existing fleet, not on the vehicles involved. They are illustrative simulations informed by public accounts, not engineering reconstructions. `?scenario=<id>` replays one when it is eligible.

| id | Load state | Modeled mechanism (on the existing fleet) | Modeled on |
| --- | --- | --- | --- |
| `amos-6` | fueled | Upper-tank vessel failure; spill, ground fire, lower stage stays on intact mounts | Falcon 9 / Amos-6, 2016 |
| `dragon-helium-line` | fueled, payload | Small hypergolic system fails at the payload; contact ignition, NO2-tinted cloud | Crew Dragon Demo-1 capsule, 2019 |
| `mk1-bulkhead` | proof test | Top bulkhead ruptures under pressure; head blown upward, nitrogen jet | Starship Mk1, 2019 |
| `sn1-thrust-puck` | proof test | Aft structure fails; vented gas lifts the stack off its mounts, it crumples on landing | Starship SN1, 2020 |
| `sn3-underpressure` | proof test | Under-pressurized lower tank buckles in place | Starship SN3, 2020 |
| `sn4-umbilical-leak` | fueled | Leaked vapour pools at the base, ignites, tanks rupture | Starship SN4, 2020 |
| `booster7-base-vapor` | fueled | Vapour under the vehicle deflagrates; aft skirt damaged, vehicle stays standing | Super Heavy Booster 7, 2022 |
| `ship36-nose-copv` | fueled | Vessel failure in the nose; spill and ground fire | Starship Ship 36, 2025 |

The supplied Amos-6 clip (50 frames at 10 fps) set these targets:
- white oxygen vents sinking downwind before the failure;
- a fireball at the top of the upper stage that grows past the vehicle within a second;
- burning spill pouring to a ground fire;
- a dark soot column, with the first stage left standing and burning at its base.

Camera auto-exposure darkening during the fireball is visible in that footage and is not modeled yet.

### Validation
- `npm run validate:fluid` checks on a real compute backend (lavapipe) that hot gas rises, cold vapour sinks and spreads, fuel burns only when ignited or hypergolic, and the projection removes divergence.
- `AFTERBURN_FAILURE_SCENARIO=<id> npm run validate:failure` renders one scenario. `npm run frames -- <dir>` renders all eight plus the original profiles.
- Visibility floors scale with the modeled fireball area, and the ground-fire frame is timed from the spill's impact.

These checks establish behaviour on software Vulkan. They do not establish photographic equivalence or Pixel 10 performance.

### Live launch steam and camera exposure
Launch-pad steam now comes from a second live solver instance (`dist/launch-steam.js`) on a 64 × 24 × 64 box grid with 6.25 m cubic cells. It exactly covers the steam renderer's 400 × 150 × 400 m domain, so it renders through the existing steam path: multiple-scattering lighting and a self-shadow light cache, refreshed every third frame.
- **Sources:** warm, buoyant vapour from a flame-trench exit, deluge steam on both sides of the mount, and plume impingement below the vehicle. Each scales with engine mass flow and throttle and fades with height (rates are illustrative).
- **Replay:** a per-launch strength history lets solver sub-steps and a fresh replay use the strength at each moment.
- **Fallback:** the Mantaflow steam bank remains when the solver is unavailable (`AFTERBURN_BAKED_STEAM=1` forces it in `validate:cinema`).
- **Failures:** a failed launch stops feeding the steam, which then fades.

`gpu/exposure.wgsl` adds a camera auto-exposure response. It meters the HDR fire and exhaust layer on the GPU, stops down within a fraction of a second when a fireball fills the frame, and recovers over about a second, as in the reference footage. The failure raster test asserts the stop-down, and that inert nitrogen vapour does not trigger it.

Neither solver's cost has been measured on a Pixel 10. During the first ~90 s of a launch the steam solver adds one sub-step per frame of advection, vorticity, divergence and 20 Jacobi iterations on 98k cells.

### Higher-resolution fire
- **Two grids:** the solver now runs two resolutions, in the style of wavelet turbulence. Velocity, oxidizer, buoyancy and the pressure solve stay on the coarse grid (48³/64³/80³). Smoke, flame, heat and fuel advect, burn and render on a grid twice as fine per axis, capped at 128 cells per axis. For a full Falcon 9 pad fireball, cells go from ~8 m to ~4 m.
- **MacCormack advection:** the fine fields use a forward pass, a backward error correction and a min/max limiter, to stop trilinear re-interpolation blurring them.
- **Sub-grid eddies:** procedural eddies from two tileable noise octaves, scaled by the local resolved speed, roll the fine fields below the coarse grid's scale.
- **Flame propagation:** a cell ignites when burning gas lies within one flame-speed step, so the front speed no longer depends on grid resolution. Explicit diffusion was capped by its stability limit on finer grids.
- **Rendering:** emission follows T⁴, with solver heat mapped to roughly 900–2250 K (illustrative), and only strongly reacting hot soot is incandescent. Cooler soot therefore stays as dark lanes inside the fire instead of a uniform white-yellow body.
- **Hypergolic releases:** they carry no separate ignition heat, and their excess NTO flashes to an orange-brown NO2 cloud.

The fine grid costs about 8× the cells of the coarse scalar step, plus one extra pass. It has not been measured on a Pixel 10.

### Three.js r187, cumulus clouds, ground and shadows
- **Three.js upgrade:** vendored Three.js moved from r180 to r187 (`three.core.js`, `three.webgpu.js`, `three.tsl.js`, unmodified upstream builds).
  - The upstream r180 `three.webgpu.js` contained a live `import` of a third-party WebGPU debugging script from `greggman.github.io`, so every page load fetched and ran it. r187 ships that line commented out.
  - The unused standalone `three.module.js` was removed.
  - The cascaded-shadow add-on (`dist/vendor/addons/CSMShadowNode.js`, `CSMFrustum.js`) is vendored with local import paths.
  - The MIT licence is in `THREE-LICENSE.txt`.
  - The native pipeline's render-target interface guard, null-backend validation and every raster check pass on r187.
- **Clouds:** they are modelled after Schneider's Horizon Zero Dawn approach, not built from ellipsoids.
  - The CPU moisture field is a periodic weather map (coverage).
  - A cloud-type height profile gives flat bases and rounded tops.
  - A 128³ Perlin-Worley texture, baked at startup (`gpu/cloud-noise.wgsl`), forms connected billows.
  - Worley erosion breaks the edges: wispy below, billowy above.
  - Two short sunward density probes add self-shadow below the light-cache resolution.
  - Direct sun has a plausible sun:sky ratio, so sunlit tops read white over grey bases.
- **Ground:** layered coastal ground of scrub, dry grass, sand and damp soil at landscape and canopy scales, with bush-clump shading and distance-faded grain. 4,000 instanced shrubs around the pad and a 1,400-crown tree line toward the horizon. Authored approximations, not scans.
- **Shadows:**
  - The sun shadow map follows the camera's view (`dist/sun-shadow.js`): 900 m at 2048², texel-snapped, soft PCF. It replaces the fixed ±150 m pad box.
  - The terrain traces toward the sun into the cloud layer, so cloud shadows move across the landscape.
  - Cascades using the vendored add-on are the next step.

## Pad geometry and materials (November 30, 2026)
- **Launch tower.** The procedural box lattice is replaced by NASA's public LC-39 "Gantry" model: the Fixed Service Structure with its lightning mast, plus the parked Rotating Service Structure. `scripts/prepare-pad-gantry.py` converts it to `dist/assets/pad-gantry.bin.gz`, about 0.7 MB with 128k triangles, and needs no Draco decoder at runtime. `dist/pad-gantry.js` loads it asynchronously; `world.ready` resolves once it is in the scene, and the launch warm-up waits for it.
- **Placement.** The tower stands on the deck beside the open flame channel. `tests/pad-gantry.test.mjs` keeps the vehicle zone and the downstream trench free of tower geometry. Everything is flat-shaded at real scale.
- **Materials.** `dist/pad-materials.js` holds world-space procedural PBR materials, so no UVs are needed. Each kind of surface gets its own roughness and metalness behaviour:
  - concrete: slab joints, stains, and soot around the trench;
  - painted steel: large-scale paint fade, rust streaks, and grime low down;
  - bare steel;
  - white tank paint;
  - rubber;
  - grating;
  - asphalt;
  - ribbed cladding;
  - refractory.

  Colours are authored approximations, not measured paint data.
- **Pad.** Bevelled deck slabs, a kerb, guard rails, deluge headers, cable trays, a steel launch mount with hold-down fittings, and refractory trench liners. Parts are merged per material, giving a few draw calls.
- **Storage.** Two spherical LH2/LOX tanks on leg rings replace the eight cylinders.
- **Still primitive:** the vegetation (instanced domes) and the buildings. Scanned CC0 vegetation (Poly Haven) runs to millions of polygons, so it is unsuitable as-is for the Pixel 10 target; card or impostor foliage is the next step.
- **Inspection frames:** `AFTERBURN_CAMERA="x,y,z,lookX,lookY,lookZ[,fov]"` overrides the cinema test camera. A camera that does not show the exhaust fails that test's exhaust assertion, but the frame is still written.
- **Auto-exposure highlight protection.** With the real tower in place, two failure checks that were already marginal tipped over, and the cause was traced for each:
  - **SN4 base fire:** the tower hides about 5% of the fire from the test camera. The meter only measured how much of the frame the fire covered. `gpu/exposure.wgsl` now also weights samples hot enough to clip (`HIGHLIGHT`), as a camera's highlight-protecting meter does, so bright fireballs stop down further.
  - **Dragon coloured rim:** this check judged the translucent rim's displayed colour, so it had counted the old lattice tower behind the fireball, while open sky failed. It now uses the fire's own emitted colour on unclipped pixels.

## Pre-rendered ground plates (December 2026)
**Why not streaming.** Render.com has no GPU instances, and a CPU server renders this scene at seconds per frame. Prerecorded launch video is ruled out by AGENTS.md and can't follow random weather, vehicles, or a failure triggered at any time.

**What is pre-rendered instead.** Only what never changes during a launch: the static launch site, path-traced offline for each weather preset from the fixed liftoff camera positions. The simulation stays live and is composited over it:
- vehicle;
- exhaust;
- steam;
- clouds;
- fire;
- failures.

**Pipeline** (`scripts/plates/`):
1. `export-scene.mjs` writes the runtime static world (exact coordinates, material tags) and the vegetation instances.
2. `fetch-textures.sh` downloads the CC0 ambientCG scans.
3. `bake-plates.py` (Blender 4.3 Cycles, headless) renders:
   - `--mode preview`: a perspective review frame;
   - `--mode plate`: an equirectangular patch (60°×47° at 30 px/°) around a shot position, with beauty (linear radiance × `scale`, sRGB WebP, alpha = ground), radial depth (16-bit log, R high byte / G low byte, PNG), albedo and world normal, plus `plate.json`.

   Every plate bake ray-casts sample pixels against its depth pass and fails on any projection drift.
4. `bake-all.sh <blender> <workdir>` bakes `liftoff-<preset>-<offset>` for the five presets × the three baked camera offsets (−90, 0, 90). The afterburn cloud environment's setup script installs Blender at `/opt/blender`.

**Runtime** (`dist/plates.js`, `PlateLayer`):
- **Dome:** a back-faced dome at the shot position samples the plate and writes its true depth (`depthNode`). The rocket, steam, clouds and fire therefore occlude correctly through the unchanged pipeline.
- **Relighting:** the plume glow and failure-fire lights relight the plate from its albedo and normal (Three.js point-light falloff).
- **Shadows:** static ground meshes stay as invisible `ShadowNodeMaterial` catchers for the vehicle's live shadow.
- **When it shows:** while the camera is within 3 m of the plate's origin, which covers the liftoff shot and failures seen from it. Otherwise live geometry is used, and also when a plate is missing or still loading.
- **Brightness:** `PLATE_CALIBRATION` matches sunlit white paint on the plate to the live vehicle's white body. The live sun is dim relative to its sky; raising it is part of the lighting unification still to do.

**Validation:**
- `tests/plates.test.mjs`: projection round-trip and depth encoding.
- `validate:cinema` with `AFTERBURN_PLATE=<dir>` (raw sidecars via `scripts/plates/raw.py`) composites a plate and checks that the depth buffer at plate pixels matches the baked distance (median < 2%). With `AFTERBURN_PLATE_SHIFT=15` the same check fails (12% error), which proves it is causal.
- `npm run frames` includes this composite when plates are present.

**Not yet:**
- plates for the tracking and telephoto shots and for the pre-launch views;
- baked lightmaps for free-camera shots;
- Pixel 10 load-time and memory measurements.

Each launch downloads one plate (about 4 files); sizes are listed in `dist/assets/plates`.

## Broadcast telemetry overlay (`dist/broadcast-hud.js`)
Lower left shows first-stage or booster telemetry, the centre shows the mission timer and a fictional mission name, and lower right shows the upper stage. A thin milestone timeline sits above, and status captions appear above the timer.

**Driven by the simulation:**
- speed (km/h) and altitude (km);
- engine diagrams, with the engine count and layout from the fleet data, lit only while that stage fires;
- LOX and fuel bars (RP-1, LH2 or solid) from remaining stage propellant.

**Milestones confirm only when the event happens in the simulation:**
- liftoff;
- Max-Q, at the peak of the simulated dynamic pressure ½ρv²;
- MECO, stage separation, second-stage ignition and cutoff.

Fairing and booster-return events are not simulated, so they are not shown.

**Countdown:** T− comes from propellant-loading progress, in real seconds to ignition.

**After an anomaly:** nothing further confirms, telemetry freezes and is flagged, and a VEHICLE ANOMALY caption shows. The overlay can never announce a successful flight after a failure.

**Placement and switches:** the failure control moved to the top right. `?hud=0` hides the overlay.

**Tests:** `tests/broadcast-hud.test.mjs`.

## Cryogenic frost, vent clouds and falling ice (`dist/cryo-frost.js`)
These are three separate effects, all driven by propellant loading and the weather's ground relative humidity. Each preset has a base value, lowered in warmer air.
- **Attached frost:** forms per tank section only where the propellant wets the wall, so the frost line climbs with the fill level.
  - **Growth:** proportional to the water vapour available (relative humidity × saturation density) and to how cold the wall is. LOX freezes it heavily; chilled RP-1 only lightly.
  - **Shader (Falcon 9 model):** patches nucleate and spread with ragged edges through 3D noise around the tank. Frost is white, matte and non-metallic. Other vehicles fade their frost sleeve by the same state.
- **Vent clouds:** water condensate from cold vented oxygen meeting humid air (the oxygen itself is invisible).
  - **Source:** puffs leave the top of each LOX tank.
  - **Behaviour:** more, larger and longer-lived in humid air; the cold, dense cloud sinks and drifts downwind.
- **Falling ice:** vibration and acceleration after ignition shed frost in patches (a separate noise pattern removes them from the tank). Matching flakes fall beside the vehicle, tumbling under gravity with flutter drag, until they land.

Rates and thicknesses are illustrative. Tests: `tests/cryo-frost.test.mjs`. Raster check: `validate:cinema` with `AFTERBURN_FROST=<relative humidity>`.
