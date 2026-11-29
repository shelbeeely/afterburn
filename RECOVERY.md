# Recovery checkpoint

The last published source is `df33eaf2d942db11d9fe4d8798c8520fa459ca3b` (Site version 10).
The execution environment disconnected before the later visual rebuild was committed.
Workspace maintenance removed that unpublished checkout. This checkpoint restores
that published source and preserves the completed fluid asset; it does not publish
or claim to restore the missing renderer changes.

## Recovered assets

- Twelve nonempty Mantaflow gas / wavelet turbulence density frames.
- 160 x 60 x 160 voxels per frame; 2 x 3 x 2 atlas, 320 x 180 x 320 total.
- 18,432,000 uncompressed bytes and a deterministic gzip transfer payload.
- Intended renderer mapping: 400 x 150 x 400 metres, centered at X/Z zero;
  18-second playback with interpolation between density snapshots.
- `scripts/recover-steam.py` reproduces the atlas from the surviving UNI noise cache.
- Saved authoring scene: `sources/steam-bake.blend` (Blender 4.3.2).

The published renderer does not yet consume this asset. Runtime rendering is
intentionally unchanged in this recovery commit.

## Unpublished renderer work requiring reconstruction

The lost work included a GPU optical-depth / skylight cache for all steam frames;
HDR bloom and edge antialiasing; mirrored-scene water reflections with clipping;
a richer shared terrain / lagoon / instanced gantry world; fuel-family exhaust
color and a larger entrainment layer; revised launch framing and cloud shapes;
compressed steam loading and smaller-adapter atlas fitting; and p90 frame-work
quality control. Rendered previews and the original completed fluid cache survive
in the conversation workspace, but those previews do not contain shader source.

Before the last steam-domain rescale, 39 numerical / lifecycle / asset tests
passed, as did native shader and raster regressions. A later scaled Shuttle render
also completed without GPU validation errors. These checks do not validate the
missing final source, establish photoreal parity, or benchmark a physical Pixel 10.

The final proposed NASA nozzle alignment / Saturn five-nozzle-layout patch did
not start executing when the workspace disconnected. Do not assume it was applied.

## Reconstruction completed in this update

The bank loader, cached GPU volume lighting, HDR bloom / AA, clipped planar reflections,
shared coastal world, cloud-bank shaping, launch framing, p90 quality control and
NASA exhaust anchors have now been reimplemented and checkpointed. The current
source and native raster tests supersede the missing unpublished source described
above. See README.md for the tested behavior and remaining fidelity limits.
