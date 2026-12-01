// Level-of-detail and impostor selection for every tracked body and static world object.
// All inputs are render-origin-local float32 positions (the floating origin keeps them small);
// arithmetic here is double, so distant objects never jitter. Constants are illustrative.
// No per-frame allocation after an object's first call: results and scratch live per object.

// Result levels by rank: 0, 1, 2, 'impostor', 'hidden'.
const LEVELS = [0, 1, 2, 'impostor', 'hidden'];
export const IMPOSTOR = 3, HIDDEN = 4;
export function levelRank(level) {return level === 'impostor' ? IMPOSTOR : level === 'hidden' ? HIDDEN : level;}

// Generic object kinds. radius is a bounding radius in metres; levels says how many mesh LODs exist.
// thresholds override the selector defaults (fraction of viewport height covered by the diameter).
export const LOD_KINDS = {
  stack: {radius: 35, levels: 3, color: 0xdfe4e6},
  booster: {radius: 23, levels: 3, color: 0xdfe4e6},
  upper: {radius: 14, levels: 3, color: 0xdfe4e6},
  'fairing-a': {radius: 7, levels: 2, color: 0xe9edee},
  'fairing-b': {radius: 7, levels: 2, color: 0xe9edee},
  payload: {radius: 4, levels: 1, color: 0xc9b98f},
  debris: {radius: 3, levels: 1, color: 0x6c6c6c},
  droneship: {radius: 55, levels: 3, color: 0x3a3f44, phases: false},
  pad: {radius: 140, levels: 3, color: 0x8a8a84, phases: false, impostor: false},
  gse: {radius: 40, levels: 2, color: 0x9a9a94, phases: false, impostor: false}
};

export const LOD_DEFAULTS = {
  // Boundaries between ranks 0|1, 1|2, 2|impostor as projected diameter / viewport height.
  // 0|1 and 1|2 match the Falcon asset's existing switch points (0.28 and 0.07 of 2*tan).
  thresholds: [0.14, 0.035, 0.008],
  hidePixels: 0.15, // impostor below this projected diameter is hidden unless sunlit
  hysteresis: 0.18, // relative band around each threshold
  blendTime: 0.25, // seconds of cross-fade after a level change
  impostorRange: 250e3, // beyond this range from the camera: impostor at most
  orbitalAltitude: 100e3, // above this altitude, objects further than orbitalRange are impostors
  orbitalRange: 20e3,
  hideRange: 4000e3,
  forceRange: 40e3, // phase forcing only applies within this range
  forcedPhases: ['pad', 'countdown', 'loading', 'ignition', 'liftoff', 'separation', 'landing', 'touchdown'],
  kinds: LOD_KINDS
};

export function createLodSelector(config = {}) {
  const c = {...LOD_DEFAULTS, ...config, kinds: {...LOD_KINDS, ...(config.kinds || {})}};
  return {config: c, objects: new Map(), phaseCache: new Map(), frame: 0};
}

function phaseForced(selector, phase) {
  if (!phase) return false;
  const cache = selector.phaseCache;
  let v = cache.get(phase);
  if (v === undefined) {
    const p = String(phase).toLowerCase();
    v = selector.config.forcedPhases.some(name => p.includes(name));
    cache.set(phase, v);
  }
  return v;
}

// Projected diameter of a sphere as a fraction of viewport height.
export function screenFraction(radius, distance, fovY) {
  return radius / (Math.max(distance, radius, 1e-3) * Math.tan(fovY / 2));
}

// Is the sphere inside the view cone? Without a camera forward vector, everything counts as on screen.
function onScreen(dx, dy, dz, distance, radius, forward, fovY, aspect) {
  if (!forward) return true;
  if (distance <= radius) return true;
  const along = (dx * forward[0] + dy * forward[1] + dz * forward[2]) / distance;
  const half = Math.atan(Math.tan(fovY / 2) * Math.max(1, aspect || 1));
  const slack = Math.asin(Math.min(1, radius / distance));
  return along >= Math.cos(Math.min(Math.PI, half + slack));
}

// selectLod(selector, {id, kind?, radius?, position, cameraPosition, cameraForward?, fovY, aspect?,
//   viewportHeight, altitude, phase, dt?, sunlit?}) → {level, blend, previous, rank, fraction, pixels, distance, forced}
// The returned object is reused per id; copy fields if you need to keep them.
export function selectLod(selector, input) {
  const c = selector.config;
  const kind = c.kinds[input.kind] || null;
  const levels = kind ? kind.levels : 3;
  const radius = input.radius ?? (kind ? kind.radius : 20);
  const p = input.position, cam = input.cameraPosition;
  const dx = p[0] - cam[0], dy = p[1] - cam[1], dz = p[2] - cam[2];
  const distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
  const fovY = input.fovY ?? 0.8;
  const fraction = screenFraction(radius, distance, fovY);
  const pixels = fraction * (input.viewportHeight ?? 720);

  let state = selector.objects.get(input.id);
  if (!state) {
    state = {rank: -1, blend: 1, result: {level: 0, blend: 1, previous: 0, rank: 0, fraction: 0, pixels: 0, distance: 0, forced: false}};
    selector.objects.set(input.id, state);
  }
  const prev = state.rank;
  const h = c.hysteresis, t = c.thresholds;

  // Screen-size rank with hysteresis: a boundary already crossed toward coarser needs (1+h) to come back.
  let rank = 0;
  for (let k = 0; k < 3; k++) {
    const limit = prev < 0 ? t[k] : prev <= k ? t[k] * (1 - h) : t[k] * (1 + h);
    if (fraction < limit) rank = k + 1;
    else break;
  }
  const hide = c.hidePixels * (prev === HIDDEN ? 1 + h : prev < 0 ? 1 : 1 - h);
  if (rank === IMPOSTOR && pixels < hide && !input.sunlit) rank = HIDDEN;

  // Range and altitude rules: far downrange or orbital-and-distant → impostor (never finer).
  const altitude = input.altitude ?? 0;
  const rangeBand = prev >= IMPOSTOR ? 1 - h : 1 + h;
  if (distance > c.impostorRange * (prev < 0 ? 1 : rangeBand) || (altitude > c.orbitalAltitude && distance > c.orbitalRange * (prev < 0 ? 1 : rangeBand))) rank = Math.max(rank, IMPOSTOR);
  if (distance > c.hideRange && !input.sunlit) rank = HIDDEN;

  // Kinds without an impostor (pad, GSE) stay on their coarsest mesh until hidden.
  if (kind && kind.impostor === false && rank === IMPOSTOR) rank = pixels < hide ? HIDDEN : 2;
  // Fewer mesh levels than three: clamp into the coarsest available mesh.
  if (rank < IMPOSTOR && rank > levels - 1) rank = levels - 1;

  // Phase hints: full detail while on screen during pad work, liftoff, separation and landing.
  let forced = false;
  if ((!kind || kind.phases !== false) && phaseForced(selector, input.phase) && distance < c.forceRange &&
      onScreen(dx, dy, dz, distance, radius, input.cameraForward, fovY, input.aspect)) {
    rank = 0;
    forced = true;
  }

  // blend: 0 on the frame a level changes, rising to 1 over blendTime (cross-fade previous → level).
  if (prev >= 0 && rank !== prev) {
    state.blend = 0;
    state.result.previous = LEVELS[prev];
  } else {
    if (prev < 0) state.result.previous = LEVELS[rank];
    state.blend = Math.min(1, state.blend + (input.dt ?? 1 / 30) / c.blendTime);
  }
  state.rank = rank;

  const r = state.result;
  r.level = LEVELS[rank];
  r.rank = rank;
  r.blend = state.blend;
  r.fraction = fraction;
  r.pixels = pixels;
  r.distance = distance;
  r.forced = forced;
  return r;
}

export function forgetLod(selector, id) {selector.objects.delete(id);}

// Map the existing Falcon9Model (dist/falcon9-asset.js) onto booster/upper entries with its 3 LOD groups,
// named 'falcon9-detail-'+lod. model.levels[stage][lod] is the group for that stage and level.
export function falconLodGroups(model) {
  const pick = stage => (model.levels?.[stage] || []).slice(0, 3);
  return {booster: {kind: 'booster', groups: pick(0)}, upper: {kind: 'upper', groups: pick(1)}};
}

// Apply a selectLod result to mesh groups and an optional impostor. Returns true if any mesh is visible.
export function applyLod(entry, result, impostor = null) {
  const groups = entry.groups || [];
  const rank = result.rank;
  for (let i = 0; i < groups.length; i++) groups[i].visible = rank < IMPOSTOR && i === Math.min(rank, groups.length - 1);
  if (impostor) impostor.visible = rank === IMPOSTOR;
  return rank < IMPOSTOR;
}

// Impostor texture: a soft-edged disc with a bright core, RGBA8, power-of-two, alpha premultiplied-ready.
export function impostorPixels(size = 64) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) for (let x = 0; x < size; x++) {
    const u = (x + 0.5) / size * 2 - 1, v = (y + 0.5) / size * 2 - 1;
    const r = Math.sqrt(u * u + v * v);
    const disc = Math.max(0, Math.min(1, (1 - r) * 4));
    const core = Math.exp(-r * r * 9);
    const i = (y * size + x) * 4;
    const lum = Math.round(255 * Math.min(1, 0.72 + 0.28 * core));
    data[i] = data[i + 1] = data[i + 2] = lum;
    data[i + 3] = Math.round(255 * disc);
  }
  return data;
}

function glintPixels(size) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) for (let x = 0; x < size; x++) {
    const u = (x + 0.5) / size * 2 - 1, v = (y + 0.5) / size * 2 - 1;
    const r2 = u * u + v * v;
    const star = Math.exp(-r2 * 30) + 0.35 * (Math.exp(-u * u * 600 - v * v * 4) + Math.exp(-v * v * 600 - u * u * 4));
    const a = Math.round(255 * Math.min(1, star) * Math.max(0, 1 - Math.sqrt(r2)));
    const i = (y * size + x) * 4;
    data[i] = data[i + 1] = data[i + 2] = a;
    data[i + 3] = 255;
  }
  return data;
}

function mipTexture(THREE, data, size, colorSpace) {
  const t = new THREE.DataTexture(data, size, size, THREE.RGBAFormat);
  t.generateMipmaps = true;
  t.minFilter = THREE.LinearMipmapLinearFilter;
  t.magFilter = THREE.LinearFilter;
  t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  t.colorSpace = colorSpace;
  t.needsUpdate = true;
  return t;
}

// createImpostor(THREE, {color, size}) → THREE.Sprite stand-in with an additive glint child.
export function createImpostor(THREE, {color = 0xdfe4e6, size = 64} = {}) {
  if (size < 4 || (size & (size - 1))) throw new Error('Impostor texture size must be a power of two');
  const map = mipTexture(THREE, impostorPixels(size), size, THREE.SRGBColorSpace);
  const material = new THREE.SpriteMaterial({map, color, transparent: true, depthWrite: false, fog: false});
  const sprite = new THREE.Sprite(material);
  sprite.name = 'lod-impostor';
  sprite.frustumCulled = false;
  sprite.castShadow = sprite.receiveShadow = false;
  const glintMap = mipTexture(THREE, glintPixels(size), size, THREE.NoColorSpace);
  const glintMaterial = new THREE.SpriteMaterial({map: glintMap, color: 0xfff4e0, transparent: true, blending: THREE.AdditiveBlending, depthWrite: false, fog: false, opacity: 0});
  const glint = new THREE.Sprite(glintMaterial);
  glint.name = 'lod-impostor-glint';
  glint.frustumCulled = false;
  glint.scale.setScalar(3);
  glint.visible = false;
  sprite.add(glint);
  sprite.userData.impostor = {glint, placement: {position: [0, 0, 0], scale: 0, distance: 0, glint: 0}};
  sprite.visible = false;
  return sprite;
}

// Pure placement used by updateImpostor (testable without Three). Writes into out and returns it.
// The sprite is pulled to at most maxDistance from the camera along the same ray, with its world size
// scaled to keep the same angular size, so it stays inside the camera far plane. minPixels keeps a
// distant vehicle at least that many pixels tall.
export function impostorPlacement(out, input) {
  const p = input.position, cam = input.cameraPosition;
  const dx = p[0] - cam[0], dy = p[1] - cam[1], dz = p[2] - cam[2];
  const d = Math.sqrt(dx * dx + dy * dy + dz * dz) || 1e-6;
  const tanHalf = Math.tan((input.fovY ?? 0.8) / 2);
  const worldPerPixel = 2 * d * tanHalf / (input.viewportHeight ?? 720);
  let size = Math.max(2 * (input.radius ?? 20), (input.minPixels ?? 1.5) * worldPerPixel);
  const maxDistance = input.maxDistance ?? Infinity;
  const k = d > maxDistance ? maxDistance / d : 1;
  out.position[0] = cam[0] + dx * k;
  out.position[1] = cam[1] + dy * k;
  out.position[2] = cam[2] + dz * k;
  out.scale = size * k;
  out.distance = d;
  // Sunlit glint: brighter when the sun is behind the camera (front-lit), fades in with range.
  let glint = 0;
  const sun = input.sunDirection;
  if (sun && (input.sunlit ?? 1) > 0) {
    const cosPhase = -(dx * sun[0] + dy * sun[1] + dz * sun[2]) / d; // sun dir points from object toward sun
    const rangeFade = Math.min(1, Math.max(0, (d - 2e3) / 20e3));
    glint = (input.sunlit ?? 1) * (0.25 + 0.75 * Math.max(0, (1 + cosPhase) / 2)) * rangeFade;
  }
  out.glint = glint;
  return out;
}

// updateImpostor(imp, {position, cameraPosition, radius, fovY, viewportHeight, sunDirection?, sunlit?,
//   opacity?, maxDistance?, minPixels?}) — no allocation.
export function updateImpostor(imp, input) {
  const data = imp.userData.impostor;
  const pl = impostorPlacement(data.placement, input);
  imp.position.set(pl.position[0], pl.position[1], pl.position[2]);
  imp.scale.set(pl.scale, pl.scale, 1);
  const opacity = input.opacity ?? 1;
  imp.material.opacity = opacity;
  data.glint.visible = pl.glint > 0.01;
  data.glint.material.opacity = pl.glint * opacity;
  return pl;
}

export function disposeImpostor(imp) {
  const data = imp.userData.impostor;
  for (const m of [imp.material, data.glint.material]) {m.map?.dispose(); m.dispose();}
}
