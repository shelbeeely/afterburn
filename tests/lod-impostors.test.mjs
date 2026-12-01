import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {gunzipSync} from 'node:zlib';
import * as T from '../dist/vendor/three.webgpu.js';
import {decodeFalconGeometry, Falcon9Model} from '../dist/falcon9-asset.js';
import {createLodSelector, selectLod, levelRank, falconLodGroups, applyLod, createImpostor, updateImpostor, disposeImpostor,
  impostorPlacement, impostorPixels, LOD_KINDS, IMPOSTOR} from '../dist/lod.js';

const FOV = 0.8, H = 720;
function lcg(seed) {let s = seed >>> 0; return () => ((s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 4294967296);}
const at = (selector, id, distance, extra = {}) => selectLod(selector, {id, kind: 'booster', position: [0, 0, -distance], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H, altitude: 1000, phase: 'ascent', ...extra});
// Distance at which a booster's projected diameter fraction equals f.
const distFor = f => LOD_KINDS.booster.radius / (f * Math.tan(FOV / 2));

test('projected screen size picks LOD 0, 1, 2, impostor and hidden as distance grows', () => {
  const s = createLodSelector();
  const seen = [];
  let last = -1;
  for (let d = 30; d < 2e6; d *= 1.15) {
    const r = at(s, 'fresh-' + d, d); // fresh object per distance: no hysteresis memory
    assert(r.rank >= last, 'rank never gets finer with distance');
    last = r.rank;
    if (!seen.includes(r.level)) seen.push(r.level);
  }
  assert.deepEqual(seen, [0, 1, 2, 'impostor', 'hidden']);
  const t = s.config.thresholds;
  assert.equal(at(s, 'a', distFor(t[0]) * 0.9).level, 0);
  assert.equal(at(s, 'b', distFor(t[0]) * 1.1).level, 1);
  assert.equal(at(s, 'c', distFor(t[1]) * 1.1).level, 2);
  assert.equal(at(s, 'd', distFor(t[2]) * 1.1).level, 'impostor');
  // Same object, same answer object (allocation-light), and level ranks round-trip.
  const r1 = at(s, 'same', 100), r2 = at(s, 'same', 120);
  assert.equal(r1, r2);
  assert.equal(levelRank('impostor'), IMPOSTOR);
});

function jitterRun(config, threshold) {
  const s = createLodSelector(config), rnd = lcg(11), d0 = distFor(threshold);
  let changes = 0, prev = null;
  for (let i = 0; i < 1000; i++) {
    const d = d0 * (1 + (rnd() - 0.5) * 0.12); // ±6% camera shake / zoom noise around the boundary
    const r = at(s, 'jitter', d, {dt: 1 / 30});
    if (prev !== null && r.level !== prev) changes++;
    prev = r.level;
  }
  return changes;
}

test('hysteresis prevents flip-flop around every threshold over 1000 jittered frames', () => {
  const t = createLodSelector().config.thresholds;
  for (const threshold of t) assert(jitterRun({}, threshold) <= 1, 'at most one settle change near ' + threshold);
  // Causal: without the hysteresis band the same jitter flips constantly.
  assert(jitterRun({hysteresis: 0}, t[0]) > 100);
});

test('blend restarts at each level change and eases to 1', () => {
  const s = createLodSelector({blendTime: 0.2});
  at(s, 'b', 100, {dt: 0.1});
  const changed = at(s, 'b', 5000, {dt: 0.1});
  assert.equal(changed.blend, 0);
  assert.equal(changed.previous, 0);
  assert.equal(at(s, 'b', 5000, {dt: 0.1}).blend, 0.5);
  assert.equal(at(s, 'b', 5000, {dt: 0.1}).blend, 1);
});

test('separation, landing and pad phases force full detail while on screen', () => {
  const s = createLodSelector();
  const d = 6000; // normally impostor/LOD 2 at this range
  assert(at(s, 'n', d).rank >= 2);
  for (const phase of ['separation', 'stage-separation', 'landing-burn', 'landing', 'pad-hold', 'liftoff']) {
    const r = at(s, 'f-' + phase, d, {phase, cameraForward: [0, 0, -1]});
    assert.equal(r.level, 0, phase);
    assert(r.forced);
  }
  // Off screen (camera looking away), coasting, or beyond the forcing range: ordinary selection.
  assert(at(s, 'away', d, {phase: 'separation', cameraForward: [0, 0, 1]}).rank >= 2);
  assert(at(s, 'coast', d, {phase: 'coast'}).rank >= 2);
  assert(at(s, 'far', 300e3, {phase: 'landing'}).rank >= IMPOSTOR);
  // Static kinds ignore flight phase hints.
  assert.notEqual(selectLod(s, {id: 'ds', kind: 'droneship', position: [0, 0, -30e3], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H, phase: 'landing'}).level, 0);
});

test('altitude and range rules: orbital or far downrange objects are impostors, close chase stays detailed', () => {
  const s = createLodSelector();
  assert.equal(at(s, 'orbit-far', 30e3, {altitude: 400e3, sunlit: 1}).level, 'impostor');
  assert.equal(at(s, 'orbit-chase', 120, {altitude: 400e3}).level, 0);
  // A big object that would still be large on screen is held to impostor beyond the downrange limit.
  const big = selectLod(s, {id: 'big', radius: 3000, position: [0, 0, -300e3], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H, altitude: 50e3});
  assert.equal(big.level, 'impostor');
  // Sunlit objects at extreme range glint instead of vanishing.
  assert.equal(at(s, 'glint', 1.5e6, {altitude: 400e3, sunlit: 1}).level, 'impostor');
  assert.equal(at(s, 'dark', 1.5e6, {altitude: 400e3, sunlit: 0}).level, 'hidden');
  // Pad/GSE have no impostor: they stay on their coarsest mesh, then hide.
  const pad = selectLod(s, {id: 'pad', kind: 'pad', position: [0, 0, -20e3], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H});
  assert.equal(pad.level, 2);
  const gse = selectLod(s, {id: 'gse', kind: 'gse', position: [0, 0, -1000], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H});
  assert.equal(gse.level, 1, 'two-level kinds clamp to their coarsest mesh');
});

test('closed loop: camera at the pad tracks an ascent; detail coarsens monotonically without popping', () => {
  const s = createLodSelector(), rnd = lcg(3), cam = [300, 2, 2500];
  let x = 0, y = 30, vx = 0, vy = 0, last = 0, changes = 0, prevLevel = null;
  const levels = new Set();
  for (let i = 0; i < 120 * 480; i++) {
    const t = i / 120, ax = t > 15 ? 6 : 0, ay = 25 - 9.8;
    vx += ax / 120; vy += ay / 120; x += vx / 120; y += vy / 120;
    if (i % 4) continue; // 30 Hz render
    const shake = [(rnd() - 0.5) * 0.4, (rnd() - 0.5) * 0.4, (rnd() - 0.5) * 0.4];
    const r = selectLod(s, {id: 'stack', kind: 'stack', position: [Math.fround(x), Math.fround(y), 0],
      cameraPosition: [cam[0] + shake[0], cam[1] + shake[1], cam[2] + shake[2]], fovY: FOV, viewportHeight: H,
      altitude: y, phase: t < 2 ? 'liftoff' : 'ascent', dt: 1 / 30});
    if (prevLevel !== null && r.level !== prevLevel) changes++;
    assert(r.rank >= last || t < 2.1, 'never returns to a finer level while receding');
    last = r.rank; prevLevel = r.level; levels.add(r.level);
  }
  assert(levels.has(0) && levels.has(1) && levels.has(2) && levels.has('impostor'));
  assert(changes <= 5, 'one change per level boundary, got ' + changes);
});

test('impostor placement from origin-local inputs is stable at 400 km; raw float32 ECEF jitters', () => {
  // Two bodies in a 400 km orbit, 1.5 km apart; the camera chases the focus body (render origin).
  const R = 6378137 + 400e3, w = Math.sqrt(3.986004418e14 / R ** 3), lag = 1500 / R;
  const pos = (t, phase) => [R * Math.cos(w * t + phase), R * Math.sin(w * t + phase) * 0.79, R * Math.sin(w * t + phase) * 0.61];
  const out = {position: [0, 0, 0]}, local = [], naive = [], far = [];
  for (let i = 0; i < 300; i++) {
    const t = 1000 + i / 30, focus = pos(t, 0), other = pos(t, lag), cam = [focus[0] + 20, focus[1] + 5, focus[2] - 40];
    // Origin-local inputs: subtract in double, then cast (what the render origin hands the renderer).
    const p = other.map((v, k) => Math.fround(v - focus[k])), c = cam.map((v, k) => Math.fround(v - focus[k]));
    impostorPlacement(out, {position: p, cameraPosition: c, radius: 14, fovY: FOV, viewportHeight: H});
    local.push(out.position.map((v, k) => v - c[k]));
    // Naive: float32 ECEF coordinates subtracted on the GPU side.
    naive.push(other.map((v, k) => Math.fround(v) - Math.fround(cam[k])));
    // A third object 400 km downrange of the origin, pulled inside a 1.5 km far plane.
    const d400 = [Math.fround(400e3), Math.fround(3e3), Math.fround(-2e3)];
    impostorPlacement(out, {position: d400, cameraPosition: c, radius: 14, fovY: FOV, viewportHeight: H, maxDistance: 1500});
    far.push({p: out.position.map((v, k) => v - c[k]), scale: out.scale, d: out.distance});
  }
  const secondDiff = series => {let m = 0; for (let i = 2; i < series.length; i++) for (let k = 0; k < 3; k++) m = Math.max(m, Math.abs(series[i][k] - 2 * series[i - 1][k] + series[i - 2][k])); return m;};
  assert(secondDiff(local) < 0.01, 'origin-local impostor path is smooth: ' + secondDiff(local));
  assert(secondDiff(naive) > 0.1, 'causal: float32 ECEF path jitters: ' + secondDiff(naive));
  for (const f of far) {
    const len = Math.hypot(...f.p);
    assert(Math.abs(len - 1500) < 1e-6);
    assert(Math.abs(f.scale / len - Math.max(28, 1.5 * 2 * f.d * Math.tan(FOV / 2) / H) / f.d) < 1e-9, 'pull-in keeps angular size');
  }
  const dir = far.map(f => f.p.map(v => v / Math.hypot(...f.p)));
  for (let i = 1; i < dir.length; i++) assert(Math.hypot(dir[i][0] - dir[i - 1][0], dir[i][1] - dir[i - 1][1], dir[i][2] - dir[i - 1][2]) < 1e-6);
});

test('Three impostor builds a mipmapped billboard with an additive sunlit glint, without per-frame allocation', () => {
  const imp = createImpostor(T, {color: 0xdfe4e6, size: 64});
  assert(imp.isSprite);
  const map = imp.material.map;
  assert(map.isDataTexture && map.image.width === 64 && map.image.height === 64);
  assert.equal(map.generateMipmaps, true);
  assert.equal(map.minFilter, T.LinearMipmapLinearFilter);
  assert.equal(imp.material.depthWrite, false);
  const glint = imp.userData.impostor.glint;
  assert.equal(glint.material.blending, T.AdditiveBlending);
  assert.equal(glint.material.map.generateMipmaps, true);
  assert.throws(() => createImpostor(T, {size: 48}));
  // The disc keeps coverage through the box-filtered mip chain (no vanishing at 1x1).
  let px = impostorPixels(64), n = 64;
  while (n > 1) {const m = n / 2, next = new Uint8Array(m * m * 4); for (let y = 0; y < m; y++) for (let x = 0; x < m; x++) for (let c = 0; c < 4; c++) next[(y * m + x) * 4 + c] = (px[((2 * y) * n + 2 * x) * 4 + c] + px[((2 * y) * n + 2 * x + 1) * 4 + c] + px[((2 * y + 1) * n + 2 * x) * 4 + c] + px[((2 * y + 1) * n + 2 * x + 1) * 4 + c]) / 4; px = next; n = m;}
  assert(px[3] > 0.55 * 255 && px[3] < 0.9 * 255, 'mip 1x1 alpha ' + px[3]);
  // Sunlit and front-lit at range: glint on. Back-lit and dark: weaker/off.
  const base = {position: [0, 0, -60e3], cameraPosition: [0, 0, 0], radius: 14, fovY: FOV, viewportHeight: H};
  const placement = imp.userData.impostor.placement;
  const lit = updateImpostor(imp, {...base, sunDirection: [0, 0, 1], sunlit: 1});
  assert.equal(lit, placement);
  assert(glint.visible && glint.material.opacity > 0.9);
  assert.equal(imp.position.z, -60e3);
  assert(imp.scale.x >= 1.5 * 2 * 60e3 * Math.tan(FOV / 2) / H - 1e-6, 'at least minPixels tall');
  updateImpostor(imp, {...base, sunDirection: [0, 0, -1], sunlit: 1});
  assert(glint.material.opacity < 0.3);
  updateImpostor(imp, {...base, sunDirection: [0, 0, 1], sunlit: 0});
  assert.equal(glint.visible, false);
  // No allocation per frame: placement object and arrays are reused.
  const arr = placement.position;
  for (let i = 0; i < 1000; i++) updateImpostor(imp, {...base, position: [i, 0, -60e3]});
  assert.equal(imp.userData.impostor.placement.position, arr);
  disposeImpostor(imp);
});

test('falconLodGroups maps the Falcon asset LOD groups and applyLod switches meshes and impostor', () => {
  const root = new URL('../dist/assets/falcon9/', import.meta.url);
  const meta = JSON.parse(fs.readFileSync(new URL('model.json', root)));
  const lods = decodeFalconGeometry(meta, new Uint8Array(gunzipSync(fs.readFileSync(new URL('model.bin.gz', root)))));
  const maps = Array.from({length: 3}, () => new T.DataTexture(new Uint8Array(4).fill(255), 1, 1));
  const model = new Falcon9Model({lods, maps, materials: Array(6).fill(new T.MeshStandardMaterial())}, [new T.Group(), new T.Group()]);
  const entries = falconLodGroups(model);
  for (const key of ['booster', 'upper']) {
    assert.equal(entries[key].groups.length, 3);
    entries[key].groups.forEach((g, i) => assert.equal(g.name, 'falcon9-detail-' + i));
  }
  const s = createLodSelector(), imp = createImpostor(T, {});
  const r = selectLod(s, {id: 'booster', kind: entries.booster.kind, position: [0, 0, -1500], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H});
  assert.equal(applyLod(entries.booster, r, imp), true);
  assert.deepEqual(entries.booster.groups.map(g => g.visible), [false, true, false]);
  assert.equal(imp.visible, false);
  const far = selectLod(s, {id: 'booster', kind: 'booster', position: [0, 0, -400e3], cameraPosition: [0, 0, 0], fovY: FOV, viewportHeight: H, sunlit: 1});
  assert.equal(far.level, 'impostor');
  assert.equal(applyLod(entries.booster, far, imp), false);
  assert.deepEqual(entries.booster.groups.map(g => g.visible), [false, false, false]);
  assert.equal(imp.visible, true);
  for (const kind of ['booster', 'upper', 'fairing-a', 'fairing-b', 'droneship', 'pad', 'gse']) assert(LOD_KINDS[kind].radius > 0);
  disposeImpostor(imp);
  model.dispose();
});
