import test from 'node:test';
import assert from 'node:assert/strict';
import {createTankStates, stepTanks, nominalFillRate, tankVolume} from '../dist/sim/tanks.js';

/* Local stand-in specs matching the TankSpec contract (illustrative values). */
const LOX = {id: 'booster-lox', group: 'booster', propellant: 'LOX', capacity: 287000, density: 1141, radius: 1.83, bottomY: 18, topY: 44, nominalPressure: 3.5e5, ventPressure: 4.0e5, burstPressure: 6.0e5};
const RP1 = {id: 'booster-rp1', group: 'booster', propellant: 'RP-1', capacity: 123500, density: 820, radius: 1.83, bottomY: 4, topY: 17, nominalPressure: 3.0e5, ventPressure: 3.4e5, burstPressure: 5.5e5};

/* Closed loop: keep the fill valve open until the tank is full, like the legacy load() step. */
function chillAndFill(ambientK, spec = LOX, limit = 20000) {
  const [s] = createTankStates([spec], ambientK);
  let t = 0, firstFill = null, wallAtFirstFill = null;
  while (s.mass < spec.capacity - 0.01 && t < limit) {
    stepTanks([s], [spec], {dt: 1, fill: {[spec.id]: nominalFillRate(spec)}, ambientK});
    t += 1;
    if (firstFill === null && s.mass > 0) { firstFill = t; wallAtFirstFill = s.wallTemperature; }
  }
  return {s, t, firstFill, wallAtFirstFill};
}

function fullTank(spec, ambientK = 290) {
  const [s] = createTankStates([spec], ambientK);
  s.wallTemperature = 92; s.temperature = PROP_K[spec.propellant]; s.mass = spec.capacity * 0.9;
  stepTanks([s], [spec], {dt: 0.01, ambientK});
  return s;
}
const PROP_K = {LOX: 90.2, 'RP-1': 266};

test('LOX fills only after chilldown, and hotter ambient means more boil-off and a longer fill', () => {
  const cold = chillAndFill(270), hot = chillAndFill(310);
  for (const r of [cold, hot]) {
    assert.ok(r.s.mass >= LOX.capacity - 0.01, 'tank filled');
    assert.ok(r.firstFill > 1, 'no propellant before chilldown');
    assert.ok(r.wallAtFirstFill < 108, `filled at ${r.wallAtFirstFill} K`);
    assert.ok(r.s.wallTemperature < 95 && r.s.temperature <= 90.21);
    assert.equal(r.s.fillFraction, 1);
    assert.ok(Math.abs(r.s.fillHeight - LOX.capacity / LOX.density / (Math.PI * LOX.radius ** 2)) < 1e-6);
  }
  assert.ok(hot.s.boiloff > cold.s.boiloff, 'hotter ambient boils off more');
  assert.ok(hot.t > cold.t, 'hotter ambient takes longer');
  assert.ok(hot.firstFill > cold.firstFill, 'hotter ambient takes longer to chill');
});

test('RP-1 has no chilldown gate and does not boil off', () => {
  const r = chillAndFill(300, RP1);
  assert.equal(r.firstFill, 1);
  assert.equal(r.s.boiloff, 0);
});

test('with pressurization on, venting starts at ventPressure and holds it', () => {
  const s = fullTank(LOX);
  let ventStart = null, maxP = 0;
  for (let i = 0; i < 4000; i++) {
    const before = s.ullagePressure;
    stepTanks([s], [LOX], {dt: 0.5, ambientK: 300, pressurize: true});
    if (ventStart === null && s.ventMassFlow > 0) ventStart = before;
    maxP = Math.max(maxP, s.ullagePressure);
  }
  assert.ok(ventStart !== null, 'relief valve opened');
  assert.ok(ventStart >= LOX.nominalPressure, `vented at ${ventStart}`);
  assert.ok(maxP <= LOX.ventPressure + 1e-6, `pressure held: ${maxP}`);
  assert.ok(Math.abs(s.ullagePressure - LOX.ventPressure) < 1, `held at ${s.ullagePressure}`);
  assert.ok(s.ventMassFlow > 0 && s.overpressure === false);
});

test('causal: a failed relief valve lets pressure exceed ventPressure and burst is flagged', () => {
  const s = fullTank(LOX);
  s.reliefFailed = true;
  let flagged = false;
  for (let i = 0; i < 20000 && !flagged; i++) {
    const r = stepTanks([s], [LOX], {dt: 0.5, ambientK: 300, pressurize: true});
    assert.equal(s.ventMassFlow, 0);
    flagged = r.overpressure.includes(LOX.id);
  }
  assert.ok(s.ullagePressure > LOX.ventPressure);
  assert.ok(flagged && s.overpressure && s.ullagePressure > LOX.burstPressure);
});

test('a leak reduces pressure and mass', () => {
  for (const leakY of [LOX.bottomY, LOX.topY]) {
    const s = fullTank(LOX);
    for (let i = 0; i < 200; i++) stepTanks([s], [LOX], {dt: 0.1, ambientK: 300, pressurize: true});
    const p0 = s.ullagePressure, m0 = s.mass + s.gasMass;
    s.leakArea = 0.01; s.leakY = leakY; s.ventOpen = false;
    for (let i = 0; i < 100; i++) stepTanks([s], [LOX], {dt: 0.1, ambientK: 300, pressurize: false});
    assert.ok(s.leakMassFlow > 0 && s.leaked > 0);
    assert.ok(s.ullagePressure < p0, `pressure ${p0} -> ${s.ullagePressure}`);
    assert.ok(s.mass + s.gasMass < m0);
  }
});

test('engine draw empties a pressurized tank to zero without going negative', () => {
  const lox = fullTank(LOX), rp = fullTank(RP1);
  const draw = {[LOX.id]: 1800, [RP1.id]: 700};
  for (let i = 0; i < 600; i++) stepTanks([lox, rp], [LOX, RP1], {dt: 0.1, ambientK: 300, pressurize: true});
  assert.ok(lox.ullagePressure > 0.99 * LOX.nominalPressure && rp.ullagePressure > 0.99 * RP1.nominalPressure);
  let starved = [], minP = Infinity;
  for (let i = 0; i < 2400; i++) {
    const r = stepTanks([lox, rp], [LOX, RP1], {dt: 1 / 12, draw, ambientK: 300, pressurize: true});
    starved = [...new Set([...starved, ...r.starved])];
    assert.ok(lox.mass >= 0 && rp.mass >= 0);
    if (lox.mass > 0) minP = Math.min(minP, lox.ullagePressure);
  }
  assert.equal(lox.mass, 0); assert.equal(rp.mass, 0);
  assert.equal(lox.fillFraction, 0); assert.equal(lox.fillHeight, 0);
  assert.deepEqual(starved.sort(), [LOX.id, RP1.id].sort());
  assert.ok(minP > 0.8 * LOX.nominalPressure, `regulator kept pressure: ${minP}`);
  assert.ok(lox.ullageVolume <= tankVolume(LOX) + 1e-9);
});

test('an unpressurized tank breathes at ambient through its open vent and vents boil-off', () => {
  const r = chillAndFill(300);
  assert.ok(Math.abs(r.s.ullagePressure - 101325) < 1);
  stepTanks([r.s], [LOX], {dt: 1, ambientK: 300});
  assert.ok(r.s.ventMassFlow > 0);
});

test('a bottom leak in an ambient-pressure tank still drains under liquid head', () => {
  const s = fullTank(RP1);
  s.leakArea = 0.001;
  stepTanks([s], [RP1], {dt: 1, ambientK: 300});
  assert.ok(s.leakMassFlow > 1, `head-driven leak ${s.leakMassFlow}`);
});

test('overpressure inside a step is reported even if pressure falls by its end', () => {
  const s = fullTank(LOX);
  s.reliefFailed = true; s.ventOpen = false;
  s.gasMass *= 8;
  s.leakArea = 0.03; s.leakY = LOX.topY;
  const r = stepTanks([s], [LOX], {dt: 5, ambientK: 300});
  assert.ok(s.ullagePressure < LOX.burstPressure, `end ${s.ullagePressure}`);
  assert.ok(r.overpressure.includes(LOX.id));
});
