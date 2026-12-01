// Fleet replay: launches fly Falcon 9 only, and replay controls parse the full-mission parameters.
import test from 'node:test';
import assert from 'node:assert/strict';
import {FLEET,pickVehicle} from '../dist/fleet-data.js';
import {replayOptions,rngStreams,seededRandom} from '../dist/scenarios.js';
import {createFlight,advanceFlight} from '../dist/flight.js';

test('pickVehicle returns Falcon 9 for many seeded draws and after a Falcon 9 launch', () => {
  const draws = [seededRandom(1), seededRandom(0xdeadbeef), Math.random, () => 0, () => 0.999999];
  for (const random of draws) for (let i = 0; i < 500; i++) {
    assert.equal(pickVehicle(random).id, 'falcon9');
    assert.equal(pickVehicle(random, 'falcon9').id, 'falcon9');
  }
  for (const v of FLEET) assert.equal(pickVehicle(() => 0.5, v.id).id, 'falcon9');
});

test('other fleet definitions stay in the repo, untouched, but are not selectable', () => {
  assert.deepEqual(FLEET.map(v => v.id), ['falcon9', 'falcon-heavy', 'saturn-v', 'sls', 'shuttle-discovery', 'shuttle-atlantis']);
});

test('?vehicle= falls back to Falcon 9 for any other id; absent stays null', () => {
  for (const id of ['falcon9', 'saturn-v', 'falcon-heavy', 'sls', 'shuttle-atlantis', 'nope', '', 'BAD ID!'])
    assert.equal(replayOptions('?vehicle=' + encodeURIComponent(id)).vehicle, 'falcon9', id);
  assert.equal(replayOptions('').vehicle, null);
  // The app resolves FLEET.find(v => v.id === replay.vehicle) first: it must always find Falcon 9.
  assert.equal(FLEET.find(v => v.id === replayOptions('?vehicle=saturn-v').vehicle).id, 'falcon9');
});

test('replayOptions parses and validates fault, mission, recovery and analysis', () => {
  const o = replayOptions('?fault=engine-out&mission=gto&recovery=asds&analysis=1');
  assert.equal(o.fault, 'engine-out'); assert.equal(o.mission, 'gto'); assert.equal(o.recovery, 'asds'); assert.equal(o.analysis, true);
  assert.equal(replayOptions('?mission=leo').mission, 'leo');
  for (const r of ['rtls', 'asds', 'expend']) assert.equal(replayOptions('?recovery=' + r).recovery, r);
  for (const bad of ['Engine-Out', 'bad id!', 'a'.repeat(41), '', 'x_y']) assert.equal(replayOptions('?fault=' + encodeURIComponent(bad)).fault, null, bad);
  assert.equal(replayOptions('?fault=' + 'a'.repeat(40)).fault, 'a'.repeat(40));
  for (const bad of ['LEO', 'geo', '', 'leo ']) assert.equal(replayOptions('?mission=' + encodeURIComponent(bad)).mission, null, bad);
  for (const bad of ['RTLS', 'droneship', '', 'expended']) assert.equal(replayOptions('?recovery=' + encodeURIComponent(bad)).recovery, null, bad);
  for (const bad of ['0', 'true', '', '11']) assert.equal(replayOptions('?analysis=' + bad).analysis, false, bad);
  const none = replayOptions('');
  assert.equal(none.fault, null); assert.equal(none.mission, null); assert.equal(none.recovery, null); assert.equal(none.analysis, false);
});

test('existing replay fields are unchanged', () => {
  const o = replayOptions('?diagnostics=1&seed=42&vehicle=falcon9&weather=1&scenario=amos-6');
  assert.deepEqual({diagnostics: o.diagnostics, seed: o.seed, vehicle: o.vehicle, weather: o.weather, scenario: o.scenario}, {diagnostics: true, seed: 42, vehicle: 'falcon9', weather: 1, scenario: 'amos-6'});
  for (const seed of ['-1', 'NaN', '4294967296', '1.4']) assert.equal(replayOptions('?seed=' + seed).seed, null);
  assert.equal(replayOptions('?seed=4294967295').seed, 4294967295);
  assert.equal(replayOptions('?weather=-1').weather, null);
  assert.equal(replayOptions('?scenario=bad id!').scenario, null);
  assert.equal(replayOptions('?diagnostics=0').diagnostics, false);
  const a = rngStreams(7), b = rngStreams(7);
  assert.deepEqual(Array.from({length: 8}, a('faults')), Array.from({length: 8}, b('faults')));
  assert.notEqual(a('weather')(), a('faults')());
});

test('closed loop: replayed launch selection flies a Falcon 9 to completion on every seed', () => {
  // Same resolution the app performs: explicit ?vehicle= first, else pickVehicle avoiding the last id.
  let last = null;
  for (const [seed, query] of [[1, ''], [2, '?vehicle=saturn-v'], [3, '?vehicle=shuttle-discovery'], [4, '']]) {
    const replay = replayOptions('?seed=' + seed + query.replace('?', '&'));
    const random = rngStreams(replay.seed)('vehicle');
    const definition = FLEET.find(v => v.id === replay.vehicle) ?? pickVehicle(random, last);
    assert.equal(definition.id, 'falcon9');
    const s = createFlight(random, {temperature: 288, wind: 10}, definition);
    for (let i = 0; i < 200000 && !s.ended; i++) advanceFlight(s, 1 / 120);
    assert(s.ended);
    assert.equal(s.stage, definition.stages.length - 1);
    assert.equal(s.dropped.length, 1);
    last = definition.id;
  }
});
