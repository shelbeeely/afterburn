import test from 'node:test';import assert from 'node:assert/strict';
import {createFlight,advanceFlight} from '../dist/flight.js';import {triggerFailure,failureVisual} from '../dist/failure-sim.js';import {FLEET} from '../dist/fleet-data.js';
import {SCENARIOS,eligibleScenarios,chooseScenario} from '../dist/failure-scenarios.js';import {fluidPlan} from '../dist/failure-fluid.js';
const capacity=s=>s.stages.reduce((n,p)=>n+p.propellant,0)+s.sides.reduce((n,p)=>n+p.propellant,0);
function loaded(fill,vehicle=FLEET[0]){const s=createFlight(()=>.5,{temperature:288,wind:6},vehicle);while(s.phase==='loading'&&(s.loaded??0)<fill*capacity(s))advanceFlight(s,1/120);return s;}
function proofTest(vehicle=FLEET[0]){const s=createFlight(()=>.5,{temperature:288,wind:6},vehicle);s.tankTemperature=110;return s;}
function run(s,id,seconds=40){assert(triggerFailure(s,()=>.5,{scenario:id}),id);const trace=[];for(let i=0;i<seconds*120&&!s.ended;i++){advanceFlight(s,1/120);if(i%12===0)trace.push({t:s.failure.age,h:s.height,broken:!!s.failure.broken});assert.equal(s.engine.thrust,0);}return trace;}
const finite=s=>[...s.failure.pieces,...s.failure.fragments].every(p=>!p.position||p.position.every(Number.isFinite)&&p.velocity.every(Number.isFinite));

test('eight scenarios, each eligible only in its load state',()=>{
 assert.equal(SCENARIOS.length,8);assert.equal(new Set(SCENARIOS.map(s=>s.id)).size,8);
 const fueled=eligibleScenarios(loaded(.6)).map(s=>s.id),proof=eligibleScenarios(proofTest()).map(s=>s.id);
 assert.deepEqual(proof.sort(),['mk1-bulkhead','sn1-thrust-puck','sn3-underpressure']);
 for(const id of ['amos-6','dragon-helium-line','sn4-umbilical-leak','booster7-base-vapor','ship36-nose-copv'])assert(fueled.includes(id),id);
 const flying=loaded(.6);flying.phase='flight';assert.equal(eligibleScenarios(flying).length,0);
 assert.equal(chooseScenario(proofTest(),()=>.5,'amos-6'),null,'an ineligible explicit scenario is refused');
 assert(SCENARIOS.every(s=>/\d{4}$/.test(s.after)),'each names the event it is modeled on');
});
test('Amos-6: upper-stage vessel failure during loading; the lower stage stays on intact mounts',()=>{
 const s=loaded(.7);run(s,'amos-6');assert(s.ended&&finite(s));assert.equal(s.failure.mode,'pressurization');assert(s.failure.combustive);
 assert(s.failure.lowerAssembly.supported,'hold-downs preserved');assert(!s.failure.upperAssembly.supported);
});
test('Ship 36: the vessel failure starts in the nose, above an upper-tank failure',()=>{
 const a=loaded(.7),b=loaded(.7);triggerFailure(a,()=>.5,{scenario:'amos-6'});triggerFailure(b,()=>.5,{scenario:'ship36-nose-copv'});
 assert(b.failure.originOffset>a.failure.originOffset+5,'nose origin is higher');
});
test('Dragon: a small hypergolic system fails at the payload with an NO2-tinted cloud',()=>{
 const s=loaded(.7),full=loaded(.7);triggerFailure(s,()=>.5,{scenario:'dragon-helium-line'});triggerFailure(full,()=>.5,{scenario:'amos-6'});
 assert(s.failure.inventory.byFuel.hypergolic>0);assert(s.failure.fireball.diameter<full.failure.fireball.diameter*.5,'capsule-scale fireball');
 const tint=s.failure.inventory.look.tint;assert(tint[0]>tint[1]&&tint[1]>tint[2],'orange-brown');assert.equal(fluidPlan(s).params.hypergolic,1);
});
test('Mk1: inert pressure test blows the top bulkhead and head upward',()=>{
 const s=proofTest();run(s,'mk1-bulkhead',20);assert.equal(s.failure.combustive,false);assert(s.failure.blowoffSpeed>3,'blow-off speed '+s.failure.blowoffSpeed);
 assert(s.events.some(e=>e.type==='bulkhead-blowoff'));assert(finite(s));
});
test('SN1: thrust-structure failure lifts the stack off its mounts, then it collapses on landing',()=>{
 const s=proofTest(),trace=run(s,'sn1-thrust-puck',20);assert.equal(s.failure.combustive,false);
 assert(Math.max(...trace.map(p=>p.h))>1.5,'hop height');assert(s.failure.broken);assert(s.events.some(e=>e.type==='landing-collapse'));
});
test('SN3: under-pressurized tank buckles in place without fire',()=>{
 const s=proofTest();run(s,'sn3-underpressure',20);assert.equal(s.failure.mode,'cryo-collapse');assert.equal(s.failure.combustive,false);assert(s.events.some(e=>e.type==='shell-buckling'));
});
test('SN4: leaked vapour ignites at the base and the tanks then rupture',()=>{
 const s=loaded(.7);triggerFailure(s,()=>.5,{scenario:'sn4-umbilical-leak'});assert.equal(s.failure.mode,'propellant-leak');assert(s.failure.originOffset<20,'starts low');
 const plan=fluidPlan(s),r=s.failure.ruptureTime??s.failure.delay;assert(plan.sourcesAt(r+.3).some(x=>x.oxidizer>0),'tank rupture follows ignition');
});
test('Booster 7: base vapour deflagration damages the aft skirt but the vehicle stays standing',()=>{
 const s=loaded(.7);run(s,'booster7-base-vapor',30);assert(s.ended&&finite(s));
 assert(!s.failure.broken,'no load-path failure');assert.equal(s.failure.structure.released.size,2);assert.equal(s.failure.mountState,'intact');
 const plan=fluidPlan(s);assert(plan.sourcesAt(1).some(x=>x.fuel>0&&x.position[1]<5&&(x.heat??0)<=0),'unlit vapour pools under the base');
});
test('replay controls accept a scenario id',async()=>{const {replayOptions}=await import('../dist/scenarios.js');assert.equal(replayOptions('?scenario=amos-6').scenario,'amos-6');assert.equal(replayOptions('?scenario=bad id!').scenario,null);});
