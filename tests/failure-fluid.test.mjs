import test from 'node:test';import assert from 'node:assert/strict';
import {createFlight,advanceFlight} from '../dist/flight.js';import {triggerFailure} from '../dist/failure-sim.js';import {FLEET} from '../dist/fleet-data.js';
import {fluidPlan} from '../dist/failure-fluid.js';import {FLUID_DEFAULTS,fluidGridSize} from '../dist/fluid-sim.js';
function loading(vehicle,fill){const s=createFlight(()=>.5,{temperature:288,wind:8},vehicle);while(s.phase==='loading'&&(s.loaded??0)<fill*s.stages.reduce((n,p)=>n+p.propellant,0))advanceFlight(s,1/120);return s;}
const total=(plan,t,key)=>plan.sourcesAt(t).reduce((n,s)=>n+(s[key]??0),0);
// Inert proof tests must stay noncombustive: no fuel and only cold vapour.
test('inert cryogenic failures release only cold vapour, never fuel',()=>{
 const s=loading(FLEET[0],.0001);s.tankTemperature=120;assert(triggerFailure(s,()=>.5,{profile:'cryo-collapse'}));const plan=fluidPlan(s);
 for(let t=0;t<12;t+=.1){assert.equal(total(plan,t,'fuel'),0);assert(total(plan,t,'heat')<=0);}
 assert(total(plan,s.failure.ruptureTime??s.failure.delay,'smoke')>0);
});
// Upper-stage rupture: premixed burst at the rupture height, a spill that descends, then a pool fire.
test('upper-stage rupture releases premixed propellant, a falling spill and a ground fire',()=>{
 const s=loading(FLEET[0],.7);assert(triggerFailure(s,()=>.5,{profile:'pressurization'}));const plan=fluidPlan(s),r=s.failure.ruptureTime??s.failure.delay;
 const burst=plan.sourcesAt(r+.1);assert(burst.some(x=>x.fuel>0&&x.oxidizer>0&&x.position[1]>40));
 const early=plan.sourcesAt(r+.5).filter(x=>x.velocity?.[1]<0),late=plan.sourcesAt(r+1.5).filter(x=>x.velocity?.[1]<0);
 assert(early.length&&late.length&&late[0].position[1]<early[0].position[1],'spill falls');
 assert(plan.sourcesAt(r+8).some(x=>x.position[1]<10&&x.fuel>0),'pool fire at the base');
 assert(plan.floor&&plan.origin[1]===0&&plan.extent>=2.4*s.failure.fireball.diameter-1e-6);
});
// Leaks accumulate unlit vapour first; ignition and the tank rupture come at the rupture time.
test('a leak accumulates unlit vapour before ignition',()=>{
 const s=loading(FLEET[0],.7);assert(triggerFailure(s,()=>.5,{profile:'propellant-leak'}));const plan=fluidPlan(s),r=s.failure.ruptureTime??s.failure.delay;
 assert(total(plan,r*.5,'fuel')>0&&total(plan,r*.5,'heat')<=0,'no ignition source before the rupture (cold vents only)');assert(total(plan,r+.1,'heat')>0);assert(plan.params.flameSpeed>FLUID_DEFAULTS.flameSpeed);
});
test('solver grid follows the adaptive volume quality',()=>{assert.equal(fluidGridSize(.32),48);assert.equal(fluidGridSize(.5),64);assert.equal(fluidGridSize(.65),80);});
