import test from 'node:test';import assert from 'node:assert/strict';
import {milestones,stageTelemetry,missionClock,formatClock,dynamicPressure,namesFor,fuelLabel} from '../dist/broadcast-hud.js';
import {FLEET} from '../dist/fleet-data.js';import {triggerFailure} from '../dist/failure-sim.js';import {createFlight,advanceFlight} from '../dist/flight.js';
const fly=(def,seconds,dt=1/30,hook)=>{const f=createFlight(()=>.5,{temperature:288,wind:5},def);const mem={},seen=[];for(let t=0;t<seconds;t+=dt){advanceFlight(f,dt);hook?.(f);const ms=milestones(f,mem);for(const m of ms)if(m.done&&!seen.includes(m.id))seen.push(m.id);}return {f,mem,seen};};
test('milestones confirm from simulated events, in flight order: liftoff, Max-Q, MECO, separation, ignition',()=>{
 const def=FLEET.find(v=>v.id==='falcon9'),{f,mem,seen}=fly(def,420);
 assert.deepEqual(seen.slice(0,2),['liftoff','maxq']);for(const id of ['meco','sep','ign'])assert(seen.includes(id),id+' confirmed');
 assert(seen.indexOf('meco')<seen.indexOf('sep')&&seen.indexOf('sep')<seen.indexOf('ign'),'staging order');
 assert(mem.maxq>20&&mem.maxq<120,'Max-Q at the simulated dynamic-pressure peak: '+mem.maxq);
 assert.equal(milestones(f,mem).find(m=>m.id==='meco').time,f.cutoffTime,'MECO time is the engine shutdown time');
});
test('after an anomaly nothing further confirms, so the overlay never announces a successful flight',()=>{
 const def=FLEET.find(v=>v.id==='falcon9');let failAt=null;
 const {f,mem}=fly(def,300,1/30,f=>{if(f.time>40&&!f.failure&&!failAt){failAt=f.time;assert(triggerFailure(f,()=>.5),'failure triggered');}});
 const ms=milestones(f,mem);assert(ms.find(m=>m.id==='liftoff').done);for(const id of ['meco','sep','ign','seco'])assert(!ms.find(m=>m.id===id).done,id+' must not confirm after the anomaly');
});
test('telemetry: speed in km/h and altitude in km from state, engines and propellant from the vehicle',()=>{
 const def=FLEET.find(v=>v.id==='falcon9'),{f}=fly(def,30);const a=stageTelemetry(f,def,0),b=stageTelemetry(f,def,1);
 assert(Math.abs(a.speed-Math.hypot(f.vx,f.vy)*3.6)<1e-9&&Math.abs(a.altitude-f.height/1000)<1e-12);
 assert.equal(a.engines,9);assert.equal(b.engines,1);assert(a.firing&&!b.firing,'booster firing, upper stage waiting');assert(a.lox<1&&a.lox>0);
 assert.equal(fuelLabel(FLEET.find(v=>v.id==='sls').stages[0].engine),'LH2');assert.equal(a.fuelName,'RP-1');assert.equal(namesFor('saturn-v').stages[0],'S-IC');
});
test('mission clock counts down to ignition in real seconds, then up from it',()=>{
 assert.equal(formatClock({sign:'-',seconds:65.4}),'T− 00:01:05');assert.equal(formatClock({sign:'+',seconds:3725}),'T+ 01:02:05');
 const f=createFlight(()=>.5,{temperature:288,wind:5},FLEET[0]);advanceFlight(f,1/30);const c=missionClock(f);assert.equal(c.sign,'-');
 assert(dynamicPressure({vx:0,vy:300,height:0})>50000);
});
