import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as THREE from '../dist/vendor/three.webgpu.js';
import {Exhaust,packEngines,plumeRegimes} from '../dist/exhaust.js';
import {engineState,ENGINE,VACUUM_ENGINE} from '../dist/engine.js';
// Legacy uniform values recorded from the pre-change dist/exhaust.js (lumped path) for these three inputs.
const GOLDEN={"sea":{"fuel":0,"exitMach":3.8430877898689824,"ambient":1,"customNozzles":0,"nozzleA":[0,0],"nozzleB":[0,0],"nozzleC":[0,0],"engineCount":9,"nozzleRadius":0.62,"clusterRadius":1.18,"clock":12,"halfSize":[24.550204801447187,82.36437716222848,24.550204801447187],"cameraLocal":[-160,110.36437716222848,300],"power":1,"spread":0.045,"pressureRatio":0.4213149647961651,"exitTemperature":1295.4228528027172,"chamberTemperature":3400,"exhaustVelocity":2763.448703793823,"twilight":0.3,"meshPosition":[0,-80.36437716222848,0],"meshScale":[24.550204801447187,82.36437716222848,24.550204801447187]},"high":{"fuel":0,"exitMach":3.8430877898689824,"ambient":0.007895386133728102,"customNozzles":0,"nozzleA":[0,0],"nozzleB":[0,0],"nozzleC":[0,0],"engineCount":9,"nozzleRadius":0.62,"clusterRadius":1.18,"clock":12,"halfSize":[196.71568917997968,241.16643661641913,196.71568917997968],"cameraLocal":[-160.00000000000003,269.1664366164191,300.00000000000006],"power":1,"spread":0.26374061735477394,"pressureRatio":53.362173509964286,"exitTemperature":1295.4228528027172,"chamberTemperature":3400,"exhaustVelocity":2763.448703793823,"twilight":0.3,"meshPosition":[0,-239.16643661641913,0],"meshScale":[196.71568917997968,241.16643661641913,196.71568917997968]},"mvac":{"fuel":0,"exitMach":4.974191332155751,"ambient":0.000004934616333580064,"customNozzles":0,"nozzleA":[0,0],"nozzleB":[0,0],"nozzleC":[0,0],"engineCount":1,"nozzleRadius":1.45,"clusterRadius":0,"clock":12,"halfSize":[652.0875954741226,420.27800992300524,652.0875954741226],"cameraLocal":[-160,448.2780099230052,300],"power":1,"spread":0.5248766966830881,"pressureRatio":6155.066536924397,"exitTemperature":913.5649996384897,"chamberTemperature":3400,"exhaustVelocity":3003.706798973403,"twilight":0.3,"meshPosition":[0,-418.27800992300524,0],"meshScale":[652.0875954741226,420.27800992300524,652.0875954741226]}};
const cases={sea:engineState(101325,5,Infinity,true,ENGINE),high:engineState(800,90,Infinity,true,ENGINE),mvac:engineState(.5,200,Infinity,true,VACUUM_ENGINE)};
const camera=()=>{const c=new THREE.PerspectiveCamera();c.position.set(-160,30,300);c.updateMatrixWorld();return c;};
const snapshot=e=>{const o={};for(const [n,v] of Object.entries(e.uniforms)){const x=v.value;o[n]=typeof x==='number'?x:x.toArray();}o.meshPosition=e.mesh.position.toArray();o.meshScale=e.mesh.scale.toArray();return o;};
const run=(state,engines,c=camera())=>{const e=new Exhaust(new THREE.Group(),false,2);e.update(state,c,12,.3,engines);return e;};
// Stand-in for the propulsion/FlightView EngineView list: nine M1D on the Falcon octaweb (outer ring r=2.0 at 45 deg, centre).
const octaweb=(mode='mainstage',throttle=1)=>Array.from({length:9},(_,k)=>{const a=k*Math.PI/4,pos=k===8?[0,0,0]:[2*Math.cos(a),0,2*Math.sin(a)];return {...engineState(101325,5,Infinity,true,{...ENGINE,count:1}),id:'m1d-'+k,kind:'M1D',mode,throttle,gimbal:[0,0],position:pos};/* nozzle first, contract fields win (as in sim/view.js) */});
const NEUTRAL={engineWeightA:[1,1,1,1],engineWeightB:[1,1,1,1],engineWeightC:1,engineTiltXA:[0,0,0,0],engineTiltXB:[0,0,0,0],engineTiltZA:[0,0,0,0],engineTiltZB:[0,0,0,0],engineTiltC:[0,0],mergedCenter:[0,0],mergedTilt:[0,0],litFraction:1,vacuum:0,retro:0,crossFlow:[0,0],nozzleGlow:0,nozzleGlowTemperature:0,nozzleExtension:0};

test('absent engines: legacy uniforms and box are identical to the pre-change lumped path, new uniforms neutral',()=>{
  for(const [k,state] of Object.entries(cases))for(const engines of [undefined,[],null]){const got=snapshot(run(state,engines));
    for(const [n,v] of Object.entries(GOLDEN[k]))assert.deepEqual(got[n],v,k+'.'+n);
    for(const [n,v] of Object.entries(NEUTRAL))assert.deepEqual(got[n],v,k+'.'+n);}
});

test('nine EngineViews with one failed: that slot is packed off, cluster thrust centre shifts away from it',()=>{
  const views=octaweb();views[2].mode='failed';const e=run(cases.sea,views),u=e.uniforms;
  assert.equal(u.engineWeightA.value.z,0,'failed engine (slot 2 at 90 deg) dark');
  assert.deepEqual([u.engineWeightA.value.x,u.engineWeightA.value.y,u.engineWeightA.value.w,...u.engineWeightB.value.toArray(),u.engineWeightC.value],[1,1,1,1,1,1,1,1]);
  assert.ok(Math.abs(u.litFraction.value-8/9)<1e-12);assert.ok(u.mergedCenter.value.y<-0.1,'merged centre moves opposite the dead +z engine');
  assert.equal(u.power.value,1);
  for(const mode of ['off','shutdown','failed','chill']){const v=octaweb();v[5].mode=mode;v[5].throttle=1;assert.equal(run(cases.sea,v).uniforms.engineWeightB.value.y,0,mode+' shows no plume');}
});

test('slots follow body-frame position, not list order; throttle and gimbal are per nozzle',()=>{
  const views=octaweb().reverse();views[0].throttle=.5;views[0].gimbal=[.05,-.02];/* reversed: index 0 is the centre engine */
  const p=packEngines(cases.sea,views,1.18);
  assert.equal(p.weights[8],.5);assert.ok(Math.abs(p.tiltX[8]-Math.sin(.05))<1e-12);assert.ok(Math.abs(p.tiltZ[8]-Math.sin(.02))<1e-12);
  assert.deepEqual(p.weights.slice(0,8),[1,1,1,1,1,1,1,1]);
  const nudged=octaweb();nudged[1].position=[2*Math.cos(.80),0,2*Math.sin(.80)];nudged[0].position=[2*Math.cos(.70),0,2*Math.sin(.70)];nudged[0].mode='failed';/* both round to slot 0/1 region; collision goes to the nearest free slot */
  const np=packEngines(cases.sea,nudged,1.18);assert.deepEqual(np.weights,[1,0,1,1,1,1,1,1,1],"failed engine keeps its own slot; the colliding one takes the nearest free slot");
  const five=Array.from({length:5},(_,k)=>({id:'e'+k,kind:'M1D',mode:k===0?'failed':'mainstage',throttle:1,gimbal:[0,0],position:k===0?[0,0,0]:[2*Math.cos((k-1)*Math.PI/2),0,2*Math.sin((k-1)*Math.PI/2)]}));
  assert.deepEqual(packEngines({...cases.sea,engineCount:5},five,1.18).weights.slice(0,5),[1,1,1,1,0],'5-engine centre maps to slot 4 by position');
  const half=packEngines(cases.sea,octaweb('mainstage',.6),1.18);assert.equal(half.power,.6);assert.deepEqual(half.weights,new Array(9).fill(1));
});

test('all engines off, shut down or failed: no plume is drawn even if the lumped throttle is stale',()=>{
  for(const mode of ['off','shutdown','failed']){const e=run(cases.sea,octaweb(mode,1));assert.equal(e.uniforms.power.value,0,mode);}
  /* a zero lumped throttle (failure / inactive stage in vehicles.js) gates lit EngineViews too */
  assert.equal(run({...cases.sea,throttle:0},octaweb()).uniforms.power.value,0);
});

test('regimes are keyed off nozzle/flow state: vacuum widening, retro compression with q-bar, nozzle-extension glow',()=>{
  const mvac=[{id:'mvac',kind:'MVac',mode:'mainstage',throttle:1,gimbal:[0,0],position:[0,0,0]}];
  const lumped=run(cases.mvac),vac=run(cases.mvac,mvac);
  assert.ok(vac.uniforms.vacuum.value>.99);assert.ok(vac.uniforms.halfSize.value.x>lumped.uniforms.halfSize.value.x*1.3,'vacuum plume is much wider');
  assert.equal(run(cases.sea,octaweb()).uniforms.vacuum.value,0,'no vacuum regime at sea level');
  const cold=run(cases.mvac,[{...mvac[0],nozzleHeat:600}]),hot=run(cases.mvac,[{...mvac[0],nozzleHeat:1500}]);
  assert.equal(cold.uniforms.nozzleGlow.value,0);assert.ok(hot.uniforms.nozzleGlow.value>20&&hot.uniforms.nozzleExtension.value>1);
  assert.ok(Math.abs(hot.mesh.position.y+hot.uniforms.halfSize.value.y-(2+hot.uniforms.nozzleExtension.value))<1e-9,'box top covers the extension');
  const entry=(qbar,flowDirection)=>run(cases.high,octaweb().slice(0,3).map(v=>({...v,qbar,flowDirection})));
  const calm=entry(0,[0,1,0]),mid=entry(4000,[0,1,0]),hard=entry(40000,[0,1,0]),ascent=entry(40000,[0,-1,0]);
  assert.equal(calm.uniforms.retro.value,0);assert.ok(Math.abs(mid.uniforms.retro.value-.5)<1e-12);assert.ok(hard.uniforms.retro.value>mid.uniforms.retro.value);
  assert.ok(hard.uniforms.halfSize.value.y<mid.uniforms.halfSize.value.y&&mid.uniforms.halfSize.value.y<calm.uniforms.halfSize.value.y,'plume length compresses with q-bar');
  assert.equal(ascent.uniforms.retro.value,0,'co-flowing air (ascent) is not retro');
  const side=entry(4000,[1,1,0]);assert.ok(side.uniforms.crossFlow.value.x>0);
});

test('appearance never feeds back: inputs are not mutated',()=>{
  const views=octaweb().map(v=>({...v,qbar:3000,flowDirection:[0,1,0],nozzleHeat:1200})),before=JSON.stringify([cases.sea,views]);
  run(cases.sea,views);assert.equal(JSON.stringify([cases.sea,views]),before);
  assert.deepEqual(plumeRegimes(cases.sea,undefined,false),{vacuum:0,retro:0,crossFlow:[0,0],glow:0,glowTemperature:0,extension:0});
});

test('generated WGSL carries the per-engine uniforms; vehicles.js passes views only for the live stage without failure',()=>{
  const ex=JSON.parse(fs.readFileSync(new URL('../dist/gpu/exhaust.json',import.meta.url)));
  for(const n of Object.keys(NEUTRAL))assert.ok(ex.fields.some(f=>f.name===n),n);
  const src=fs.readFileSync(new URL('../dist/vehicles.js',import.meta.url),'utf8');
  assert.match(src,/!flight\.failure&&!this\.propulsionFailed&&e\.stageIndex===flight\.stage&&!d\.sides\.length&&Array\.isArray\(flight\.engines\)/);
  assert.match(src,/e\.update\(state,camera,clock,twilight,views\)/);
});
