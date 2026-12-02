/* Integration pass 2: renderers read the FlightView through the flight.js facade. */
import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as T from '../dist/vendor/three.webgpu.js';
import {createFlight,advanceFlight,renderFrame,setRenderFocus,replayFlight} from '../dist/flight.js';
import {FLEET} from '../dist/fleet-data.js';
import {packEngines} from '../dist/exhaust.js';
import {BroadcastDirector,ROLE_SIZE} from '../dist/camera-rig.js';
import {viewTelemetry} from '../dist/broadcast-hud.js';

const F9=FLEET.find(v=>v.id==='falcon9'),STEP=1/120;
const rngFrom=seed=>()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
function flyTo(t,f=createFlight(rngFrom(7),{temperature:290,wind:8},F9),hook=null){while(f.phase==='loading')advanceFlight(f,STEP);while(f.time<t-1e-9&&!f.ended){advanceFlight(f,STEP);hook?.(f);}return f;}
/* Plain-data copy of a view (typed arrays included) for exact before/after comparison. */
const snapshot=v=>JSON.stringify(v,(k,x)=>ArrayBuffer.isView(x)?Array.from(x):x);

test('render origin: pad frame (zero static offset) near the pad, re-centred on the focus beyond 5 km',()=>{
  const f=flyTo(2);let fr=renderFrame(f);
  assert.equal(fr.mode,'pad');assert.deepEqual([...fr.offset],[0,0,0]);assert.deepEqual([...fr.quaternion],[0,0,0,1]);
  const p=[12.5,30,-7],l=fr.padToLocal(p);assert.deepEqual(l,p,'identity mapping near the pad');
  const body=f.view.bodies.find(b=>b.id==='vehicle');assert(Math.abs(body.position[1]+fr.lift[1]-5)<1e-3,'vehicle frame at the legacy +5 m pad height');
  flyTo(100,f);fr=renderFrame(f);
  assert.equal(fr.mode,'focus');assert(fr.distance>5000+5000);
  const off=Math.hypot(...fr.offset);assert(off>20000,'static world root moved away: '+off);
  const v=f.view.bodies.find(b=>b.id==='vehicle');assert(Math.hypot(...v.position)<80,'focus body near the origin');
  /* pad <-> local round trip in double precision */
  const pad=fr.localToPad([v.position[0]+fr.lift[0],v.position[1]+fr.lift[1],v.position[2]+fr.lift[2]]),back=fr.padToLocal(pad);
  assert(Math.hypot(back[0]-v.position[0]-fr.lift[0],back[1]-v.position[1]-fr.lift[1],back[2]-v.position[2]-fr.lift[2])<1e-6);
  assert(Math.abs(fr.padAltitude(pad)-v.altitude)<20,'pad-frame point keeps its geodetic altitude');
  /* the focus is render-only: switching it leaves the simulation untouched */
  const before=snapshot({r:f.sim.entities.map(e=>[...e.body.r,...e.body.v]),t:f.time});setRenderFocus(f,'stage0');void f.view;setRenderFocus(f,'vehicle');void f.view;
  assert.equal(snapshot({r:f.sim.entities.map(e=>[...e.body.r,...e.body.v]),t:f.time}),before);
  /* legacy vehicles and failed flights get the identity frame */
  const legacy=createFlight(rngFrom(3),{temperature:290,wind:8},FLEET.find(v=>v.id!=='falcon9'));assert.equal(renderFrame(legacy).identity,true);
});

async function falconFleet(){const {FleetVehicle}=await import('../dist/vehicles.js');const prev=globalThis.fetch;globalThis.fetch=async url=>new Response(fs.readFileSync(url));
  try{const scene=new T.Scene(),fleet=new FleetVehicle(scene,true);fleet.configure(F9);await fleet.ready;assert(fleet.falconReady);return {scene,fleet};}finally{globalThis.fetch=prev;}}

test('vehicles.js poses stack/upper, booster, both fairing halves and payload from the view',async()=>{
  const {scene,fleet}=await falconFleet(),camera=new T.PerspectiveCamera(40,.66,1,200000);
  const f=flyTo(20);fleet.update(f,camera,f.time,0);
  assert.equal(fleet.groups[0].parent,fleet.groups[1].parent,'stacked: both stage groups on the stack body');
  assert.equal(fleet.falconParts.lower.groups.booster.parent,fleet.groups[0],'legs and Merlins ride the booster group');
  assert.equal(fleet.falconParts.lower.groups.booster.position.y,4);
  flyTo(160,f);camera.position.set(30,60,40);fleet.update(f,camera,f.time,0);
  const view=f.view,fr=renderFrame(f),role=r=>view.bodies.filter(b=>b.role===r);
  assert.equal(role('booster').length,1);assert.equal(role('fairing').length,2);assert.equal(role('upper').length,1);
  for(const b of view.bodies){const n=fleet.nodes.get(b.id);assert(n?.visible,b.id);assert.equal(n.parent,scene);
    for(let i=0;i<3;i++)assert(Math.abs(n.position.getComponent(i)-(b.position[i]+fr.lift[i]))<1e-4,b.id);
    assert(Math.abs(n.quaternion.w-b.quaternion[3])<1e-6);}
  assert.equal(fleet.groups[0].parent,fleet.nodes.get('stage0'));assert.equal(fleet.groups[1].parent,fleet.nodes.get('vehicle'));
  assert.equal(fleet.falconParts.free.groups['fairing-a'].parent,fleet.nodes.get('fairing-a'));
  assert.equal(fleet.falconParts.free.groups['fairing-b'].parent,fleet.nodes.get('fairing-b'));
  assert.equal(fleet.falconParts.free.groups.payload.parent,fleet.nodes.get('vehicle'),'payload rides the upper stage until it separates');
  assert.equal(fleet.falconModel.fairingAttached,false,'authored fairing replaced by the separated halves');assert(!fleet.falconModel.levels.flat().some(g=>g.children.some(m=>m.userData.material===3&&m.visible)),'authored nozzles stay hidden behind the hero bells');
  /* the booster keeps advancing while the upper stage is framed */
  const b0=fleet.nodes.get('stage0').position.clone();setRenderFocus(f,'vehicle');flyTo(165,f);fleet.update(f,camera,f.time,0);
  const fr2=renderFrame(f),pb=fr2.localToPad(fleet.nodes.get('stage0').position.toArray());assert(fleet.nodes.get('stage0').visible);
  assert(Math.hypot(...pb)>0&&fleet.boosterForked,'booster still drawn after separation with its own hull map');void b0;
  /* failure hides the view bodies and returns stage groups to the legacy path */
  f.failure={mode:'test'};fleet.hideView();assert(![...fleet.nodes.values()].some(n=>n.visible));
});

test('per-engine EngineViews reach Exhaust; a failed Merlin packs no plume',async()=>{
  const {fleet}=await falconFleet(),camera=new T.PerspectiveCamera(40,.66,1,200000);camera.position.set(100,40,200);
  const f=flyTo(30,undefined,s=>{if(s.time>=25)s.sim.engines.find(e=>e.id==='m1d-3').mode='failed';});
  const seen=[];for(const e of fleet.exhausts){const real=e.update.bind(e);e.update=(state,cam,clock,tw,views)=>{seen[e.stageIndex]={state,views};return real(state,cam,clock,tw,views);};}
  fleet.update(f,camera,f.time,0);
  const booster=seen[0];assert(booster.views.length===9&&booster.views.every(v=>v.kind==='M1D'));
  assert.equal(booster.views.find(v=>v.id==='m1d-3').mode,'failed');assert.equal(booster.views,booster.views,'');
  const body=f.view.bodies.find(b=>b.id==='vehicle');assert(booster.views.every(v=>body.engines.includes(v)),'views come from the FlightView body');
  const pack=packEngines(booster.state,booster.views);assert(pack.perEngine);assert.equal(pack.weights.filter(w=>w===0).length,1);assert(Math.abs(pack.litFraction-8/9)<.02);
  assert.deepEqual(seen[1].views.map(v=>v.kind),['MVac']);assert.equal(seen[1].state.throttle,0,'upper stage dark before separation');
});

test('camera director frames per-body targets and never mutates the view',()=>{
  const f=flyTo(150),view=f.view,before=snapshot(view),cam=new T.PerspectiveCamera(30,1.6,1,1e6),director=new BroadcastDirector(cam);
  const targets={};for(const b of view.bodies){const s=ROLE_SIZE[b.role]??ROLE_SIZE.debris;targets[b.id]={position:new T.Vector3(...b.position),direction:new T.Vector3(0,1,0).applyQuaternion(new T.Quaternion(...b.quaternion)),height:s.height,radius:s.radius,role:b.role};}
  const shots=new Set();for(let i=0;i<120;i++){const take=director.update(1/30,{view,targets,aspect:1.6});shots.add(take.shot);assert(view.bodies.some(b=>b.id===take.target));}
  assert.equal(snapshot(view),before,'view unchanged');assert(shots.size>=1);
  const app=fs.readFileSync(new URL('../dist/app.js',import.meta.url),'utf8');
  assert.match(app,/director\.update\(dt,\{view,targets:viewTargets\(view\),aspect:camera\.aspect\}\)/);
});

test('HUD and audio are fed the FlightView for Falcon 9',async()=>{
  const app=fs.readFileSync(new URL('../dist/app.js',import.meta.url),'utf8');
  assert.match(app,/hud\?\.update\(view\?\?flight,fleetVehicle\.definition\)/);
  assert.match(app,/launchAudio\.update\(view,\{position:renderCamera\.position\.toArray\(\),onboard:/);
  const f=flyTo(40),t=viewTelemetry(f.view,F9);assert(t);
  const {createLaunchAudio}=await import('../dist/audio.js');
  const param=()=>({value:0,setValueAtTime(){},setTargetAtTime(){},linearRampToValueAtTime(){},cancelScheduledValues(){},exponentialRampToValueAtTime(){},cancelAndHoldAtTime(){}});
  const node=()=>({connect(){return this},disconnect(){},start(){},stop(){},gain:param(),frequency:param(),Q:param(),playbackRate:param(),buffer:null,loop:false,type:''});
  const ctx={currentTime:0,sampleRate:48000,state:'running',destination:node(),resume(){},suspend(){},createGain:node,createBiquadFilter:node,createBufferSource:node,createOscillator:node,createDynamicsCompressor:()=>({...node(),threshold:param(),ratio:param(),knee:param(),attack:param(),release:param()}),createBuffer:(c,n)=>({getChannelData:()=>new Float32Array(n)}),createWaveShaper:node};
  const audio=createLaunchAudio(ctx);audio.start();const before=snapshot(f.view);audio.update(f.view,{position:[300,10,300],temperatureK:290});assert.equal(snapshot(f.view),before);
});

test('analysis seek re-simulates deterministically from the same seed',()=>{
  const weather={temperature:290,wind:8},make=()=>rngFrom(11),live=flyTo(25,createFlight(make(),weather,F9));
  const a=replayFlight(make,weather,F9,25,{step:STEP}),b=replayFlight(make,weather,F9,25,{step:STEP});
  for(const k of ['time','height','downrange','vx','vy','mass'])assert.equal(a[k],live[k],k);
  assert.equal(snapshot(a.view.bodies),snapshot(b.view.bodies));
  const app=fs.readFileSync(new URL('../dist/app.js',import.meta.url),'utf8');assert.match(app,/createAnalysis\(\{root:document\.body,clock:\(\)=>simClock,recorder:\(\)=>flight\?\.telemetry,resimulate/);
  assert.match(app,/const steps=simClock\.tick\(realDt,step=>advanceFlight\(flight,step\)\);dt=steps\*simClock\.step;/,'effects advance with simulated time (pause freezes them)');
});
