// Unit 21: per-body camera targets and split-attention directing over a FlightView.
import test from 'node:test';import assert from 'node:assert/strict';
import fs from 'node:fs';import os from 'node:os';import path from 'node:path';import {execFileSync} from 'node:child_process';
import {fileURLToPath,pathToFileURL} from 'node:url';
import * as T from '../dist/vendor/three.webgpu.js';
import {CAMERAS,CAMERA_EV,shotFor,desiredShot,viewEvents,targetsFromView,BroadcastDirector,MIN_SHOT} from '../dist/camera-rig.js';
import {createFlight,advanceFlight} from '../dist/flight.js';import {FLEET} from '../dist/fleet-data.js';import {activePosition} from '../dist/staging.js';

const root=fileURLToPath(new URL('..',import.meta.url));

/* ---- a scripted FlightView timeline (test stand-in for unit 10's view) ----
   liftoff 0, MECO 145, separation 148, SES-1 156, boostback 160-200, fairing 195, entry 380-400,
   landing burn 520, touchdown 530, SECO 540, payload separation 560. */
const EVENTS=[['liftoff',0],['meco',145],['stage-separation',148],['ses-1',156],['boostback-start',160],['fairing-separation',195],
 ['entry-burn',380],['landing-burn',520],['touchdown',530],['seco',540],['payload-separation',560]];
const engines=(n,kind,on)=>Array.from({length:n},(_,i)=>({id:kind+i,kind,mode:on?'mainstage':'off',throttle:on?1:0,gimbal:[0,0],position:[0,0,0]}));
const body=(id,role,position,extra={})=>({id,role,position,quaternion:[0,0,0,1],velocity:[0,0,0],altitude:position[1],speed:0,qbar:0,mach:0,engines:[],legs:[],fins:[],frost:[],vents:[],...extra});
function flightView(t){
 const events=EVENTS.filter(([,time])=>time<=t).map(([type,time])=>({type,time}));
 const alt=t<=0?0:Math.min(200000,30*t*t/2);
 if(t<148){
  const phase=t<0?'countdown':'ascent';
  return {time:t,tMinus:Math.max(0,-t),phase,focus:'stack',events,bodies:[body('stack','stack',[0,alt,0],{engines:engines(9,'M1D',t>=-2&&t<145)})]};
 }
 const boosterAlt=t<200?alt:t<530?Math.max(0,120000-(t-200)*363):0;
 const boosterFiring=(t>=160&&t<200)||(t>=380&&t<400)||(t>=520&&t<530);
 const bodies=[body('b1','booster',[t*40,boosterAlt,0],{engines:engines(9,'M1D',boosterFiring)}),
  body('s2','upper',[t*80,alt+30,0],{engines:engines(1,'MVac',t>=156&&t<540)})];
 if(t>=195)bodies.push(body('fa','fairing-a',[t*80-30,alt+20,8]),body('fb','fairing-b',[t*80-30,alt+20,-8]));
 if(t>=560)bodies.push(body('p1','payload',[t*80+5,alt+45,0]));
 return {time:t,tMinus:0,phase:t<540?'separated':'orbit',focus:'s2',events,bodies};
}
function runs(samples){
 const out=[];for(const s of samples){const last=out.at(-1);if(last&&last.shot===s.shot&&last.target===s.target){last.end=s.time;continue;}out.push({shot:s.shot,target:s.target,start:s.time,end:s.time});}
 return out;
}
function timeline(viewAt,t0,t1,dt){
 const samples=[];let sel=null;
 for(let i=0,t=t0;t<=t1;i++,t=t0+i*dt){sel=shotFor(viewAt(t),sel);samples.push({time:t,shot:sel.shot,target:sel.target});}
 return runs(samples);
}

test('new per-body cameras exist with the entry shape and an exposure setting',()=>{
 for(const name of ['boosterTracker','upperTracker','interstageOnboard','mvacOnboard','fairingCam','droneshipCam','orbitalChase']){
  const c=CAMERAS[name];assert(c,name);assert(['fixed','track','onboard'].includes(c.kind),name);assert.equal(typeof c.focal,'function',name);assert(Number.isFinite(CAMERA_EV[name]),name);
  if(c.kind!=='onboard')assert.equal(typeof c.position,'function',name);if(c.kind==='track')assert(c.mount,name);
 }
 const [x,y,z]=CAMERAS.droneshipCam.position(0,[1000,0,2000]);assert(Math.hypot(x-1000,z-2000)<60&&y<10,'the deck camera sits on the given deck');
});

test('FlightView timeline: split-attention cuts and targets in order, every shot held at least MIN_SHOT',()=>{
 const dt=.1,seq=timeline(flightView,-5,600,dt);
 const at=t=>seq.find(r=>t>=r.start&&t<=r.end);
 const expect=[[-2,'padOverview','stack'],[4,'engineCloseup','stack'],[15,'liftoffTracker','stack'],[60,'ascentTracker','stack'],[146,'stageTracker','stack'],
  [150,'interstageOnboard','s2'],[159,'mvacOnboard','s2'],[165,'boosterTracker','b1'],[172,'mvacOnboard','s2'],[181,'boosterTracker','b1'],
  [199,'fairingCam','fa'],[300,'mvacOnboard','s2'],[385,'boosterTracker','b1'],[525,'droneshipCam','b1'],[550,'orbitalChase','s2'],[580,'orbitalChase','p1']];
 for(const [t,shot,target] of expect){const r=at(t);assert.deepEqual([r.shot,r.target],[shot,target],'t='+t+' '+JSON.stringify(r));}
 /* key cuts land at their events (within the hold) */
 const first=(shot,target)=>seq.find(r=>r.shot===shot&&(target===undefined||r.target===target));
 assert(Math.abs(first('interstageOnboard').start-148)<=dt+1e-9,'cut to the interstage camera at separation');
 assert(first('fairingCam').start>=195&&first('fairingCam').start<=195+MIN_SHOT,'fairing camera at fairing separation');
 assert(first('droneshipCam').start>=520&&first('droneshipCam').start<=520+MIN_SHOT,'deck camera for the landing burn');
 assert(first('orbitalChase','s2').start>=540&&first('orbitalChase','s2').start<=540+MIN_SHOT,'orbital chase after SECO');
 /* split attention: booster and upper alternate between separation and the fairing */
 const between=seq.filter(r=>r.start>=154&&r.start<195).map(r=>r.target);let switches=0;for(let i=1;i<between.length;i++)if(between[i]!==between[i-1])switches++;
 assert(switches>=3,'alternates booster and upper stage: '+between.join(','));
 for(const r of seq.slice(0,-1))assert(r.end+dt-r.start>=MIN_SHOT-1e-6,'shot too short: '+JSON.stringify(r));
});

test('minimum shot duration stops flicker when the inputs flicker',()=>{
 /* booster engines toggling every 0.4 s at low altitude and fairing/entry events crowding each other */
 const view=t=>{const v=flightView(t);if(t>=148){const b=v.bodies[0];b.altitude=4000;b.engines=engines(9,'M1D',Math.floor(t/.4)%2===0);v.events=v.events.filter(e=>!['landing-burn','touchdown','entry-burn'].includes(e.type));}return v;};
 const dt=1/30,seq=timeline(view,140,260,dt);
 assert(seq.length>3,'still cuts');for(const r of seq.slice(0,-1))assert(r.end+dt-r.start>=MIN_SHOT-1e-6,'flicker: '+JSON.stringify(r));
});

test('a vanished target body releases the hold at once',()=>{
 const v=flightView(200),held={shot:'fairingCam',target:'gone',since:199.5};
 const sel=shotFor(v,held);assert.notEqual(sel.target,'gone');assert.equal(sel.since,200);
});

test('event parsing accepts arrays and maps and keeps the earliest time',()=>{
 assert.deepEqual(viewEvents({events:[{type:'SECO',time:9},{name:'seco-1',t:8},'meco',{id:'stage-sep',time:3}]}),{seco:8,separation:3});
 assert.deepEqual(viewEvents({events:{meco:2,'fairing-sep':{time:5}}}),{meco:2,fairing:5});
 assert.deepEqual(viewEvents({}),{});
});

function deepFreeze(o,seen=new Set()){if(o===null||typeof o!=='object'||seen.has(o))return o;seen.add(o);for(const k of Reflect.ownKeys(o))deepFreeze(o[k],seen);return Object.freeze(o);}
const vec3=b=>({position:new T.Vector3().fromArray(b.position),direction:new T.Vector3(0,1,0),height:{booster:47.7,upper:14,stack:70}[b.role]??10,radius:1.83,role:b.role});

test('the director only reads its inputs: deep-frozen views, targets and vehicle survive a full timeline',()=>{
 const camera=new T.PerspectiveCamera(30,9/16,.1,2e6),d=new BroadcastDirector(camera,{seed:4});d.reset(90,4);
 const cuts=[];
 for(let t=-3;t<=600;t+=1/10){
  const view=flightView(t),targets={droneship:{position:new T.Vector3(24000,0,0)}};for(const b of view.bodies)targets[b.id]=vec3(b);
  const vehicle={position:new T.Vector3(0,0,0),direction:new T.Vector3(0,1,0),height:70};
  const before=JSON.stringify([view,targets,vehicle]);deepFreeze(view);deepFreeze(targets);deepFreeze(vehicle);
  const r=d.update(1/10,{view,vehicle,targets,aspect:9/16});
  assert.equal(JSON.stringify([view,targets,vehicle]),before,'inputs unchanged at t='+t);
  assert(camera.position.toArray().every(Number.isFinite)&&Number.isFinite(r.focal),'finite camera at t='+t);
  if(r.cut)cuts.push([r.shot,r.target]);
 }
 assert.deepEqual(cuts.slice(0,6).map(c=>c[0]),['padOverview','engineCloseup','liftoffTracker','ascentTracker','stageTracker','interstageOnboard']);
 assert(cuts.some(c=>c[0]==='droneshipCam'&&c[1]==='b1')&&cuts.some(c=>c[0]==='orbitalChase'&&c[1]==='p1'));
 /* also from bodies alone (no targets map) and with forced shots, still frozen */
 for(const force of [null,'boosterTracker',{shot:'fairingCam',target:'fa'},'interstageOnboard','droneshipCam','orbitalChase','onboard']){
  const view=deepFreeze(flightView(200));const r=d.update(1/30,{view,aspect:9/16,force});
  assert(camera.position.toArray().every(Number.isFinite),String(force));if(force)assert.equal(r.shot,force.shot??force);
 }
});

test('camera choice never feeds back into the sim: following the booster leaves the upper stage identical',()=>{
 /* closed loop: a two-body point-mass stand-in sim publishes a FlightView each step; the director reads it */
 const runSim=director=>{
  const sim={t:148,bodies:[{id:'b1',role:'booster',p:[0,70000,0],v:[1500,900,0],burn:[160,200]},{id:'s2',role:'upper',p:[0,70030,0],v:[2300,1100,0],burn:[156,400]}]};
  for(let i=0;i<120*120;i++){
   const dt=1/120;sim.t+=dt;
   for(const b of sim.bodies){const a=[0,-9.6,0];if(sim.t>=b.burn[0]&&sim.t<b.burn[1])a[0]+=b.role==='upper'?20:-30;for(let k=0;k<3;k++){b.v[k]+=a[k]*dt;b.p[k]+=b.v[k]*dt;}}
   if(director&&i%4===0){
    const view={time:sim.t,tMinus:0,phase:'separated',events:[{type:'separation',time:148}],focus:'b1',
     bodies:sim.bodies.map(b=>({id:b.id,role:b.role,position:b.p,quaternion:[0,0,0,1],velocity:b.v,altitude:b.p[1],engines:engines(1,'x',sim.t>=b.burn[0]&&sim.t<b.burn[1])}))};
    director.update(4/120,{view,aspect:9/16,force:{shot:'boosterTracker',target:'b1'}});
    director.update(0,{view,aspect:9/16}); /* and the automatic split-attention choice */
   }
  }
  return JSON.stringify(sim.bodies.find(b=>b.role==='upper'));
 };
 const director=new BroadcastDirector(new T.PerspectiveCamera(30,9/16,.1,2e6));
 assert.equal(runSim(director),runSim(null));
});

test('desiredShot uses body state when events are missing',()=>{
 const v=flightView(525);v.events=[];assert.deepEqual(desiredShot(v),{shot:'droneshipCam',target:'b1'},'low booster burning = landing burn');
 const w=flightView(170);w.events=[];assert.ok(['mvacOnboard','boosterTracker'].includes(desiredShot(w).shot));
 const ts=targetsFromView({bodies:[{id:'x',role:'upper',position:[1,2,3],quaternion:[0,0,Math.sin(Math.PI/4),Math.cos(Math.PI/4)]}]});
 assert(Math.abs(ts.x.direction.x+1)<1e-9&&ts.x.height===14,'body +y axis rotated by the attitude quaternion');
});

/* ---- legacy: identical to the previous implementation ---- */
function previousImplementation(){
 let source;
 try{
  const commits=execFileSync('git',['log','--format=%H','--','dist/camera-rig.js'],{cwd:root,encoding:'utf8'}).trim().split('\n').filter(Boolean);
  for(const c of commits){const s=execFileSync('git',['show',c+':dist/camera-rig.js'],{cwd:root,encoding:'utf8'});if(!s.includes('desiredShot')){source=s;break;}}
 }catch{return null;}
 if(!source)return null;
 const dir=fs.mkdtempSync(path.join(os.tmpdir(),'camera-rig-prev-')),file=path.join(dir,'camera-rig.prev.mjs');
 fs.writeFileSync(file,source.replace("'./vendor/three.webgpu.js'",JSON.stringify(pathToFileURL(path.join(root,'dist/vendor/three.webgpu.js')).href)));
 return import(pathToFileURL(file).href);
}

test('legacy flight objects get exactly the previous shots and camera',async t=>{
 const prev=await previousImplementation();if(!prev){t.skip('previous camera-rig.js not available from git');return;}
 const definition=FLEET.find(x=>x.id==='falcon9'),flight=createFlight(()=>.5,undefined,definition);
 const camA=new T.PerspectiveCamera(30,9/16,1,2e5),camB=new T.PerspectiveCamera(30,9/16,1,2e5);
 const a=new prev.BroadcastDirector(camA,{seed:3}),b=new BroadcastDirector(camB,{seed:3});a.reset(90,3);b.reset(90,3);
 const seen=new Set();let steps=0;
 for(let i=0;i<120*230;i++){
  advanceFlight(flight,1/120);if(i%4)continue;steps++;
  assert.equal(shotFor(flight),prev.shotFor(flight),'shot at '+flight.time);
  const position=new T.Vector3().fromArray(activePosition(flight)),dir=new T.Vector3(Math.sin(flight.thrustAngle??0),Math.cos(flight.thrustAngle??0),0).normalize();
  const state=()=>({flight,vehicle:{position:position.clone(),direction:dir.clone(),height:definition.height,radius:1.87},aspect:9/16});
  const ra=a.update(1/30,state()),rb=b.update(1/30,state());seen.add(ra.shot);
  assert.deepEqual(rb,ra,'director result at '+flight.time);
  assert.deepEqual(camB.matrixWorld.elements,camA.matrixWorld.elements);assert.deepEqual(camB.projectionMatrix.elements,camA.projectionMatrix.elements);
 }
 /* synthetic legacy objects covering every branch */
 for(const f of [{time:0,phase:'loading'},...[1,4,15,60].map(time=>({time,phase:'flight',separationTime:null,cutoffTime:null})),
  {time:150,phase:'flight',cutoffTime:149,separationTime:null},{time:155,phase:'flight',cutoffTime:149,separationTime:152},{time:165,phase:'flight',cutoffTime:149,separationTime:152},{time:200,phase:'flight',cutoffTime:149,separationTime:152}])
  assert.equal(shotFor(f),prev.shotFor(f));
 assert(steps>1000&&seen.size>=4,'covered several shots: '+[...seen]);
});
