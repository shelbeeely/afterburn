import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';import {gunzipSync} from 'node:zlib';import {createFlight,advanceFlight} from '../dist/flight.js';import {triggerFailure,failureVisual} from '../dist/failure-sim.js';import {FLEET} from '../dist/fleet-data.js';import {activeVelocity} from '../dist/staging.js';
/* Falcon 9 now lifts off at hold-down release, 3 s after the ignition command (countdown terminal count), so 12 s of burn is airborne. */
function burning(vehicle=FLEET[0],seconds=12){const s=createFlight(()=>.5,{temperature:288,wind:8},vehicle);while(s.phase==='loading')advanceFlight(s,1/120);for(let i=0;i<seconds*120;i++)advanceFlight(s,1/120);return s;}
test('failure is inhibited in unprepared warm loading and terminal states, and repeated triggers are idempotent',()=>{const idle=createFlight();assert.equal(triggerFailure(idle),false);const s=burning();assert(triggerFailure(s,()=>.5));const f=s.failure;assert.equal(s.engine.thrust,0);assert.equal(s.engine.massFlow,0);assert.equal(triggerFailure(s),false);assert.equal(s.failure,f);const end=burning();end.ended=true;assert.equal(triggerFailure(end),false);});
test('flight phase selects pad, ascent or staging failures and never resumes propulsion',()=>{for(const [seconds,kind] of [[1,'pad'],[12,'ascent']]){const s=burning(FLEET[0],seconds);assert(triggerFailure(s,()=>.5));assert.equal(s.failure.kind,kind);for(let i=0;i<120*60&&!s.ended;i++){advanceFlight(s,1/120);assert.equal(s.engine.throttle,0);assert.equal(s.engine.massFlow,0);}assert(s.ended);assert(s.failure.broken);assert(failureVisual(s).opacity<.001);assert(s.failure.pieces.every(p=>p.position.every(Number.isFinite)&&p.velocity.every(Number.isFinite)));}const s=burning();s.cutoffTime=s.time;assert(triggerFailure(s));assert.equal(s.failure.kind,'staging');for(let i=0;i<200;i++)advanceFlight(s,1/120);assert(s.events.some(e=>e.type==='failure-joint-rupture'));});
test('fracture fragments inherit motion and vent reactions conserve modeled linear momentum',()=>{const s=burning(FLEET[1],8);let seed=123;const rng=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};triggerFailure(s,rng);while(!s.failure.broken)advanceFlight(s,1/120);const parts=[...s.failure.pieces,...s.failure.fragments];assert.equal(s.failure.pieces.filter(p=>p.index!==undefined||p.side!==undefined).length,4);assert(s.failure.fragments.length>=4);const mass=parts.reduce((n,p)=>n+p.mass,0),mean=[0,0,0];for(const p of parts)for(let i=0;i<3;i++)mean[i]+=p.mass*p.velocity[i]/mass;const inherited=activeVelocity(s);assert(Math.abs(mean[0]-inherited[0])<.2);assert(Math.abs(mean[1]-inherited[1])<.2);assert(new Set(parts.map(p=>p.velocity[0])).size>1);const before=parts.map(p=>p.position.slice());advanceFlight(s,.05);assert(parts.some((p,i)=>p.position[0]!==before[i][0]));});
test('fluid fire cache contains evolving combustion and smoke fields',()=>{
 const root=new URL('../dist/assets/',import.meta.url),meta=JSON.parse(fs.readFileSync(new URL('failure-volume.json',root))),b=gunzipSync(fs.readFileSync(new URL('failure-volume.bin.gz',root)));
 assert.match(meta.source,/Mantaflow/);assert.equal(meta.frames,12);assert.deepEqual(meta.layout,[2,3,2]);assert.equal(b.length,meta.size**3*12*4);
 const heat=[],smoke=[],fuel=[];const N=meta.size,W=N*2,H=N*3;
 for(let f=0;f<12;f++){let h=0,d=0,v=0;for(let z=0;z<N;z++)for(let y=0;y<N;y++)for(let x=0;x<N;x++){const i=(((z+Math.floor(f/6)*N)*H+y+Math.floor(f/2)%3*N)*W+x+f%2*N)*4;d+=b[i];h+=b[i+1];v+=b[i+3];}heat.push(h);smoke.push(d);fuel.push(v);assert(d>100);}
 assert(Math.max(...heat)>10000);assert(heat[11]<Math.max(...heat)*.2,'Flame must decay after fuel supply stops');assert(fuel[11]<Math.max(...fuel)*.2);assert(smoke[11]>0,'Smoke persists after combustion');assert(new Set(smoke).size>8,'Smoke snapshots must evolve throughout the solve');assert(new Set(heat).size>3,'Combustion must evolve before cooling');
});

test('every fleet family develops finite posed structural fragments and completes its failure sequence',()=>{for(const vehicle of FLEET){const s=burning(vehicle,5);assert(triggerFailure(s,()=>.6));for(let i=0;i<120*60&&!s.ended;i++)advanceFlight(s,1/120);assert(s.ended,vehicle.id);assert(s.failure.age<=s.failure.endAge+.01);for(const p of s.failure.pieces){assert(p.position.every(Number.isFinite));assert(p.rotation.every(Number.isFinite));assert(p.angularVelocity.every(Number.isFinite));}assert.equal(s.engine.thrust,0);}});

test('blast audio is scheduled after propagation delay and reset cancels the pending sound',async()=>{const {FailureEffects}=await import('../dist/failure-effects.js'),T=await import('../dist/vendor/three.webgpu.js'),{cloudComposite,atmosphere}=await import('../dist/atmosphere.js');const fx=new FailureEffects(new T.Scene(),cloudComposite(atmosphere().uniforms)),s=burning();triggerFailure(s,()=>.5);let started=null,stopped=false;const node={connect(){},start(t){started=t;},stop(){stopped=true;}},parameter={setValueAtTime(){},linearRampToValueAtTime(){},exponentialRampToValueAtTime(){}};const context={currentTime:10,sampleRate:80,createBuffer(){return{getChannelData(){return new Float32Array(320);}};},createBufferSource(){return node;},createGain(){return{gain:parameter,connect(){}};},createBiquadFilter(){return{frequency:{value:0},connect(){}};},destination:{}};const camera=new T.PerspectiveCamera();camera.position.fromArray(failureVisual(s).origin);camera.position.x+=343;fx.sound(context,camera,s);assert(started>11&&started<12);s.failure.broken=true;s.failure.age=.1;fx.sound(context,camera,s);assert(started>11&&started<11.1);fx.reset();assert(stopped);assert.equal(fx.sounds.length,0);assert.equal(fx.shards.count,0);});

test('pad rupture expands to a ground-anchored catastrophic blast rather than the airborne profile',()=>{const s=burning(FLEET[0],1);triggerFailure(s,()=>.5);const precursor=failureVisual(s);assert.equal(precursor.radius,24);assert(precursor.origin[1]<12);while(!s.failure.broken)advanceFlight(s,1/120);const burst=failureVisual(s);assert(Math.abs(burst.radius-s.failure.fireball.diameter)<1e-9);assert(burst.frame>=.65);assert(burst.origin[1]>=24&&burst.origin[1]<30);assert(burst.seed<0);for(let i=0;i<120*3;i++)advanceFlight(s,1/120);const after=failureVisual(s);assert(after.origin[1]>=burst.origin[1]&&after.origin[1]<24+1);assert(after.frame>burst.frame);while(s.failure.age<s.failure.ruptureTime+s.failure.fireball.duration&&!s.ended)advanceFlight(s,1/120);const lifted=failureVisual(s);assert(lifted.origin[1]>24+.6*s.failure.fireball.diameter,'buoyant lift-off after growth');});

test('failed launch steam freezes at shutdown and fades instead of continuing the powered launch bake',async()=>{const {PadSmoke}=await import('../dist/pad-smoke.js');const smoke=new PadSmoke();await smoke.ready;smoke.useBank({width:2,height:2,depth:2,frames:12,seconds:18},new Uint8Array(96));const s=burning();smoke.update(0,s,{temperature:288});const frame=smoke.frame,opacity=smoke.opacity;triggerFailure(s,()=>.5);smoke.update(0,s,{temperature:288});for(let i=0;i<120*5;i++)advanceFlight(s,1/120);smoke.update(5,s,{temperature:288});assert.equal(smoke.frame,frame);assert(smoke.opacity<opacity*.15);assert.equal(smoke.job,null);smoke.reset();assert.equal(smoke.failureFade,null);assert.equal(smoke.opacity,0);});
test('pad failure follows engine fire and rupture without a premature forced collapse',()=>{const s=burning(FLEET[0],1);triggerFailure(s,()=>.5);assert.equal(s.failure.cause,'engine-system-fire');assert.equal(s.failure.sequence,'engine-fire');assert.equal(s.engine.thrust,0);for(let i=0;i<60;i++)advanceFlight(s,1/120);assert.equal(s.failure.sequence,'engine-fire');assert(!s.failure.broken);while(!s.failure.broken)advanceFlight(s,1/120);assert.equal(s.failure.sequence,'tank-rupture');assert(s.failure.structure.wallTemperature>600);assert(s.failure.ruptureTime>.5);assert.equal(s.engine.massFlow,0);});

test('loading failure profiles distinguish pressure-vessel ignition, leaked fuel fire and inert collapse',()=>{for(const profile of ['pressurization','propellant-leak','cryo-collapse']){const s=createFlight(()=>.5,{temperature:288,wind:8},FLEET[0]),capacity=FLEET[0].stages.reduce((n,p)=>n+p.propellant,0);if(profile==='cryo-collapse'){while(s.tankTemperature>150)advanceFlight(s,1/120);}else while(s.loaded<capacity*.7)advanceFlight(s,1/120);assert.equal(s.phase,'loading');assert(triggerFailure(s,()=>.5,{profile}));assert.equal(s.failure.mode,profile);assert.equal(s.failure.combustive,profile!=='cryo-collapse');assert(!s.events.some(e=>e.type==='ignition'));while(!s.failure.broken)advanceFlight(s,1/120);const v=failureVisual(s);assert.equal(v.combustive,profile!=='cryo-collapse');if(profile==='pressurization')assert(v.origin[1]>50);if(profile==='cryo-collapse'){assert.equal(s.failure.sequence,'pressure-release');assert(s.failure.pieces[0].center[1]<22);}assert.equal(s.engine.thrust,0);}});
test('chilled but unfueled loading selects a noncombustive scenario',()=>{const s=createFlight(()=>.5,{temperature:288,wind:0},FLEET[0]);s.tankTemperature=100;assert(!triggerFailure(s,()=>.5,{profile:'pressurization'}));assert(triggerFailure(s,()=>.5));assert(['cryo-collapse','bulkhead-blowoff','thrust-puck'].includes(s.failure.mode));assert.equal(s.failure.combustive,false);assert.equal(s.failure.testMedium,'inert-cryogen');assert.match(s.failure.label,/modeled on Starship/);});

test('upper-stage rupture releases a connected upper assembly with payload without adding mass',()=>{const s=createFlight(()=>.5,{temperature:288,wind:0},FLEET[0]),capacity=FLEET[0].stages.reduce((n,p)=>n+p.propellant,0);while(s.loaded<capacity*.7)advanceFlight(s,1/120);const mass=s.mass;triggerFailure(s,()=>.5,{profile:'pressurization'});const payload=s.failure.pieces.find(p=>p.fragment==='payload');assert(payload);assert.equal(payload.mass,s.payload);assert(Math.abs(s.failure.pieces.reduce((n,p)=>n+p.mass,0)-mass)<.0001);while(!s.failure.broken)advanceFlight(s,1/120);const height=payload.position[1];for(let i=0;i<120;i++)advanceFlight(s,1/120);assert(payload.position[1]<height-4);assert.equal(s.engine.thrust,0);});
test('launch preparation reports a missing fluid cache before revealing the scene',async()=>{
 const {prewarmLaunch}=await import('../dist/prewarm.js');
 await assert.rejects(()=>prewarmLaunch({renderer:{compileAsync(){}},fleet:{ready:Promise.resolve()},padSmoke:{ready:Promise.resolve()},failureFx:{ready:Promise.resolve(),volumeError:new Error('Missing cache')},post:{uniforms:{detailVolume:{value:{}}}}}),/Fire simulation could not load/);
});
function preparedPad(profile){const s=createFlight(()=>.5,{temperature:288,wind:8},FLEET[0]);if(profile==='cryo-collapse')s.tankTemperature=100;else{const capacity=s.stages.reduce((n,p)=>n+p.propellant,0);while(s.loaded<capacity*.7)advanceFlight(s,1/120);}let seed=987;const rng=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};assert(triggerFailure(s,rng,{profile}));return s;}
test('pad supports hold the original pose until rupture without gravity drift or forced tilt',()=>{
 for(const profile of ['pressurization','propellant-leak','cryo-collapse']){
  const s=preparedPad(profile),pose=[s.height,s.downrange,s.crossrange,s.thrustAngle];assert(s.failure.padSupported);assert.equal(s.failure.mountState,'intact');
  while(s.failure.structure.damage<.3&&!s.failure.broken){advanceFlight(s,1/120);assert.deepEqual([s.height,s.downrange,s.crossrange,s.thrustAngle],pose);assert.equal(s.vy,0);assert(!s.failure.broken);assert(!s.events.some(e=>e.type==='failure-supports-lost'));}
 }
});
test('upper rupture preserves the supported lower stage while the detached payload falls',async()=>{
 const s=preparedPad('pressurization');while(!s.failure.broken)advanceFlight(s,1/120);
 const lower=s.failure.pieces.find(p=>p.index===0),upper=s.failure.pieces.find(p=>p.index===1),payload=s.failure.pieces.find(p=>p.fragment);
 assert(lower.supported);assert.equal(lower.supportParent,'pad');assert(!lower.destroyed);assert(upper.ruptured);assert(!upper.destroyed);assert(!payload.supported);assert(Math.hypot(...payload.angularVelocity)>0&&Math.hypot(...payload.angularVelocity)<.15);assert.equal(payload.attachedTo,'upper-structure');assert(Math.hypot(payload.velocity[0],payload.velocity[2])<=1.3);
 const position=[...lower.position],height=payload.position[1];for(let i=0;i<360;i++)advanceFlight(s,1/120);
 assert.deepEqual(lower.position,position);assert.deepEqual(lower.angularVelocity,[0,0,0]);assert(payload.position[1]<height-4);assert.equal(s.failure.mountState,'intact');
 const {FleetVehicle}=await import('../dist/vehicles.js'),T=await import('../dist/vendor/three.webgpu.js');const view=new FleetVehicle(new T.Scene(),true);view.configure(FLEET[0]);await view.ready;view.update(s,new T.PerspectiveCamera(),s.time,0);assert(view.groups[0].visible,'Surviving base must not disappear on a timer');assert(view.groups[1].visible);assert(view.fractures.active);assert(view.fractures.layouts[1].originals.every(p=>!p.object.visible));assert(view.fractures.layouts[1].parts[1].parent===view.fractures.upperRoot);
});
test('base shell rupture preserves hold-downs and releases only the upper load path',()=>{
 const s=preparedPad('propellant-leak');while(!s.failure.broken)advanceFlight(s,1/120);
 assert.equal(s.failure.mountState,'intact');assert.equal(s.events.filter(e=>e.type==='failure-supports-lost').length,1);
 const lower=s.failure.pieces.find(p=>p.index===0),upper=s.failure.pieces.find(p=>p.index===1);assert(lower.ruptured);assert(lower.supported);assert(!lower.destroyed);assert(!upper.supported);assert.equal(upper.attachedTo,'upper-structure');assert(Math.hypot(...upper.angularVelocity)<.15);const y=upper.position[1];for(let i=0;i<120;i++)advanceFlight(s,1/120);assert(upper.position[1]<y-4);
});
test('cold buckling retains pad and stack supports instead of ejecting intact stages',()=>{
 const s=preparedPad('cryo-collapse');while(!s.failure.broken)advanceFlight(s,1/120);const poses=s.failure.pieces.map(p=>[...p.position]);for(let i=0;i<240;i++)advanceFlight(s,1/120);s.failure.pieces.forEach((p,i)=>{assert(p.supported);assert(!p.destroyed);assert.deepEqual(p.position,poses[i]);assert.deepEqual(p.angularVelocity,[0,0,0]);});assert.equal(s.failure.mountState,'intact');
});
test('an already airborne rocket is never reattached to the pad and keeps its attitude until rupture',()=>{
 const s=burning(FLEET[0],1);s.height=2;s.vy=8;s.thrustAngle=.04;triggerFailure(s,()=>.6);assert.equal(s.failure.kind,'pad');assert(!s.failure.padSupported);const height=s.height;for(let i=0;i<30;i++)advanceFlight(s,1/120);assert(s.height>height);assert.equal(s.thrustAngle,.04);assert.equal(s.failure.mountState,'released');
});

test('fluid atlas prioritizes early reaction frames while retaining the final smoke state',()=>{const m=JSON.parse(fs.readFileSync(new URL('../dist/assets/failure-volume.json',import.meta.url)));assert.deepEqual(m.sourceFrames,[3,6,10,14,19,25,32,40,52,66,81,96]);assert.equal(m.statistics.filter(s=>s.flame>1).length,7);assert.equal(m.statistics.at(-1).flame,0);assert.equal(m.size**3*m.frames*4,24576000);});
// Staging faults once chose the most recently dropped core stage, however old or distant:
// in Saturn V's S-II coast that was the S-IC (~220 s earlier) and the fault injected ~4 km/s.
// Contact also used only the axial gap, so Shuttle "struck" a tank that had moved 9 m aside.
function flightUntil(vehicle,predicate,limit=600){const s=createFlight(()=>.5,{temperature:288,wind:8},vehicle);while(s.phase==='loading')advanceFlight(s,1/120);for(let i=0;i<limit*120&&!predicate(s);i++)advanceFlight(s,1/120);assert(predicate(s),'scenario reached');return s;}
const speed=s=>activeVelocity(s);
test('staging fault never targets a stale dropped stage or injects large velocity',()=>{
 const s=flightUntil(FLEET.find(v=>v.id==='saturn-v'),s=>s.stage===1&&s.cutoffTime!==null&&s.time-s.cutoffTime<1);
 const before=speed(s);assert(triggerFailure(s,()=>.5));assert.equal(s.failure.kind,'staging');
 const after=speed(s),dv=Math.hypot(...after.map((v,i)=>v-before[i]));assert(dv<20,`delta-v ${dv}`);assert.notEqual(s.failure.collisionWith,'stage0');assert(s.failure.jointCollapse);
});
test('recontact needs lateral overlap: a tank that moved aside is not struck',()=>{
 const s=flightUntil(FLEET.find(v=>v.id==='shuttle-discovery'),s=>s.dropped.some(d=>d.id==='stage0')&&s.time-s.dropped.find(d=>d.id==='stage0').created>4);
 assert(triggerFailure(s,()=>.5));for(let i=0;i<480;i++)advanceFlight(s,1/120);assert(!s.events.some(e=>e.type==='failure-collision'));
});
test('recontact impulse is shared so modeled linear momentum is conserved',()=>{
 const s=flightUntil(FLEET[0],s=>s.stage===1&&s.dropped.some(d=>d.id==='stage0'));
 const prev=s.dropped.find(d=>d.id==='stage0'),va=speed(s),vp=prev.velocity.slice(),ma=s.mass,mp=prev.mass;
 assert(triggerFailure(s,()=>.5));assert.equal(s.failure.collisionWith,'stage0');
 const da=speed(s).map((v,i)=>v-va[i]),dp=prev.velocity.map((v,i)=>v-vp[i]);
 for(let i=0;i<3;i++)assert(Math.abs(ma*da[i]+mp*dp[i])<1e-6*ma,`axis ${i}`);
 assert(Math.hypot(...da)<10);
});

// Liquid-propellant fireballs were a fixed 130 m (pad) / 70 m (air) box played over 9 s with a
// fixed rise and one sooty look, whatever the vehicle carried. They now follow the Project PYRO
// correlations (D = 3.86 W^0.32 m, t = 0.299 W^0.32 s) for the liquid propellant on board.
test('fireball size, duration, lift-off and look follow the liquid propellant on board',async()=>{
 const {fireballSize,fireballState,propellantInventory,FUEL_LOOK}=await import('../dist/fireball.js');
 const f=fireballSize(105000);assert(Math.abs(f.diameter-3.86*105000**.32)<1e-9);assert(Math.abs(f.duration-.299*105000**.32)<1e-9);
 assert(f.diameter>140&&f.diameter<170&&f.duration>11&&f.duration<13,'upper-stage scale');
 const early=fireballState(f,f.duration*.1),peak=fireballState(f,f.duration/3),end=fireballState(f,f.duration);
 assert(early.diameter<peak.diameter&&Math.abs(peak.diameter-f.diameter)<1e-9);assert(peak.lift<1);assert(Math.abs(end.lift-.75*f.diameter)<1e-6);
 const full=burning(FLEET[0],1),light=burning(FLEET[0],1);light.stagePropellant=light.stagePropellant.map(m=>m*.1);
 triggerFailure(full,()=>.5);triggerFailure(light,()=>.5);
 assert(full.failure.fireball.diameter>light.failure.fireball.diameter*1.9,'10x propellant ~ 2.1x diameter');assert(full.failure.endAge>light.failure.endAge);
 const sls=propellantInventory({...burning(FLEET.find(v=>v.id==='sls'),1)}),falcon=propellantInventory(burning(FLEET[0],1));
 assert(sls.liquid<sls.total,'solid boosters are excluded from the fireball mass');assert(falcon.look.soot>sls.look.soot&&sls.look.albedo>falcon.look.albedo);
 for(const k of ['soot','albedo','flame'])assert.equal(falcon.look[k],FUEL_LOOK.kerosene[k]);assert.deepEqual(falcon.look.tint,[1,1,1]);
 const cold=burning(FLEET[0],1);cold.loaded=0;
});
