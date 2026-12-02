import {advanceFailure} from './failure-sim.js';
import {detach,rotate,attitude,activePosition,bodyOrigin,clearance,shiftOrigin} from './staging.js';
import {engineState,ENGINE,VACUUM_ENGINE} from './engine.js';
import {Recorder} from './sim/recorder.js';
import {recordLegacy} from './sim/legacy-bridge.js';
import {createMissionSim,startMissionSim,stepMissionSim,latchMissionSim,padPose,entity,MISSION_PAYLOAD} from './sim/mission-sim.js';
import {nozzleAt} from './sim/propulsion.js';
import {buildFlightView} from './sim/view.js';
import {createRenderOrigin,updateOrigin,toLocalDouble,staticWorldOffset,staticWorldQuaternion,staticWorldDistance} from './sim/render-origin.js';
import {PAD_FRAME,ecefToGeodetic} from './sim/geo.js';
import {rngStreams} from './scenarios.js';
// SI units throughout. Fictional vehicle; environmental / thermal calculations are not SpaceX data.
const G=9.80665,R=287.05287;
export const STAGES=Object.freeze([{dryMass:26000,propellant:330000,engine:ENGINE},{dryMass:9000,propellant:105000,engine:VACUUM_ENGINE}]);
const PAYLOAD=10000;
const ISA=[{h:0,t:288.15,p:101325,l:-.0065},{h:11000,t:216.65,p:22632.06,l:0},{h:20000,t:216.65,p:5474.889,l:.001},{h:32000,t:228.65,p:868.0187,l:.0028},{h:47000,t:270.65,p:110.9063,l:0},{h:51000,t:270.65,p:66.93887,l:-.0028},{h:71000,t:214.65,p:3.95642,l:-.002}];
export function airAt(altitude,surfaceK=288.15){const h=Math.max(0,altitude);if(h>86000){const base=airAt(86000,surfaceK),temperature=186.87,pressure=base.pressure*Math.exp(-(h-86000)*G/(R*temperature));return {temperature,pressure,density:pressure/(R*temperature),soundSpeed:Math.sqrt(1.4*R*temperature)};}const offset=(surfaceK-288.15)*Math.exp(-h/11000);let b=ISA[0];for(const layer of ISA)if(h>=layer.h)b=layer;const standardT=b.t+b.l*(h-b.h),pressure=b.l===0?b.p*Math.exp(-G*(h-b.h)/(R*b.t)):b.p*Math.pow(standardT/b.t,-G/(R*b.l));const temperature=standardT+offset;return {temperature,pressure,density:pressure/(R*temperature),soundSpeed:Math.sqrt(1.4*R*temperature)};}
export function createFlight(rng=Math.random,weather={temperature:288.15,wind:8},vehicle=null){const stages=vehicle?.stages??STAGES,sides=vehicle?.sides??[],payload=vehicle?.payload??PAYLOAD;const s={vehicleHeight:vehicle?.height,vehicleId:vehicle?.id??'fictional',stages,payload,sides,sidePropellant:sides.map(()=>0),dropped:[],stageClock:0,crossrange:0,vCross:0,lastSeparation:null,time:0,phase:'loading',loadTime:0,virtualLoadSeconds:0,height:0,downrange:0,vx:0,vy:0,wind:weather.wind,temperature:weather.temperature,tankTemperature:weather.temperature,loaded:0,propellant:0,boiloff:0,mass:45000,heading:(rng()-.5)*.3,turn:.85+rng()*.3,ended:false,engine:engineState(101325,0,0,false),thrustAngle:0,stage:0,separated:false,stagePropellant:stages.map(()=>0),events:[],telemetry:new Recorder(),cutoffTime:null,separationTime:null,upperIgnitionTime:null,upperCutoffTime:null,booster:null};if(vehicle?.id==='falcon9')attachMission(s,rng,weather);return s;}
function load(s,dt){s.loadTime+=dt;let remaining=dt*240;s.virtualLoadSeconds+=remaining;while(remaining>0){const step=Math.min(1,remaining);remaining-=step;const ambientHeat=600*(s.temperature-s.tankTemperature)+18000;const coolantHeat=Math.max(0,80000*(s.tankTemperature-90.2));s.tankTemperature+=(ambientHeat-coolantHeat)/(6000*900)*step;const capacity=s.stages.reduce((a,b)=>a+b.propellant,0)+s.sides.reduce((a,b)=>a+b.propellant,0);const wet=s.loaded/capacity;const heatToLiquid=(180*(s.temperature-90.2)+12000)*wet;const boil=heatToLiquid/213000*step;s.boiloff+=boil;if(s.tankTemperature<108)s.loaded=Math.min(capacity,Math.max(0,s.loaded+165*(capacity/435000)*step-boil));}const capacity=s.stages.reduce((a,b)=>a+b.propellant,0)+s.sides.reduce((a,b)=>a+b.propellant,0);s.stagePropellant=s.stages.map(v=>s.loaded*v.propellant/capacity);s.sidePropellant=s.sides.map(v=>s.loaded*v.propellant/capacity);updateMass(s);if(s.loaded>=capacity-.01&&s.tankTemperature<93){s.phase='flight';s.events.push({type:'ignition',time:0});}}

function acceleration(s,h,vx,vy,mass,time=s.time,availability=1){const a=airAt(h,s.temperature),mach=Math.hypot(vx-s.wind,vy)/a.soundSpeed;const cd=.22+.23*Math.exp(-Math.pow((mach-1.05)/.3,2))+.08/(1+mach);const speed=Math.hypot(vx-s.wind,vy),drag=.5*a.density*speed*cd*11.5/mass;const angle=s.thrustAngle,thrust=(engineAt(s,a.pressure,time).thrust+sideThrust(s,a.pressure,time))*availability;return [Math.sin(angle)*thrust/mass-(vx-s.wind)*drag,Math.cos(angle)*thrust/mass-G*Math.pow(6371000/(6371000+h),2)-vy*drag];}

function engineAt(s,pressure,time){const enabled=s.phase==='flight'||s.phase==='upper-stage';const elapsed=time-s.stageClock;return engineState(pressure,elapsed,s.stagePropellant[s.stage],enabled,s.stages[s.stage].engine);}
function atmospherePressure(s){return airAt(s.height,s.temperature).pressure;}
function sideThrust(s,pressure,time){return s.stage===0?s.sides.reduce((total,v,i)=>total+engineState(pressure,time,s.sidePropellant[i],true,v.engine).thrust,0):0;}
function updateMass(s){s.propellant=s.stagePropellant.reduce((a,b)=>a+b,0)+s.sidePropellant.reduce((a,b)=>a+b,0);s.mass=s.payload+s.stages.slice(s.stage).reduce((a,b,i)=>a+b.dryMass+s.stagePropellant[i+s.stage],0)+s.sides.reduce((a,b,i)=>a+(s.dropped.some(d=>d.id==='side'+i)?0:b.dryMass+s.sidePropellant[i]),0);}
function event(s,type){s.events.push({type,time:s.time});}
function boosterStep(s,dt){for(const b of s.dropped){if(b.position[1]<=0)continue;const a=airAt(b.position[1],s.temperature),wind=[s.wind*Math.cos(s.heading),0,s.wind*Math.sin(s.heading)],rel=b.velocity.map((v,i)=>v-wind[i]),speed=Math.hypot(...rel),drag=.5*a.density*speed*.75*11.5/b.mass;for(let i=0;i<3;i++)b.velocity[i]-=rel[i]*drag*dt;b.velocity[1]-=G*Math.pow(6371000/(6371000+b.position[1]),2)*dt;for(let i=0;i<3;i++)b.position[i]+=b.velocity[i]*dt;b.position[1]=Math.max(0,b.position[1]);b.height=bodyOrigin(b,s.time)[1];b.downrange=b.position[0]*Math.cos(s.heading)+b.position[2]*Math.sin(s.heading);b.vx=b.velocity[0]*Math.cos(s.heading)+b.velocity[2]*Math.sin(s.heading);b.vy=b.velocity[1];}}
function stepFlight(s,dt){if(s.sim)return stepMission(s,dt);if(s.ended)return s;if(s.failure)return advanceFailure(s,dt);if(s.phase==='loading'){load(s,dt);return s;}
const startTime=s.time;s.time+=dt;
if(s.phase==='coast'&&s.time-s.cutoffTime>=1.8){
const previousStage=s.stage,definition=s.stages[previousStage],offset=definition.offset??52,normalLocal=definition.separation==='tank'?[0,0,1]:[0,1,0],normal=rotate(attitude(s.thrustAngle,s.heading),normalLocal),droppedMass=definition.dryMass+s.stagePropellant[previousStage];const retained=s.mass-droppedMass;
const dropped=detach(s,{id:'stage'+previousStage,mass:droppedMass,retainedMass:retained,center:definition.centerOfMass??[0,Math.max(12,offset*.5),0],normal:normalLocal,speed:2.2*droppedMass/s.mass,spin:definition.separation==='tank'?[.004,.002,-.003]:[.005,-.002,.004]});s.dropped.push(dropped);s.booster??=dropped;s.separated=true;s.stage++;s.separationTime=s.time;s.phase='separation';shiftOrigin(s,[0,offset,0]);s.lastSeparation={body:dropped,normal,initialGap:definition.separation==='tank'?0:offset};updateMass(s);event(s,previousStage===0?'separation':'stage-'+(previousStage+1)+'-separation');}
if(s.phase==='separation'&&s.time-s.separationTime>=2.2&&clearance(s,s.lastSeparation.body,s.lastSeparation.normal,s.lastSeparation.initialGap)>=4){s.upperIgnitionTime=s.time;s.stageClock=s.time;s.phase='upper-stage';event(s,s.stage===1?'upper-ignition':'stage-'+(s.stage+1)+'-ignition');}
const engine=engineAt(s,airAt(s.height,s.temperature).pressure,startTime+dt*.5),available=s.stagePropellant[s.stage];const burn=Math.min(available,engine.massFlow*dt);let sideBurn=0;if(s.stage===0)s.sides.forEach((v,i)=>{const e=engineState(atmospherePressure(s),startTime+dt*.5,s.sidePropellant[i],true,v.engine);const burned=Math.min(s.sidePropellant[i],e.massFlow*dt);s.sidePropellant[i]-=burned;sideBurn+=burned;});const m=s.mass-(burn+sideBurn)*.5,availability=engine.massFlow>0?burn/(engine.massFlow*dt):(sideBurn>0?1:0);
if(s.height>0||engine.thrust+sideThrust(s,atmospherePressure(s),s.time)>m*G){const k1=acceleration(s,s.height,s.vx,s.vy,m,startTime,availability),k2=acceleration(s,s.height+s.vy*dt*.5,s.vx+k1[0]*dt*.5,s.vy+k1[1]*dt*.5,m,startTime+dt*.5,availability),k3=acceleration(s,s.height+(s.vy+k1[1]*dt*.5)*dt*.5,s.vx+k2[0]*dt*.5,s.vy+k2[1]*dt*.5,m,startTime+dt*.5,availability),k4=acceleration(s,s.height+(s.vy+k2[1]*dt*.5)*dt,s.vx+k3[0]*dt,s.vy+k3[1]*dt,m,s.time,availability);s.downrange+=dt*(s.vx+(k1[0]+k2[0]+k3[0])*dt/6);s.height=Math.max(0,s.height+dt*(s.vy+(k1[1]+k2[1]+k3[1])*dt/6));s.vx+=dt*(k1[0]+2*k2[0]+2*k3[0]+k4[0])/6;s.vy+=dt*(k1[1]+2*k2[1]+2*k3[1]+k4[1])/6;}
s.crossrange+=(s.vCross??0)*dt;s.stagePropellant[s.stage]-=burn;updateMass(s);
if(s.stagePropellant[s.stage]===0&&s.phase!=='coast'&&s.phase!=='separation'&&s.phase!=='final-coast'){if(s.stage<s.stages.length-1){s.cutoffTime=s.time;s.phase='coast';event(s,s.stage===0?'booster-cutoff':'stage-'+(s.stage+1)+'-cutoff');}else{s.upperCutoffTime=s.time;s.phase='final-coast';event(s,'upper-cutoff');}}
s.sides.forEach((v,i)=>{if(s.sidePropellant[i]===0&&!s.dropped.some(d=>d.id==='side'+i)){const side=v.x<0?-1:1;const d=detach(s,{id:'side'+i,mass:v.dryMass,retainedMass:s.mass-v.dryMass,anchor:[v.x,0,0],center:v.centerOfMass??[0,24,0],normal:[-side,0,0],speed:.8*v.dryMass/(s.mass-v.dryMass),spin:[0,side*.005,side*.012]});s.dropped.push(d);updateMass(s);event(s,'side-'+i+'-separation');}});updateMass(s);
s.engine=engineAt(s,airAt(s.height,s.temperature).pressure,s.time);const pitchRate=.005*s.turn,targetPitch=Math.min(s.stage>0?1.3:.7,Math.max(0,s.time-3)*pitchRate);s.thrustAngle+=Math.max(-pitchRate*dt,Math.min(pitchRate*dt,targetPitch-s.thrustAngle));boosterStep(s,dt);
if(s.upperCutoffTime!==null&&s.time-s.upperCutoffTime>=8){s.ended=true;s.phase='complete';event(s,'complete');}return s;}
/* Facade: advance the legacy model, then record Earth-referenced telemetry for every body. */
export function advanceFlight(s,dt){stepFlight(s,dt);/* After a Falcon 9 failure the legacy failure model owns the state, so it records as before. */if(!s.sim||s.failure)recordLegacy(s.telemetry,s);return s;}

/* Falcon 9: the trajectory comes from the mission sim (dist/sim/mission-sim.js): per-engine thrust and gimbal,
   tanks, mass properties, J2 gravity, winds, aero, attitude control, guidance and the mission sequencer, with
   every body in the ECI World. The legacy fields below are filled from it every step for existing consumers.
   Loading keeps the legacy thermal load() model; the loaded state is handed to the sim at ignition. */
const COUNTDOWN_EVENTS=new Set(['health-check','holddown-release','hold-hold-hold','scrub']);
function attachMission(s,rng,weather){/* Seed from the two draws createFlight already made, so later draws from the shared rng are unchanged. */const seed=(Math.floor((s.heading/.3+.5)*4294967296)^Math.imul(Math.floor((s.turn-.85)/.3*4294967296),2654435761))>>>0,sim=createMissionSim({streams:rngStreams(seed),weather,recorder:s.telemetry,payloadMass:MISSION_PAYLOAD});s.sim=sim;s.seed=seed;s.payload=MISSION_PAYLOAD;s.mission=sim.target;s.engines=[];s.simEvents=0;
/* Legacy heading (+x east, +z south) from the guidance launch azimuth (radians from north, Earth-relative). */
const az=sim.ascent.azimuth.rotating;s.heading=Math.atan2(-Math.cos(az),Math.sin(az));s.turn=1;
Object.defineProperty(s,'view',{get(){return missionView(s);},enumerable:false,configurable:true});}
function stepMission(s,dt){if(s.ended)return s;const sim=s.sim;if(s.failure){latchMissionSim(sim);s.engines.length=0;return advanceFailure(s,dt);}
if(s.phase==='loading'){load(s,dt);if(s.phase!=='loading'){const capacity=s.stages.reduce((a,b)=>a+b.propellant,0);startMissionSim(sim,{fill:s.loaded/capacity,tankTemperature:s.tankTemperature});syncMission(s);}return s;}
stepMissionSim(sim,dt);syncMission(s);return s;}
function lumpedEngine(states,profile,pa){let thrust=0,flow=0,sum=0,lit=0;for(const e of states){thrust+=e.thrust;flow+=e.nozzle?.massFlow??e.massFlow;/* visual (nozzle-model) flow: launch steam scales with it */sum+=e.throttle;if(e.throttle>0)lit++;}const n=nozzleAt(profile,lit?sum/lit:0,pa);n.throttle=states.length?sum/states.length:0;n.thrust=thrust;n.massFlow=flow;n.engineCount=profile.count;return n;}
function engineViews(s,sim){const specs=sim.vehicle.engines;for(let i=0;i<specs.length;i++){const e=sim.engines[i],sp=specs[i],v=s.engines[i]??(s.engines[i]={gimbal:[0,0],position:[0,0,0]});if(e.nozzle)for(const k in e.nozzle)v[k]=e.nozzle[k];v.id=e.id;v.kind=sp.kind;v.mode=e.mode;v.throttle=e.throttle;v.gimbal[0]=e.gimbal[0];v.gimbal[1]=e.gimbal[1];v.position[0]=sp.position[0];v.position[1]=sp.position[1];v.position[2]=sp.position[2];}s.engines.length=specs.length;}
function legacyKinematics(target,pose,heading){const c=Math.cos(heading),n=Math.sin(heading),p=pose.position,v=pose.velocity;target.height=p[1];target.downrange=p[0]*c+p[2]*n;target.vx=v[0]*c+v[2]*n;target.vy=v[1];return {crossrange:-p[0]*n+p[2]*c,vCross:-v[0]*n+v[2]*c,angle:Math.atan2(pose.axis[0]*c+pose.axis[2]*n,pose.axis[1])};}
function syncMission(s){const sim=s.sim,v=entity(sim,'vehicle'),b=v.body,booster=entity(sim,'stage0'),separated=sim.mission.t.separation!==null&&!!booster;
s.time=sim.world.time;s.stage=separated?1:0;s.separated=separated;if(sim.scrubbed&&!s.ended){s.ended=true;s.scrubbed=true;}
const pose=padPose(sim,b,[0,separated?(s.stages[0].offset??45.5):0,0]),k=legacyKinematics(s,pose,s.heading);s.crossrange=k.crossrange;s.vCross=k.vCross;s.thrustAngle=k.angle;s.mass=b.mass;
const tanks=sim.vehicle.tanks;let pb=0,pu=0,cb=0,cu=0;for(let i=0;i<tanks.length;i++){if(tanks[i].group==='booster'){pb+=sim.tanks[i].mass;cb+=tanks[i].capacity;}else{pu+=sim.tanks[i].mass;cu+=tanks[i].capacity;}}
/* Legacy stage propellant keeps the fleet definition's scale (fraction of each stage's capacity). */
s.stagePropellant[0]=s.stages[0].propellant*pb/cb;s.stagePropellant[1]=s.stages[1].propellant*pu/cu;s.propellant=s.stagePropellant[0]+s.stagePropellant[1];s.loaded=s.propellant;
s.tankTemperature=sim.tanks[tanks.findIndex(t=>t.id==='booster-lox')].wallTemperature;
const live=sim.engines.filter((e,i)=>(sim.vehicle.engines[i].kind==='MVac')===separated);s.engine=lumpedEngine(live,s.stages[s.stage].engine,v.sense.air?.pressure??101325);engineViews(s,sim);
if(booster){let d=s.dropped.find(x=>x.id==='stage0');if(!d){d={id:'stage0',center:[0,0,0],angularVelocity:[0,0,0],created:s.time,heading:s.heading};s.dropped.push(d);s.booster=d;}
const bp=padPose(sim,booster.body),bk=legacyKinematics(d,bp,s.heading);d.mass=booster.body.mass;d.position=bp.position;d.velocity=bp.velocity;d.rotation=bp.quaternion;d.angle=bk.angle;if(!s.lastSeparation)s.lastSeparation={body:d,normal:pose.axis,initialGap:s.stages[0].offset??45.5};}
if(!sim.liftedOff){/* Clamped to the pad: report exact rest (the ECI round trip leaves ~1e-14 m/s of noise, which failure-sim would read as lift-off). */s.height=0;s.downrange=0;s.crossrange=0;s.vx=0;s.vy=0;s.vCross=0;s.thrustAngle=0;}
s.phase=s.scrubbed?'complete':sim.legacyPhase;
for(;s.simEvents<sim.events.length;s.simEvents++){const e=sim.events[s.simEvents];if(e.tMinus!==undefined&&!COUNTDOWN_EVENTS.has(e.type))continue;const ev={...e,time:e.time};delete ev.tMinus;delete ev.simTime;delete ev.realTime;s.events.push(ev);
if(e.type==='booster-cutoff')s.cutoffTime=e.time;else if(e.type==='separation')s.separationTime=e.time;else if(e.type==='upper-ignition'){s.upperIgnitionTime=e.time;s.stageClock=e.time;}else if(e.type==='upper-cutoff')s.upperCutoffTime=e.time;else if(e.type==='complete'){s.ended=true;s.phase='complete';}}
for(let i=s.telemetry.events.length;i<s.events.length;i++)s.telemetry.event(s.events[i]);}
function missionView(s){const sim=s.sim;/* The sim stops at a failure (the legacy failure model takes over), so it has no current view then. */if(!sim.started||s.failure)return null;const focusId=entity(sim,s.focus)?s.focus:'vehicle';if(s.viewCache&&s.viewCache.step===sim.steps&&s.viewCache.focus===focusId)return s.viewCache.view;const c=s.viewCache??(s.viewCache={step:-1,focus:null,view:null,origin:createRenderOrigin(),bodies:[],frame:createFrame()});c.focus=focusId;
updateOrigin(c.origin,{focusEcef:entity(sim,focusId).sense.ecef??null});originFrame(c.frame,c.origin);c.bodies.length=0;for(const e of sim.entities)c.bodies.push({body:e.body,role:e.role,engines:e.engineStates,engineSpecs:e.engineSpecs,tanks:e.tankStates,tankSpecs:e.tankSpecs});
c.view=buildFlightView({world:sim.world,phase:sim.phase,bodies:c.bodies,origin:c.origin,focus:focusId,events:sim.events,surfaceK:sim.temperature,wind:sim.wind.windAt},c.view);c.step=sim.steps;return c.view;}

/* Render frame (floating origin) for renderers, which must not import dist/sim. The scene graph works in
   render-local float32 metres around the origin; the app's camera rig, the volume composite, particles and
   failure effects keep working in the legacy pad frame (+x east, +y up, +z south, doubles in JS).
   - offset/quaternion place the static world root (pad frame -> local, staticWorldOffset/Quaternion); both
     are identity while the focus body is within PAD_RADIUS (5 km) of the pad, so the static world and plates
     are unchanged there.
   - lift is the legacy render convention (sim pad frame 5 m below the render pad frame: `activePosition()+5`)
     in local axes: a body is drawn at view position + lift, and padToLocal maps p -> L(p - lift) + lift.
   - padToLocal/localToPad convert points (double precision through ECEF); padAltitude is the geodetic
     altitude of a pad-frame point; rotatePadToLocal/rotateLocalToPad convert directions.
   Non-Falcon flights and failed flights (no view) get the identity frame. */
const PAD_LIFT=5;
function createFrame(){return {mode:'pad',blend:0,distance:0,staticDistance:0,offset:new Float32Array(3),quaternion:new Float32Array([0,0,0,1]),lift:new Float32Array([0,PAD_LIFT,0]),origin:null,identity:true,
 padToLocal(p,out=[0,0,0]){if(this.identity){out[0]=p[0];out[1]=p[1];out[2]=p[2];return out;}toLocalDouble(this.origin,padToEcef(p),out);out[0]+=this.lift[0];out[1]+=this.lift[1];out[2]+=this.lift[2];return out;},
 localToPad(l,out=[0,0,0]){if(this.identity){out[0]=l[0];out[1]=l[1];out[2]=l[2];return out;}const o=this.origin,m=o.matrix,L=this.lift;l=[l[0]-L[0],l[1]-L[1],l[2]-L[2]];const e=[o.ecef[0]+m[0]*l[0]+m[3]*l[1]+m[6]*l[2],o.ecef[1]+m[1]*l[0]+m[4]*l[1]+m[7]*l[2],o.ecef[2]+m[2]*l[0]+m[5]*l[1]+m[8]*l[2]];return ecefToPad(e,out);},
 rotatePadToLocal(v,out=[0,0,0]){return rotateQ(this.quaternion,v,out,1);},
 rotateLocalToPad(v,out=[0,0,0]){return rotateQ(this.quaternion,v,out,-1);},
 padAltitude(p){if(this.identity&&Math.abs(p[0])+Math.abs(p[2])<2e4)return p[1];return ecefToGeodetic(padToEcef(p)).height;}};}
const IDENTITY_FRAME=createFrame();
function padToEcef(p){const f=PAD_FRAME,o=f.origin,y=p[1]-PAD_LIFT;return [o[0]+f.east[0]*p[0]+f.up[0]*y-f.north[0]*p[2],o[1]+f.east[1]*p[0]+f.up[1]*y-f.north[1]*p[2],o[2]+f.east[2]*p[0]+f.up[2]*y-f.north[2]*p[2]];}
function ecefToPad(e,out){const f=PAD_FRAME,o=f.origin,d=[e[0]-o[0],e[1]-o[1],e[2]-o[2]],dot=a=>a[0]*d[0]+a[1]*d[1]+a[2]*d[2];out[0]=dot(f.east);out[1]=dot(f.up)+PAD_LIFT;out[2]=-dot(f.north);return out;}
function rotateQ(q,v,out,sign){const x=q[0]*sign,y=q[1]*sign,z=q[2]*sign,w=q[3],tx=2*(y*v[2]-z*v[1]),ty=2*(z*v[0]-x*v[2]),tz=2*(x*v[1]-y*v[0]);out[0]=v[0]+w*tx+(y*tz-z*ty);out[1]=v[1]+w*ty+(z*tx-x*tz);out[2]=v[2]+w*tz+(x*ty-y*tx);return out;}
function originFrame(f,o){f.origin=o;f.mode=o.mode;f.blend=o.blend;f.distance=o.distance;f.identity=o.blend<=0;staticWorldQuaternion(o,f.quaternion);rotateQ(f.quaternion,[0,PAD_LIFT,0],f.lift,1);
 /* static root: local = Q*(p - lift) + offset + Q*lift = Q*p + offset; zero in pad mode */
 if(f.identity){f.offset[0]=f.offset[1]=f.offset[2]=0;f.staticDistance=0;f.quaternion[0]=f.quaternion[1]=f.quaternion[2]=0;f.quaternion[3]=1;f.lift[0]=0;f.lift[1]=PAD_LIFT;f.lift[2]=0;}
 else{staticWorldOffset(o,f.offset);f.staticDistance=staticWorldDistance(o);}return f;}
/* The current render frame of a flight (identity before the sim starts, after a failure and for legacy vehicles). */
export function renderFrame(s){const v=s?.sim?s.view:null;return v&&s.viewCache?s.viewCache.frame:IDENTITY_FRAME;}
/* Choose the body the floating origin follows (a FlightView body id; render-only, never touches sim state). */
export function setRenderFocus(s,id){if(s)s.focus=id??'vehicle';return s;}
/* Deterministic re-simulation for the analysis seek: makeRng() must return the rng exactly as it stood when the
   original flight was created (same seed, same draws). Loading and flight both advance in fixed `step`s, as the
   app's SimClock does, so the replay reaches mission time t with the same state. A triggered failure is not replayed. */
export function replayFlight(makeRng,weather,vehicle,t,{step=1/120,progress=null}={}){const f=createFlight(makeRng(),weather,vehicle);let n=0;
 while(f.phase==='loading'&&!f.ended&&n<2e6){advanceFlight(f,step);n++;}
 while(!f.ended&&f.time<t-1e-9){advanceFlight(f,step);if(progress&&++n%600===0)progress(Math.min(1,f.time/Math.max(t,1e-6)));}return f;}
