/* Fault catalogue, injection and latching rules for the causal failure model (Phase 6).

   A fault is a STATE CHANGE on the engineering model: an engine goes to 'failed', a gimbal or fin
   actuator freezes, a tank gets a leak area, a joint loses strength, a leg fails to deploy. Every
   consequence (thrust loss, attitude error, starvation, breakup, tip-over) must come from the
   propulsion, tank, joint, attitude and contact modules that read that state. Nothing here plays
   back an outcome.

   sim = {engines:[EngineState], tanks:[TankState], joints:[JointState], fins:[FinState],
          legs:[LegState], specs:{engines:[EngineSpec], tanks:[TankSpec], joints:[JointSpec],
          fins:[FinSpec], legs:[LegSpec]}, mode?}
   FinState = {id, deflection, command?, stuck}; LegState = {id, deploy (0..1), deployFailed,
   strengthScale}. `mode` is the failure-scenarios.js mode when the vehicle is in a loading or
   proof-test scenario; inert proof-test modes never produce fuel or ignition sources here.

   Extra per-state fields written by this module (ignored by modules that do not know them):
   EngineState.faultLatched, .ignitionFault, .stuckAngle (plus propulsion.js's own ignitionOk=false and
   reason); FinState.stuckAngle; TankState.leakPosition (body frame) and leakY (tanks.js leak height). Fault bookkeeping lives in sim.faultState.

   All constants are illustrative (chosen for plausible behaviour), not measured vehicle limits or
   an accident reconstruction. Randomness comes only from the rng passed in (the 'faults' stream). */
import {sub,dot,cross,length,normalize,scale,add} from './vec.js';

/* Must stay identical to INERT_MODES in failure-sim.js (checked by tests/faults.test.mjs). */
export const INERT_MODES=Object.freeze(['cryo-collapse','bulkhead-blowoff','thrust-puck']);

export const FAULT_CONSTANTS=Object.freeze({
 fratricideProbability:.2,   /* chance an engine loss damages a ring neighbour (illustrative) */
 mainstageThreshold:.85,     /* fraction of nominal chamber pressure counted as mainstage */
 ignitionCeiling:.4,         /* a failed ignition never climbs above this fraction */
 leakArea:[2e-4,3e-3],       /* m^2 */
 jointScale:[.35,.7],        /* damaged joint strengthScale multiplier */
 legScale:[.2,.5],           /* weakened leg strengthScale multiplier */
 fireReach:12,               /* m: leaked vapour within this distance of a running engine ignites */
 vapourFuelPerKg:.6,         /* fluid-source units per kg/s of leaked fuel (matches failure-fluid scale) */
 vapourOxidizerPerKg:.5
});

/* Phase buckets. Mission (Phase 2) and legacy flight.js phase names both map onto them. 'loading'
   belongs to failure-scenarios.js and has no faults here, so those rules are never bypassed. */
const BUCKETS={
 countdown:'pad','terminal-count':'pad',ignition:'pad','pad-ignition':'pad','engine-chill':'pad',
 liftoff:'ascent',flight:'ascent',ascent:'ascent','max-q':'ascent',
 meco:'staging',separation:'staging','stage-separation':'staging',
 'ses-1':'upper','ses-2':'upper','upper-stage':'upper','fairing-separation':'upper',
 'seco-1':'coast','seco-2':'coast',coast:'coast','final-coast':'coast','payload-separation':'coast',
 flip:'boostback',boostback:'boostback',
 'entry-burn':'entry',entry:'entry',
 descent:'descent','aero-descent':'descent',
 'landing-burn':'landing',landing:'landing'
};
export const PHASE_BUCKETS=Object.freeze(['pad','ascent','staging','upper','coast','boostback','entry','descent','landing']);
export function phaseBucket(phase){if(PHASE_BUCKETS.includes(phase))return phase;return BUCKETS[phase]??null;}

const RUNNING=['mainstage'];
const STARTING=['off','chill','ignition','spinup'];

export const FAULTS=Object.freeze([
 {id:'engine-loss',subject:'engine',perEngine:true,title:'Engine loss',
  phases:['pad','ascent','upper','boostback','entry','landing']},
 {id:'ignition-failure',subject:'engine',perEngine:true,title:'Ignition failure',
  phases:['pad','staging','upper','boostback','entry','landing']},
 {id:'stuck-gimbal',subject:'engine',perEngine:true,title:'Stuck engine gimbal',
  phases:['ascent','upper','boostback','entry','landing']},
 {id:'stuck-fin',subject:'fin',title:'Stuck grid fin',
  phases:['entry','descent','landing']},
 {id:'leak',subject:'tank',title:'Propellant tank leak',
  phases:['pad','ascent','staging','upper','coast','boostback','entry','descent']},
 {id:'damaged-joint',subject:'joint',title:'Damaged structural connection',
  phases:['pad','ascent','staging','upper','coast','descent','landing']},
 {id:'leg-failure',subject:'leg',title:'Landing-leg failure',
  phases:['boostback','entry','descent','landing']}
].map(f=>Object.freeze({...f,phases:Object.freeze(f.phases)})));
export const faultById=id=>FAULTS.find(f=>f.id===id)??null;

/* ---------- eligibility (from the view snapshot and phase) ---------- */
function viewEngines(view){return (view?.bodies??[]).flatMap(b=>b.engines??[]);}
function viewFins(view){return (view?.bodies??[]).flatMap(b=>b.fins??[]);}
function viewLegs(view){return (view?.bodies??[]).flatMap(b=>b.legs??[]);}
const inertView=view=>INERT_MODES.includes(view?.failureMode)||view?.operation==='proof-test';

export function eligibleFaults(view,phase=view?.phase){
 const bucket=phaseBucket(phase);if(!bucket||inertView(view))return [];
 const hasBodies=Array.isArray(view?.bodies)&&view.bodies.length>0;
 const engines=viewEngines(view),fins=viewFins(view),legs=viewLegs(view);
 return FAULTS.filter(f=>{
  if(!f.phases.includes(bucket))return false;
  if(!hasBodies)return true;
  switch(f.id){
   case 'engine-loss':return engines.some(e=>RUNNING.includes(e.mode));
   case 'ignition-failure':return engines.some(e=>STARTING.includes(e.mode));
   case 'stuck-gimbal':return engines.some(e=>e.mode!=='failed'&&e.mode!=='off'&&!e.stuck);
   case 'stuck-fin':return fins.some(f=>(f.deploy??0)>0&&!f.stuck);
   case 'leg-failure':return legs.length>0;
   default:return true;
  }
 });
}
/* Seeded pick among eligible faults; an explicit id (e.g. ?fault=) must be eligible. */
export function chooseFault(view,phase,rng,id=null){
 const list=eligibleFaults(view,phase);if(id)return list.find(f=>f.id===id)??null;
 return list.length?list[Math.min(list.length-1,Math.floor(rng()*list.length))]:null;
}

/* ---------- helpers ---------- */
const lerp=([a,b],t)=>a+(b-a)*t;
const pick=(list,rng)=>list[Math.min(list.length-1,Math.floor(rng()*list.length))];
const specOf=(list,id)=>(list??[]).find(s=>s.id===id)??null;
function faultState(sim){return sim.faultState??=({catastrophic:false,reason:null,latched:[],records:[]});}
function zeroEngine(e){e.mode='failed';e.throttle=0;e.throttleCommand=0;e.chamberPressure=0;e.thrust=0;e.massFlow=0;}
export function chamberThreshold(spec,fraction=FAULT_CONSTANTS.mainstageThreshold){return fraction*(spec?.profile?.chamberPressure??9e6);}

/* Engines adjacent on the same stage's ring, ordered by azimuth about the body +y axis. The centre
   engine neighbours every outer engine of its stage. */
export function ringNeighbours(engineSpecs,id){
 const self=specOf(engineSpecs,id);if(!self)return [];
 const outer=engineSpecs.filter(s=>s.group===self.group&&s.ring==='outer');
 if(self.ring!=='outer')return outer.map(s=>s.id);
 if(outer.length<2)return [];
 const sorted=[...outer].sort((a,b)=>Math.atan2(a.position[2],a.position[0])-Math.atan2(b.position[2],b.position[0]));
 const i=sorted.findIndex(s=>s.id===id),n=sorted.length;
 return [...new Set([sorted[(i+n-1)%n].id,sorted[(i+1)%n].id])].filter(x=>x!==id);
}

function engineTargets(sim,fault,modes){
 const specs=sim.specs?.engines??[];
 return sim.engines.filter(e=>modes.includes(e.mode)&&!e.faultLatched&&(!fault.group||specOf(specs,e.id)?.group===fault.group)&&(!fault.target||e.id===fault.target));
}

/* ---------- injection ---------- */
/* fault: a FAULTS entry or id, optionally with {target (state id), group, scale, area, kind,
   fratricide (probability override), time}. Only state changes; returns a record or null when no
   eligible target exists. */
export function injectFault(sim,fault,rng){
 const base=typeof fault==='string'?faultById(fault):faultById(fault?.id);
 if(!base)throw new Error('unknown fault '+(fault?.id??fault));
 const f=typeof fault==='string'?base:{...base,...fault};
 if(INERT_MODES.includes(sim.mode))return null; /* proof tests stay with failure-scenarios.js */
 const fs=faultState(sim),C=FAULT_CONSTANTS;let record=null;
 switch(f.id){
  case 'engine-loss':{
   const list=engineTargets(sim,f,RUNNING);if(!list.length)return null;
   const e=pick(list,rng),roll=rng(),p=f.fratricide??C.fratricideProbability;
   latchEngine(sim,e.id);const damaged=[e.id];
   const near=ringNeighbours(sim.specs?.engines??[],e.id).map(id=>sim.engines.find(x=>x.id===id)).filter(x=>x&&x.mode!=='failed');
   const choice=rng();
   if(roll<p&&near.length){const n=near[Math.min(near.length-1,Math.floor(choice*near.length))];latchEngine(sim,n.id);damaged.push(n.id);}
   record={id:f.id,target:e.id,engines:damaged,fratricide:damaged.length>1,
    label:`Engine ${e.id} lost`+(damaged.length>1?`; neighbour ${damaged[1]} damaged`:'')};
   break;}
  case 'ignition-failure':{
   const list=engineTargets(sim,f,STARTING);if(!list.length)return null;
   const e=pick(list,rng);e.ignitionFault=true;e.ignitionOk=false; /* propulsion.js: chamber pressure never builds, start window then fails it */
   record={id:f.id,target:e.id,engines:[e.id],label:`Engine ${e.id} failed to reach mainstage`};
   break;}
  case 'stuck-gimbal':{
   const list=sim.engines.filter(e=>e.mode!=='failed'&&e.mode!=='off'&&!e.stuck&&(!f.target||e.id===f.target)&&(!f.group||specOf(sim.specs?.engines,e.id)?.group===f.group));
   if(!list.length)return null;
   const e=pick(list,rng);e.stuck=true;e.stuckAngle=[...(e.gimbal??[0,0])];
   record={id:f.id,target:e.id,angle:[...e.stuckAngle],label:`Engine ${e.id} gimbal stuck`};
   break;}
  case 'stuck-fin':{
   const list=(sim.fins??[]).filter(x=>!x.stuck&&(!f.target||x.id===f.target));if(!list.length)return null;
   const x=pick(list,rng);x.stuck=true;x.stuckAngle=x.deflection??0;
   record={id:f.id,target:x.id,angle:x.stuckAngle,label:`Grid fin ${x.id} stuck`};
   break;}
  case 'leak':{
   const list=(sim.tanks??[]).filter(t=>!(t.leakArea>0)&&(!f.target||t.id===f.target)&&(!f.group||specOf(sim.specs?.tanks,t.id)?.group===f.group));
   if(!list.length)return null;
   const t=pick(list,rng),spec=specOf(sim.specs?.tanks,t.id),area=f.area??lerp(C.leakArea,rng()),h=rng(),az=rng()*2*Math.PI;
   t.leakArea=area;
   if(spec){t.leakPosition=[(spec.radius??0)*Math.cos(az),spec.bottomY+(spec.topY-spec.bottomY)*h,(spec.radius??0)*Math.sin(az)];t.leakY=t.leakPosition[1];}
   record={id:f.id,target:t.id,area,position:t.leakPosition?[...t.leakPosition]:null,label:`${spec?.propellant??'Propellant'} tank ${t.id} leaking`};
   break;}
  case 'damaged-joint':{
   const list=(sim.joints??[]).filter(j=>j.state==='intact'&&(!f.target||j.id===f.target));if(!list.length)return null;
   const j=pick(list,rng),k=f.scale??lerp(C.jointScale,rng());
   j.strengthScale=(j.strengthScale??1)*k;
   record={id:f.id,target:j.id,strengthScale:j.strengthScale,label:`Connection ${j.id} damaged`};
   break;}
  case 'leg-failure':{
   const list=(sim.legs??[]).filter(l=>!l.deployFailed&&(!f.target||l.id===f.target));if(!list.length)return null;
   const l=pick(list,rng),r=rng(),kind=f.kind??((l.deploy??0)<1&&r<.5?'deploy':'strength');
   if(kind==='deploy'&&(l.deploy??0)>=1)return null;
   if(kind==='deploy'){l.deployFailed=true;l.deployStuckAt=l.deploy??0;}else l.strengthScale=(l.strengthScale??1)*(f.scale??lerp(C.legScale,rng()));
   record={id:f.id,target:l.id,kind,label:kind==='deploy'?`Leg ${l.id} failed to deploy`:`Leg ${l.id} weakened`};
   break;}
 }
 if(record){record.title=base.title;record.time=f.time??null;fs.records.push(record);}
 return record;
}

/* ---------- latching ---------- */
/* A per-engine fault latches only that engine. */
export function latchEngine(sim,id){const e=sim.engines.find(x=>x.id===id);if(!e)return;zeroEngine(e);e.faultLatched=true;e.reason??='fault';const fs=faultState(sim);if(!fs.latched.includes(id))fs.latched.push(id);}
/* Catastrophic failure, breakup or flight termination: every engine off for good (AGENTS.md:
   powered exhaust stays off after failure). */
export function catastrophicLatch(sim,reason='breakup'){const fs=faultState(sim);fs.catastrophic=true;fs.reason??=reason;for(const e of sim.engines)latchEngine(sim,e.id);return fs;}
export const isLatched=(sim,id)=>!!sim.faultState&&(sim.faultState.catastrophic||sim.faultState.latched.includes(id));

/* Filter a commandEngines() command so latched engines are never started, throttled or gimballed. */
export function guardCommand(sim,command={}){
 const fs=sim.faultState;if(!fs)return command;
 const ok=id=>!isLatched(sim,id),out={...command};
 if(command.start)out.start=command.start.filter(ok);
 if(command.gimbal)out.gimbal=Object.fromEntries(Object.entries(command.gimbal).filter(([id])=>ok(id)));
 if(fs.catastrophic&&'throttle'in command)out.throttle=0;
 return out;
}

/* Re-assert fault state on the engine/fin states. Call after commandEngines and after stepEngines
   (and after the fin actuator step), so no later command or flag can undo a fault. */
export function enforceFaults(sim){
 const specs=sim.specs?.engines??[];
 for(const e of sim.engines){
  if(e.faultLatched||isLatched(sim,e.id)){zeroEngine(e);e.faultLatched=true;continue;}
  if(e.ignitionFault){
   const ceiling=chamberThreshold(specOf(specs,e.id),FAULT_CONSTANTS.ignitionCeiling);
   if(e.chamberPressure>ceiling)e.chamberPressure=ceiling;
   /* The start sequence can never complete: hold the engine out of mainstage and produce no thrust. */
   if(e.mode==='spinup'||e.mode==='mainstage'){e.mode='ignition';e.thrust=0;e.massFlow=0;}
  }
  if(e.stuck&&e.stuckAngle){e.gimbal=[...e.stuckAngle];}
 }
 for(const x of sim.fins??[])if(x.stuck&&x.stuckAngle!==undefined)x.deflection=x.stuckAngle;
 for(const l of sim.legs??[])if(l.deployFailed)l.deploy=Math.min(l.deploy??0,l.deployStuckAt??0);
 return sim;
}

/* Health check for an ignition set: every listed engine above the mainstage chamber-pressure
   threshold. On the pad a miss means abort (clamps stay closed); in flight the burn continues on
   the engines that did light. */
export function ignitionOutcome(sim,{phase,set}){
 const specs=sim.specs?.engines??[],ids=set??sim.engines.map(e=>e.id);
 const lit=ids.filter(id=>{const e=sim.engines.find(x=>x.id===id);return e&&e.mode==='mainstage'&&!e.ignitionFault&&e.chamberPressure>=chamberThreshold(specOf(specs,id));});
 if(lit.length===ids.length)return {action:'nominal',running:lit,missing:[]};
 const missing=ids.filter(id=>!lit.includes(id));
 if(phaseBucket(phase)==='pad')return {action:'pad-abort',running:lit,missing};
 return {action:lit.length?'reduced-set':'no-ignition',running:lit,missing};
}

/* ---------- leak vapour as fire sources ---------- */
/* Fluid-solver source descriptors ({position (body frame), radius, fuel, oxidizer, heat, smoke,
   velocity}) for leaked vapour, the shape failure-fluid.js emits. Leaked RP-1 is fuel, leaked LOX
   oxidizer; vapour only carries ignition heat within fireReach of a running engine. Inert
   proof-test modes never get fuel or ignition sources. */
export function leakFireSources(sim){
 if(INERT_MODES.includes(sim.mode))return [];
 const C=FAULT_CONSTANTS,out=[];
 const hot=sim.engines.filter(e=>e.mode==='mainstage'&&e.thrust>0).map(e=>specOf(sim.specs?.engines,e.id)?.position).filter(Boolean);
 for(const t of sim.tanks??[]){
  if(!(t.leakArea>0)||!(t.leakMassFlow>0)||!t.leakPosition)continue;
  const spec=specOf(sim.specs?.tanks,t.id);if(!spec||(spec.propellant!=='RP-1'&&spec.propellant!=='LOX'))continue;
  const reach=hot.length?Math.min(...hot.map(p=>length(sub(p,t.leakPosition)))):Infinity;
  const ignites=reach<=C.fireReach,fuel=spec.propellant==='RP-1'?t.leakMassFlow*C.vapourFuelPerKg:0,oxidizer=spec.propellant==='LOX'?t.leakMassFlow*C.vapourOxidizerPerKg:0;
  const radial=normalize([t.leakPosition[0],0,t.leakPosition[2]]),outward=length(radial)>0?radial:[1,0,0];
  out.push({tank:t.id,position:[...t.leakPosition],radius:Math.max(.5,Math.sqrt(t.leakArea)*20),fuel,oxidizer,heat:ignites&&fuel>0?1.2:0,smoke:ignites&&fuel>0?.2:0,velocity:scale(outward,4),ignites:ignites&&fuel>0});
 }
 return out;
}

/* ---------- flight termination (AFSS) ---------- */
/* envelope: {origin, up, downrange (unit vectors, same frame as position), maxCrossrange,
   minDownrange?, maxDownrange?, maxAltitude?, maxImpactCrossrange?, gravity?}. Defaults use ENU
   (up +z, downrange +x). Terminates on a breakup event or an envelope breach, including the
   flat-Earth instantaneous impact point leaving the corridor. */
export function afssCheck({position,velocity=[0,0,0],envelope={},breakup=false}){
 if(breakup)return {terminate:true,reason:'breakup'};
 if(!position||position.some(v=>!Number.isFinite(v)))return {terminate:true,reason:'state-invalid'};
 const up=normalize(envelope.up??[0,0,1]),down=normalize(envelope.downrange??[1,0,0]),side=normalize(cross(up,down));
 const rel=sub(position,envelope.origin??[0,0,0]),h=dot(rel,up),x=dot(rel,down),y=dot(rel,side);
 const g=envelope.gravity??9.81,vu=dot(velocity,up),fall=(vu+Math.sqrt(Math.max(0,vu*vu+2*g*Math.max(0,h))))/g;
 const impact=add(rel,scale(velocity,fall)),iy=dot(impact,side),ix=dot(impact,down);
 const detail={crossrange:y,downrange:x,altitude:h,impactCrossrange:iy,impactDownrange:ix};
 if(envelope.maxCrossrange!==undefined&&Math.abs(y)>envelope.maxCrossrange)return {terminate:true,reason:'crossrange',...detail};
 if(envelope.minDownrange!==undefined&&x<envelope.minDownrange)return {terminate:true,reason:'uprange',...detail};
 if(envelope.maxDownrange!==undefined&&x>envelope.maxDownrange)return {terminate:true,reason:'downrange',...detail};
 if(envelope.maxAltitude!==undefined&&h>envelope.maxAltitude)return {terminate:true,reason:'altitude',...detail};
 if(envelope.maxImpactCrossrange!==undefined&&Math.abs(iy)>envelope.maxImpactCrossrange)return {terminate:true,reason:'impact-point',...detail};
 return {terminate:false,reason:null,...detail};
}
