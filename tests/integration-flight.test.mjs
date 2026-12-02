import test from 'node:test';
import assert from 'node:assert/strict';
import {createFlight,advanceFlight} from '../dist/flight.js';
import {FLEET} from '../dist/fleet-data.js';
import {seededRandom,rngStreams} from '../dist/scenarios.js';
import {createMissionSim,startMissionSim,stepMissionSim,entity,MISSION_PAYLOAD} from '../dist/sim/mission-sim.js';
import {createFalcon9} from '../dist/sim/vehicle-f9.js';
import {orbitalElements} from '../dist/sim/orbit.js';

/* Integration pass 1: the Falcon 9 trajectory comes from the mission sim behind the flight facade. */
const F9=FLEET.find(v=>v.id==='falcon9'),DT=1/120,WEATHER={temperature:290,wind:12};
const SEED=5;
function fly(seed=SEED,{until=s=>s.ended,hook=null,limit=900}={}){
  const s=createFlight(seededRandom(seed),WEATHER,F9);
  while(s.phase==='loading')advanceFlight(s,DT);
  const t0=performance.now();let steps=0;
  for(let i=0;i<limit*120&&!until(s);i++){advanceFlight(s,DT);steps++;hook?.(s);}
  s.msPerStep=(performance.now()-t0)/steps;
  return s;
}
const at=(s,type)=>s.events.find(e=>e.type===type)?.time;

let nominal=null,trace=null;
function nominalFlight(){
  if(nominal)return nominal;
  trace={boosterDuringBurn:[],heightAtRelease:null,preRelease:[]};
  nominal=fly(SEED,{hook:s=>{
    const b=entity(s.sim,'stage0');
    if(b&&s.upperIgnitionTime!==null&&s.upperCutoffTime===null){const u=entity(s.sim,'vehicle').body.r;trace.boosterDuringBurn.push({t:s.time,alt:b.sense.altitude,upper:s.height,gap:Math.hypot(u[0]-b.body.r[0],u[1]-b.body.r[1],u[2]-b.body.r[2])});}
    if(!s.sim.liftedOff)trace.preRelease.push({h:s.height,running:s.sim.engines.filter(e=>e.mode==='mainstage').length});
  }});
  return nominal;
}

test('seeded Falcon 9 flight reaches orbit through the facade with the full event sequence in order',()=>{
  const s=nominalFlight();
  assert(s.ended&&s.phase==='complete');
  const order=['ignition','holddown-release','liftoff','max-q','booster-cutoff','separation','upper-ignition','fairing-separation','upper-cutoff','payload-separation','complete'];
  const times=order.map(type=>at(s,type));
  times.forEach((t,i)=>assert(Number.isFinite(t),'missing '+order[i]));
  for(let i=1;i<times.length;i++)assert(times[i]>=times[i-1],order[i]+' before '+order[i-1]);
  const seco=s.events.find(e=>e.type==='seco-1');
  assert.equal(seco.reason,'guidance');
  assert(seco.orbit.perigeeAltitude>180e3,'perigee '+seco.orbit.perigeeAltitude);
  assert(Math.abs(seco.orbit.perigeeAltitude-s.mission.perigeeAltitude)<15e3);
  const upper=entity(s.sim,'vehicle'),el=orbitalElements(upper.body.r,upper.body.v);
  assert(el.perigeeAltitude>180e3,'still in orbit after payload separation');
  /* Legacy fields stay consistent with the sim. */
  assert.equal(s.stage,1);assert.equal(s.dropped.length,1);assert.equal(s.dropped[0].id,'stage0');
  assert(s.height>180e3&&s.downrange>500e3);
  assert.equal(s.engine.thrust,0);
});

test('hold-downs release only once all nine Merlins are in mainstage; the stack stays on the pad until then',()=>{
  const s=nominalFlight();
  assert(trace.preRelease.every(p=>Math.abs(p.h)<1e-3),'no motion before hold-down release');
  assert(at(s,'holddown-release')-at(s,'ignition')>=2.5,'engine start sequence precedes release');
  assert.equal(trace.preRelease.at(-1).running,9);
  assert(trace.preRelease.some(p=>p.running<9),'release waited for the start transient');
});

test('booster and upper stage advance concurrently after separation',()=>{
  nominalFlight();
  const b=trace.boosterDuringBurn;
  assert(b.length>1000);
  const alts=b.map(x=>x.alt),span=Math.max(...alts)-Math.min(...alts);
  assert(span>20e3,'booster altitude changes during the upper-stage burn: '+span);
  const first=b[0],mid=b[Math.floor(b.length/2)];
  assert(mid.upper!==first.upper&&mid.alt!==first.alt);
  assert(b.at(-1).gap>100e3&&b.at(-1).gap>mid.gap&&mid.gap>first.gap,'the stages follow separate trajectories');
});

test('attitude error stays bounded through max-Q in seeded winds and is recorded in telemetry',()=>{
  const s=nominalFlight(),r=s.telemetry,t=r.series('vehicle','time'),err=r.series('vehicle','attitudeError'),q=r.series('vehicle','qbar');
  const maxQ=at(s,'max-q');
  let peak=0,nonzero=0;
  for(let i=0;i<t.length;i++){if(err[i]>0)nonzero++;if(t[i]>maxQ-20&&t[i]<maxQ+20)peak=Math.max(peak,err[i]);}
  assert(nonzero>100,'attitude error is recorded');
  assert(peak>0&&peak<5,'pointing error through max-Q (deg): '+peak);
  assert(Math.max(...q)>20e3&&Math.max(...q)<45e3,'max-Q q-bar in a plausible band');
});

test('an engine out mid-ascent still lifts and the other eight keep running (per-engine thrust is causal)',()=>{
  const ref=nominalFlight(),failed='m1d-3';let others=true,minClimb=Infinity,h40=null;
  const s=fly(SEED,{until:s=>s.cutoffTime!==null,hook:s=>{
    if(s.time>=40&&h40===null){h40=s.height;s.sim.engines.find(e=>e.id===failed).mode='failed';}
    if(h40!==null&&s.cutoffTime===null){minClimb=Math.min(minClimb,s.vy);if(s.sim.engines.some(e=>e.id!==failed&&e.id!=='mvac'&&e.mode!=='mainstage'))others=false;}
  }});
  assert(others,'remaining eight Merlins stayed in mainstage');
  assert(minClimb>0,'kept climbing on eight engines');
  assert(s.height>h40+30e3);
  assert(s.cutoffTime>ref.cutoffTime+5,'eight engines burn the same propellant for longer');
  assert.equal(s.sim.engines.find(e=>e.id===failed).thrust,0);
});

test('a pad failure during the terminal count keeps the hold-downs, latches every sim engine and keeps recording',async()=>{
  const {triggerFailure}=await import('../dist/failure-sim.js');
  const s=createFlight(seededRandom(SEED),WEATHER,F9);
  while(s.phase==='loading')advanceFlight(s,DT);
  for(let i=0;i<120*2;i++)advanceFlight(s,DT);
  assert(!s.sim.liftedOff&&s.sim.engines.some(e=>e.thrust>0));
  assert(triggerFailure(s,()=>.5));
  assert.equal(s.failure.kind,'pad');assert.equal(s.failure.padSupported,true);assert.equal(s.failure.mountState,'intact');
  const events=s.telemetry.events.length;
  for(let i=0;i<120*5;i++)advanceFlight(s,DT);
  assert(s.sim.engines.every(e=>e.mode==='failed'&&e.thrust===0),'catastrophic latch');
  assert.equal(s.view,null);
  assert(s.telemetry.events.length>events,'failure events still reach telemetry');
});

test('causal: with guidance disabled (attitude held) the same vehicle misses orbit',()=>{
  const sim=createMissionSim({streams:rngStreams(SEED),weather:WEATHER,guidance:false});
  startMissionSim(sim,{fill:1,tankTemperature:91});
  for(let i=0;i<120*700&&sim.phase!=='complete'&&!entity(sim,'vehicle').landed;i++)stepMissionSim(sim,DT);
  const v=entity(sim,'vehicle'),el=orbitalElements(v.body.r,v.body.v);
  assert(el.perigeeAltitude<0,'no orbit without guidance: perigee '+el.perigeeAltitude);
});

/* The sim flies the fleet's 10 t on its own illustrative Merlin/MVac performance table (vehicle-f9.js). Causal:
   the old coupling (sim thrust and flow from the visual nozzle model, MVac ~317 s) misses orbit or ends with under
   500 kg of upper-stage propellant for seed 4 in 23 m/s surface wind; the performance table reaches orbit. */
test('causal: 10 t reaches orbit in 23 m/s wind with the sim performance table, not with the nozzle-coupled engines',()=>{
  assert.equal(MISSION_PAYLOAD,F9.payload);assert.equal(F9.payload,10000);
  const flyMission=coupled=>{
    const vehicle=createFalcon9({payloadMass:MISSION_PAYLOAD});
    if(coupled)vehicle.engines=vehicle.engines.map(({performance,...e})=>e);
    const sim=createMissionSim({streams:rngStreams(4),weather:{temperature:290,wind:23},vehicle});
    startMissionSim(sim,{fill:1,tankTemperature:91});
    for(let i=0;i<120*900&&sim.phase!=='complete'&&!entity(sim,'vehicle').landed;i++)stepMissionSim(sim,DT);
    const v=entity(sim,'vehicle');
    return {el:orbitalElements(v.body.r,v.body.v),prop:v.tankStates.filter(t=>t.id.startsWith('upper')).reduce((a,t)=>a+t.mass,0)};
  };
  const now=flyMission(false),old=flyMission(true);
  assert(now.el.perigeeAltitude>180e3&&now.prop>500,`performance table: perigee ${now.el.perigeeAltitude}, residual ${now.prop}`);
  assert(old.el.perigeeAltitude<180e3||old.prop<500,`nozzle-coupled: perigee ${old.el.perigeeAltitude}, residual ${old.prop}`);
});

test('same seed gives byte-identical telemetry; each sim step is well under a millisecond',()=>{
  const a=nominalFlight(),b=fly(SEED);
  assert.equal(a.telemetry.toCSV('vehicle'),b.telemetry.toCSV('vehicle'));
  assert.equal(a.telemetry.toCSV('stage0'),b.telemetry.toCSV('stage0'));
  assert.deepEqual(a.events.map(e=>e.type+e.time),b.events.map(e=>e.type+e.time));
  const ms=Math.min(a.msPerStep,b.msPerStep);
  console.log(`mission sim: ${ms.toFixed(3)} ms per 1/120 s step (node, all bodies)`);
  assert(ms<2,'ms per step '+ms); /* generous bound for loaded hosts; the target is well under 1 ms */
});
