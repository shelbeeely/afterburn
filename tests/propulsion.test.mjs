import test from 'node:test';
import assert from 'node:assert/strict';
import {ENGINE,engineState} from '../dist/engine.js';
import {createEngineStates,commandEngines,stepEngines,nozzleAt} from '../dist/sim/propulsion.js';
import {createBody,stepBody} from '../dist/sim/rigid-body.js';
import {gravity} from '../dist/sim/gravity.js';
import {qfromAxisAngle,qrotate,length,diag} from '../dist/sim/vec.js';

/* Local stand-in for unit 1's Falcon 9 engine specs (contract shape; illustrative numbers). */
const PROFILE=Object.freeze({...ENGINE,count:1});
function nineSpecs(over={}){
  const specs=[{id:'e0',ring:'center',position:[0,0,0]}];
  for(let i=0;i<8;i++){const a=i*Math.PI/4;specs.push({id:'e'+(i+1),ring:'outer',position:[1.2*Math.cos(a),0,1.2*Math.sin(a)]});}
  return specs.map(s=>({...s,group:'booster',kind:'M1D',profile:PROFILE,gimbalRange:.087,gimbalRate:.35,gimbalLag:.05,
    throttleMin:.4,throttleMax:1,startTime:0,tanks:{fuel:'b-rp1',oxidizer:'b-lox'},mixtureRatio:2.36,...over}));
}
const ids=specs=>specs.map(s=>s.id);
const tanksFull=()=>({'b-rp1':{id:'b-rp1',mass:1.2e5,ullagePressure:3.4e5},'b-lox':{id:'b-lox',mass:2.9e5,ullagePressure:3.4e5}});

function runUntil(states,specs,opts,t,until=()=>false){
  let out=null;for(let i=0;i<Math.round(t*120);i++){out=stepEngines(states,specs,{dt:1/120,ambientPressure:101325,...opts});if(until(out))break;}return out;
}

test('per-engine thrust matches the count-1 nozzle and the start sequence reaches mainstage', ()=>{
  const specs=nineSpecs(),st=createEngineStates(specs);
  assert.ok(st.every(s=>s.mode==='off'));
  commandEngines(st,{start:ids(specs),throttle:1});
  const seen=new Set();
  for(let i=0;i<6*120;i++){stepEngines(st,specs,{dt:1/120,ambientPressure:101325,tanks:tanksFull()});seen.add(st[0].mode);}
  assert.deepEqual([...seen],['chill','ignition','spinup','mainstage']);
  const full=engineState(101325,10,Infinity,true,PROFILE).thrust;
  for(const s of st){assert.equal(s.mode,'mainstage');assert.ok(Math.abs(s.thrust/full-1)<.01,s.thrust);}
  assert.ok(Math.abs(nozzleAt(PROFILE,.5,101325).throttle-.5)<1e-9);
  /* throttle clamps at throttleMin */
  commandEngines(st,{throttle:.1});runUntil(st,specs,{tanks:tanksFull()},3);
  assert.ok(Math.abs(st[0].throttle-.4)<.01,st[0].throttle);
});

function liftoffSim({gimbalAt=2,gimbal=[0,0],failed=null,specOver={},stuck=false,seconds=12}={}){
  const specs=nineSpecs(specOver),states=createEngineStates(specs),tanks=tanksFull();
  if(failed)states.find(s=>s.id===failed).ignitionOk=false;
  const com=[0,25,0],m=5.5e5,R=6378137;
  const body=createBody({id:'stack',r:[R,0,0],q:qfromAxisAngle([0,0,1],-Math.PI/2),mass:m,inertia:diag(2.25e8,9.2e5,2.25e8)});
  let held=true,loads={force:[0,0,0],moment:[0,0,0],draw:{}},t=0,liftoffAt=null,gimballed=false;
  body.loads=(b,state)=>({force:qrotate(state.q,loads.force),moment:loads.moment});
  body.fixed=()=>{};
  commandEngines(states,{start:ids(specs),throttle:1});
  const log=[];
  for(let i=0;i<seconds*120;i++){
    loads=stepEngines(states,specs,{dt:1/120,ambientPressure:101325,tanks,centerOfMass:com});
    for(const [id,k] of Object.entries(loads.draw))tanks[id].mass-=k/120;
    /* hold-downs release once every engine reports mainstage and thrust beats weight */
    const weight=m*length(gravity(body.r));
    if(held&&states.every(s=>s.mode==='mainstage'||s.mode==='failed')&&loads.force[1]>weight){held=false;body.fixed=null;liftoffAt=t;}
    if(!held&&!gimballed&&t-liftoffAt>=gimbalAt){gimballed=true;if(stuck)for(const s of states)s.stuck=true;commandEngines(states,{gimbal:Object.fromEntries(ids(specs).map(id=>[id,gimbal]))});}
    stepBody(body,t,1/120);t+=1/120;
    log.push({t,alt:length(body.r)-R,w:[...body.w],loads});
  }
  return {states,specs,body,log,liftoffAt,tanks};
}

test('closed loop: nine engines lift a 550 t rigid body off the pad', ()=>{
  const {log,liftoffAt,states}=liftoffSim();
  assert.ok(liftoffAt!==null&&liftoffAt<4,`liftoff at ${liftoffAt}`);
  const end=log.at(-1);
  assert.ok(end.alt>20,`altitude ${end.alt}`);
  assert.ok(states.every(s=>s.mode==='mainstage'));
  assert.ok(Math.abs(end.w[2])<1e-9&&Math.abs(end.w[0])<1e-9);
});

test('closed loop: a pitch gimbal on all engines produces the expected pitch-rate sign; disabled gimbal does not', ()=>{
  /* +pitch gimbal tilts thrust toward -x below the CoM -> negative moment about +z -> negative pitch rate */
  const on=liftoffSim({gimbal:[.03,0]}).log.at(-1);
  assert.ok(on.w[2]<-.01,`pitch rate ${on.w[2]}`);
  assert.ok(Math.abs(on.w[0])<1e-9);
  const neg=liftoffSim({gimbal:[-.03,0]}).log.at(-1);
  assert.ok(neg.w[2]>.01);
  /* causal check: same command with the gimbal actuator disabled (zero rate) leaves the pitch rate ~0 */
  const off=liftoffSim({gimbal:[.03,0],specOver:{gimbalRate:0}}).log.at(-1);
  assert.ok(Math.abs(off.w[2])<1e-9,`disabled pitch rate ${off.w[2]}`);
  /* range limit and rate limit */
  const sat=liftoffSim({gimbal:[.5,0],seconds:6});
  assert.ok(sat.states.every(s=>Math.abs(s.gimbal[0]-.087)<1e-9));
});

test('a stuck gimbal ignores commands', ()=>{
  const r=liftoffSim({gimbal:[.03,.03],stuck:true});
  assert.ok(r.states.every(s=>s.gimbal[0]===0&&s.gimbal[1]===0));
  assert.ok(Math.abs(r.log.at(-1).w[2])<1e-9);
  /* in flight: gimbal to +pitch, then stick and command the opposite way; the pitch rate keeps its sign */
  const specs0=nineSpecs(),st0=createEngineStates(specs0);
  commandEngines(st0,{start:ids(specs0),gimbal:Object.fromEntries(ids(specs0).map(id=>[id,[.03,0]]))});
  runUntil(st0,specs0,{tanks:tanksFull()},5);
  for(const s of st0)s.stuck=true;
  commandEngines(st0,{gimbal:Object.fromEntries(ids(specs0).map(id=>[id,[-.03,0]]))});
  const o=runUntil(st0,specs0,{tanks:tanksFull(),centerOfMass:[0,25,0]},1);
  assert.ok(st0.every(s=>Math.abs(s.gimbal[0]-.03)<1e-6)&&o.moment[2]<0);
  /* stuck mid-travel stays frozen */
  const specs=nineSpecs(),st=createEngineStates(specs);
  commandEngines(st,{gimbal:{e0:[.05,0]}});runUntil(st,specs,{},.06);
  const frozen=st[0].gimbal[0];assert.ok(frozen>0&&frozen<.05);
  st[0].stuck=true;commandEngines(st,{gimbal:{e0:[-.05,0]}});runUntil(st,specs,{},1);
  assert.equal(st[0].gimbal[0],frozen);
});

test('an engine that fails to ignite latches failed, removes 1/9 thrust and produces a moment', ()=>{
  const specs=nineSpecs(),st=createEngineStates(specs);
  st[1].ignitionOk=false; /* outer engine at +x */
  commandEngines(st,{start:ids(specs),throttle:1});
  const out=runUntil(st,specs,{tanks:tanksFull(),centerOfMass:[0,25,0]},7);
  assert.equal(st[1].mode,'failed');assert.equal(st[1].reason,'ignition');assert.equal(st[1].thrust,0);
  const full=engineState(101325,10,Infinity,true,PROFILE).thrust;
  assert.ok(Math.abs(out.force[1]/(9*full)-8/9)<.01,out.force[1]/(9*full));
  assert.ok(out.moment[2]<-1e5,`pitch moment ${out.moment[2]}`); /* missing thrust at +x */
  /* latched: a restart command never relights it */
  commandEngines(st,{start:['e1']});runUntil(st,specs,{tanks:tanksFull()},6);
  assert.equal(st[1].mode,'failed');
  /* closed loop: lift-off still happens on eight, with an attitude rate from the asymmetric thrust */
  const r=liftoffSim({failed:'e1'});
  assert.ok(r.liftoffAt!==null&&Math.abs(r.log.at(-1).w[2])>1e-3);
});

test('starvation: a dry tank or low ullage pressure shuts the engine down and thrust decays', ()=>{
  const specs=nineSpecs(),st=createEngineStates(specs),tanks=tanksFull();
  commandEngines(st,{start:ids(specs),throttle:1});
  runUntil(st,specs,{tanks},5);
  assert.ok(st.every(s=>s.mode==='mainstage'));
  /* draw is split by mixture ratio */
  const out=stepEngines(st,specs,{dt:1/120,ambientPressure:101325,tanks});
  assert.ok(Math.abs(out.draw['b-lox']/out.draw['b-rp1']-2.36)<1e-9);
  tanks['b-lox'].mass=0; /* LOX tank runs dry */
  const thrusts=[];
  for(let i=0;i<240;i++){const o=stepEngines(st,specs,{dt:1/120,ambientPressure:101325,tanks});thrusts.push(o.force[1]);}
  assert.ok(st.every(s=>s.reason==='starvation'&&(s.mode==='shutdown'||s.mode==='off')));
  assert.ok(thrusts[0]>0&&thrusts[0]<out.force[1]&&thrusts[10]<thrusts[0]&&thrusts.at(-1)===0,'thrust decays to zero');
  assert.ok(st.every(s=>s.mode==='off'));
  /* low ullage pressure starves too */
  const st2=createEngineStates(specs),t2=tanksFull();
  commandEngines(st2,{start:ids(specs)});runUntil(st2,specs,{tanks:t2},5);
  t2['b-rp1'].ullagePressure=5e4;runUntil(st2,specs,{tanks:t2},.1);
  assert.equal(st2[0].reason,'starvation');
});

test('review regressions: zero command in spinup, shared-tank draw cap, restart only from off, dt guard', ()=>{
  const specs=nineSpecs({throttleMin:0}),st=createEngineStates(specs);
  commandEngines(st,{start:['e0'],throttle:{e0:1}});runUntil(st,specs,{},.9);
  assert.equal(st[0].mode,'spinup');
  st[0].pcLimit=0;runUntil(st,specs,{},6);
  assert.equal(st[0].mode,'off');assert.equal(st[0].reason,'commanded');
  commandEngines(st,{start:['e0']});st[0].pcLimit=1;runUntil(st,specs,{},5);
  assert.equal(st[0].mode,'mainstage');
  /* nine engines on one tank holding ~1.5 engine-steps of LOX never draw it below zero */
  const s9=nineSpecs(),e9=createEngineStates(s9),tanks=tanksFull();
  commandEngines(e9,{start:ids(s9)});runUntil(e9,s9,{tanks},5);
  tanks['b-lox'].mass=1.5*e9[0].massFlow*2.36/3.36/120;
  let drawn=0;for(let i=0;i<60;i++){const o=stepEngines(e9,s9,{dt:1/120,ambientPressure:101325,tanks});const k=(o.draw['b-lox']??0)/120;drawn+=k;tanks['b-lox'].mass-=k;}
  assert.ok(tanks['b-lox'].mass>=-1e-9,tanks['b-lox'].mass);
  /* a start on a nearly empty tank starves at the first ignition step */
  const s1=nineSpecs(),e1=createEngineStates(s1),t1=tanksFull();t1['b-rp1'].mass=1e-3;
  commandEngines(e1,{start:['e0']});runUntil(e1,s1,{tanks:t1},1);
  assert.equal(e1[0].reason,'starvation');
  /* restart is refused while a shutdown is still decaying */
  const s2=nineSpecs(),e2=createEngineStates(s2);commandEngines(e2,{start:['e0']});runUntil(e2,s2,{},5);
  commandEngines(e2,{shutdown:['e0']});runUntil(e2,s2,{},.05);commandEngines(e2,{start:['e0']});
  assert.equal(e2[0].mode,'shutdown');
  assert.throws(()=>stepEngines(e2,s2,{}),/dt/);
  /* throttle above 100% scales thrust */
  assert.ok(nozzleAt(PROFILE,1.08,0).thrust>nozzleAt(PROFILE,1,0).thrust*1.07);
});
