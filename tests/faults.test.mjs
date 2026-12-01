import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {FAULTS,INERT_MODES,eligibleFaults,chooseFault,injectFault,catastrophicLatch,guardCommand,enforceFaults,ignitionOutcome,leakFireSources,afssCheck,ringNeighbours,phaseBucket,chamberThreshold} from '../dist/sim/faults.js';
import {createBody,stepBody} from '../dist/sim/rigid-body.js';
import {diag,sub,cross,length} from '../dist/sim/vec.js';
import {rngStreams} from '../dist/scenarios.js';
import {ENGINE} from '../dist/engine.js';

/* ---- Local stand-ins matching the shared EngineState / TankState / JointState contracts. The real
   propulsion, tank and joint modules replace these when they land; values are illustrative. ---- */
const DEG=Math.PI/180,T0=845e3,PC=ENGINE.chamberPressure,COM=[0,20,0],L=COM[1];
function engineSpecs(){const list=[{id:'E0',group:'booster',kind:'M1D',position:[0,0,0],ring:'center'}];for(let k=0;k<8;k++){const a=k*Math.PI/4;list.push({id:'E'+(k+1),group:'booster',kind:'M1D',position:[1.5*Math.cos(a),0,1.5*Math.sin(a)],ring:'outer'});}return list.map(s=>({...s,profile:{...ENGINE,count:1},gimbalRange:5*DEG,gimbalRate:20*DEG,gimbalLag:.05,throttleMin:.4,throttleMax:1,startTime:0,tanks:{fuel:'RP1',oxidizer:'LOX1'},mixtureRatio:2.36}));}
const createEngineStates=specs=>specs.map(s=>({id:s.id,mode:'off',throttle:0,throttleCommand:1,chamberPressure:0,gimbal:[0,0],gimbalCommand:[0,0],stuck:false,thrust:0,massFlow:0,nozzle:null}));
/* Deliberately naive: `start` restarts any engine, even a failed one (worst case for latching). */
function commandEngines(states,{start,shutdown,throttle,gimbal}={}){for(const e of states){if(start?.includes(e.id))e.mode='ignition';if(shutdown?.includes(e.id))e.mode='shutdown';if(throttle!==undefined)e.throttleCommand=throttle;if(gimbal?.[e.id])e.gimbalCommand=[...gimbal[e.id]];}}
function thrustDir([p,y]){return [-Math.sin(p)*Math.cos(y),Math.cos(p)*Math.cos(y),Math.sin(y)];}
function stepEngines(states,specs,{dt,centerOfMass}){let force=[0,0,0],moment=[0,0,0];for(const e of states){const s=specs.find(x=>x.id===e.id);e.throttle=Math.min(s.throttleMax,Math.max(s.throttleMin,e.throttleCommand));const burning=['ignition','spinup','mainstage'].includes(e.mode);e.chamberPressure+=((burning?e.throttle*PC:0)-e.chamberPressure)*Math.min(1,dt/.3);if(e.mode==='ignition'&&e.chamberPressure>.3*PC)e.mode='spinup';if(e.mode==='spinup'&&e.chamberPressure>.85*PC)e.mode='mainstage';if(e.mode==='shutdown'&&e.chamberPressure<.01*PC)e.mode='off';if(e.mode==='failed')e.chamberPressure=0;if(!e.stuck)for(let i=0;i<2;i++){const d=Math.max(-s.gimbalRate*dt,Math.min(s.gimbalRate*dt,e.gimbalCommand[i]-e.gimbal[i]));e.gimbal[i]=Math.max(-s.gimbalRange,Math.min(s.gimbalRange,e.gimbal[i]+d));}e.thrust=e.mode==='mainstage'?T0*e.throttle:e.mode==='spinup'?T0*e.chamberPressure/PC:0;e.massFlow=e.thrust/(282*9.80665);const f=thrustDir(e.gimbal).map(v=>v*e.thrust);force=force.map((v,i)=>v+f[i]);moment=moment.map((v,i)=>v+cross(sub(s.position,centerOfMass),f)[i]);}return {force,moment};}
const totalThrust=states=>states.reduce((n,e)=>n+e.thrust,0);

/* Closed loop: engines -> 6-DOF body (rigid-body.js) -> PD+I attitude -> gimbal allocation. */
function runLoop({seed=7,inject=null,injectAt=8,duration=40,disturbance=0,onStep=null}={}){
 const streams=rngStreams(seed),noise=streams('dispersions'),faultRng=streams('faults');
 const specs=engineSpecs(),sim={engines:createEngineStates(specs),tanks:[],joints:[],fins:[],legs:[],specs:{engines:specs}};
 const body=createBody({id:'stack',r:[7e6,0,0],mass:4e5,inertia:diag(5e7,1e6,5e7),gravity:false});
 let moment=[0,0,0],gust=0;body.loads=()=>({force:[0,0,0],moment:[moment[0],moment[1],moment[2]+gust]});
 const dt=1/120,K={p:5e7,d:7e7,i:1.5e7},integ=[0,0];let record=null;const trace=[];
 const step=(cmd)=>{cmd=guardCommand(sim,cmd);commandEngines(sim.engines,cmd);enforceFaults(sim);const out=stepEngines(sim.engines,specs,{dt,centerOfMass:COM});enforceFaults(sim);return out;};
 step({start:specs.map(s=>s.id),throttle:1});
 for(let i=0;i<Math.round(duration/dt);i++){
  const t=i*dt,q=body.q,sgn=q[3]<0?-1:1,ex=2*sgn*q[0],ez=2*sgn*q[2];
  integ[0]+=ex*dt;integ[1]+=ez*dt;
  const tx=-K.p*ex-K.d*body.w[0]-K.i*integ[0],tz=-K.p*ez-K.d*body.w[2]-K.i*integ[1];
  const T=Math.max(1,totalThrust(sim.engines)),lim=5*DEG,p=Math.max(-lim,Math.min(lim,-tz/(L*T))),y=Math.max(-lim,Math.min(lim,-tx/(L*T)));
  if(inject&&!record&&t>=injectAt)record=injectFault(sim,inject,faultRng);
  gust=disturbance*(Math.sin(.5*t)+.3*(noise()-.5));
  const out=step({gimbal:Object.fromEntries(sim.engines.map(e=>[e.id,[p,y]]))});moment=out.moment;
  stepBody(body,t,dt);
  const err=2*Math.acos(Math.min(1,Math.abs(body.q[3])));trace.push({t,err,thrust:totalThrust(sim.engines),modes:sim.engines.map(e=>e.mode)});
  onStep?.(sim,t);
 }
 return {sim,trace,record};
}
const window=(trace,a,b)=>trace.filter(s=>s.t>=a&&s.t<b);
const peak=list=>Math.max(...list.map(s=>s.err));
const rms=list=>Math.sqrt(list.reduce((n,s)=>n+s.err*s.err,0)/list.length);

test('catalogue lists every fault with phase eligibility',()=>{
 assert.deepEqual(FAULTS.map(f=>f.id),['engine-loss','ignition-failure','stuck-gimbal','stuck-fin','leak','damaged-joint','leg-failure']);
 for(const f of FAULTS){assert(f.phases.length>0);assert(f.title);}
 assert.equal(phaseBucket('max-q'),'ascent');assert.equal(phaseBucket('upper-stage'),'upper');assert.equal(phaseBucket('loading'),null);
});

test('eligibility follows phase and the view snapshot; loading and proof tests are left to failure-scenarios',()=>{
 const engines=mode=>Array.from({length:9},(_,i)=>({id:'E'+i,mode}));
 assert.deepEqual(eligibleFaults({phase:'loading',bodies:[{engines:engines('off')}]}),[]);
 assert.deepEqual(eligibleFaults({phase:'ascent',operation:'proof-test',bodies:[{engines:engines('mainstage')}]}),[]);
 assert.deepEqual(eligibleFaults({phase:'ascent',failureMode:'cryo-collapse',bodies:[{engines:engines('mainstage')}]}),[]);
 const ascent=eligibleFaults({phase:'max-q',bodies:[{engines:engines('mainstage'),fins:[{deploy:0}],legs:[0,0,0,0]}]}).map(f=>f.id);
 assert(ascent.includes('engine-loss')&&ascent.includes('stuck-gimbal')&&ascent.includes('leak')&&ascent.includes('damaged-joint'));
 assert(!ascent.includes('stuck-fin')&&!ascent.includes('leg-failure')&&!ascent.includes('ignition-failure'));
 const pad=eligibleFaults({phase:'countdown',bodies:[{engines:engines('chill')}]}).map(f=>f.id);
 assert(pad.includes('ignition-failure')&&!pad.includes('engine-loss'));
 const descent=eligibleFaults({phase:'descent',bodies:[{engines:engines('off'),fins:[{deploy:1,deflection:0}],legs:[0,0,0,0]}]}).map(f=>f.id);
 assert(descent.includes('stuck-fin')&&descent.includes('leg-failure')&&!descent.includes('engine-loss'));
 const a=chooseFault({phase:'ascent'},'ascent',rngStreams(3)('faults')),b=chooseFault({phase:'ascent'},'ascent',rngStreams(3)('faults'));
 assert.equal(a.id,b.id);assert.equal(chooseFault({phase:'ascent'},'ascent',Math.random,'stuck-fin'),null);
});

test('inert proof-test modes match failure-sim.js and never get fuel or ignition sources',()=>{
 const src=readFileSync(new URL('../dist/failure-sim.js',import.meta.url),'utf8');
 const m=src.match(/const INERT_MODES=\[([^\]]*)\]/);assert(m);
 assert.deepEqual(m[1].split(',').map(s=>s.trim().replace(/'/g,'')),[...INERT_MODES]);
 for(const mode of INERT_MODES){
  const sim={mode,engines:[{id:'E0',mode:'mainstage',thrust:T0}],tanks:[{id:'RP1',leakArea:1e-3,leakMassFlow:20,leakPosition:[1.8,2,0]}],specs:{engines:[{id:'E0',position:[0,0,0]}],tanks:[{id:'RP1',propellant:'RP-1',radius:1.83,bottomY:1,topY:8}]}};
  assert.deepEqual(leakFireSources(sim),[]);
  assert.equal(injectFault({...sim,tanks:[{id:'RP1'}]},'leak',rngStreams(1)('faults')),null);
 }
});

test('engine-out: thrust drops by exactly 1/9, the other eight keep running, attitude error rises then recovers',()=>{
 const nominal=runLoop(),out=runLoop({inject:{id:'engine-loss',target:'E3',fratricide:0}});
 assert.equal(out.record.target,'E3');assert.equal(out.record.fratricide,false);assert.match(out.record.label,/E3/);
 const before=out.trace.find(s=>s.t>=7.9).thrust,after=out.trace.at(-1).thrust;
 assert.equal(before,9*T0);assert(Math.abs(after/before-8/9)<1e-12);
 const last=out.trace.at(-1).modes;assert.equal(last.filter(m=>m==='mainstage').length,8);assert.equal(last[3],'failed');
 const pre=peak(window(out.trace,4,8)),spike=peak(window(out.trace,8,20)),tail=peak(window(out.trace,35,40));
 assert(spike>20*Math.max(pre,1e-9)&&spike>1e-3,`error must rise after engine-out (pre ${pre}, peak ${spike})`);
 assert(tail<.2*spike,`error must recover (peak ${spike}, tail ${tail})`);
 /* Causal: without the injection, thrust, modes and attitude are unchanged. */
 assert.equal(nominal.trace.at(-1).thrust,9*T0);assert(nominal.trace.at(-1).modes.every(m=>m==='mainstage'));
 assert(peak(window(nominal.trace,8,20))<1e-6);
});

test('engine loss with fratricide damages a ring neighbour, seeded',()=>{
 const specs=engineSpecs();assert.deepEqual(ringNeighbours(specs,'E3').sort(),['E2','E4']);assert.equal(ringNeighbours(specs,'E0').length,8);
 const run=seed=>{const sim={engines:createEngineStates(specs).map(e=>({...e,mode:'mainstage',thrust:T0})),specs:{engines:specs}};return injectFault(sim,{id:'engine-loss',fratricide:1},rngStreams(seed)('faults'));};
 const r=run(11);assert.equal(r.engines.length,2);assert(ringNeighbours(specs,r.engines[0]).includes(r.engines[1]));assert.deepEqual(run(11),r);
});

test('stuck gimbal raises attitude error against the nominal run with the same seed',()=>{
 const opts={disturbance:3e6,duration:30,injectAt:Math.PI},nominal=runLoop(opts),stuck=runLoop({...opts,inject:'stuck-gimbal'});
 assert(stuck.record&&stuck.record.angle.some(a=>Math.abs(a)>1e-4),'frozen at its current (nonzero) angle');
 const id=stuck.record.target,e=stuck.sim.engines.find(x=>x.id===id);assert.deepEqual(e.gimbal,stuck.record.angle);
 const a=rms(window(nominal.trace,4,30)),b=rms(window(stuck.trace,4,30));
 assert(b>1.1*a,`stuck gimbal rms ${b} vs nominal ${a}`);
 assert.deepEqual(window(nominal.trace,0,3).map(s=>s.err),window(stuck.trace,0,3).map(s=>s.err),'identical before injection');
});

test('stuck fin holds its angle; failed leg deploy stays stowed; weakened leg keeps reduced strength',()=>{
 const sim={engines:[],fins:[{id:'F1',deflection:.1,stuck:false},{id:'F2',deflection:0,stuck:false}],legs:[{id:'L1',deploy:0,strengthScale:1}],specs:{}};
 const rng=rngStreams(5)('faults');const r=injectFault(sim,{id:'stuck-fin',target:'F1'},rng);assert.equal(r.angle,.1);
 sim.fins[0].deflection=-.2;sim.fins[1].deflection=-.2;enforceFaults(sim);assert.equal(sim.fins[0].deflection,.1);assert.equal(sim.fins[1].deflection,-.2);
 injectFault(sim,{id:'leg-failure',kind:'deploy'},rng);for(let i=0;i<10;i++){sim.legs[0].deploy=Math.min(1,sim.legs[0].deploy+.2);enforceFaults(sim);}assert.equal(sim.legs[0].deploy,0);
 const s2={engines:[],legs:[{id:'L2',deploy:1,strengthScale:1}],specs:{}},r2=injectFault(s2,{id:'leg-failure'},rng);assert.equal(r2.kind,'strength');assert(s2.legs[0].strengthScale<.5);
});

/* Joint stand-in: JointState contract, breaks when any load component exceeds strength*strengthScale. */
function evaluateJoints(states,specs,loads){const out=[];for(const j of states){if(j.state!=='intact')continue;const s=specs.find(x=>x.id===j.id),l=loads[j.id];j.load=l;if(['axial','shear','bending'].some(k=>l[k]>s.strength[k]*j.strengthScale)){j.state='broken';out.push(j.id);}}return out;}
function jointRun(inject){
 const specs=[{id:'interstage',kind:'interstage',a:'booster',b:'upper',strength:{axial:4.2e6,shear:1e9,bending:1e9}}];
 const sim={engines:[],joints:[{id:'interstage',state:'intact',load:{axial:0,shear:0,bending:0},damage:0,strengthScale:1}],specs:{joints:specs}};
 /* Axial load on the interstage: thrust-driven acceleration of the upper mass as the stack burns down. */
 const T=9*T0,mUpper=1.2e5,m0=5.5e5,mdot=9*T0/(282*9.80665),dt=.1,log=[];let broke=null,record=null;
 for(let t=0;t<100;t+=dt){const m=m0-mdot*t,axial=T/m*mUpper;if(inject&&!record&&t>=20)record=injectFault(sim,{id:'damaged-joint',target:'interstage',scale:.6},rngStreams(2)('faults'));const b=evaluateJoints(sim.joints,specs,{interstage:{axial,shear:0,bending:0}});log.push({t,axial,state:sim.joints[0].state});if(b.length&&broke===null)broke={t,axial};}
 return {sim,log,broke,record,strength:specs[0].strength.axial};
}
test('damaged joint breaks only once load exceeds the reduced strength',()=>{
 const nominal=jointRun(false),hurt=jointRun(true);
 assert.equal(nominal.broke,null,'nominal never breaks');
 assert(hurt.record&&Math.abs(hurt.sim.joints[0].strengthScale-.6)<1e-12);
 const at20=hurt.log.find(s=>s.t>=20);assert.equal(at20.state,'intact','not broken at injection');
 assert(hurt.broke,'breaks later');assert(hurt.broke.axial>.6*hurt.strength);
 const prev=hurt.log[hurt.log.findIndex(s=>s.state==='broken')-1];assert(prev.axial<=.6*hurt.strength,'breaks at the first step over the reduced strength');
 assert(hurt.broke.t>25);
});

/* Tank stand-in: ullage gas at fixed temperature, no pressurant make-up; a leak below the fill line
   drains liquid (Bernoulli through leakArea), which grows the ullage and lowers its pressure. */
const tankSpecs=[{id:'RP1',group:'booster',propellant:'RP-1',capacity:5e4,density:820,radius:1.83,bottomY:1,topY:8,nominalPressure:3.4e5,ventPressure:3.8e5,burstPressure:6e5},{id:'LOX2',group:'upper',propellant:'LOX',capacity:7.5e4,density:1140,radius:1.83,bottomY:45,topY:55,nominalPressure:3.4e5,ventPressure:3.8e5,burstPressure:6e5}];
function createTankStates(specs){return specs.map(s=>{const vol=Math.PI*s.radius**2*(s.topY-s.bottomY),mass=.9*s.capacity,liq=mass/s.density;return {id:s.id,mass,temperature:s.propellant==='LOX'?66:266,ullagePressure:s.nominalPressure,wallTemperature:250,fillFraction:liq/vol,fillHeight:liq/(Math.PI*s.radius**2),ventMassFlow:0,leakArea:0,leakMassFlow:0,_gas:s.nominalPressure*(vol-liq)};});}
function stepTanks(states,specs,{dt}){for(const t of states){const s=specs.find(x=>x.id===t.id),area=Math.PI*s.radius**2,vol=area*(s.topY-s.bottomY);const dp=Math.max(0,t.ullagePressure-101325+s.density*9.81*Math.max(0,t.fillHeight-((t.leakPosition?.[1]??s.bottomY)-s.bottomY)));t.leakMassFlow=t.leakArea>0?.6*t.leakArea*Math.sqrt(2*s.density*dp):0;t.mass=Math.max(0,t.mass-t.leakMassFlow*dt);const liq=t.mass/s.density;t.fillHeight=liq/area;t.fillFraction=liq/vol;t.ullagePressure=t._gas/Math.max(1e-6,vol-liq);}}
test('leak lowers tank pressure; leaked fuel near running engines becomes an igniting fire source',()=>{
 const run=inject=>{const specs=engineSpecs(),sim={engines:createEngineStates(specs).map(e=>({...e,mode:'mainstage',thrust:T0})),tanks:createTankStates(tankSpecs),specs:{engines:specs,tanks:tankSpecs}};const recs=[];if(inject){const rng=rngStreams(9)('faults');recs.push(injectFault(sim,{id:'leak',target:'RP1',area:1.5e-3},rng),injectFault(sim,{id:'leak',target:'LOX2',area:2e-3},rng));}for(let i=0;i<600;i++)stepTanks(sim.tanks,tankSpecs,{dt:.1});return {sim,recs};};
 const nominal=run(false),leak=run(true);
 for(const id of ['RP1','LOX2']){const a=nominal.sim.tanks.find(t=>t.id===id),b=leak.sim.tanks.find(t=>t.id===id);assert.equal(a.ullagePressure,tankSpecs.find(s=>s.id===id).nominalPressure,'nominal pressure holds');assert(b.ullagePressure<.97*a.ullagePressure,`${id} leak lowers pressure`);assert(b.mass<a.mass);}
 assert(leak.recs[0].area>=2e-4&&leak.recs[0].area<=3e-3);assert.match(leak.recs[0].label,/RP-1/);
 const src=leakFireSources(leak.sim),rp=src.find(s=>s.tank==='RP1'),lox=src.find(s=>s.tank==='LOX2');
 assert(rp.fuel>0&&rp.heat>0&&rp.ignites,'RP-1 vapour by the engines ignites');
 assert(lox.oxidizer>0&&lox.fuel===0&&lox.heat===0,'LOX far from engines adds oxidizer only');
 /* With every engine off there is no ignition source. */
 for(const e of leak.sim.engines){e.mode='off';e.thrust=0;}assert(leakFireSources(leak.sim).every(s=>s.heat===0));
 assert.deepEqual(leakFireSources(nominal.sim),[]);
});

test('catastrophic latch keeps every engine off even when later commands try to start them',()=>{
 const specs=engineSpecs(),sim={engines:createEngineStates(specs),specs:{engines:specs}},dt=1/120,ids=specs.map(s=>s.id);
 const step=(cmd,guard=true)=>{if(guard)cmd=guardCommand(sim,cmd);commandEngines(sim.engines,cmd);enforceFaults(sim);stepEngines(sim.engines,specs,{dt,centerOfMass:COM});enforceFaults(sim);};
 step({start:ids,throttle:1});for(let i=0;i<600;i++)step({});assert(sim.engines.every(e=>e.mode==='mainstage'));
 /* Causal reference: without a latch, shutdown then restart brings the engines back. */
 const ref={engines:sim.engines.map(e=>({...e,gimbal:[...e.gimbal],gimbalCommand:[...e.gimbalCommand]}))};commandEngines(ref.engines,{shutdown:ids});for(let i=0;i<600;i++)stepEngines(ref.engines,specs,{dt,centerOfMass:COM});commandEngines(ref.engines,{start:ids,throttle:1});for(let i=0;i<600;i++)stepEngines(ref.engines,specs,{dt,centerOfMass:COM});assert(ref.engines.every(e=>e.mode==='mainstage'));
 catastrophicLatch(sim,'fts');assert.equal(sim.faultState.reason,'fts');
 for(let i=0;i<600;i++)step({start:ids,throttle:1,gimbal:{E1:[.05,0]}},i%2===0); /* guarded and unguarded commands alike */
 assert(sim.engines.every(e=>e.mode==='failed'&&e.thrust===0&&e.chamberPressure===0&&e.massFlow===0));
 assert.deepEqual(guardCommand(sim,{start:ids,throttle:1}),{start:[],throttle:0});
});

test('per-engine fault latches only that engine',()=>{
 const specs=engineSpecs(),sim={engines:createEngineStates(specs).map(e=>({...e,mode:'mainstage',thrust:T0})),specs:{engines:specs}};
 injectFault(sim,{id:'engine-loss',target:'E5',fratricide:0},rngStreams(1)('faults'));
 const cmd=guardCommand(sim,{start:specs.map(s=>s.id)});assert(!cmd.start.includes('E5'));assert.equal(cmd.start.length,8);
 commandEngines(sim.engines,{shutdown:['E1']});commandEngines(sim.engines,{start:['E1','E5']});enforceFaults(sim);
 assert.equal(sim.engines.find(e=>e.id==='E1').mode,'ignition','healthy engine can restart');assert.equal(sim.engines.find(e=>e.id==='E5').mode,'failed');
 assert.equal(sim.faultState.catastrophic,false);
});

test('ignition failure: the engine never reaches mainstage; pad aborts, a landing burn runs on a reduced set',()=>{
 const run=(inject,phase,set)=>{const specs=engineSpecs(),sim={engines:createEngineStates(specs),specs:{engines:specs}},dt=1/120;let rec=null;if(inject)rec=injectFault(sim,{id:'ignition-failure',target:set[1]},rngStreams(4)('faults'));let maxPc=0;commandEngines(sim.engines,guardCommand(sim,{start:set,throttle:1}));for(let i=0;i<600;i++){enforceFaults(sim);stepEngines(sim.engines,specs,{dt,centerOfMass:COM});enforceFaults(sim);if(rec)maxPc=Math.max(maxPc,sim.engines.find(e=>e.id===rec.target).chamberPressure);}return {sim,rec,maxPc,outcome:ignitionOutcome(sim,{phase,set})};};
 const all=engineSpecs().map(s=>s.id),pad=run(true,'countdown',all);
 assert.equal(pad.outcome.action,'pad-abort');assert.deepEqual(pad.outcome.missing,['E1']);
 assert(pad.maxPc<=chamberThreshold({profile:ENGINE},.4)+1e-6&&pad.maxPc<chamberThreshold({profile:ENGINE}));
 assert.notEqual(pad.sim.engines.find(e=>e.id==='E1').mode,'mainstage');assert.equal(pad.sim.engines.find(e=>e.id==='E1').thrust,0);
 const land=run(true,'landing-burn',['E0','E1','E5']);assert.equal(land.outcome.action,'reduced-set');assert.deepEqual(land.outcome.running,['E0','E5']);
 assert.equal(run(false,'countdown',all).outcome.action,'nominal');assert.equal(run(false,'landing-burn',['E0','E1','E5']).outcome.action,'nominal');
});

test('AFSS terminates on envelope breach or breakup only',()=>{
 const envelope={origin:[0,0,0],up:[0,0,1],downrange:[1,0,0],maxCrossrange:8e3,minDownrange:-2e3,maxImpactCrossrange:20e3};
 assert.equal(afssCheck({position:[5e3,1e3,10e3],velocity:[900,10,600],envelope}).terminate,false);
 assert.deepEqual(afssCheck({position:[5e3,1e3,10e3],velocity:[900,10,600],envelope,breakup:true}),{terminate:true,reason:'breakup'});
 assert.equal(afssCheck({position:[5e3,9e3,10e3],velocity:[0,0,0],envelope}).reason,'crossrange');
 assert.equal(afssCheck({position:[-3e3,0,2e3],velocity:[0,0,0],envelope}).reason,'uprange');
 const r=afssCheck({position:[5e3,2e3,10e3],velocity:[100,600,300],envelope});assert.equal(r.reason,'impact-point');assert(Math.abs(r.impactCrossrange)>20e3);
});
