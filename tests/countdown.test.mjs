// Countdown closed loop: the T-clock drives local tank, engine and hold-down stand-ins that follow the shared
// TankState / EngineState / JointState contracts, and the stand-ins feed back into the next countdown step.
import test from 'node:test';import assert from 'node:assert/strict';
import {createCountdown,countdownStep,upperWindMax,COUNTDOWN} from '../dist/sim/countdown.js';
import {rngStreams} from '../dist/scenarios.js';

const PC=9e6,DT=1/120;
const ENGINES=Array.from({length:9},(_,i)=>({id:'M1D-'+(i+1),group:'booster',profile:{chamberPressure:PC}}));
const TANKS=[
  {id:'booster-lox',group:'booster',propellant:'LOX',capacity:287000},
  {id:'booster-rp1',group:'booster',propellant:'RP-1',capacity:123000},
  {id:'upper-lox',group:'upper',propellant:'LOX',capacity:75000},
  {id:'upper-rp1',group:'upper',propellant:'RP-1',capacity:32000}
];
const JOINTS=[1,2,3,4].map(i=>({id:'holddown-'+i,kind:'holddown'}));

/* Stand-in tanks: fill and boil-off (LOX only, stops once pressurized). Stepped in ground time. */
function stepTanks(states,{dt,fill,pressurize}){for(const s of states){const spec=TANKS.find(t=>t.id===s.id);
  s.ventMassFlow=spec.propellant==='LOX'&&s.mass>0&&!pressurize?spec.capacity*2e-5:0;
  s.mass=Math.min(spec.capacity,Math.max(0,s.mass+((fill[s.id]??0)-s.ventMassFlow)*dt));s.fillFraction=s.mass/spec.capacity;s.ullagePressure=pressurize?3.5e5:1.2e5;}}
/* Stand-in engines: off -> chill -> ignition -> spinup -> mainstage with a lagged chamber pressure. */
function commandEngines(states,cmd){for(const e of states){
  if(cmd.chill?.includes(e.id)&&e.mode==='off')e.mode='chill';
  if(cmd.start?.includes(e.id)&&(e.mode==='off'||e.mode==='chill')){e.mode='ignition';e.t=0;}
  if(cmd.shutdown?.includes(e.id)&&e.mode!=='failed'&&e.mode!=='off')e.mode='shutdown';}}
function stepEngines(states,dt){let thrust=0;for(const e of states){e.t=(e.t??0)+dt;
  if(e.mode==='ignition'&&e.t>.3)e.mode='spinup';
  const target=(e.mode==='spinup'||e.mode==='mainstage')?PC*(e.pcScale??1)*(e.hung?.5:1):0;
  e.chamberPressure+=(target-e.chamberPressure)*Math.min(1,dt/.5);
  if(e.mode==='spinup'&&!e.hung&&e.chamberPressure>.9*PC*(e.pcScale??1))e.mode='mainstage';
  if(e.mode==='shutdown'&&e.chamberPressure<.01*PC)e.mode='off';
  if(e.mode==='failed')e.chamberPressure=0;
  e.thrust=e.chamberPressure/PC*845e3;thrust+=e.thrust;}return thrust;}

/* Runs a full count. hooks.engines(states, tMinus) can inject faults; wind(simTime) gives upper-level wind. */
function run({seed=1,options={},wind=()=>20,hooks={},maxReal=400}={}){
  const rng=rngStreams(seed)('countdown');
  const c=createCountdown({tanks:TANKS,engines:ENGINES,joints:JOINTS,technicalHoldChance:0,...options},rng);
  const tanks=TANKS.map(t=>({id:t.id,mass:0,temperature:295,ullagePressure:1e5,wallTemperature:295,fillFraction:0,fillHeight:0,ventMassFlow:0,leakArea:0,leakMassFlow:0}));
  const engines=ENGINES.map(e=>({id:e.id,mode:'off',throttle:1,throttleCommand:1,chamberPressure:0,gimbal:[0,0],thrust:0,massFlow:0}));
  const joints=JOINTS.map(j=>({id:j.id,state:'intact'}));
  const body={altitude:0,velocity:0,mass:549000};
  let load={fill:{},pressurize:false};const trace={steps:[],releases:[],engineCommands:[],compressions:new Set(),terminalReal:null};
  let r;
  for(let i=0;i<maxReal/DT;i++){
    hooks.engines?.(engines,c.tMinus);
    r=countdownStep(c,{dt:DT,tanks,engines,upperWind:wind(c.simTime,c)});
    for(const cmd of r.commands){
      if(cmd.type==='load')load=cmd;
      if(cmd.type==='engines'){commandEngines(engines,cmd);trace.engineCommands.push({...cmd,tMinus:r.tMinus});}
      if(cmd.type==='release'){const j=joints.find(x=>x.id===cmd.joint);
        trace.releases.push({joint:cmd.joint,modes:engines.map(e=>e.mode),pcs:engines.map(e=>e.chamberPressure)});if(j.state==='intact')j.state='released';}
    }
    stepTanks(tanks,{dt:r.dtSim,fill:load.fill,pressurize:load.pressurize});
    const thrust=stepEngines(engines,DT);
    /* Hold-downs carry the load until every clamp is released. */
    if(joints.every(j=>j.state==='released')){body.velocity+=(thrust/body.mass-9.81)*DT;body.velocity=Math.max(0,body.velocity);body.altitude+=body.velocity*DT;}
    trace.compressions.add(r.timeCompression);
    if(r.events.some(e=>e.type==='terminal-count'))trace.terminalReal=c.realTime;
    if(r.phase==='liftoff'&&c.realTime-(c.log.find(e=>e.type==='liftoff').realTime)>3)break;
    if(r.scrubbed)break;
  }
  return {c,r,tanks,engines,joints,body,trace,types:c.log.map(e=>e.type)};
}

test('nominal count loads on chilled lines, runs the terminal count in real time and releases all four hold-downs at T-0',()=>{
  const {c,r,joints,body,trace,types,engines}=run();
  const order=['power-up','rp1-load','lox-load','upper-lox-load','engine-chill','strongback-retract','terminal-count','ignition','health-check','holddown-release','liftoff'];
  let at=-1;for(const t of order){const i=types.indexOf(t);assert(i>at,`${t} after the previous milestone: ${types.join(' ')}`);at=i;}
  assert.equal(r.phase,'liftoff');assert.equal(r.scrubbed,false);
  assert(joints.every(j=>j.state==='released'),'all four hold-downs released');assert.equal(trace.releases.length,4);
  for(const rel of trace.releases)assert(rel.modes.every(m=>m==='mainstage'),'release only with every engine in mainstage');
  assert(body.altitude>0.5,'the stack leaves the pad once released');
  const lox=c.log.find(e=>e.type==='lox-load');assert(lox.lineTemperature<=COUNTDOWN.loxLineReady,'LOX load waits for a chilled transfer line');
  assert(Math.abs(c.log.find(e=>e.type==='ignition').tMinus-3)<1e-6);assert(Math.abs(c.log.find(e=>e.type==='holddown-release').tMinus)<1e-6);
  const start=trace.engineCommands.find(x=>x.start);assert.deepEqual(start.start,ENGINES.map(e=>e.id),'all nine booster engines started');
  assert(trace.compressions.has(COUNTDOWN.timeCompression)&&trace.compressions.has(1),'compressed loading, real-time terminal count');
  const liftReal=c.log.find(e=>e.type==='liftoff').realTime;assert(Math.abs(liftReal-trace.terminalReal-60)<.05,`terminal count lasted ${liftReal-trace.terminalReal}s of real time`);
  assert(liftReal<80,'loading ran compressed behind the transition');
  assert(engines.every(e=>e.mode==='mainstage'));
});

test('a slow transfer-line chilldown holds propellant load until the line is cold',()=>{
  const {c,types}=run({options:{lineChillTau:300}});
  const h=c.log.find(e=>e.type==='hold'&&e.reason==='gate');assert(h&&h.milestone==='propellant-load','gate hold at propellant load');
  const lox=c.log.find(e=>e.type==='lox-load');assert(lox.tMinus<=COUNTDOWN.propellantLoad);assert(lox.lineTemperature<=COUNTDOWN.loxLineReady);
  assert(types.includes('holddown-release'),'the count still completes after the gate clears');
});

test('an ignition failure at T-2 s aborts: hold-hold-hold, every engine commanded off, clamps intact, no liftoff',()=>{
  const {c,r,joints,body,trace,types,engines}=run({hooks:{engines:(es,t)=>{if(t<=2&&es[4].mode!=='failed'&&es[4].mode!=='off')es[4].mode='failed';}}});
  assert(types.includes('hold-hold-hold'));const hh=c.log.find(e=>e.type==='hold-hold-hold');assert(hh.tMinus<=2&&hh.tMinus>1.9,'abort at the failure, not later');
  const shut=trace.engineCommands.find(x=>x.shutdown);assert(shut&&ENGINES.every(e=>shut.shutdown.includes(e.id)),'shutdown commanded for all engines');
  assert.equal(trace.releases.length,0,'no release command');assert(joints.every(j=>j.state==='intact'),'clamps intact');
  assert(!types.includes('liftoff'));assert.equal(body.altitude,0);
  assert(engines.every(e=>e.mode==='off'||e.mode==='failed'),'engines safed: '+engines.map(e=>e.mode));
  assert(r.scrubbed&&types.includes('scrub'),'abort ends in a scrub after safing');
});

test('never releases with any engine below mainstage or outside chamber-pressure limits',()=>{
  const faults=[
    es=>{es[2].hung=true;},                        /* stuck in spin-up */
    es=>{es[7].pcScale=.7;},                       /* mainstage flag but low chamber pressure: never reaches mainstage */
    (es,t)=>{if(t<=.5&&es[0].mode==='mainstage')es[0].chamberPressure=.5*PC;}, /* late pressure drop */
    (es,t)=>{if(t<=1&&es[3].mode!=='failed'&&es[3].mode!=='off')es[3].mode='failed';}
  ];
  for(const [i,f] of faults.entries()){
    const {joints,trace,types,body}=run({seed:10+i,hooks:{engines:(es,t)=>{if(t<=3)f(es,t);}}});
    assert.equal(trace.releases.length,0,`fault ${i}: no release`);assert(joints.every(j=>j.state==='intact'));
    assert(types.includes('hold-hold-hold'),`fault ${i} aborts`);assert.equal(body.altitude,0);
  }
});

test('a seeded upper-level wind violation inside T-10 min holds, recycles to T-10 min and then launches',()=>{
  /* Weather from the 'weather' stream: a jet-stream gust window that opens during the terminal count. */
  const w=rngStreams(7)('weather'),peak=60+10*w(),len=600+600*w();
  const profile=(h,t,c)=>{const gust=c&&c.tMinus<=45&&!c.gusted?(c.gustUntil??=c.simTime+len):c?.gustUntil;const on=gust!=null&&c.simTime<gust;if(c&&gust!=null&&!on)c.gusted=true;const k=Math.exp(-(((h-12000)/3000)**2));return [(on?peak:30)*k,5*k,0];};
  const wind=(t,c)=>upperWindMax((h,tt)=>profile(h,tt,c),t);
  const {c,types,joints,r}=run({seed:7,wind});
  const hold=c.log.find(e=>e.type==='hold'&&e.reason==='weather');assert(hold,'weather hold');assert(hold.wind>COUNTDOWN.windLimit);
  const rec=c.log.find(e=>e.type==='recycle');assert(rec&&rec.to===COUNTDOWN.recycleTo,'recycled to T-10 min');
  assert(types.indexOf('recycle')>types.indexOf('hold')&&types.lastIndexOf('terminal-count')>types.indexOf('recycle'),'count resumed and reached the terminal count again');
  assert.equal(r.phase,'liftoff');assert(joints.every(j=>j.state==='released'));
  assert.equal(c.recycles,1);
});

test('persistent high winds scrub once the window is used up; a technical hold is seeded and deterministic',()=>{
  const windy=run({wind:()=>80});assert(windy.r.scrubbed);assert.equal(windy.c.log.at(-1).type,'scrub');assert.equal(windy.c.log.at(-1).reason,'window');
  assert(windy.joints.every(j=>j.state==='intact'));assert(!windy.types.includes('ignition'));
  const a=run({seed:3,options:{technicalHoldChance:1,technicalScrubChance:0}}),b=run({seed:3,options:{technicalHoldChance:1,technicalScrubChance:0}});
  assert(a.c.log.some(e=>e.type==='hold'&&e.reason==='technical'));assert.equal(a.r.phase,'liftoff');
  assert.deepEqual(a.c.log,b.c.log,'same seed, same count');
  const other=run({seed:4,options:{technicalHoldChance:1,technicalScrubChance:0}});
  assert.notEqual(other.c.log.find(e=>e.reason==='technical').tMinus,a.c.log.find(e=>e.reason==='technical').tMinus,'hold time comes from the seed');
  const s=run({seed:3,options:{technicalHoldChance:1,technicalScrubChance:1}});assert(s.r.scrubbed);assert.equal(s.c.log.at(-1).reason,'technical');
});
