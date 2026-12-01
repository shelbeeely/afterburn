import test from 'node:test';import assert from 'node:assert/strict';
import {createMission,missionStep,legacyPhaseFor,BOOSTER_ENGINES,UPPER_ENGINE} from '../dist/sim/mission.js';

/* Closed loop: a synthetic but physically consistent point-mass plant (thrust from engine modes,
   propellant drawn by mass flow, exponential atmosphere for q-bar and the q*v heating proxy,
   pusher-driven clearance after release, RCS-damped attitude) driven only by the sequencer's
   commands. Guidance is a tiny stand-in with the ascentStep output shape. Numbers illustrative. */
const G=9.81,M1D={thrust:845e3,mdot:305},MVAC={thrust:981e3,mdot:288};
function plant(over={}){
  const p={t:-2,h:0,v:0,mB:410000,mU:111000,payload:8000,fairing:1900,boosterDry:25600,upperDry:4000,
    released:new Set(),sepT:null,payloadT:null,rcs:false,attErr:.3,rate:.02,engines:{},timers:{},
    pusher:.6,coast:0,guidance:{cutoff:false,phase:'ascent'},vSeco1:7800,dvSes2:1500,secondBurn:false,
    vAtSes2:null,...over};
  for(const id of BOOSTER_ENGINES)p.engines[id]='mainstage';p.engines[UPPER_ENGINE]='off';
  return p;
}
function apply(p,cmds){
  for(const c of cmds){
    if(c.type==='engines'){
      for(const id of c.start||[]){p.engines[id]='ignition';p.timers[id]=0;}
      for(const id of c.shutdown||[]){if(p.engines[id]!=='off'){p.engines[id]='shutdown';p.timers[id]=0;}}
    }else if(c.type==='release'){p.released.add(c.joint);if(c.joint==='interstage')p.sepT=p.t;if(c.joint==='payload-adapter')p.payloadT=p.t;}
    else if(c.type==='rcs')p.rcs=c.mode==='attitude-hold';
  }
}
function advance(p,dt){
  const next={ignition:['spinup',.3],spinup:['mainstage',.3],shutdown:['off',.8]};
  for(const id in p.engines){const n=next[p.engines[id]];if(!n)continue;p.timers[id]+=dt;if(p.timers[id]>=n[1]){p.engines[id]=n[0];p.timers[id]=0;}}
  const sep=p.released.has('interstage'),fairingOn=!p.released.has('fairing-a');
  let thrust=0;
  for(const id of BOOSTER_ENGINES)if(p.engines[id]==='mainstage'&&p.mB>0&&!sep){thrust+=M1D.thrust;p.mB=Math.max(0,p.mB-M1D.mdot*dt);}
  if(p.engines[UPPER_ENGINE]==='mainstage'&&p.mU>0){thrust+=MVAC.thrust;p.mU=Math.max(0,p.mU-MVAC.mdot*dt);}
  const mass=(sep?0:p.boosterDry+p.mB)+p.upperDry+p.mU+(p.released.has('payload-adapter')?0:p.payload)+(fairingOn?p.fairing:0);
  const gamma=p.v<60?Math.PI/2:Math.PI/2-1.35*Math.min(1,(p.v-60)/2500);
  const gEff=G*Math.max(0,1-p.v*p.v/7800**2);
  if(p.t>=0){p.v=Math.max(0,p.v+(thrust/mass-gEff*Math.sin(gamma))*dt);p.h+=p.v*Math.sin(gamma)*dt;}
  if(sep)p.clearance=(p.clearance||0)+p.pusher*dt+(p.engines[UPPER_ENGINE]==='mainstage'?.5*MVAC.thrust/mass*dt*dt:0);
  if(p.payloadT!==null)p.payloadClearance=(p.payloadClearance||0)+.4*dt;
  if(p.rcs){p.attErr*=Math.exp(-dt/8);p.rate*=Math.exp(-dt/4);}
  /* Guidance stand-in: cutoff on target speed; a GTO coast reignites after a parking arc. */
  const g=p.guidance;
  if(g.phase==='ascent'&&p.v>=p.vSeco1&&sep)p.guidance={cutoff:true,phase:p.secondBurn?'coast':'orbit'};
  else if(g.phase==='coast'){p.coast+=dt;p.guidance=p.coast>=600?{cutoff:false,ignite:true,phase:'transfer'}:{cutoff:true,phase:'coast'};}
  else if(g.phase==='transfer'){if(p.vAtSes2===null)p.vAtSes2=p.v;p.guidance={cutoff:p.v>=p.vAtSes2+p.dvSes2,phase:p.v>=p.vAtSes2+p.dvSes2?'orbit':'transfer'};}
  p.t+=dt;
}
function input(p){
  const rho=1.225*Math.exp(-p.h/8500),qbar=.5*rho*p.v*p.v;
  return {time:p.t,liftedOff:p.t>=0,altitude:p.h,qbar,heating:qbar*p.v,mach:p.v/300,
    propellant:{booster:p.mB,upper:p.mU},engines:{...p.engines},
    clearance:{interstage:p.clearance||0,'payload-adapter':p.payloadClearance||0},
    guidance:{...p.guidance},orbit:{perigeeAltitude:p.h,apogeeAltitude:p.h},
    payload:{attitudeError:p.attErr,rates:[p.rate,0,0]}};
}
function run(plantOver={},missionOver={},tEnd=1400,dt=.1){
  const p=plant(plantOver),m=createMission(missionOver),events=[],legacy=[],trace=[];
  while(p.t<tEnd&&m.phase!=='complete'){
    const inp=input(p),out=missionStep(m,inp);
    for(const e of out.events)events.push({...e,heating:inp.heating,input:inp});
    if(legacy.at(-1)!==out.legacyPhase)legacy.push(out.legacyPhase);
    trace.push({t:inp.time,heating:inp.heating,phase:out.phase,commands:out.commands});
    apply(p,out.commands);advance(p,dt);
  }
  return {p,m,events,types:events.map(e=>e.type),legacy,trace};
}

test('closed-loop LEO mission runs liftoff to payload separation in order, on conditions',()=>{
  const r=run();
  assert.deepEqual(r.types,['liftoff','max-q','meco','booster-cutoff','separation','ses-1','upper-ignition',
    'fairing-separation','seco-1','upper-cutoff','payload-separation','complete']);
  assert.deepEqual(r.legacy,['flight','coast','separation','upper-stage','final-coast','complete']);
  const at=type=>r.events.find(e=>e.type===type);
  /* Max-Q is the q-bar peak, MECO holds the recovery reserve, release waits for tail-off. */
  assert.ok(at('max-q').qbar>5000&&at('max-q').time<at('meco').time);
  assert.ok(Math.abs(at('meco').input.propellant.booster-30000)<500,'MECO at the recovery reserve');
  assert.ok(BOOSTER_ENGINES.every(id=>at('separation').input.engines[id]==='off'));
  /* SES-1 only after the clearance gate. */
  assert.ok(at('ses-1').input.clearance.interstage>=4);
  /* Fairing only after heating falls below threshold, and heating was above it at SES-1. */
  assert.ok(at('ses-1').heating>1135,'heating still high at SES-1 so the gate matters');
  assert.ok(at('fairing-separation').heating<1135);
  const fairingT=at('fairing-separation').time;
  assert.ok(r.trace.filter(s=>s.t>fairingT-.5&&s.t<=fairingT).every(s=>s.heating<1135));
  /* Payload goes only with engine off, fairing gone, attitude held and rates small. */
  const ps=at('payload-separation');
  assert.ok(ps.input.payload.attitudeError<=2*Math.PI/180&&ps.input.engines[UPPER_ENGINE]==='off');
  assert.ok(r.p.v>=7800&&r.m.phase==='complete');
  /* Commands use the shared shape and real joint/engine ids. */
  const cmds=r.trace.flatMap(s=>s.commands);
  assert.deepEqual(cmds.filter(c=>c.type==='release').map(c=>c.joint),['interstage','fairing-a','fairing-b','payload-adapter']);
  assert.deepEqual(cmds.find(c=>c.shutdown&&c.shutdown.length>1).shutdown,BOOSTER_ENGINES);
  assert.ok(cmds.some(c=>c.type==='engines'&&c.start?.[0]==='mvac'));
});

test('GTO-like mission coasts, waits for guidance ignite, then SES-2 and SECO-2',()=>{
  const r=run({secondBurn:true,payload:3000,vSeco1:7700,dvSes2:900},{secondBurn:true},3000);
  assert.deepEqual(r.types.filter(t=>/seco|ses-2|upper-cutoff|payload|complete/.test(t)),
    ['seco-1','ses-2','seco-2','upper-cutoff','payload-separation','complete']);
  const at=type=>r.events.find(e=>e.type===type);
  assert.ok(at('ses-2').input.guidance.ignite===true);
  assert.ok(at('seco-2').time-at('ses-2').time>10,'SECO-2 is not the coast cutoff flag');
  assert.deepEqual(r.legacy,['flight','coast','separation','upper-stage','final-coast','upper-stage','final-coast','complete']);
});

test('expendable booster cuts off on depletion, not the reserve',()=>{
  const r=run({},{recovery:false});
  const meco=r.events.find(e=>e.type==='meco');
  assert.equal(meco.reason,'depletion');assert.ok(meco.input.propellant.booster<=50);
  assert.equal(r.m.phase,'complete');
});

test('causal: with no clearance growth SES-1 never commands MVac start',()=>{
  const r=run({pusher:0},{},400);
  assert.ok(r.types.includes('separation'));
  assert.ok(!r.types.includes('ses-1'));
  assert.ok(!r.trace.some(s=>s.commands.some(c=>c.start?.includes('mvac'))));
  assert.equal(r.m.phase,'separation');
});

test('causal: fairing stays on while heating stays high, and payload waits for it',()=>{
  const r=run({},{fairingHeating:0},1400);
  assert.ok(!r.types.includes('fairing-separation')&&!r.types.includes('payload-separation'));
});

test('legacy phase mapping covers every sequencer phase',()=>{
  assert.equal(legacyPhaseFor('ascent'),'flight');assert.equal(legacyPhaseFor('meco'),'coast');
  assert.equal(legacyPhaseFor('parking-coast'),'final-coast');assert.equal(legacyPhaseFor('complete'),'complete');
});
