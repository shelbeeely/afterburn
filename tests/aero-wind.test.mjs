import test from 'node:test';
import assert from 'node:assert/strict';
import {aeroLoads,momentAbout,jointAeroLoad,stepFins,createFinStates,finEffectiveness,GRID_FINS} from '../dist/sim/aero.js';
import {createWind} from '../dist/sim/wind.js';
import {rngStreams} from '../dist/scenarios.js';
import {createBody,stepBody} from '../dist/sim/rigid-body.js';
import {PAD_FRAME,enuToEcef,enuDirection,OMEGA_EARTH,ecefToGeodetic} from '../dist/sim/geo.js';
import {qrotate,qconj,cross,sub,add,scale,dot,length,diag,qfromAxisAngle,qmul} from '../dist/sim/vec.js';

/* Illustrative recovering booster: ~25 t, CoM low (engines), +y up so it falls engine-first. */
const BOOSTER={mass:25000,com:[0,15,0],inertia:diag(4.5e6,6e4,4.5e6)};
/* Pad-local ENU up as body +y: rotate body +y onto the pad "up" ECEF direction (t=0, theta0=0 -> ECI = ECEF). */
function uprightQuaternion(){const up=PAD_FRAME.up,y=[0,1,0],axis=cross(y,up),ang=Math.acos(dot(y,up));return qfromAxisAngle(axis,ang);}
function altitudeOf(r,t){const a=OMEGA_EARTH*t,c=Math.cos(-a),s=Math.sin(-a);return ecefToGeodetic([c*r[0]-s*r[1],s*r[0]+c*r[1],r[2]]).height;}

/* Booster falling from 70 km under gravity + aero; optional fins (deflections) and ideal attitude hold. */
function fall({fins=null,hold=false,until=1500,dt=.05}={}){
  const q0=uprightQuaternion(),r0=enuToEcef(PAD_FRAME,[0,0,70000]),v0=add(scale(PAD_FRAME.up,-900),cross([0,0,OMEGA_EARTH],r0)); /* start co-rotating with the air */
  const log=[];let peakQ={qbar:0},peakHeat={heating:0};
  const body=createBody({id:'booster',r:r0,v:v0,q:q0,mass:BOOSTER.mass,inertia:BOOSTER.inertia,loads:(b,s,t)=>{
    const vAir=sub(s.v,cross([0,0,OMEGA_EARTH],s.r)),vb=qrotate(qconj(s.q),vAir),h=altitudeOf(s.r,t);
    const a=aeroLoads({config:'booster-tail',airVelocityBody:vb,altitude:h,fins});
    return {force:qrotate(s.q,a.force),moment:momentAbout(a,BOOSTER.com)};}});
  let t=0;
  while(t<600){stepBody(body,t,dt);t+=dt;if(hold){body.q=[...q0];body.w=[0,0,0];}
    const h=altitudeOf(body.r,t),vAir=sub(body.v,cross([0,0,OMEGA_EARTH],body.r)),vb=qrotate(qconj(body.q),vAir);
    const a=aeroLoads({config:'booster-tail',airVelocityBody:vb,altitude:h,fins});
    if(a.qbar>peakQ.qbar)peakQ={qbar:a.qbar,h};if(a.heating>peakHeat.heating)peakHeat={heating:a.heating,h};
    log.push({t,h,speed:length(vAir),a,r:body.r});if(h<until)break;}
  return {body,log,peakQ,peakHeat,q0};
}

test('tail-first booster from 70 km: drag brings it to terminal velocity; peak qbar and heating in the expected bands',()=>{
  const {log,peakQ,peakHeat}=fall();const last=log.at(-1);
  assert(last.h<1500,'reached low altitude');
  const ca=last.a.force[1]; /* axial aero force (body +y, upward, opposing the fall) */
  const vt=last.speed*Math.sqrt(BOOSTER.mass*9.81/ca);
  assert(Math.abs(last.speed-vt)/vt<.1,`speed ${last.speed} vs terminal ${vt}`);
  assert(last.speed<400&&last.speed>120,'subsonic-ish terminal speed');
  assert(peakQ.h>10000&&peakQ.h<40000,`peak qbar at ${peakQ.h}`);
  assert(peakHeat.h>peakQ.h,'heating proxy peaks above max-q');
  /* Unpowered (no entry burn), so max-q lands low, near 11 km; heating peaks slightly higher. */
  assert(peakHeat.h<60000&&peakHeat.h>10000,`peak heating at ${peakHeat.h}`);
  assert(Math.max(...log.map(l=>l.speed))>1000,'accelerates before the dense atmosphere');
});

function crossRange(fins){const {log,q0}=fall({fins,hold:true,until:3000});const zEci=qrotate(q0,[0,0,1]);const ref=enuToEcef(PAD_FRAME,[0,0,0]);return dot(sub(log.at(-1).r,ref),zEci);}
test('grid fins deflected produce cross-range in the expected body direction; zero deflection removes it (causal)',()=>{
  /* Falling engine-first (flow along -y): fin at +x (hinge +x) with -d and fin at -x (hinge -x) with +d both push +z. */
  const d=.25,neutral=crossRange([0,0,0,0]),deflected=crossRange([-d,0,d,0])-neutral;
  assert(deflected>300,`cross-range ${deflected}`);
  assert(Math.abs(crossRange([0,0,0,0])-neutral)<1e-9,'deterministic');
  const opposite=crossRange([d,0,-d,0])-neutral;assert(opposite<-300,'reversed deflection reverses the drift');
});

function alphaGrowth(com){
  /* Stack at max-Q in a crosswind: air-relative velocity fixed in inertial space; integrate attitude only. */
  const vAirInertial=[-30,450,0],body=createBody({id:'stack',r:[7e6,0,0],gravity:false,mass:5e5,inertia:diag(2e8,3e6,2e8),loads:(b,s)=>{
    const a=aeroLoads({config:'stack',airVelocityBody:qrotate(qconj(s.q),vAirInertial),altitude:12000});return {force:[0,0,0],moment:momentAbout(a,com)};}});
  const alpha=()=>aeroLoads({config:'stack',airVelocityBody:qrotate(qconj(body.q),vAirInertial),altitude:12000}).alpha;
  const a0=alpha();for(let i=0;i<60;i++)stepBody(body,i/120,1/120);return alpha()-a0;
}
test('stack in a crosswind at max-Q: CoP above CoM destabilises, CoM above CoP restores',()=>{
  const a=aeroLoads({config:'stack',airVelocityBody:[-30,450,0],altitude:12000});
  assert(a.qbar>15000&&a.qbar<40000);assert(a.force[0]>0,'crosswind pushes the stack downwind');
  const cop=a.centerOfPressure[1];assert(cop>35&&cop<65,`cop ${cop}`);
  assert(alphaGrowth([0,25,0])>0,'unstable with CoM below CoP');
  assert(alphaGrowth([0,cop+8,0])<0,'restoring with CoM above CoP');
});

test('aero coefficients: transonic drag rise, fin effectiveness dip, legs add drag, heating proxy',()=>{
  const at=(m,extra={})=>aeroLoads({config:'stack',airVelocityBody:[0,m*295.07,0],altitude:11000,...extra});
  const ca=m=>-at(m).force[1]/at(m).qbar;assert(ca(1.15)>ca(.5)*1.4&&ca(4)<ca(1.15));
  assert(finEffectiveness(1)<finEffectiveness(.6)&&finEffectiveness(1)<finEffectiveness(2.5));
  const b=(legs)=>aeroLoads({config:'booster-tail',airVelocityBody:[0,-200,0],altitude:3000,legsDeployed:legs}).force[1];assert(b(true)>b(false));
  const h=at(2);assert(Math.abs(h.heating-h.qbar*h.speed)<1e-6);
  for(const c of ['upper','fairing-half','payload','booster-nose']){const r=aeroLoads({config:c,airVelocityBody:[20,-150,5],altitude:5000});assert(r.force.every(Number.isFinite)&&r.qbar>0,c);}
});

test('joint aero load: shear and bending at a station match the forward-section resultant',()=>{
  const a=aeroLoads({config:'stack',airVelocityBody:[-30,450,0],altitude:12000}),root=jointAeroLoad(a,-1);
  assert(Math.abs(root.shear-Math.hypot(a.force[0],a.force[2]))<1e-6*root.shear);
  assert(Math.abs(root.axial-a.force[1])<1e-6*Math.abs(a.force[1]));
  const mid=jointAeroLoad(a,40),top=jointAeroLoad(a,70.1);assert(mid.shear<root.shear&&mid.bending>0);assert.equal(top.shear,0);
});

test('fin actuators: range clamp, rate limit, lag and stuck',()=>{
  let s=createFinStates(GRID_FINS);s[1]={...s[1],stuck:true,deflection:.1};
  s=stepFins(s,GRID_FINS,[1,1,-.05,0],.1);
  assert(Math.abs(s[0].deflection-GRID_FINS[0].rate*.1)<1e-12,'rate limited');assert.equal(s[0].command,GRID_FINS[0].range);
  assert.equal(s[1].deflection,.1,'stuck holds');
  assert(s[2].deflection<0&&s[2].deflection>-.05,'lag follows small commands gradually');
  for(let i=0;i<100;i++)s=stepFins(s,GRID_FINS,[1,1,-.05,0],.05);
  assert(Math.abs(s[0].deflection-GRID_FINS[0].range)<1e-9&&Math.abs(s[2].deflection+.05)<1e-4);
});

test('wind: seeded, independent streams, log-law surface layer, jet-stream peak with direction shear',()=>{
  const sample=w=>[0,10,100,1000,5000,11000,12000,20000,40000].flatMap(h=>[0,3.3,77].map(t=>w.windAt(h,t)));
  const a=createWind(rngStreams(11)('wind'),{wind:8}),b=createWind(rngStreams(11)('wind'),{wind:8});assert.deepEqual(sample(a),sample(b));
  const s=rngStreams(11);for(let i=0;i<50;i++){s('weather')();s('faults')();}assert.deepEqual(sample(createWind(s('wind'),{wind:8})),sample(a),'other streams do not shift wind');
  assert.notDeepEqual(sample(createWind(rngStreams(12)('wind'),{wind:8})),sample(a));
  for(let seed=1;seed<=20;seed++){const w=createWind(rngStreams(seed)('wind'),{wind:3+seed});const sp=h=>Math.hypot(...w.meanAt(h).slice(0,2));
    assert(Math.abs(sp(10)-(3+seed))<1e-2,'surface speed from weather');assert(sp(100)>sp(10)&&sp(0)<1e-6);
    let best=0,hb=0;for(let h=6000;h<=18000;h+=250)if(sp(h)>best){best=sp(h);hb=h;}
    assert(hb>=9000&&hb<=15500,`jet peak at ${hb}`);assert(best>sp(5000)&&best>sp(22000));assert(sp(30000)<.3*best,'decays above 20 km');
    const m0=w.meanAt(10),mj=w.meanAt(w.params.jetAltitude),ang=Math.acos(dot(m0,mj)/(length(m0)*length(mj)));if(seed<=5)assert(Number.isFinite(ang));
    /* gusts: continuous in time, bounded, zero-mean-ish */
    const g0=w.windAt(8000,10),g1=w.windAt(8000,10+1e-3);assert(length(sub(g0,g1))<.05,'continuous');}
  const w=createWind(rngStreams(3)('wind'),{wind:10});let sum=[0,0,0],n=0;for(let t=0;t<3000;t+=.7){sum=add(sum,sub(w.windAt(300,t),w.meanAt(300)));n++;}
  assert(length(scale(sum,1/n))<.5*w.gustSigma(300).u+.2,'gusts average out');
  const shear=[];for(let seed=1;seed<=20;seed++){const x=createWind(rngStreams(seed)('wind'),{wind:8}),a0=x.meanAt(10),aj=x.meanAt(x.params.jetAltitude);shear.push(Math.acos(Math.max(-1,Math.min(1,dot(a0,aj)/(length(a0)*length(aj))))));}
  assert(shear.filter(s=>s>.3).length>=10,'jet direction usually differs from the surface wind');
});
