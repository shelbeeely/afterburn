/* Booster recovery guidance (unit 12): closed-loop landings and causal checks.

   Plant (test-only stand-in for the vehicle, propulsion, aero and attitude units): a point-mass booster
   integrated in Earth-fixed ECEF with J2 gravity, Coriolis and centrifugal terms, ISA density, a Mach-
   dependent Cd (5% higher than the guidance model, as model mismatch), 1/3 engines of 845 kN SL /
   914 kN vac each with spool-up delay, propellant mass flow, and grid-fin lift from the commanded
   deflections. Attitude is simplified: body +y slews toward the commanded axis at a capped rate (RCS
   and aerodynamic rate when unpowered, gimbal rate when powered); Earth rotation of the attitude
   frame is ignored. Touchdown is the sphere-through-target height reaching zero (see recovery.js). */
import test from 'node:test';
import assert from 'node:assert/strict';
import {add,sub,scale,dot,cross,length,normalize,qmul,qrotate,qfromAxisAngle} from '../dist/sim/vec.js';
import {PAD,OMEGA_EARTH,createFrame,geodeticToEcef,ecefToEnu,enuDirection} from '../dist/sim/geo.js';
import {gravity} from '../dist/sim/gravity.js';
import {createRecovery,recoveryStep,predictImpact,stoppingDrop,airAt,boosterCd,finTangent,downrangeSite,heightAbove,qFromTo,LANDING_ZONE,RECOVERY_DEFAULTS} from '../dist/sim/gnc/recovery.js';

const DEG=Math.PI/180,G0=9.80665,OMEGA=[0,0,OMEGA_EARTH];
const AZIMUTH=60*DEG;   /* illustrative ground-track azimuth */

/* Separation state: `downrange` metres along the track at `altitude`, speed at flight-path angle gamma. */
function separation({downrange,altitude=65000,speed=2000,gamma,cross:crossVel=0}){
  const site=downrangeSite(AZIMUTH,downrange),f=createFrame(site.latitude,site.longitude,0);
  const r=geodeticToEcef(site.latitude,site.longitude,altitude);
  const along=[Math.sin(AZIMUTH),Math.cos(AZIMUTH),0],side=[Math.cos(AZIMUTH),-Math.sin(AZIMUTH),0];
  const v=enuDirection(f,add(add(scale(along,speed*Math.cos(gamma)),[0,0,speed*Math.sin(gamma)]),scale(side,crossVel)));
  return {r,v,q:qFromTo([0,1,0],normalize(v))};
}

function simulate({profile,sep,propellant,fins=true,opts={},dt=1/60,maxTime=1200}){
  const rec=createRecovery({profile,...opts});
  const o=rec.opts;let {r,v,q}=sep,mass=o.dryMass+propellant,spool=0,t=0,out=null,phases=new Set(),legsAt=null,minFin=0;
  const mdotFull=o.thrustVac/(o.ispVac*G0);
  while(t<maxTime){
    out=recoveryStep(rec,{t,dt,r,v,q,mass});
    phases.add(out.phase);
    if(out.legDeploy&&legsAt===null)legsAt=t;
    if(out.phase==='landed')break;
    const n={none:0,center:1,one:1,three:3}[out.engineSet];
    spool=n>0?spool+dt:0;
    const h=heightAbove(rec.radius,r),air=airAt(h),s=length(v),up=normalize(r);
    const axis=qrotate(q,[0,1,0]),tgtAxis=qrotate(out.attitudeTarget,[0,1,0]);
    const rate=(n>0?20:10)*DEG,ang=Math.acos(Math.max(-1,Math.min(1,dot(axis,tgtAxis))));
    if(ang>1e-9){const c=cross(axis,tgtAxis);q=length(c)>1e-12?qmul(qfromAxisAngle(c,Math.min(ang,rate*dt)),q):q;}
    const factor=Math.max(0,Math.min(1,(spool-0.3)/0.4)),thr=n>0?Math.max(o.throttleMin,Math.min(1,out.throttle)):0;
    const fuel=mass>o.dryMass;
    const thrust=fuel?n*thr*factor*(o.thrustVac-(o.thrustVac-o.thrustSL)*air.pressure/101325):0;
    let f=scale(qrotate(q,[0,1,0]),thrust);
    const qbar=0.5*air.density*s*s;
    if(fins&&out.finCommand.deploy)o.fins.forEach((fin,i)=>{f=add(f,qrotate(q,scale(finTangent(fin),qbar*fin.area*o.finLiftSlope*out.finCommand.deflection[i])));});
    if(s>0)f=sub(f,scale(v,0.5*air.density*s*1.05*boosterCd(s/air.soundSpeed)*o.area));
    const acc=add(sub(sub(gravity(r),scale(cross(OMEGA,v),2)),cross(OMEGA,cross(OMEGA,r))),scale(f,1/mass));
    v=add(v,scale(acc,dt));r=add(r,scale(v,dt));
    if(fuel)mass-=n*thr*factor*mdotFull*dt;
    t+=dt;
    if(heightAbove(rec.radius,r)<=0&&out.phase!=='landing-burn'){/* impact without a burn in progress */
      const up2=normalize(r),vr=dot(v,up2);return {crashed:true,vz:vr,lateral:length(sub(v,scale(up2,vr))),miss:length(ecefToEnu(rec.frame,r).slice(0,2)),phases,rec,t};}
  }
  const td=rec.touchdown;
  return td?{crashed:-td.vz>2||td.lateral>1,vz:td.vz,lateral:td.lateral,miss:td.miss,phases,rec,t,legsAt,propellantLeft:mass-o.dryMass}:{crashed:true,timeout:true,phases,rec,t};
}

const CASES={
  rtls:{profile:'rtls',sep:separation({downrange:60000,gamma:50*DEG}),propellant:51000},
  asds:{profile:'asds',sep:separation({downrange:80000,speed:2180,gamma:30*DEG,cross:25}),propellant:24000,opts:{azimuth:AZIMUTH}},
};


const withinLimits=res=>{assert.ok(!res.crashed,`crashed: ${JSON.stringify({vz:res.vz,lateral:res.lateral,miss:res.miss,timeout:res.timeout})}`);assert.ok(-res.vz<2,`vz ${res.vz}`);assert.ok(res.lateral<1,`lateral ${res.lateral}`);assert.ok(res.miss<20,`miss ${res.miss}`);};
const legsInTime=res=>{assert.ok(res.legsAt!==null,'legs never commanded');assert.ok(res.rec.touchdown.time-res.legsAt>=res.rec.opts.deployTime,'legs commanded too late to finish deploying');};

test('illustrative landing sites: LZ ~9 km south of LC-39A, droneship ~600 km down the ground track', ()=>{
  const e=ecefToEnu(createFrame(PAD.latitude,PAD.longitude,0),geodeticToEcef(LANDING_ZONE.latitude,LANDING_ZONE.longitude,0));
  assert.ok(Math.abs(e[1]+9000)<50&&Math.abs(e[0])<3000,`LZ enu ${e}`);
  const rec=createRecovery({profile:'asds',azimuth:AZIMUTH}),d=ecefToEnu(createFrame(PAD.latitude,PAD.longitude,0),rec.frame.origin);
  assert.ok(Math.abs(Math.hypot(d[0],d[1])-600e3)<5e3,`asds range ${Math.hypot(d[0],d[1])}`);
});

test('profile comes from the rng stream when not given, never Math.random', ()=>{
  const saved=Math.random;Math.random=()=>{throw new Error('Math.random used');};
  try{assert.equal(createRecovery({},()=>0.1).profile,'rtls');assert.equal(createRecovery({},()=>0.9).profile,'asds');}finally{Math.random=saved;}
});

test('predictImpact: drag shortens the arc and reports peak q-bar/heating; vacuum drop matches free fall', ()=>{
  const {r,v}=CASES.asds.sep,radius=createRecovery({profile:'asds',azimuth:AZIMUTH}).radius;
  const drag=predictImpact(r,v,{mass:40000,radius}),vac=predictImpact(r,v,{mass:40000,radius,area:0});
  assert.ok(length(sub(vac.impact,r))>length(sub(drag.impact,r))+1e3);
  assert.ok(drag.peakQbar<vac.peakQbar&&drag.peakQbar>1e4&&drag.peakHeating>0);
  const p=geodeticToEcef(0,0,1000),fall=predictImpact(p,[0,0,0],{radius:length(p)-1000,area:0,dt:0.05});
  assert.ok(Math.abs(fall.time-Math.sqrt(2*1000/9.78))<0.1,`fall ${fall.time}`);
});

test('hover-slam stopping drop matches the constant-deceleration solution without drag', ()=>{
  const o=RECOVERY_DEFAULTS,s=stoppingDrop({altitude:0,vz:-200,mass:30000,engines:1,throttle:0.7,thrustSL:845e3,thrustVac:845e3,massFlow:0,cdA:0,vTouch:0,dt:0.001});
  const a=0.7*845e3/30000-G0;assert.ok(Math.abs(s.drop-200*200/(2*a))<2,`drop ${s.drop}`);
  const withDrag=stoppingDrop({altitude:3000,vz:-200,mass:30000,engines:1,throttle:0.7,thrustSL:845e3,thrustVac:914e3,massFlow:o.thrustVac/(o.ispVac*G0),cdA:o.area});
  assert.ok(withDrag.drop<s.drop);
});

test('RTLS closed loop: flip, boostback, entry, fins and hover-slam land on the LZ within limits', ()=>{
  const res=simulate(CASES.rtls);
  for(const p of ['flip','boostback','coast','entry-burn','descent','landing-burn','landed'])assert.ok(res.phases.has(p),p);
  withinLimits(res);legsInTime(res);
});

test('ASDS closed loop: no boostback, lands on the droneship ~600 km downrange within limits', ()=>{
  const res=simulate(CASES.asds);
  assert.ok(!res.phases.has('boostback'));
  for(const p of ['flip','coast','entry-burn','descent','landing-burn','landed'])assert.ok(res.phases.has(p),p);
  withinLimits(res);legsInTime(res);
});

test('causal: without grid-fin steering both profiles miss the target by more than 200 m', ()=>{
  for(const k of ['rtls','asds']){const res=simulate({...CASES[k],fins:false});assert.ok(res.miss>200,`${k} miss ${res.miss}`);}
});

test('causal: a landing burn lit 5 s late crashes', ()=>{
  const c=CASES.asds,res=simulate({...c,opts:{...c.opts,ignitionBias:5}});
  assert.ok(res.crashed&&-res.vz>10,`vz ${res.vz}`);
});

test('commands use the mission shape and the step is deterministic', ()=>{
  const run=()=>{const rec=createRecovery({profile:'rtls'}),{r,v,q}=CASES.rtls.sep,outs=[];for(let i=0;i<600;i++)outs.push(recoveryStep(rec,{t:i/60,dt:1/60,r,v,q,mass:78000}));return outs;};
  const a=run(),b=run();assert.deepEqual(a,b);
  const cmds=a.flatMap(o=>o.commands);
  assert.ok(cmds.every(c=>['engines','rcs','deploy'].includes(c.type)));
  assert.ok(cmds.some(c=>c.type==='rcs'&&c.enabled));
  const last=a.at(-1);assert.equal(last.attitudeTarget.length,4);assert.ok(['none','three','one','center'].includes(last.engineSet));
});
