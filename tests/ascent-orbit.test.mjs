import test from 'node:test';
import assert from 'node:assert/strict';
import {createAscent,ascentStep,launchAzimuth,ASCENT_DEFAULTS} from '../dist/sim/gnc/ascent.js';
import {orbitalElements,missionTargets,visViva} from '../dist/sim/orbit.js';
import {gravity,MU,R_EQ} from '../dist/sim/gravity.js';
import {PAD,geodeticToEcef,ecefToEci,ecefToEciVelocity,ecefToGeodetic,eciToEcef,OMEGA_EARTH} from '../dist/sim/geo.js';
import {add,sub,scale,cross,length,normalize,dot} from '../dist/sim/vec.js';
import {airAt} from '../dist/flight.js';
import {rngStreams} from '../dist/scenarios.js';
const DEG=Math.PI/180,G0=9.80665;
/* Illustrative two-stage point-mass vehicle (round public-order numbers, not flight data). */
const VEHICLE={
  s1:{dry:27200,prop:395700,thrustSL:7607e3,thrustVac:8227e3,isp:311,area:21.2,reserve:0},
  s2:{dry:4500,prop:92670,thrust:981e3,isp:348,area:21.2},fairing:1900,fairingAltitude:110e3,separationCoast:3,
};
const cd=m=>m<.8?.28:m<1.2?.28+.22*(m-.8)/.4:Math.max(.25,.5-.08*(m-1.2));
/* Closed-loop flight: guidance (or an open-loop program) returns direction and throttle once per step; RK4 integrates the point mass in ECI. */
function fly({target,dt=.05,payload=12000,control='guidance',guidanceOptions={},program,maxTime=4000,coastDt=1}){
  const rPad=ecefToEci(geodeticToEcef(PAD.latitude,PAD.longitude,PAD.height),0);
  let r=rPad,v=ecefToEciVelocity(geodeticToEcef(PAD.latitude,PAD.longitude,PAD.height),[0,0,0],0),t=0;
  let stage=1,s1prop=VEHICLE.s1.prop,s2prop=VEHICLE.s2.prop,fairing=true,engineOn=true,ignitionAt=0;
  const g=createAscent(target,guidanceOptions),log={maxQ:0,maxQTime:0,events:[],minAltitudeAfterLiftoff:Infinity};
  let cmd={direction:normalize(r),throttle:1,cutoff:false},seco=null;
  const mass=()=>(stage===1?VEHICLE.s1.dry+s1prop:0)+VEHICLE.s2.dry+s2prop+payload+(fairing?VEHICLE.fairing:0);
  const env=(rr,vv,tt)=>{const h=ecefToGeodetic(eciToEcef(rr,tt)).height,air=airAt(h),va=sub(vv,cross([0,0,OMEGA_EARTH],rr)),sp=length(va);return {h,air,va,sp,qbar:.5*air.density*sp*sp,mach:sp/air.soundSpeed};};
  const thrustAvail=e=>stage===1?VEHICLE.s1.thrustVac-(VEHICLE.s1.thrustVac-VEHICLE.s1.thrustSL)*Math.min(1,e.air.pressure/101325):VEHICLE.s2.thrust;
  const mdotFull=()=>stage===1?VEHICLE.s1.thrustVac/(VEHICLE.s1.isp*G0):VEHICLE.s2.thrust/(VEHICLE.s2.isp*G0);
  const deriv=(rr,vv,m,tt)=>{const e=env(rr,vv,tt),thr=engineOn&&t>=ignitionAt?cmd.throttle:0,T=thrustAvail(e)*thr,D=e.qbar*cd(e.mach)*(stage===1?VEHICLE.s1.area:VEHICLE.s2.area);
    const a=add(gravity(rr),scale(add(scale(cmd.direction,T),scale(e.sp>0?e.va:[0,0,0],-D/(e.sp||1))),1/m));return {dr:vv,dv:a,dm:-mdotFull()*thr};};
  while(t<maxTime){
    const e=env(r,v,t),m=mass();
    if(e.qbar>log.maxQ){log.maxQ=e.qbar;log.maxQTime=t;}
    if(t>5)log.minAltitudeAfterLiftoff=Math.min(log.minAltitudeAfterLiftoff,e.h);
    if(e.h<-10&&t>5)return {...log,crashed:true,t,guidance:g,final:orbitalElements(r,v)};
    if(fairing&&e.h>VEHICLE.fairingAltitude)fairing=false;
    const input={t,r,v,mass:m,thrust:thrustAvail(e),stage,qbar:e.qbar,airVelocity:e.va};
    cmd=control==='guidance'?ascentStep(g,input):program(input,{stage,t});
    if(stage===2&&cmd.cutoff&&engineOn){engineOn=false;seco=seco??{t,el:orbitalElements(r,v),mass:m,prop:s2prop};if(!target.transfer||g.phase==='orbit')break;}
    if(stage===2&&cmd.ignite){engineOn=true;}
    if(stage===2&&g.phase==='orbit'&&!engineOn)break;
    const step=engineOn?dt:coastDt;
    const k=(rr,vv,m)=>deriv(rr,vv,m,t);
    const a1=k(r,v,m),a2=k(add(r,scale(a1.dr,step/2)),add(v,scale(a1.dv,step/2)),m+a1.dm*step/2),a3=k(add(r,scale(a2.dr,step/2)),add(v,scale(a2.dv,step/2)),m+a2.dm*step/2),a4=k(add(r,scale(a3.dr,step)),add(v,scale(a3.dv,step)),m+a3.dm*step);
    r=add(r,scale(add(add(a1.dr,scale(a2.dr,2)),add(scale(a3.dr,2),a4.dr)),step/6));
    v=add(v,scale(add(add(a1.dv,scale(a2.dv,2)),add(scale(a3.dv,2),a4.dv)),step/6));
    const burned=-(a1.dm+2*a2.dm+2*a3.dm+a4.dm)/6*step;t+=step;
    if(stage===1){s1prop-=burned;if(s1prop<=VEHICLE.s1.reserve){log.events.push({type:'meco',t,altitude:env(r,v,t).h,speed:length(v)});stage=2;ignitionAt=t+VEHICLE.separationCoast;}}
    else{s2prop-=burned;if(s2prop<=0){s2prop=0;engineOn=false;log.events.push({type:'depletion',t});seco=seco??{t,el:orbitalElements(r,v),mass:mass(),prop:0,depleted:true};break;}}
  }
  const el=orbitalElements(r,v);
  return {...log,seco,final:el,guidance:g,t,s2prop};
}
const LEO={kind:'leo',perigeeAltitude:200e3,apogeeAltitude:300e3,inclination:51.6*DEG};
test('orbital elements recover a known orbit and its apsides',()=>{
  const rp=R_EQ+200e3,ra=R_EQ+300e3,a=(rp+ra)/2,i=51.6*DEG,O=40*DEG,w=30*DEG,nu=70*DEG,e=(ra-rp)/(ra+rp),p=a*(1-e*e);
  const rPf=[p/(1+e*Math.cos(nu))*Math.cos(nu),p/(1+e*Math.cos(nu))*Math.sin(nu),0],vPf=[-Math.sqrt(MU/p)*Math.sin(nu),Math.sqrt(MU/p)*(e+Math.cos(nu)),0];
  const rot=x=>{const c=Math.cos,s=Math.sin;let [X,Y,Z]=[x[0]*c(w)-x[1]*s(w),x[0]*s(w)+x[1]*c(w),x[2]];[Y,Z]=[Y*c(i)-Z*s(i),Y*s(i)+Z*c(i)];return [X*c(O)-Y*s(O),X*s(O)+Y*c(O),Z];};
  const el=orbitalElements(rot(rPf),rot(vPf));
  assert(Math.abs(el.semiMajorAxis-a)<1e-3);assert(Math.abs(el.eccentricity-e)<1e-10);
  for(const [k,x] of [['inclination',i],['raan',O],['argumentOfPerigee',w],['trueAnomaly',nu]])assert(Math.abs(el[k]-x)<1e-9,k);
  assert(Math.abs(el.perigeeAltitude-200e3)<1e-3&&Math.abs(el.apogeeAltitude-300e3)<1e-3);
  assert(Math.abs(el.period-2*Math.PI*Math.sqrt(a**3/MU))<1e-6);assert(Math.abs(el.specificEnergy+MU/(2*a))<1e-6);
  const c=orbitalElements([R_EQ+400e3,0,0],[0,Math.sqrt(MU/(R_EQ+400e3)),0]);assert(c.eccentricity<1e-12&&c.inclination===0&&Number.isFinite(c.trueAnomaly));
  const h=orbitalElements([R_EQ,0,0],[0,20e3,0]);assert(!h.bound&&h.apogeeRadius===Infinity&&h.period===Infinity);
});
test('mission targets are seeded LEO or GTO-like transfers',()=>{
  const kinds=new Set(),incs=new Set();
  for(let s=1;s<200;s++){const a=missionTargets(rngStreams(s)('mission')),b=missionTargets(rngStreams(s)('mission'));assert.deepEqual(a,b);kinds.add(a.kind);incs.add(Math.round(a.inclination/DEG*10)/10);
    if(a.kind==='leo'){assert(a.perigeeAltitude>=195e3&&a.perigeeAltitude<=205e3&&a.apogeeAltitude>=290e3&&a.apogeeAltitude<=310e3);assert([51.6,28.5].includes(Math.round(a.inclination/DEG*10)/10));}
    else{assert(a.coast&&a.transfer.apogeeAltitude>35e6);}}
  assert(kinds.has('leo')&&kinds.has('gto')&&incs.has(51.6)&&incs.has(28.5));
});
test('launch azimuth matches the spherical relation and clamps below the pad latitude',()=>{
  const az=launchAzimuth(51.6*DEG);assert(Math.abs(Math.sin(az.inertial)-Math.cos(51.6*DEG)/Math.cos(PAD.latitude))<1e-12);
  assert(az.rotating<az.inertial&&az.rotating>az.inertial-5*DEG,'Earth rotation turns the surface azimuth north');
  const low=launchAzimuth(28.5*DEG);assert(Math.abs(low.inertial-90*DEG)<1e-12);assert(Math.abs(low.reachableInclination-PAD.latitude)<1e-12);
});
let nominal;
const nominalFlight=()=>nominal??=fly({target:LEO});
test('closed loop: guidance flies the pad to a 51.6 deg LEO with q-bar inside the bucket',()=>{
  const f=nominalFlight(),el=f.seco.el;
  assert(f.seco&&!f.seco.depleted,'SECO came from guidance, not depletion');
  assert(el.perigeeAltitude>180e3,`perigee ${el.perigeeAltitude}`);
  assert(Math.abs(el.inclination-LEO.inclination)<.5*DEG,`inclination ${el.inclination/DEG}`);
  assert(Math.abs(el.apogeeAltitude-300e3)<25e3,`apogee ${el.apogeeAltitude}`);
  assert(f.maxQ<ASCENT_DEFAULTS.qbarLimit*1.06,`max q ${f.maxQ}`);
  const types=f.guidance.events.map(e=>e.type);for(const k of ['pitch-kick','gravity-turn','peg-start','seco-1'])assert(types.includes(k),k);
  assert(f.s2prop>0);
  console.log(`LEO: SECO T+${f.seco.t.toFixed(1)} s, ${(el.perigeeAltitude/1e3).toFixed(1)} x ${(el.apogeeAltitude/1e3).toFixed(1)} km, i=${(el.inclination/DEG).toFixed(3)} deg, max-Q ${(f.maxQ/1e3).toFixed(1)} kPa at T+${f.maxQTime.toFixed(1)}, S2 residual ${f.s2prop.toFixed(0)} kg`);
});
test('timestep halving converges to the same orbit',()=>{
  const coarse=fly({target:LEO,dt:.1}).seco.el,fine=nominalFlight().seco.el,finer=fly({target:LEO,dt:.025}).seco.el;
  const d=(a,b)=>({p:Math.abs(a.perigeeAltitude-b.perigeeAltitude),ap:Math.abs(a.apogeeAltitude-b.apogeeAltitude),i:Math.abs(a.inclination-b.inclination)});
  const d1=d(coarse,fine),d2=d(fine,finer);
  /* the energy cutoff lands on a step boundary, so apogee error scales with dt */
  assert(d1.p<500&&d1.ap<6e3&&d1.i<.02*DEG,JSON.stringify(d1));
  assert(d2.p<250&&d2.ap<3e3&&d2.i<.01*DEG,JSON.stringify(d2));
  console.log(`dt halving: |dperigee| ${d1.p.toFixed(1)} -> ${d2.p.toFixed(1)} m, |dapogee| ${d1.ap.toFixed(0)} -> ${d2.ap.toFixed(0)} m, |di| ${(d1.i/DEG).toFixed(5)} -> ${(d2.i/DEG).toFixed(5)} deg`);
});
test('28.5 deg target from LC-39A reaches the pad-latitude plane (due east)',()=>{
  const target={kind:'leo',perigeeAltitude:200e3,apogeeAltitude:300e3,inclination:28.5*DEG},f=fly({target,payload:14000}),el=f.seco.el;
  assert(!f.seco.depleted&&el.perigeeAltitude>180e3,`perigee ${el.perigeeAltitude}`);
  assert(Math.abs(el.inclination-target.inclination)<.5*DEG,`inclination ${el.inclination/DEG}`);
});
test('GTO-like target: SECO-1 parking orbit, coast to the equator, SES-2 apogee raise',()=>{
  const target={kind:'gto',perigeeAltitude:200e3,apogeeAltitude:225e3,inclination:28.5*DEG,coast:true,transfer:{apogeeAltitude:35786e3}};
  const f=fly({target,payload:4500,dt:.05,coastDt:.5}),types=f.guidance.events.map(e=>e.type),el=f.final;
  for(const k of ['seco-1','ses-2','seco-2'])assert(types.includes(k),k);
  const ses2=f.guidance.events.find(e=>e.type==='ses-2'),seco1=f.guidance.events.find(e=>e.type==='seco-1');
  assert(ses2.t-seco1.t>=ASCENT_DEFAULTS.coastMinimum);
  assert(el.perigeeAltitude>180e3,`perigee ${el.perigeeAltitude}`);
  assert(Math.abs(el.apogeeAltitude-35786e3)<500e3,`apogee ${el.apogeeAltitude}`);
  assert(Math.abs(el.inclination-28.5*DEG)<.5*DEG,`inclination ${el.inclination/DEG}`);
  console.log(`GTO: SECO-1 T+${seco1.t.toFixed(0)} s, SES-2 T+${ses2.t.toFixed(0)} s, ${(el.perigeeAltitude/1e3).toFixed(0)} x ${(el.apogeeAltitude/1e3).toFixed(0)} km, i=${(el.inclination/DEG).toFixed(2)} deg, S2 residual ${f.s2prop.toFixed(0)} kg`);
});
test('causal: q-bar bucket is what holds max-Q under the limit',()=>{
  const free=fly({target:LEO,guidanceOptions:{qbarLimit:1e9}});
  assert(free.maxQ>ASCENT_DEFAULTS.qbarLimit*1.15,`unthrottled max q ${free.maxQ}`);
  assert(nominalFlight().maxQ<ASCENT_DEFAULTS.qbarLimit*1.06);
});
test('causal: a fixed open-loop pitch program in place of guidance misses the orbit',()=>{
  const nominalSeco=nominalFlight().seco.t,az=launchAzimuth(LEO.inclination).rotating;
  const program=({t,r},{stage})=>{
    const up=normalize(r),east=normalize(cross([0,0,1],up)),north=cross(up,east),heading=add(scale(north,Math.cos(az)),scale(east,Math.sin(az)));
    /* tabulated pitch-from-vertical: 0 until 10 s, then linear to 65 deg at MECO, 90 deg (horizontal) on stage 2 */
    const pitch=stage===1?Math.min(65,Math.max(0,(t-10)*65/140))*DEG:Math.min(90,65+(t-153)*25/60)*DEG;
    return {direction:normalize(add(scale(up,Math.cos(pitch)),scale(heading,Math.sin(pitch)))),throttle:1,cutoff:stage===2&&t>=nominalSeco};
  };
  const f=fly({target:LEO,control:'guidance-off',program}),el=(f.seco??{el:f.final}).el;
  const hit=el.perigeeAltitude>180e3&&Math.abs(el.inclination-LEO.inclination)<.5*DEG&&Math.abs(el.apogeeAltitude-300e3)<25e3;
  assert(!hit,`open loop unexpectedly reached ${el.perigeeAltitude} x ${el.apogeeAltitude}`);
  console.log(`open loop: ${(el.perigeeAltitude/1e3).toFixed(0)} x ${(el.apogeeAltitude/1e3).toFixed(0)} km, i=${(el.inclination/DEG).toFixed(2)} deg, max-Q ${(f.maxQ/1e3).toFixed(1)} kPa`);
});
test('guidance is pure output: same inputs give the same commands, and it never moves the vehicle',()=>{
  const a=createAscent(LEO),b=createAscent(LEO),r=ecefToEci(geodeticToEcef(PAD.latitude,PAD.longitude,0),0),v=cross([0,0,OMEGA_EARTH],r),input={t:0,r,v,mass:5e5,thrust:7.6e6,stage:1,qbar:0};
  const ca=ascentStep(a,input),cb=ascentStep(b,input);assert.deepEqual(ca,cb);assert.deepEqual(input.r,r);assert(Math.abs(length(ca.direction)-1)<1e-12);
  assert(dot(ca.direction,normalize(r))>.9999,'vertical rise');
});
