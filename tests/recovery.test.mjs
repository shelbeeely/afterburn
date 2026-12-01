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
    if(process.env.RECOVERY_DEBUG)for(const e of out.events)console.log(e.type,t.toFixed(1),'h',(heightAbove(rec.radius,r)/1e3).toFixed(2),'v',length(v).toFixed(0),'m',mass.toFixed(0),JSON.stringify(e,(k,x)=>typeof x==='number'?+x.toFixed(1):x));
    if(out.legDeploy&&legsAt===null)legsAt=t;
    if(process.env.RECOVERY_DEBUG==='3'&&out.phase==='landing-burn'&&(heightAbove(rec.radius,r)<120&&Math.abs(t%0.25)<dt/2)){const u=normalize(r),vr=dot(v,u);console.log('  L',t.toFixed(0),heightAbove(rec.radius,r).toFixed(0),vr.toFixed(1),length(sub(v,scale(u,vr))).toFixed(1),out.throttle.toFixed(2),(Math.acos(dot(qrotate(q,[0,1,0]),u))/DEG).toFixed(1),(Math.acos(dot(qrotate(out.attitudeTarget,[0,1,0]),u))/DEG).toFixed(1),length(ecefToEnu(rec.frame,r).slice(0,2).concat(0)).toFixed(0));}
    if(process.env.RECOVERY_DEBUG==='2'&&out.phase==='descent'&&Math.abs(t%5)<dt/2)console.log('  d',t.toFixed(0),(heightAbove(rec.radius,r)/1e3).toFixed(1),out.predicted.miss.map(x=>x.toFixed(0)).join(','),out.predicted.time.toFixed(0),out.finCommand.deflection.map(x=>(x/DEG).toFixed(1)).join(','),length(out.finCommand.force||[0,0,0]).toFixed(0));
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

export const CASES={
  rtls:{profile:'rtls',sep:separation({downrange:60000,gamma:50*DEG}),propellant:51000},
  asds:{profile:'asds',sep:separation({downrange:80000,speed:2180,gamma:30*DEG,cross:25}),propellant:24000,opts:{azimuth:AZIMUTH}},
};

if(process.env.RECOVERY_DEBUG){for(const [k,c] of Object.entries(CASES)){const res=simulate(c);console.log(k,JSON.stringify({...res,phases:[...res.phases],rec:undefined}),res.rec.touchdown);}}
