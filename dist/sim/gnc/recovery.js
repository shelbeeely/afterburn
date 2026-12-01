/* Booster recovery guidance (Phase 5, unit 12).

   createRecovery({profile:'rtls'|'asds', target, ...}, rng) builds a pure state object;
   recoveryStep(r, input) advances it one fixed step and returns
   {phase, attitudeTarget, throttle, engineSet, finCommand, legDeploy, rcs, commands, events, predicted}.

   Frames: positions and velocities are Earth-fixed (ECEF, metres, Earth-relative m/s). The attitude
   quaternion q is body -> ECEF, body +y toward the nose (engines push along +y). Altitude is measured
   above the sphere through the landing target (exact at the target, within ~1 km of the WGS84
   ellipsoid over a 600 km arc), which keeps the hundreds of ballistic predictions per second cheap.

   Phases: flip (RCS/cold-gas reorientation) -> boostback (RTLS only, 3 engines, then centre-engine trim
   until the predicted impact with drag reaches the target) -> coast (apogee, engines-first hold, fins
   out) -> entry-burn (3 engines, triggered when the ballistic prediction crosses a q-bar/heating
   limit) -> descent (grid fins steer the predicted impact error) -> landing-burn (hover-slam ignition
   solved from the predicted stopping drop; closed-loop throttle and attitude) -> landed.
   Legs deploy at a time-to-go that covers their deploy time.

   Every constant here is illustrative: not measured Falcon 9 data, not a flight-software
   reconstruction. Pure module: no globals, no Math.random (rng only picks the profile when none is
   given). Commands use the mission command shape ({type:'engines'|'rcs'|'deploy', ...}). */
import {add,sub,scale,dot,cross,length,normalize,qmul,qconj,qrotate,qfromAxisAngle} from '../vec.js';
import {PAD,PAD_FRAME,OMEGA_EARTH,createFrame,geodeticToEcef,ecefToGeodetic,ecefToEnu,enuDirection,enuToEcef} from '../geo.js';
import {gravity} from '../gravity.js';

const G0=9.80665,R_AIR=287.053,DEG=Math.PI/180,R_MEAN=6371000;
const OMEGA=[0,0,OMEGA_EARTH];

/* International Standard Atmosphere to 86 km, isothermal above (illustrative stand-in for the aero unit). */
const ISA=[[0,288.15,-0.0065,101325],[11000,216.65,0,22632.06],[20000,216.65,0.001,5474.889],[32000,228.65,0.0028,868.0187],[47000,270.65,0,110.9063],[51000,270.65,-0.0028,66.93887],[71000,214.65,-0.002,3.956420],[86000,186.87,0,0.3734]];
export function airAt(altitude){
  const h=Math.max(0,altitude);let b=ISA[0];for(const l of ISA)if(h>=l[0])b=l;
  const [h0,t0,lapse,p0]=b,temperature=t0+lapse*(h-h0);
  const pressure=lapse===0?p0*Math.exp(-G0*(h-h0)/(R_AIR*t0)):p0*Math.pow(temperature/t0,-G0/(R_AIR*lapse));
  return {temperature,pressure,density:pressure/(R_AIR*temperature),soundSpeed:Math.sqrt(1.4*R_AIR*temperature)};
}
/* Stagnation heating proxy (Sutton-Graves form, nose radius 1 m), W/m^2. Illustrative scale only. */
export const heatingProxy=(density,speed,noseRadius=1)=>1.7415e-4*Math.sqrt(Math.max(0,density)/noseRadius)*speed*speed*speed;
/* Tail-first booster drag coefficient vs Mach (illustrative). */
export const boosterCd=mach=>0.85+0.45*Math.exp(-(((mach-1.3)/0.7)**2))+(mach>1.3?0.15*Math.min(1,(mach-1.3)/2):0);

/* Illustrative landing sites. LZ: ~9 km south (and 2 km east) of LC-39A on the Cape Canaveral side,
   in the spirit of the public landing-zone geography; not a surveyed pad position. */
function enuSite(frame,e){const g=ecefToGeodetic(enuToEcef(frame,e));return {latitude:g.latitude,longitude:g.longitude,height:0};}
export const LANDING_ZONE=Object.freeze({id:'lz-illustrative',...enuSite(PAD_FRAME,[2000,-9000,0])});
/* Great-circle point `range` metres from `from` along initial azimuth (rad, from north toward east). */
export function downrangeSite(azimuth,range,from=PAD){
  const d=range/R_MEAN,l1=from.latitude,sl=Math.sin(l1)*Math.cos(d)+Math.cos(l1)*Math.sin(d)*Math.cos(azimuth),l2=Math.asin(sl);
  const lon=from.longitude+Math.atan2(Math.sin(azimuth)*Math.sin(d)*Math.cos(l1),Math.cos(d)-Math.sin(l1)*sl);
  return {latitude:l2,longitude:lon,height:0};
}
/* ASDS: droneship ~600 km down the ground track (illustrative). */
export const asdsSite=(azimuth,range=600e3,from=PAD)=>({id:'asds-illustrative',...downrangeSite(azimuth,range,from)});

/* Height above the sphere of radius `radius` centred on the Earth (see header). */
export const heightAbove=(radius,p)=>length(p)-radius;

/* Shortest-arc rotation taking unit vector a to unit vector b. */
export function qFromTo(a,b){
  const c=cross(a,b),d=dot(a,b);
  if(d<-0.999999){let axis=cross([1,0,0],a);if(length(axis)<1e-6)axis=cross([0,0,1],a);return qfromAxisAngle(axis,Math.PI);}
  const w=1+d,l=Math.hypot(c[0],c[1],c[2],w);return [c[0]/l,c[1]/l,c[2]/l,w/l];
}
/* Target attitude that points body +y along `axis` (ECEF), keeping roll by a minimal rotation from q. */
export const pointAxis=(q,axis)=>qmul(qFromTo(qrotate(q,[0,1,0]),normalize(axis)),q);
const angleBetween=(a,b)=>Math.acos(Math.max(-1,Math.min(1,dot(normalize(a),normalize(b)))));

/* Earth-fixed ballistic acceleration with drag: gravity (J2) plus Coriolis and centrifugal terms. */
function ballisticAccel(p,v,o){
  const h=heightAbove(o.radius,p),air=o.air(h),vAir=o.wind?sub(v,o.wind):v,s=length(vAir);
  let a=sub(sub(gravity(p),scale(cross(OMEGA,v),2)),cross(OMEGA,cross(OMEGA,p)));
  if(o.cdA>0&&s>0){const cd=typeof o.cd==='function'?o.cd(s/air.soundSpeed):o.cd;a=sub(a,scale(vAir,0.5*air.density*s*cd*o.area/o.mass));}
  return a;
}
/* Predict the ballistic impact (with drag) from r,v (ECEF). Returns impact point/time/velocity plus the
   peak q-bar and heating along the arc, the first time either exceeds its limit, and the velocity at
   the entry interface. RK4 with a 1 s step and linear interpolation at the ground. */
export function predictImpact(r,v,o={}){
  const opts={mass:30000,area:Math.PI*1.83*1.83,cd:boosterCd,air:airAt,radius:length(r)-65000,dt:1,maxTime:1500,qbarLimit:Infinity,heatLimit:Infinity,entryAltitude:70000,wind:null,...o};
  opts.cdA=opts.area>0?1:0;
  let p=r,vel=v,t=0,peakQbar=0,peakHeating=0,exceedTime=null,entryVelocity=null,h=heightAbove(opts.radius,p);
  const sample=(pp,vv,tt)=>{const hh=heightAbove(opts.radius,pp),air=opts.air(hh),s=length(opts.wind?sub(vv,opts.wind):vv),q=0.5*air.density*s*s,heat=heatingProxy(air.density,s);
    if(q>peakQbar)peakQbar=q;if(heat>peakHeating)peakHeating=heat;if(exceedTime===null&&(q>opts.qbarLimit||heat>opts.heatLimit))exceedTime=tt;return hh;};
  sample(p,vel,0);
  if(h<=0)return {impact:p,time:0,velocity:vel,peakQbar,peakHeating,exceedTime,entryVelocity:vel,apogee:h};
  let apogee=h;
  while(t<opts.maxTime){
    const dt=opts.dt,f=(pp,vv)=>ballisticAccel(pp,vv,opts);
    const a1=f(p,vel),p2=add(p,scale(vel,dt/2)),v2=add(vel,scale(a1,dt/2)),a2=f(p2,v2),p3=add(p,scale(v2,dt/2)),v3=add(vel,scale(a2,dt/2)),a3=f(p3,v3),p4=add(p,scale(v3,dt)),v4=add(vel,scale(a3,dt)),a4=f(p4,v4);
    const np=add(p,scale(add(add(vel,v4),scale(add(v2,v3),2)),dt/6)),nv=add(vel,scale(add(add(a1,a4),scale(add(a2,a3),2)),dt/6));
    const nh=sample(np,nv,t+dt);
    if(entryVelocity===null&&h>opts.entryAltitude&&nh<=opts.entryAltitude){const k=(h-opts.entryAltitude)/(h-nh);entryVelocity=add(vel,scale(sub(nv,vel),k));}
    if(nh>apogee)apogee=nh;
    if(nh<=0){const k=h/(h-nh);return {impact:add(p,scale(sub(np,p),k)),time:t+dt*k,velocity:add(vel,scale(sub(nv,vel),k)),peakQbar,peakHeating,exceedTime,entryVelocity:entryVelocity||vel,apogee};}
    p=np;vel=nv;h=nh;t+=dt;
  }
  return {impact:p,time:t,velocity:vel,peakQbar,peakHeating,exceedTime,entryVelocity:entryVelocity||vel,apogee,timedOut:true};
}

/* Hover-slam solve: altitude lost while braking from (vz, vh) at constant throttle with thrust opposed
   to velocity, mass flow and drag included, until the descent rate reaches vTouch. */
export function stoppingDrop({altitude,vz,vh=0,mass,engines,throttle,thrustSL,thrustVac,massFlow,cdA=0,cd=boosterCd,air=airAt,vTouch=1,dt=0.05,maxTime=120}){
  let h=altitude,z=vz,x=Math.abs(vh),m=mass,t=0;const down=-z;
  if(down<=vTouch)return {drop:0,time:0,finalMass:m};
  while(t<maxTime){
    const a=air(h),thrust=engines*throttle*(thrustVac-(thrustVac-thrustSL)*a.pressure/101325),s=Math.hypot(x,z)||1e-9;
    const dragAcc=cdA>0?0.5*a.density*s*s*cdA*cd(s/a.soundSpeed)/m:0,acc=thrust/m+dragAcc;
    x=Math.max(0,x-acc*(x/s)*dt);z+=(acc*(-z/s)-G0)*dt;h+=z*dt;m-=engines*throttle*massFlow*dt;t+=dt;
    if(-z<=vTouch)break;
  }
  return {drop:altitude-h,time:t,finalMass:m};
}

const DEFAULT_FINS=[0,90,180,270].map((az,i)=>({id:`gridfin-${i}`,position:[2.4*Math.cos(az*DEG),40,2.4*Math.sin(az*DEG)],hingeAxis:normalize([Math.cos(az*DEG),0,Math.sin(az*DEG)]),area:1.2,range:20*DEG,rate:40*DEG}));
/* Fin force direction per unit positive deflection: tangential, t = y x radial (body frame). */
export const finTangent=fin=>normalize(cross([0,1,0],normalize([fin.position[0],0,fin.position[2]])));

export const RECOVERY_DEFAULTS=Object.freeze({
  dryMass:27000,              /* kg, booster with legs and fins, illustrative */
  thrustSL:845e3,thrustVac:914e3,ispVac:311,
  throttleMin:0.4,throttleMax:1,
  area:Math.PI*1.83*1.83,cd:boosterCd,
  fins:DEFAULT_FINS,finLiftSlope:6,   /* per rad, lumped grid-fin + body lift, illustrative */
  flipDelay:3,flipRate:10*DEG,flipTolerance:6*DEG,
  boostbackLoft:4*DEG,boostbackTrimRange:12000,boostbackTolerance:40,
  entryAltitude:70000,qbarLimit:150000,heatLimit:120000,entryLead:25,entryCutoffMargin:0.85,entryMaxTilt:10*DEG,entryTiltGain:1*DEG/1000,
  finGain:3,finMaxAccel:25,predictInterval:0.1,
  landingEngines:'auto',landingThrottle:0.7,minLandingDecel:5,ignitionDelay:0.5,ignitionMargin:30,ignitionBias:0,
  landingDvReserve:450,touchdownSpeed:0.8,maxTilt:12*DEG,highTilt:50*DEG,highTiltAltitude:150,lateralLead:5,verticalGain:1.15,touchdownHeight:0,
  deployTime:2.5,legMargin:1.5,
  engineIds:{center:['m1d-0'],one:['m1d-0'],three:['m1d-0','m1d-1','m1d-5'],none:[]},
});
const ENGINE_COUNT={none:0,center:1,one:1,three:3};

function resolveTarget(target){
  if(Array.isArray(target)){const g=ecefToGeodetic(target);return {latitude:g.latitude,longitude:g.longitude,height:g.height};}
  return {latitude:target.latitude,longitude:target.longitude,height:target.height||0};
}

export function createRecovery(options={},rng=null){
  const o={...RECOVERY_DEFAULTS,...options};
  const profile=o.profile||(rng?(rng()<0.5?'rtls':'asds'):'asds');
  if(profile!=='rtls'&&profile!=='asds')throw new Error(`unknown recovery profile ${profile}`);
  const site=o.target?resolveTarget(o.target):profile==='rtls'?LANDING_ZONE:asdsSite(o.azimuth??(45*DEG),o.range??600e3);
  const frame=createFrame(site.latitude,site.longitude,site.height);
  return {
    opts:o,profile,site,frame,radius:length(frame.origin),
    phase:'flip',t0:null,engineSet:'none',throttle:0,rcs:false,finsDeployed:false,legDeploy:false,legDeployTime:null,
    fin:o.fins.map(()=>0),finAccel:[0,0,0],lastPredict:-Infinity,predict:null,prevMiss:Infinity,
    radialPrev:null,ignitionTime:null,touchdown:null,time:0,
  };
}

/* Horizontal (east, north) miss of an ECEF point relative to the target. */
const missEnu=(r,p)=>{const e=ecefToEnu(r.frame,p);return [e[0],e[1],0];};

function setEngines(r,set,out,throttle){
  if(r.engineSet!==set){
    const ids=r.opts.engineIds,prev=ids[r.engineSet]||[],next=ids[set]||[];
    out.commands.push({type:'engines',set,start:next.filter(id=>!prev.includes(id)),shutdown:prev.filter(id=>!next.includes(id)),throttle});
    r.engineSet=set;
  }
  r.throttle=set==='none'?0:throttle;
}
function setRcs(r,on,out){if(r.rcs!==on){out.commands.push({type:'rcs',enabled:on});r.rcs=on;}}
function event(r,out,type,extra={}){const e={type,time:r.time,...extra};out.events.push(e);}
function enterPhase(r,out,phase,extra){r.phase=phase;event(r,out,phase,extra);}

function predictFrom(r,input,mass,force=false){
  if(!force&&r.predict&&r.time-r.lastPredict<r.opts.predictInterval-1e-9)return r.predict;
  const o=r.opts;
  r.predict=predictImpact(input.r,input.v,{mass,area:o.area,cd:o.cd,radius:r.radius,qbarLimit:o.qbarLimit,heatLimit:o.heatLimit,entryAltitude:o.entryAltitude,wind:input.wind||null});
  r.predict.miss=missEnu(r,r.predict.impact);
  r.lastPredict=r.time;
  return r.predict;
}
const engineThrust=(o,pressure)=>o.thrustVac-(o.thrustVac-o.thrustSL)*pressure/101325;
const massFlow=o=>o.thrustVac/(o.ispVac*G0);

/* Fin deflections producing the ECEF force `force` (lateral part), least squares over the fins. */
function allocateFins(r,q,force,qbar,dt){
  const o=r.opts,fb=qrotate(qconj(q),force),ts=o.fins.map(finTangent);
  let a=0,b=0,c=0;for(const t of ts){a+=t[0]*t[0];b+=t[0]*t[2];c+=t[2]*t[2];}
  const det=a*c-b*b,ix=det>1e-9?(c*fb[0]-b*fb[2])/det:0,iz=det>1e-9?(a*fb[2]-b*fb[0])/det:0;
  return o.fins.map((f,i)=>{
    const want=qbar>1?(ts[i][0]*ix+ts[i][2]*iz)/(qbar*f.area*o.finLiftSlope):0,cmd=Math.max(-f.range,Math.min(f.range,want));
    const step=f.rate*dt;return r.fin[i]+Math.max(-step,Math.min(step,cmd-r.fin[i]));
  });
}

export function recoveryStep(r,input){
  const o=r.opts,dt=input.dt??1/120;
  r.time=input.t??(r.time+dt);
  if(r.t0===null)r.t0=r.time;
  const out={phase:r.phase,attitudeTarget:input.q,throttle:0,engineSet:r.engineSet,finCommand:null,legDeploy:r.legDeploy,rcs:null,commands:[],events:[],predicted:null};
  const pos=input.r,vel=input.v,mass=input.mass,vAir=input.wind?sub(vel,input.wind):vel,speed=length(vAir);
  const up=normalize(pos),vr=dot(vel,up),h=heightAbove(r.radius,pos)-o.touchdownHeight,air=airAt(h+o.touchdownHeight),qbar=0.5*air.density*speed*speed;
  const nEngThrust=engineThrust(o,air.pressure),propellant=mass-o.dryMass;
  const landingReserve=mass*(1-Math.exp(-o.landingDvReserve/(o.ispVac*G0)));
  const retro=speed>1?scale(vAir,-1/speed):up;
  let axis=null,finForce=null;
  if(r.radialPrev!==null&&r.radialPrev>0&&vr<=0&&r.phase!=='landed')event(r,out,'apogee',{altitude:h});
  r.radialPrev=vr;

  if(r.phase==='flip'){
    setEngines(r,'none',out,0);
    if(r.time-r.t0>=o.flipDelay){
      if(r.profile==='rtls'){const p=predictFrom(r,input,mass);axis=boostbackAxis(r,p,up);}
      else{const p=predictFrom(r,input,mass);axis=scale(normalize(p.entryVelocity),-1);}
      setRcs(r,true,out);
      const err=angleBetween(qrotate(input.q,[0,1,0]),axis);
      if(err<o.flipTolerance){
        if(r.profile==='rtls'){enterPhase(r,out,'boostback',{miss:length(r.predict.miss)});setEngines(r,'three',out,1);}
        else{enterPhase(r,out,'coast');deployFins(r,out);}
      }
    }
  }
  else if(r.phase==='boostback'){
    const miss0=r.predict?length(r.predict.miss):Infinity,close=miss0<2*o.boostbackTrimRange;
    const p=predictFrom(r,input,mass,close),miss=length(p.miss);
    axis=boostbackAxis(r,p,up);
    const lowFuel=propellant<=landingReserve+o.dryMass*0.25;
    if(miss<o.boostbackTolerance||(miss<o.boostbackTrimRange&&miss>r.prevMiss)||lowFuel){
      setEngines(r,'none',out,0);enterPhase(r,out,'coast',{miss,lowFuel});deployFins(r,out);
    }else setEngines(r,miss<o.boostbackTrimRange?'center':'three',out,1);
    r.prevMiss=miss;
  }
  else if(r.phase==='coast'){
    const p=predictFrom(r,input,mass);
    axis=scale(normalize(p.entryVelocity),-1);setRcs(r,true,out);
    if(vr<0&&p.exceedTime!==null&&p.exceedTime<=o.entryLead){
      if(propellant>landingReserve*1.05){setEngines(r,'three',out,1);enterPhase(r,out,'entry-burn',{peakQbar:p.peakQbar,peakHeating:p.peakHeating});}
      else enterPhase(r,out,'descent',{skippedEntry:true});
    }
  }
  else if(r.phase==='entry-burn'){
    const p=predictFrom(r,input,mass);setRcs(r,false,out);
    /* Steer the impact while braking: tilt off retrograde against the predicted miss (entryTiltGain rad per metre, capped). */
    const mv=enuDirection(r.frame,[p.miss[0],p.miss[1],0]),mh=sub(mv,scale(retro,dot(mv,retro))),tilt=Math.min(o.entryMaxTilt,length(p.miss)*o.entryTiltGain);
    axis=length(mh)>1e-6?normalize(add(scale(retro,Math.cos(tilt)),scale(normalize(mh),-Math.sin(tilt)))):retro;
    const ok=p.peakQbar<=o.qbarLimit*o.entryCutoffMargin&&p.peakHeating<=o.heatLimit*o.entryCutoffMargin;
    if(ok||propellant<=landingReserve){setEngines(r,'none',out,0);enterPhase(r,out,'descent',{peakQbar:p.peakQbar,peakHeating:p.peakHeating,lowFuel:!ok});}
    else setEngines(r,'three',out,1);
  }
  if(r.phase==='descent'){
    const p=predictFrom(r,input,mass);axis=retro;setRcs(r,false,out);
    const tgo=Math.max(p.time,2),missV=enuDirection(r.frame,[p.miss[0],p.miss[1],0]);
    let acc=scale(missV,-o.finGain/(tgo*tgo));const am=length(acc);if(am>o.finMaxAccel)acc=scale(acc,o.finMaxAccel/am);
    finForce=scale(acc,mass);
    const plan=landingPlan(r,h,vr,sub(vAir,scale(up,vr)),mass,nEngThrust);
    if(h<=plan.drop+(-vr)*(o.ignitionDelay-o.ignitionBias)+o.ignitionMargin){
      r.ignitionTime=r.time;setEngines(r,plan.set,out,o.landingThrottle);enterPhase(r,out,'landing-burn',{altitude:h,set:plan.set,plannedDrop:plan.drop,horizontalSpeed:length(sub(vel,scale(up,vr))),miss:length(missEnu(r,pos)),predictedMiss:length(p.miss)});
    }else legCheck(r,out,(h-plan.drop)/Math.max(1,-vr)+plan.time);
  }
  if(r.phase==='landing-burn'){
    const res=landingGuidance(r,input,h,vr,up,mass,nEngThrust,air,speed);
    axis=res.axis;setEngines(r,r.engineSet,out,res.throttle);legCheck(r,out,res.tgo);
    if(h<=0.05||input.contact){
      r.touchdown={time:r.time,vz:vr,lateral:length(sub(vel,scale(up,vr))),miss:length(missEnu(r,pos))};
      setEngines(r,'none',out,0);enterPhase(r,out,'landed',r.touchdown);
    }
  }
  if(r.phase==='landed'){setEngines(r,'none',out,0);axis=up;setRcs(r,false,out);}

  /* Fins: deflect only once deployed; neutral outside the aerodynamic descent. */
  if(r.finsDeployed){r.fin=allocateFins(r,input.q,finForce||[0,0,0],qbar,dt);}
  out.phase=r.phase;out.engineSet=r.engineSet;out.throttle=r.throttle;out.legDeploy=r.legDeploy;
  out.attitudeTarget=axis?pointAxis(input.q,axis):input.q;
  out.rcs=r.rcs&&axis?{enabled:true,torqueAxis:normalize(qrotate(qconj(input.q),cross(qrotate(input.q,[0,1,0]),axis)))}:{enabled:false,torqueAxis:[0,0,0]};
  out.finCommand={deploy:r.finsDeployed,deflection:r.fin.slice(),force:finForce};
  out.predicted=r.predict?{impact:r.predict.impact,miss:r.predict.miss,time:r.predict.time,peakQbar:r.predict.peakQbar,peakHeating:r.predict.peakHeating}:null;
  return out;
}

function deployFins(r,out){if(!r.finsDeployed){r.finsDeployed=true;out.commands.push({type:'deploy',target:'fins'});event(r,out,'fins-deploy');}}
function legCheck(r,out,tgo){
  if(!r.legDeploy&&tgo<=r.opts.deployTime+r.opts.legMargin){r.legDeploy=true;r.legDeployTime=r.time;out.commands.push({type:'deploy',target:'legs'});event(r,out,'legs-deploy',{timeToGo:tgo});}
}
/* Boostback thrust axis: back along the horizontal impact miss, lofted a little above the horizon. */
function boostbackAxis(r,p,up){
  const m=enuDirection(r.frame,[p.miss[0],p.miss[1],0]),hz=normalize(sub(m,scale(up,dot(m,up))));
  return normalize(add(scale(hz,-Math.cos(r.opts.boostbackLoft)),scale(up,Math.sin(r.opts.boostbackLoft))));
}
/* Pick one or three engines and solve the stopping drop at the planned throttle. */
function landingPlan(r,h,vr,vh,mass,thrust){
  const o=r.opts;let set=o.landingEngines==='three'?'three':'one';
  if(o.landingEngines==='auto'&&thrust*o.landingThrottle/mass-G0<o.minLandingDecel)set='three';
  const s=stoppingDrop({altitude:h,vz:vr,vh:length(vh),mass,engines:ENGINE_COUNT[set],throttle:o.landingThrottle,thrustSL:o.thrustSL,thrustVac:o.thrustVac,massFlow:massFlow(o),cdA:o.area,cd:o.cd,vTouch:o.touchdownSpeed});
  return {set,drop:s.drop,time:s.time};
}
/* Closed-loop hover-slam: vertical constant-deceleration law to the touchdown speed, lateral
   zero-effort-miss/velocity law with a tilt limit; thrust axis = required force direction. */
function landingGuidance(r,input,h,vr,up,mass,thrust,air,speed){
  const o=r.opts,n=ENGINE_COUNT[r.engineSet]||1,vt=o.touchdownSpeed,hh=Math.max(h,0.3);
  const vh=sub(input.v,scale(up,vr));
  const drag=0.5*air.density*speed*speed*o.area*o.cd(speed/air.soundSpeed);
  let aUp=G0+(vr<-vt?o.verticalGain*(vr*vr-vt*vt)/(2*hh):1.5*(-vt-vr));
  aUp-=drag*Math.max(0,-vr)/Math.max(speed,1e-6)/mass;
  const tgo=Math.max(0.5,2*hh/Math.max(vt,-vr+vt));
  const rel=sub(enuToEcef(r.frame,[0,0,0]),input.r),relH=sub(rel,scale(up,dot(rel,up)));
  const tl=tgo-o.lateralLead;
  let aLat=tl>1.5?sub(scale(relH,6/(tl*tl)),scale(vh,4/tl)):sub(scale(relH,0.4),scale(vh,1.5));
  const maxLat=Math.tan(h>o.highTiltAltitude?o.highTilt:o.maxTilt)*Math.max(aUp,1),al=length(aLat);if(al>maxLat)aLat=scale(aLat,maxLat/al);
  const f=add(scale(up,Math.max(aUp,0.1)),aLat),need=length(f)*mass;
  const throttle=Math.max(o.throttleMin,Math.min(o.throttleMax,need/(n*thrust)));
  return {axis:normalize(f),throttle,tgo};
}
