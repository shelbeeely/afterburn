/* Full-mission coordinator: composes the dist/sim units into one Falcon 9 flight in the ECI World.
   Every body (stack, then booster + upper stage, fairing halves, payload) is a 6-DOF rigid body that advances
   every step. Per step, for each body: sense (geodetic position, air, wind, aero), guidance and attitude
   control, actuator allocation (engine gimbals, RCS), per-engine propulsion, then the World integrates all
   bodies together and tanks, mass, CoM and inertia are updated from the propellant drawn.
   The countdown (dist/sim/countdown.js) owns the terminal count from engine start to hold-down release; the
   mission sequencer (dist/sim/mission.js) owns liftoff to payload separation. Neither moves anything itself:
   their commands are applied here.
   All constants in the composed units are illustrative; nothing here is validated flight software, FEA or
   CFD. Renderers must not import this module; they read the flight facade (dist/flight.js) and its view. */
import {World} from './world.js';
import {gravity} from './gravity.js';
import {createBody,setMassProperties} from './rigid-body.js';
import {createFalcon9} from './vehicle-f9.js';
import {combine,primitiveInertia} from './mass.js';
import {createTankStates,stepTanks} from './tanks.js';
import {createEngineStates,commandEngines,stepEngines,enginePerformance,PROPULSION_DEFAULTS} from './propulsion.js';
import {aeroLoads,momentAbout} from './aero.js';
import {createWind} from './wind.js';
import {createAttitude,attitudeStep,allocate} from './gnc/attitude.js';
import {createAscent,ascentStep} from './gnc/ascent.js';
import {createMission,missionStep,BOOSTER_ENGINES} from './mission.js';
import {createJointStates,releaseJoint,splitBody,clearance,combineGroups} from './joints.js';
import {createRcsState,commandRcs,stepRcs} from './rcs.js';
import {createCountdown,countdownStep} from './countdown.js';
import {orbitalElements,missionTargets} from './orbit.js';
import {PAD_FRAME,OMEGA_EARTH,earthAngle,eciToEcef,ecefToEci,eciToEcefVelocity,ecefToGeodetic,enuBasis,ecefToPadLocal} from './geo.js';
import {add,sub,scale,dot,cross,length,normalize,qmul,qconj,qrotate,qnormalize} from './vec.js';
import {Recorder} from './recorder.js';
import {rngStreams} from '../scenarios.js';
import {airAt} from '../flight.js';
import {FLEET} from '../fleet-data.js';

const DEG=180/Math.PI;
const RUNNING=new Set(['ignition','spinup','mainstage']);
const SPIN=[0,0,OMEGA_EARTH];
/* Terminal count handed to countdown.js: every earlier milestone is collapsed onto the ignition command at T-3 s.
   The Merlins arrive chilled (the countdown's engine-chill milestone runs during loading, minutes before T-0), so
   TEA-TEB starts at once and the start sequence (propulsion.js) reaches mainstage before the T-0 health check. */
export const TERMINAL_COUNT=3;
/* Payload carried by the mission sim (kg, illustrative): the fleet's Falcon 9 payload, flown with the
   simulation-only engine performance in vehicle-f9.js. Not a Falcon 9 capability figure. */
export const MISSION_PAYLOAD=FLEET.find(v=>v.id==='falcon9').payload;
/* Ascent guidance tuning for this vehicle model (illustrative): a pitch kick slightly gentler than the ascent.js
   default, started later. With the simulation engine performance a 2 deg kick left stage 1 steep and stage 2 lofted
   ~70 km above insertion; 3 deg raised the minimum 10 t residual over seeds 1-12 at 23 m/s from ~0.6 t to ~1.6 t. */
export const ASCENT_TUNING=Object.freeze({kickAngle:3*Math.PI/180,kickSpeed:60});
/* Cold-gas attitude hold: RCS torque is a few hundred N m, so the rate demand must stay small enough to brake. */
export const RCS_GAINS=Object.freeze({wn:.3,zeta:.9,maxRate:.4*Math.PI/180});
const TRIM_TAU=10,TRIM_LIMIT=.2; /* s, rad: pointing-trim integral (illustrative) */

/* Body->parent quaternion from the body axes expressed in the parent frame. */
export function quatFromAxes(x,y,z){
  const m00=x[0],m10=x[1],m20=x[2],m01=y[0],m11=y[1],m21=y[2],m02=z[0],m12=z[1],m22=z[2],tr=m00+m11+m22;let q;
  if(tr>0){const s=Math.sqrt(tr+1)*2;q=[(m21-m12)/s,(m02-m20)/s,(m10-m01)/s,.25*s];}
  else if(m00>m11&&m00>m22){const s=Math.sqrt(1+m00-m11-m22)*2;q=[.25*s,(m01+m10)/s,(m02+m20)/s,(m21-m12)/s];}
  else if(m11>m22){const s=Math.sqrt(1+m11-m00-m22)*2;q=[(m01+m10)/s,.25*s,(m12+m21)/s,(m02-m20)/s];}
  else{const s=Math.sqrt(1+m22-m00-m11)*2;q=[(m02+m20)/s,(m12+m21)/s,.25*s,(m10-m01)/s];}
  return qnormalize(q);
}
const qAboutZ=a=>[0,0,Math.sin(a/2),Math.cos(a/2)];
/* Shortest rotation taking unit vector a onto unit vector b. */
function qFromTo(a,b){const c=cross(a,b),d=dot(a,b);if(d<-.999999){const p=Math.abs(a[0])<.9?normalize(cross(a,[1,0,0])):normalize(cross(a,[0,1,0]));return [p[0],p[1],p[2],0];}return qnormalize([c[0],c[1],c[2],1+d]);}
/* Body frame at rest on the pad: body +x east, +y up, +z south (the legacy pad-local axes). Body->ECEF. */
const PAD_Q=quatFromAxes(PAD_FRAME.east,PAD_FRAME.up,scale(PAD_FRAME.north,-1));

/* LEO target from the 'mission' stream (GTO-like targets wait for the coast/SES-2 integration pass). */
function leoTarget(rng){let first=true;return missionTargets(()=>{if(first){first=false;return rng()*.7;}return rng();});}

function dryGroups(vehicle){
  const ids=[...new Set(vehicle.parts.map(p=>p.group))],out={};
  for(const id of ids){const c=combine(vehicle.parts.filter(p=>p.group===id).map(p=>({mass:p.dryMass,position:p.position,inertia:p.inertia})));out[id]={id,mass:c.mass,centerOfMass:c.centerOfMass,inertia:c.inertia};}
  return out;
}

/* createMissionSim({seed | streams, weather, vehicle, target?, payloadMass?, recorder?, guidance?})
   guidance:false holds the pad attitude for the whole flight (causal check: guidance must matter). */
export function createMissionSim(options={}){
  const streams=options.streams??rngStreams(options.seed??1);
  const weather=options.weather??{temperature:288.15,wind:8};
  const vehicle=options.vehicle??createFalcon9({payloadMass:options.payloadMass??MISSION_PAYLOAD});
  const target=options.target??leoTarget(streams('mission'));
  const sim={
    vehicle,weather,target,streams,temperature:weather.temperature??288.15,
    guidanceEnabled:options.guidance!==false,
    wind:createWind(streams('wind'),weather),
    world:new World({theta0:0}),
    tanks:createTankStates(vehicle.tanks,weather.temperature??288.15),
    engines:createEngineStates(vehicle.engines),
    joints:createJointStates(vehicle.joints),
    rcs:{booster:createRcsState(vehicle.thrusters.filter(t=>t.group==='booster'),vehicle.gasBudget),upper:createRcsState(vehicle.thrusters.filter(t=>t.group==='upper'),vehicle.gasBudget)},
    dry:dryGroups(vehicle),
    ascent:createAscent(target,{...ASCENT_TUNING,...options.ascent}),
    mission:createMission({recovery:options.recovery??true,maxQMinimum:20000,...options.mission}),
    countdown:null,started:false,liftedOff:false,catastrophic:false,
    entities:[],events:[],steps:0,
    recorder:options.recorder??new Recorder(),
    guidance:null,phase:'pad',legacyPhase:'flight',
    missionInput:{engines:{},propellant:{booster:0,upper:0},clearance:{},payload:{attitudeError:0,rates:[0,0,0]}},
  };
  sim.nominal={m1d:vehicle.engines.find(e=>e.kind==='M1D'),mvac:vehicle.engines.find(e=>e.kind==='MVac')};
  sim.mvacIsp=enginePerformance(sim.nominal.mvac,1,0).specificImpulse;
  const body=createBody({id:'vehicle',r:PAD_FRAME.origin,mass:1});
  sim.world.add(body);
  addEntity(sim,body,'stack',['booster','interstage','upper','payload','fairing-a','fairing-b']);
  return sim;
}

const tankElement=(spec,m)=>{const h=Math.min(Math.max(0,m)/(spec.density*Math.PI*spec.radius**2),spec.topY-spec.bottomY);return {mass:m,centerOfMass:[0,spec.bottomY+h/2,0],inertia:primitiveInertia(m,{kind:'cylinder',radius:spec.radius,length:h})};};
/* Part groups of an entity with their current propellant, in the splitBody group shape. */
function groupsOf(sim,ent){
  return ent.groups.map(id=>{const d=sim.dry[id],parts=[d];for(let i=0;i<ent.tankSpecs.length;i++){const s=ent.tankSpecs[i];if(s.group===id&&ent.tankStates[i].mass>0)parts.push(tankElement(s,ent.tankStates[i].mass));}return parts.length===1?{...d}:{id,...combineGroups(parts)};});
}
function updateMass(sim,ent,shift=true){
  const b=ent.body,mp=combineGroups(groupsOf(sim,ent));
  if(shift&&b.centerOfMass){const d=sub(mp.centerOfMass,b.centerOfMass);if(d[0]||d[1]||d[2])b.r=add(b.r,qrotate(b.q,d));}
  setMassProperties(b,mp.mass,mp.inertia);b.centerOfMass=mp.centerOfMass;
}

function addEntity(sim,body,role,groups){
  const gs=new Set(groups),v=sim.vehicle;
  const engineSpecs=v.engines.filter(e=>gs.has(e.group)),tankSpecs=v.tanks.filter(t=>gs.has(t.group));
  const rcsGroup=role==='booster'?'booster':role==='upper'?'upper':null;
  const ent={id:body.id,body,role,groups:[...groups],engineSpecs,engineStates:engineSpecs.map(s=>sim.engines.find(e=>e.id===s.id)),
    tankSpecs,tankStates:tankSpecs.map(s=>sim.tanks.find(t=>t.id===s.id)),
    rcsGroup,rcsSpecs:rcsGroup?v.thrusters.filter(t=>t.group===rcsGroup):null,rcsDuty:{},
    ctrl:createAttitude(),rcsCtrl:createAttitude(RCS_GAINS),saturated:false,hold:null,guidedDirection:null,trim:[0,0,0],qTarget:null,attitudeError:0,
    force:[0,0,0],moment:[0,0,0],draw:{},thrust:0,landed:false,vRef:null,
    sense:{altitude:0,latitude:0,longitude:0,air:null,airVelocity:[0,0,0],qbar:0,mach:0,heating:0,up:[0,0,1],accel:9.80665}};
  if(ent.rcsSpecs)for(const t of ent.rcsSpecs)ent.rcsDuty[t.id]=0;
  body.loads=(b,state)=>({force:qrotate(state.q,ent.force),moment:ent.moment});
  sim.entities.push(ent);
  updateMass(sim,ent,false);
  return ent;
}
export const entity=(sim,id)=>sim.entities.find(e=>e.id===id)??null;

/* Hold-down clamp: the stack moves with the Earth until every hold-down is released. */
function clamp(sim,ent){
  return (b,t)=>{const qe=PAD_Q;b.q=qmul(qAboutZ(earthAngle(t,sim.world.theta0)),qe);const pE=add(PAD_FRAME.origin,qrotate(qe,b.centerOfMass??[0,0,0]));b.r=ecefToEci(pE,t,sim.world.theta0);b.v=cross(SPIN,b.r);b.w=qrotate(qconj(b.q),SPIN);};
}
function groundFix(sim,ent){
  const b=ent.body,t=sim.world.time,th=sim.world.theta0,pE=eciToEcef(b.r,t,th),qe=qmul(qAboutZ(-earthAngle(t,th)),b.q);
  b.fixed=(body,time)=>{body.q=qmul(qAboutZ(earthAngle(time,th)),qe);body.r=ecefToEci(pE,time,th);body.v=cross(SPIN,body.r);body.w=qrotate(qconj(body.q),SPIN);};
  ent.landed=true;sim.world.event('impact',{body:b.id});
}

/* Hand the loaded vehicle to the sim: tank fill (fraction of capacity), LOX wall temperature, pressurized. */
export function startMissionSim(sim,{fill=1,tankTemperature=90.2}={}){
  if(sim.started)return sim;sim.started=true;
  const v=sim.vehicle;
  for(let i=0;i<v.tanks.length;i++){
    const spec=v.tanks[i],st=sim.tanks[i],lox=spec.propellant==='LOX';
    st.mass=spec.capacity*Math.min(1,Math.max(0,fill));st.temperature=lox?90.2:266;
    if(lox)st.wallTemperature=Math.min(st.wallTemperature,tankTemperature);
    const vol=Math.PI*spec.radius**2*(spec.topY-spec.bottomY),ull=Math.max(vol*.005,vol-st.mass/spec.density),gasT=.5*(st.temperature+st.wallTemperature);
    st.gasMass=0;st.pressurantMass=spec.nominalPressure*ull/(2077*gasT);
  }
  stepTanks(sim.tanks,v.tanks,{dt:1e-3,ambientK:sim.temperature,pressurize:true});
  const ent=sim.entities[0];updateMass(sim,ent,false);
  ent.body.fixed=clamp(sim,ent);
  for(let i=0;i<v.engines.length;i++)if(BOOSTER_ENGINES.includes(v.engines[i].id)){const e=sim.engines[i];e.mode='chill';e.timer=PROPULSION_DEFAULTS.chillTime+(v.engines[i].startTime??0);}ent.body.fixed(ent.body,sim.world.time);
  const o=TERMINAL_COUNT;
  sim.countdown=createCountdown({powerUp:o,propellantLoad:o,upperLoxLoad:o,engineChill:o,strongbackRetract:o,terminal:o,ignition:o,
    engineIds:[...BOOSTER_ENGINES],joints:v.joints,tanks:v.tanks,nominalChamberPressure:sim.nominal.m1d.profile.chamberPressure,ambientK:sim.temperature});
  return sim;
}

/* Catastrophic latch (structural failure from failure-sim.js): every engine off for good. */
export function latchMissionSim(sim){
  if(sim.catastrophic)return;sim.catastrophic=true;
  for(const e of sim.engines){e.mode='failed';e.reason=e.reason??'latched';e.throttle=0;e.thrust=0;e.massFlow=0;e.throttleCommand=0;}
}

function sense(sim,ent){
  const b=ent.body,t=sim.world.time,th=sim.world.theta0,s=ent.sense,com=b.centerOfMass;
  const rO=sub(b.r,qrotate(b.q,com)),pE=eciToEcef(rO,t,th),geo=ecefToGeodetic(pE);
  s.latitude=geo.latitude;s.longitude=geo.longitude;s.altitude=geo.height;s.ecef=pE;
  const h=Math.max(0,geo.height),air=airAt(h,sim.temperature),basis=enuBasis(geo.latitude,geo.longitude),w=sim.wind.windAt(h,t);
  const windE=add(add(scale(basis.east,w[0]),scale(basis.north,w[1])),scale(basis.up,w[2]));
  s.up=ecefToEci(basis.up,t,th);s.east=ecefToEci(basis.east,t,th);s.north=ecefToEci(basis.north,t,th);
  s.air=air;s.airVelocity=sub(sub(b.v,cross(SPIN,b.r)),ecefToEci(windE,t,th));
  const speed=length(s.airVelocity);s.qbar=.5*air.density*speed*speed;s.mach=speed/air.soundSpeed;s.heating=s.qbar*speed;
  if(b.fixed||ent.landed){s.aero=null;return s;}
  const config=ent.role==='stack'?'stack':ent.role==='booster'?'booster':ent.role==='fairing'?'fairing-half':ent.role==='payload'?'payload':'upper';
  const geometry=ent.role==='upper'&&ent.groups.includes('fairing-a')?{y0:45.5,y1:70}:null;
  s.aero=aeroLoads({config,airVelocityBody:qrotate(qconj(b.q),s.airVelocity),altitude:h,temperatureK:sim.temperature,geometry});
  s.heating=s.aero.heating;
  return s;
}

function availableThrust(sim,ent,pa){let n=0;const states=ent.engineStates;for(let i=0;i<states.length;i++)if(RUNNING.has(states[i].mode))n+=enginePerformance(ent.engineSpecs[i],1,pa).thrust;return n;}

/* Attitude target for the guided body (stack, then upper stage) from the mission phase and guidance. */
function guidedTarget(sim,ent,dt){
  const b=ent.body,phase=sim.mission.phase,s=ent.sense;
  const burning=phase==='ascent'||phase==='max-q'||phase==='second-stage'||phase==='second-burn';
  if(!sim.guidanceEnabled){ent.hold??=[...b.q];return {q:ent.hold,throttle:1};}
  if(!burning){ent.hold??=[...b.q];ent.guidedDirection=null;return {q:ent.hold,throttle:1};}
  ent.hold=null;
  const stage=ent.role==='stack'?1:2,pa=s.air.pressure;
  const thrust=stage===1?availableThrust(sim,ent,pa):enginePerformance(sim.nominal.mvac,1,pa).thrust;
  /* Stage 1 steers on a reference velocity integrated from thrust, gravity and axial drag only (no aero normal
     force), projected into the launch plane (the vertical plane through the launch azimuth). Winds and gusts then
     act on the vehicle through aero loads and angle of attack, but do not steer the pitch kick and gravity turn:
     a wind-independent pitch programme computed on board. Stage 2 (PEG) closes the loop on the real state. */
  let reference;
  if(stage===1){const vr=sub(ent.vRef??b.v,cross(SPIN,b.r)),az=sim.ascent.azimuth.rotating,h=add(scale(s.north,Math.cos(az)),scale(s.east,Math.sin(az))),n=cross(s.up,h);reference=sub(vr,scale(n,dot(vr,n)));}
  const g=ascentStep(sim.ascent,{t:sim.world.time,r:b.r,v:b.v,mass:b.mass,thrust:Math.max(thrust,1),stage,qbar:s.qbar,airVelocity:reference,isp:stage===2?sim.mvacIsp:undefined});
  /* Shutdown tail-off: the chamber decays with the propulsion lag after the cutoff command, adding about
     thrust * lag of impulse. Near the end of the burn, cut when the orbit after that impulse meets the target. */
  if(stage===2&&g.phase==='peg'&&!g.cutoff&&(g.tgo??Infinity)<15){
    const mvac=ent.engineStates.find(e=>e.id==='mvac'),dv=scale(qrotate(b.q,[0,1,0]),(mvac?.thrust??0)*PROPULSION_DEFAULTS.chamberLag/b.mass),el=orbitalElements(b.r,add(b.v,dv)),ins=sim.ascent.insertion;
    if(el.specificEnergy>=ins.energy&&el.perigeeRadius>ins.radius-15e3){g.cutoff=true;g.throttle=0;}
  }
  sim.guidance=g;
  /* Pointing trim: the attitude loop is a proportional rate demand, so a turning direction is tracked with a lag.
     A slow outer integral of the pointing error (axis to guidance direction, perpendicular part) offsets the
     command so the axis itself converges onto the guidance direction (zero angle of attack in the turn). */
  const d=g.direction,axis=qrotate(b.q,[0,1,0]);
  if(ent.guidedDirection&&dt>0){const e=sub(d,axis),ep=sub(e,scale(d,dot(e,d))),k=dt/TRIM_TAU;for(let i=0;i<3;i++)ent.trim[i]+=ep[i]*k;
    const tp=sub(ent.trim,scale(d,dot(ent.trim,d))),n=length(tp);for(let i=0;i<3;i++)ent.trim[i]=n>TRIM_LIMIT?tp[i]*TRIM_LIMIT/n:tp[i];}
  else ent.trim.fill(0);
  ent.guidedDirection=d;
  const lead=normalize(add(d,ent.trim));
  return {q:qmul(qFromTo(axis,lead),b.q),throttle:g.throttle};
}

function control(sim,ent,dt){
  const b=ent.body,s=ent.sense,com=b.centerOfMass;
  ent.force[0]=ent.force[1]=ent.force[2]=0;ent.moment[0]=ent.moment[1]=ent.moment[2]=0;ent.draw={};ent.thrust=0;
  const pa=s.air.pressure;
  let target=null,throttle=null;
  if(!b.fixed&&!ent.landed){
    if(ent.id==='vehicle'){const g=guidedTarget(sim,ent,dt);target=g.q;throttle=g.throttle;}
    else if(ent.role==='booster'){ent.hold??=[...b.q];target=ent.hold;}
  }
  ent.qTarget=target;
  let gimbal=null;
  if(target){
    /* Engine gimbals while any engine is in mainstage, otherwise the cold-gas hold gains. */
    const ctrl=ent.engineStates.some(e=>e.mode==='mainstage')?ent.ctrl:ent.rcsCtrl;
    const torque=attitudeStep(ctrl,{q:b.q,w:b.w,qTarget:target,dt,inertia:b.inertia,saturated:ent.saturated});
    /* Telemetry: pointing error to the guidance direction while guided, else the controller's error. */
    ent.attitudeError=ent.guidedDirection?Math.acos(Math.max(-1,Math.min(1,dot(qrotate(b.q,[0,1,0]),ent.guidedDirection)))):ctrl.angle;
    const a=allocate(torque,{engines:ent.engineStates,specs:ent.engineSpecs,centerOfMass:com,thrusters:ent.rcsSpecs});
    ent.saturated=a.saturated;gimbal=a.gimbal;
    if(ent.rcsSpecs){for(const id in ent.rcsDuty)ent.rcsDuty[id]=a.rcs[id]??0;commandRcs(sim.rcs[ent.rcsGroup],ent.rcsDuty);}
  }else if(ent.rcsSpecs){for(const id in ent.rcsDuty)ent.rcsDuty[id]=0;commandRcs(sim.rcs[ent.rcsGroup],ent.rcsDuty);}
  if(ent.engineStates.length){
    const cmd={};if(gimbal)cmd.gimbal=gimbal;
    if(throttle!=null&&ent.role==='stack'){cmd.throttle={};for(const e of ent.engineStates)if(e.id!=='mvac')cmd.throttle[e.id]=throttle;}
    commandEngines(ent.engineStates,cmd);
    const out=stepEngines(ent.engineStates,ent.engineSpecs,{dt,ambientPressure:pa,tanks:ent.tankStates,centerOfMass:com});
    ent.draw=out.draw;for(const e of ent.engineStates)ent.thrust+=e.thrust;
    if(!b.fixed){ent.force[0]+=out.force[0];ent.force[1]+=out.force[1];ent.force[2]+=out.force[2];ent.moment[0]+=out.moment[0];ent.moment[1]+=out.moment[1];ent.moment[2]+=out.moment[2];}
  }
  if(ent.rcsSpecs&&!b.fixed){
    const r=stepRcs(sim.rcs[ent.rcsGroup],ent.rcsSpecs,{dt,centerOfMass:com});
    for(let i=0;i<3;i++){ent.force[i]+=r.force[i];ent.moment[i]+=r.moment[i];}
  }
  if(ent.role==='stack'&&!b.fixed){
    /* Reference velocity for the stage-1 pitch programme: everything except the aero normal force. */
    ent.vRef??=[...b.v];const fy=ent.force[1]+(s.aero?s.aero.force[1]:0),fx=ent.force[0],fz=ent.force[2],a=qrotate(b.q,[fx/b.mass,fy/b.mass,fz/b.mass]),g=gravity(b.r);
    for(let i=0;i<3;i++)ent.vRef[i]+=(a[i]+g[i])*dt;
  }
  if(s.aero){const m=momentAbout(s.aero,com);for(let i=0;i<3;i++){ent.force[i]+=s.aero.force[i];ent.moment[i]+=m[i];}}
  s.accel=Math.max(0,ent.force[1]/b.mass);
}

/* Split a body at a joint. vehicle-f9.js lists the departing part as side a for fairings and the payload adapter,
   so the pusher/clearance axis is oriented from side a toward side b's centre of mass: side b (the upper stage)
   moves along it, side a away from it, whatever the spec's sign. */
const SPLITS={interstage:{a:['booster','interstage'],id:'stage0',role:'booster'},'fairing-a':{a:['fairing-a'],id:'fairing-a',role:'fairing'},'fairing-b':{a:['fairing-b'],id:'fairing-b',role:'fairing'},'payload-adapter':{a:['payload'],id:'payload',role:'payload'}};
function release(sim,jointId){
  const split=SPLITS[jointId];
  if(!split){releaseJoint(sim.joints,jointId);return null;}
  const ent=sim.entities.find(e=>e.id==='vehicle'&&split.a.every(g=>e.groups.includes(g)));if(!ent)return null;
  releaseJoint(sim.joints,jointId);updateMass(sim,ent);
  const spec=sim.vehicle.joints.find(j=>j.id===jointId),groups=groupsOf(sim,ent);
  const A=groups.filter(g=>split.a.includes(g.id)),B=groups.filter(g=>!split.a.includes(g.id));
  const ca=combineGroups(A).centerOfMass,cb=combineGroups(B).centerOfMass,sign=dot(spec.axis,sub(cb,ca))>=0?1:-1,axis=scale(spec.axis,sign);
  const joint={...spec,axis,pusher:spec.pusher?{...spec.pusher,axis:scale(spec.pusher.axis??spec.axis,sign)}:undefined};
  const body=ent.body;body.groups=groups;
  const [a,b]=splitBody(body,A,B,joint,{ids:[split.id,'vehicle']});
  sim.world.remove(body.id);sim.world.add(a);sim.world.add(b);
  const i=sim.entities.indexOf(ent);sim.entities.splice(i,1);
  const ea=addEntity(sim,a,split.role,split.a),eb=addEntity(sim,b,'upper',ent.groups.filter(g=>!split.a.includes(g)));
  /* The upper stage keeps the stack's controller state and latched attitude. */
  eb.ctrl=ent.ctrl;eb.rcsCtrl=ent.rcsCtrl;eb.hold=ent.hold;eb.saturated=ent.saturated;
  return [ea,eb];
}

function applyCommands(sim,commands){
  for(const c of commands){
    if(c.type==='engines'){if(c.start||c.shutdown)commandEngines(sim.engines,{start:c.start,shutdown:c.shutdown});if(typeof c.throttle==='number'){const ids=new Set(c.start??[]);for(const e of sim.engines)if(ids.has(e.id))e.throttleCommand=c.throttle;}}
    else if(c.type==='release'){
      if(c.joint.startsWith('holddown')){releaseJoint(sim.joints,c.joint);
        if(!sim.liftedOff&&sim.joints.filter(j=>j.id.startsWith('holddown')).every(j=>j.state!=='intact')){sim.liftedOff=true;const e=sim.entities[0];e.body.fixed=null;}}
      else release(sim,c.joint);
    }
  }
}
function pushEvents(sim,events){for(const e of events){const ev={...e,time:e.time??sim.world.time};sim.events.push(ev);sim.world.events.push(ev);}}

/* One mission step: countdown or sequencer, per-body control and actuators, World integration, tanks and mass. */
export function stepMissionSim(sim,dt){
  if(!sim.started||!(dt>0))return sim;
  const world=sim.world,t=world.time;
  /* 1. Sequencing from the last sensed state. */
  if(!sim.liftedOff&&!sim.catastrophic){
    const r=countdownStep(sim.countdown,{dt,tanks:sim.tanks,engines:sim.engines,ambientK:sim.temperature,lineTemperature:{LOX:90.2,'RP-1':266},time:t});
    pushEvents(sim,r.events.filter(e=>e.type!=='ignition'&&e.type!=='liftoff').map(e=>({...e,time:t})));
    applyCommands(sim,r.commands.filter(c=>c.type==='engines'||c.type==='release'));
    if(r.scrubbed)sim.scrubbed=true;
  }
  const vehicle=entity(sim,'vehicle'),booster=entity(sim,'stage0'),payload=entity(sim,'payload'),input=sim.missionInput;
  input.time=t;input.liftedOff=sim.liftedOff;input.altitude=vehicle.sense.altitude;input.mach=vehicle.sense.mach;input.qbar=vehicle.sense.qbar;input.heating=vehicle.sense.heating;
  let pb=0,pu=0;for(let i=0;i<sim.tanks.length;i++){if(sim.vehicle.tanks[i].group==='booster')pb+=sim.tanks[i].mass;else pu+=sim.tanks[i].mass;}
  input.propellant.booster=pb;input.propellant.upper=pu;
  for(const e of sim.engines)input.engines[e.id]=e.mode;
  if(booster)input.clearance.interstage=clearance(booster.body,vehicle.body,undefined,'interstage');
  if(payload)input.clearance['payload-adapter']=clearance(payload.body,vehicle.body,undefined,'payload-adapter');
  input.guidance=sim.guidance??{cutoff:false};
  input.orbit=sim.mission.t.ses1!==null?orbitalElements(vehicle.body.r,vehicle.body.v):null;
  input.payload.attitudeError=vehicle.attitudeError;input.payload.rates=vehicle.body.w;
  const m=missionStep(sim.mission,input);
  sim.phase=m.phase;sim.legacyPhase=m.legacyPhase;
  if(!sim.catastrophic)applyCommands(sim,m.commands);
  pushEvents(sim,m.events);
  /* 2. Per-body sensing, guidance, attitude control and actuators. */
  for(const ent of sim.entities){sense(sim,ent);control(sim,ent,dt);}
  if(sim.catastrophic)for(const e of sim.engines){e.mode='failed';e.throttle=0;e.thrust=0;e.massFlow=0;}
  /* 3. Integrate every body together. */
  world.advance(dt);
  sim.steps++;
  /* 4. Tanks, mass properties, ground impact and telemetry. */
  for(const ent of sim.entities){
    if(ent.tankStates.length)stepTanks(ent.tankStates,ent.tankSpecs,{dt,draw:ent.draw,ambientK:sim.temperature,ambientPressure:ent.sense.air.pressure,pressurize:true,accel:ent.sense.accel});
    if(!ent.landed){updateMass(sim,ent);
      if(sim.liftedOff&&!ent.body.fixed){const com=ent.body.centerOfMass,rO=sub(ent.body.r,qrotate(ent.body.q,com)),h=ecefToGeodetic(eciToEcef(rO,world.time,world.theta0)).height;if(h<-1)groundFix(sim,ent);}}
    record(sim,ent);
  }
  return sim;
}

/* Telemetry at the recorder's rate (the sample is only built when the recorder will store it). */
function record(sim,ent){
  const rec=sim.recorder;if(!rec)return;
  const t=sim.world.time,track=rec.tracks.get(ent.id);
  if(track&&t-track.last<rec.interval-1e-9)return;
  if(!track&&rec.tracks.size>=rec.maxBodies)return;
  const b=ent.body,s=ent.sense,ecef=s.ecef??eciToEcef(b.r,t),vE=eciToEcefVelocity(b.r,b.v,t,sim.world.theta0),local=ecefToPadLocal(ecef);
  let throttle=0,lit=0,prop=0;for(const e of ent.engineStates)if(RUNNING.has(e.mode)){throttle+=e.throttle;lit++;}
  for(const st of ent.tankStates)prop+=st.mass;
  const axis=qrotate(b.q,[0,1,0]),up=s.up;
  rec.record(ent.id,t,{latitude:s.latitude*DEG,longitude:s.longitude*DEG,altitude:s.altitude,speed:length(vE),inertialSpeed:length(b.v),verticalSpeed:dot(sub(b.v,cross(SPIN,b.r)),up),
    downrange:Math.hypot(local[0],local[2]),qbar:s.qbar,mach:s.mach,mass:b.mass,throttle:lit?throttle/lit:0,thrust:ent.thrust,
    pitch:Math.acos(Math.max(-1,Math.min(1,dot(axis,up))))*DEG,attitudeError:ent.qTarget?ent.attitudeError*DEG:0,propellant:prop});
}

/* Flattened pad-local pose of a body-frame point for legacy consumers: horizontal position from the pad
   tangent frame (+x east, +z south), height = geodetic altitude; velocity Earth-relative with the vertical
   along the local up; attitude relative to the local east/up/south axes at the body. */
export function padPose(sim,b,point=[0,0,0]){
  const t=sim.world.time,th=sim.world.theta0,p=add(b.r,qrotate(b.q,sub(point,b.centerOfMass??[0,0,0]))),pE=eciToEcef(p,t,th),geo=ecefToGeodetic(pE),local=ecefToPadLocal(pE);
  const basis=enuBasis(geo.latitude,geo.longitude),vE=eciToEcefVelocity(b.r,b.v,t,th),vLocal=ecefToPadLocal(add(PAD_FRAME.origin,vE));
  const toLocal=u=>{const e=eciToEcef(qrotate(b.q,u),t,th);return [dot(e,basis.east),dot(e,basis.up),-dot(e,basis.north)];};
  const x=toLocal([1,0,0]),y=toLocal([0,1,0]),z=toLocal([0,0,1]);
  return {position:[local[0],geo.height,local[2]],velocity:[vLocal[0],dot(vE,basis.up),vLocal[2]],axis:y,quaternion:quatFromAxes(x,y,z),altitude:geo.height};
}
