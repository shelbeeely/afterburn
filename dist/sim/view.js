/* FlightView: the one per-frame snapshot renderers, cameras, audio and the HUD read. It never feeds back into
   the simulation: building a view only reads World and part states.
   FlightView = {time, tMinus, phase, bodies:[BodyView], events, focus}
   BodyView = {id, role, position (Float32Array(3), render-local, body-frame origin), quaternion (Float32Array(4),
     body -> render-local), velocity (Float32Array(3), Earth-relative, render-local axes), altitude (geodetic m),
     speed (Earth-relative m/s), qbar (Pa), mach, engines:[EngineView], legs:[angle], fins:[{deploy, deflection}],
     frost:[{tankId, bottomY, fillHeight, wallTemperature}], vents:[{position, massFlow}]}
   EngineView = {id, kind, mode, throttle, gimbal, position, ...nozzle}
   Engine, vent and other part positions are in the vehicle body frame (+y toward the nose, origin on the axis
   at the booster gimbal plane); combine with the body's position and quaternion to place them.
   The body position is the body-frame origin: r_ECI minus the rotated centre of mass (entry.centerOfMass, or
   body.centerOfMass, body frame; default zero).
   Pass the previous view as `prev` to reuse its objects; the per-frame allocation is then a few small temporaries. */
import {eciToEcef,eciToEcefVelocity,ecefToGeodetic} from './geo.js';
import {toLocal,directionToLocal,quatToLocal} from './render-origin.js';
import {airAt} from '../flight.js';

const ZERO=[0,0,0];
function rotate(q,v){const x=q[0],y=q[1],z=q[2],w=q[3],tx=2*(y*v[2]-z*v[1]),ty=2*(z*v[0]-x*v[2]),tz=2*(x*v[1]-y*v[0]);return [v[0]+w*tx+(y*tz-z*ty),v[1]+w*ty+(z*tx-x*tz),v[2]+w*tz+(x*ty-y*tx)];}
function resize(list,n,make){while(list.length<n)list.push(make());list.length=n;return list;}
const findSpec=(specs,id,i)=>specs?(specs.find?.(s=>s.id===id)??specs[i]??null):null;

function engineViews(out,engines,specs){
  resize(out,engines?.length??0,()=>({}));
  for(let i=0;i<out.length;i++){const e=engines[i],s=findSpec(specs,e.id,i),v=out[i];
    /* nozzle fields first so the contract fields always win */
    if(e.nozzle)for(const k in e.nozzle)v[k]=e.nozzle[k];
    v.id=e.id;v.kind=s?.kind??e.kind??null;v.mode=e.mode??'off';v.throttle=e.throttle??0;
    v.gimbal=v.gimbal??[0,0];v.gimbal[0]=e.gimbal?.[0]??0;v.gimbal[1]=e.gimbal?.[1]??0;
    const p=s?.position??e.position??ZERO;v.position=v.position??[0,0,0];v.position[0]=p[0];v.position[1]=p[1];v.position[2]=p[2];}
  return out;
}
function legViews(out,legs){resize(out,legs?.length??0,()=>0);for(let i=0;i<out.length;i++){const l=legs[i];out[i]=typeof l==='number'?l:(l?.angle??0);}return out;}
function finViews(out,fins){resize(out,fins?.length??0,()=>({deploy:0,deflection:0}));for(let i=0;i<out.length;i++){const f=fins[i],v=out[i];v.deploy=f?.deploy??(f?.deployed?1:0);v.deflection=f?.deflection??f?.angle??0;}return out;}
function frostViews(out,tanks,specs){resize(out,tanks?.length??0,()=>({tankId:null,bottomY:0,fillHeight:0,wallTemperature:0}));for(let i=0;i<out.length;i++){const t=tanks[i],s=findSpec(specs,t.id,i),v=out[i];v.tankId=t.id;v.bottomY=s?.bottomY??0;v.fillHeight=t.fillHeight??0;v.wallTemperature=t.wallTemperature??t.temperature??0;}return out;}
/* Vents: explicit [{position, massFlow}] when given; otherwise one relief vent per tank at the top of its wall
   (illustrative placement) carrying the tank's ventMassFlow. */
function ventViews(out,vents,tanks,specs){
  if(vents){resize(out,vents.length,()=>({position:[0,0,0],massFlow:0}));for(let i=0;i<out.length;i++){const s=vents[i],v=out[i],p=s.position??ZERO;v.position[0]=p[0];v.position[1]=p[1];v.position[2]=p[2];v.massFlow=s.massFlow??0;}return out;}
  resize(out,tanks?.length??0,()=>({position:[0,0,0],massFlow:0}));for(let i=0;i<out.length;i++){const t=tanks[i],s=findSpec(specs,t.id,i),v=out[i];v.position[0]=s?.radius??0;v.position[1]=s?.topY??0;v.position[2]=0;v.massFlow=t.ventMassFlow??0;}return out;
}
function newBodyView(){return {id:null,role:null,position:new Float32Array(3),quaternion:new Float32Array(4),velocity:new Float32Array(3),altitude:0,speed:0,qbar:0,mach:0,engines:[],legs:[],fins:[],frost:[],vents:[]};}

/* air(altitude) -> {density, soundSpeed}; wind(altitude, time) -> ENU wind [e,n,u] (m/s) or omitted for calm. */
export function buildFlightView({world,time=world?.time??0,tMinus=null,phase=null,bodies=[],origin,focus=null,events=world?.events??[],air=airAt,surfaceK=288.15,wind=null},prev=null){
  const view=prev??{time:0,tMinus:null,phase:null,bodies:[],events:[],focus:null};
  view.time=time;view.tMinus=tMinus;view.phase=phase;view.events=events;view.focus=typeof focus==='string'?focus:(focus?.id??null);
  const theta0=world?.theta0??0;resize(view.bodies,bodies.length,newBodyView);
  for(let i=0;i<bodies.length;i++){const entry=bodies[i],b=entry.body,v=view.bodies[i];
    v.id=b.id;v.role=entry.role??'debris';
    const com=entry.centerOfMass??b.centerOfMass??ZERO,off=com===ZERO?ZERO:rotate(b.q,com),rEci=[b.r[0]-off[0],b.r[1]-off[1],b.r[2]-off[2]];
    const ecef=eciToEcef(rEci,time,theta0),vEcef=eciToEcefVelocity(b.r,b.v,time,theta0);
    toLocal(origin,ecef,v.position);quatToLocal(origin,b.q,time,theta0,v.quaternion);directionToLocal(origin,vEcef,v.velocity);
    const geo=ecefToGeodetic(ecef),altitude=geo.height;v.altitude=altitude;v.speed=Math.hypot(vEcef[0],vEcef[1],vEcef[2]);
    let rel=v.speed;if(wind){const wv=wind(Math.max(0,altitude),time),sl=Math.sin(geo.latitude),cl=Math.cos(geo.latitude),so=Math.sin(geo.longitude),co=Math.cos(geo.longitude);/* ENU -> ECEF */const wx=-so*wv[0]-sl*co*wv[1]+cl*co*wv[2],wy=co*wv[0]-sl*so*wv[1]+cl*so*wv[2],wz=cl*wv[1]+sl*wv[2];rel=Math.hypot(vEcef[0]-wx,vEcef[1]-wy,vEcef[2]-wz);}
    const a=air(Math.max(0,altitude),surfaceK);v.qbar=.5*a.density*rel*rel;v.mach=a.soundSpeed>0?rel/a.soundSpeed:0;
    engineViews(v.engines,entry.engines,entry.engineSpecs);legViews(v.legs,entry.legs);finViews(v.fins,entry.fins);
    frostViews(v.frost,entry.tanks,entry.tankSpecs);ventViews(v.vents,entry.vents,entry.tanks,entry.tankSpecs);}
  return view;
}
