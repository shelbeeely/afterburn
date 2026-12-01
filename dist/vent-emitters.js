/* Vent particle emitters from sim vent mass flow, for the existing GPU particle Pool.
 *
 * ventEmitters(view) -> [{position, direction, rate, temperature, bodyId, velocity}]
 *  - view is a FlightView; each body's vents are [{position, massFlow, direction?, temperature?}] with position
 *    in the body frame (+y to the nose, origin at the booster gimbal plane), like EngineView.position.
 *  - position/direction/velocity are returned in the render-local frame (body.position + body.quaternion * p).
 *  - rate (particles/s) is proportional to vent mass flow; temperature (K) is the vented gas temperature.
 * Emitters are downstream of sim state only; nothing here feeds back into the sim. Pass `out` to reuse the
 * array and its objects across frames (no per-frame allocation once warmed up).
 * Constants are illustrative presentation values. */
export const VENT_TUNING={particlesPerKg:40,maxRate:400,minMassFlow:1e-4,defaultTemperature:95,exitSpeed:6};

function rotate(q,v,o){const [x,y,z,w]=q,tx=2*(y*v[2]-z*v[1]),ty=2*(z*v[0]-x*v[2]),tz=2*(x*v[1]-y*v[0]);
 o[0]=v[0]+w*tx+(y*tz-z*ty);o[1]=v[1]+w*ty+(z*tx-x*tz);o[2]=v[2]+w*tz+(x*ty-y*tx);return o;}

export function ventEmitters(view,out=[],tuning=VENT_TUNING){
 let n=0;const tmp=[0,0,0];
 for(const body of view?.bodies??[]){
  const q=body.quaternion??[0,0,0,1],p0=body.position??[0,0,0],v0=body.velocity??[0,0,0];
  for(const vent of body.vents??[]){
   const flow=vent.massFlow??0;if(!(flow>tuning.minMassFlow))continue;
   const e=out[n]??(out[n]={position:[0,0,0],direction:[0,0,0],velocity:[0,0,0],rate:0,temperature:0,bodyId:null});n++;
   rotate(q,vent.position,tmp);e.position[0]=p0[0]+tmp[0];e.position[1]=p0[1]+tmp[1];e.position[2]=p0[2]+tmp[2];
   /* Default direction: radially outward from the axis at the vent; straight up for a vent on the axis. */
   let d=vent.direction;if(!d){const r=Math.hypot(vent.position[0],vent.position[2]);d=r>1e-6?[vent.position[0]/r,0,vent.position[2]/r]:[0,1,0];}
   rotate(q,d,tmp);const l=Math.hypot(tmp[0],tmp[1],tmp[2])||1;e.direction[0]=tmp[0]/l;e.direction[1]=tmp[1]/l;e.direction[2]=tmp[2]/l;
   for(let k=0;k<3;k++)e.velocity[k]=v0[k]+e.direction[k]*tuning.exitSpeed;
   e.rate=Math.min(tuning.maxRate,flow*tuning.particlesPerKg);e.temperature=vent.temperature??tuning.defaultTemperature;e.bodyId=body.id??null;
  }
 }
 out.length=n;return out;
}
