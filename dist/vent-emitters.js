/* Vent particle emitters from sim vent mass flow, for the existing GPU particle Pool.
 *
 * ventEmitters(view) -> [{position, direction, rate, temperature, bodyId, velocity}]
 *  - view is a FlightView; each body's vents are [{position, massFlow, direction?, temperature?}] with position
 *    in the body frame (+y to the nose, origin at the booster gimbal plane), like EngineView.position.
 *  - position/direction/velocity are returned in the render-local frame (body.position + body.quaternion * p).
 *  - rate (particles/s) is proportional to vent mass flow; temperature (K) is the vented gas temperature.
 *  - ring ({radius, center} in the body frame, untransformed) is passed through when a vent describes a band.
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
   e.rate=Math.min(tuning.maxRate,flow*tuning.particlesPerKg);e.temperature=vent.temperature??tuning.defaultTemperature;e.bodyId=body.id??null;e.ring=vent.ring??null;
  }
 }
 out.length=n;return out;
}

/* Until the facade publishes FlightView vents, this builds the same vent view from the legacy flight state:
 * the LOX vents at the top of each LOX tank flow while the tanks are chilled during loading (the same gate the
 * old app.js vent clouds used). LEGACY_VENT_FLOW is an illustrative boil-off rate, chosen so the condensate
 * puff count matches the previous look. `ring` lets a puff start anywhere around the vent band. */
export const LEGACY_VENT_FLOW=1.65;
export function legacyVentView(def,flight){
 const loading=flight?.phase==='loading',cold=loading&&flight.tankTemperature<170;
 const r={'saturn-v':5.1,sls:4.3}[def?.id]??1.9,z=def?.orbiter?-7.8:0,falcon=def?.id==='falcon9'||def?.id==='falcon-heavy';
 const heights=falcon?[41.5,51.8]:[(def?.height??70)*.42,(def?.height??70)*.6];
 return {bodies:[{id:'stack',position:[0,0,0],quaternion:[0,0,0,1],velocity:[0,0,0],
  vents:heights.map(y=>({position:[r,y,z],massFlow:cold?LEGACY_VENT_FLOW:0,ring:{radius:r,center:[0,y,z]}}))}]};
}

/* Vent condensate: cold vented gas chills humid air so its water condenses into droplets and ice crystals (the
 * vented oxygen itself is invisible). Puff count follows the emitter rate (vent mass flow) and humidity; humid air
 * gives larger, longer-lived puffs; the dense cold cloud sinks and drifts downwind. Calls
 * add(position[3], velocity[3], size, life) for each puff; rng is the caller's seeded stream. */
export function condensatePuffs(emitters,dt,{humidity=.7,wind=0,rng},add){
 let n=0;
 for(let k=0;k<emitters.length;k++){const e=emitters[k],ring=e.ring;
  const count=Math.floor(e.rate*dt*Math.max(0,humidity)+rng());
  for(let i=0;i<count;i++){let p,ox,oz;
   if(ring){const a=rng()*6.28;ox=Math.cos(a);oz=Math.sin(a);p=[ring.center[0]+ox*ring.radius,ring.center[1],ring.center[2]+oz*ring.radius];}
   else{ox=e.direction[0];oz=e.direction[2];p=[e.position[0],e.position[1],e.position[2]];}
   add(p,[wind*.55+ox*1.5+(rng()-.5)*1.5,-1.1-rng()*.8,oz*1.5+(rng()-.5)*1.5],(1.4+rng()*1.8)*(.6+humidity*.6),(4+rng()*4)*(.5+humidity));n++;}
 }
 return n;
}
