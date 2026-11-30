// Broadcast camera rig: physically placed cameras with real lenses, a heavy tracking mount, and
// event-driven cuts, after the roles used in launch coverage (pad cameras, long-range trackers,
// onboard). Lenses are modelled through a virtual full-frame sensor and focal length
// (camera.filmGauge / setFocalLength): distance sets perspective, focal length sets framing. Ground
// cameras never move toward the vehicle to fake magnification. Positions, focal ranges and mount
// limits are authored approximations of typical coverage, not a survey of real camera sites.
import * as THREE from './vendor/three.webgpu.js';

export const FILM_GAUGE=36; // mm, virtual full-frame sensor (long side)
const D2R=Math.PI/180;

// Horizontal FOV (degrees) of a focal length on the full-frame sensor's long side.
export function horizontalFov(focal,gauge=FILM_GAUGE){return 2*Math.atan(gauge/2/focal)/D2R;}
// Focal length that makes a vertical `extent` (metres) at `distance` fill `fill` of the frame height.
// Three.js puts the film gauge on the long side: frame height = gauge / max(aspect, 1).
export function filmHeight(aspect,gauge=FILM_GAUGE){return gauge/Math.max(aspect,1);}
export function focalForFraming(extent,distance,aspect,fill=1,gauge=FILM_GAUGE){return filmHeight(aspect,gauge)*distance/(extent/fill);}

// Heavy pan/tilt mount: follows the target angles through a response delay with a damped
// second-order response, angular velocity and acceleration limits, a slow operator aiming error that
// is corrected, and fine angular jitter. All errors are angles, so longer lenses show them more.
export class TrackingMount{
 constructor({delay=.12,omega=3.2,damping=.9,maxRate=25,maxAccel=40,drift=.00035,jitter=.00002,seed=1}={}){
  Object.assign(this,{delay,omega,damping,maxRate:maxRate*D2R,maxAccel:maxAccel*D2R,drift,jitter});
  this.seed=seed>>>0||1;this.history=[];this.yaw=0;this.pitch=0;this.vy=0;this.vp=0;this.ey=0;this.ep=0;this.t=0;this.active=false;
 }
 random(){this.seed=(Math.imul(this.seed,1664525)+1013904223)>>>0;return this.seed/4294967296;}
 static angles(from,to){const d=new THREE.Vector3().subVectors(to,from);return {yaw:Math.atan2(d.x,-d.z),pitch:Math.atan2(d.y,Math.hypot(d.x,d.z))};}
 // Cut to this camera already framed on the target (operators pre-frame before the director cuts).
 reset(from,target){const a=TrackingMount.angles(from,target);this.yaw=a.yaw;this.pitch=a.pitch;this.vy=this.vp=0;this.ey=this.ep=0;this.history=[{t:this.t,yaw:a.yaw,pitch:a.pitch}];this.active=true;}
 update(dt,from,target){
  this.t+=dt;const a=TrackingMount.angles(from,target);if(!this.active)this.reset(from,target);
  this.history.push({t:this.t,yaw:a.yaw,pitch:a.pitch});while(this.history.length>2&&this.history[1].t<=this.t-this.delay)this.history.shift();
  const seen=this.history[0];
  // Operator aiming error: Ornstein-Uhlenbeck drift (time constant ~1.5 s) that the operator keeps correcting.
  const k=Math.min(1,dt/1.5),s=Math.sqrt(2*k);this.ey+=-this.ey*k+(this.random()*2-1)*this.drift*s*1.7;this.ep+=-this.ep*k+(this.random()*2-1)*this.drift*s*1.7;
  let dy=seen.yaw+this.ey-this.yaw;dy=Math.atan2(Math.sin(dy),Math.cos(dy));const dp=seen.pitch+this.ep-this.pitch;
  const w=this.omega,c=2*this.damping*w;
  const ay=THREE.MathUtils.clamp(w*w*dy-c*this.vy,-this.maxAccel,this.maxAccel),ap=THREE.MathUtils.clamp(w*w*dp-c*this.vp,-this.maxAccel,this.maxAccel);
  this.vy=THREE.MathUtils.clamp(this.vy+ay*dt,-this.maxRate,this.maxRate);this.vp=THREE.MathUtils.clamp(this.vp+ap*dt,-this.maxRate,this.maxRate);
  this.yaw+=this.vy*dt;this.pitch=THREE.MathUtils.clamp(this.pitch+this.vp*dt,-1.5,1.5);
  const j=this.jitter;return {yaw:this.yaw+(this.random()-.5)*2*j,pitch:this.pitch+(this.random()-.5)*2*j};
 }
}
export function directionFromAngles(yaw,pitch,out=new THREE.Vector3()){return out.set(Math.sin(yaw)*Math.cos(pitch),Math.sin(pitch),-Math.cos(yaw)*Math.cos(pitch));}

// Camera roles. position(o) uses the launch's random camera offset o (baked plate offsets: -90, 0, 90).
// Manual exposure per camera, in EV relative to the weather preset's base exposure: each operator sets
// the iris for what fills their frame (the engine close-up is mostly plume and lit steam; long-lens
// trackers see bright sky and plume). White balance is fixed (no auto white balance anywhere).
export const CAMERA_EV={padOverview:0,engineCloseup:-.7,liftoffTracker:-.3,ascentTracker:-.45,stageTracker:-.45,onboard:.2};
export const CAMERAS={
 padOverview:{kind:'fixed',position:o=>[180+o*.25,20,330],focal:(v,aspect)=>focalForFraming(Math.max(v.height*2.2,165),380,aspect),look:v=>[-10,Math.max(v.height*.55,55),0]}, /* rocket, 107 m tower and exhaust */
 engineCloseup:{kind:'fixed',position:o=>[95+o*.05,7,135],focal:(v,aspect)=>focalForFraming(30,165,aspect),look:()=>[0,15,0]}, /* engines and mount; the vehicle rises out of frame */
 liftoffTracker:{kind:'track',position:o=>[900+o,12,1100],mount:{omega:3.4,maxRate:12,maxAccel:20},
  /* widens as the vehicle climbs so the plume stays in frame */
  focal:(v,aspect,s)=>focalForFraming(v.height*(2.2+2.8*Math.min(1,s.height/1500)),s.distance,aspect)},
 ascentTracker:{kind:'track',position:o=>[2600+o*2,8,5600],mount:{omega:2.6,maxRate:6,maxAccel:8,drift:.00025,jitter:.000012},
  focal:(v,aspect,s)=>focalForFraming(v.height*3.2,s.distance,aspect),maxFocal:4000},
 stageTracker:{kind:'track',position:o=>[2600+o*2,8,5600],mount:{omega:2.2,maxRate:6,maxAccel:8,drift:.0003,jitter:.000012},
  /* framing loosens around separation so both bodies stay in shot, then tightens on the upper stage */
  focal:(v,aspect,s)=>focalForFraming(v.height*(3+9*Math.exp(-Math.pow((s.sinceSeparation-1.5)/2.5,2))),s.distance,aspect),maxFocal:4000},
 onboard:{kind:'onboard',focal:()=>20}
};

// Event-driven cut list (seconds of flight time). Failures keep their own cameras in app.js.
export function shotFor(flight){
 const t=flight.time;
 if(flight.phase==='loading')return 'padOverview';
 if(flight.separationTime!==null&&flight.separationTime!==undefined){const since=t-flight.separationTime;
  if(since>-2&&since<9)return 'stageTracker';if(since>=9&&since<17)return 'onboard';return 'ascentTracker';}
 if(flight.cutoffTime!==null&&flight.cutoffTime!==undefined&&t-flight.cutoffTime>-2)return 'stageTracker';
 if(t<2.5)return 'padOverview';if(t<6.5)return 'engineCloseup';if(t<28)return 'liftoffTracker';return 'ascentTracker';
}

export class BroadcastDirector{
 constructor(camera,{seed=1}={}){this.camera=camera;camera.filmGauge=FILM_GAUGE;this.seed=seed;this.shot=null;this.mount=null;this.logFocal=Math.log(50);this.ev=0;this.offset=0;this.position=new THREE.Vector3();this.look=new THREE.Vector3();this.lastCut=0;}
 reset(offset=0,seed=this.seed){this.offset=offset;this.seed=seed;this.shot=null;}
 // state: {flight, vehicle:{position(Vector3), direction(Vector3), height}, aspect}
 update(dt,{flight,vehicle,aspect,force=null}){
  const name=force??shotFor(flight),spec=CAMERAS[name],cut=name!==this.shot,cam=this.camera;
  const v=vehicle,target=new THREE.Vector3().copy(v.position).addScaledVector(v.direction,v.height*.6); /* upper-middle of the vehicle */
  if(cut){this.shot=name;this.mount=spec.kind==='track'?new TrackingMount({...spec.mount,seed:this.seed+name.length*977}):null;}
  let focal;
  if(spec.kind==='onboard'){
   /* Parented to the vehicle: mounted 0.6 m off the second stage's skin, looking aft past the stage and
      engines, tilted outward so the body runs down one side of the frame and the plume and Earth fill the
      rest. After staging the operator's preset favours Earth (more outward tilt). */
   const side=new THREE.Vector3(0,0,1).cross(v.direction);if(side.lengthSq()<1e-6)side.set(1,0,0);side.normalize();
   const tangent=new THREE.Vector3().crossVectors(v.direction,side).normalize(),r=v.radius??1.9;
   const since=flight.separationTime!=null?flight.time-flight.separationTime:-1,tilt=(since>=0?35:12)*D2R;
   this.position.copy(v.position).addScaledVector(v.direction,v.height*.66).addScaledVector(side,r+.6);
   const aim=v.direction.clone().negate().multiplyScalar(Math.cos(tilt)).addScaledVector(side,Math.sin(tilt));this.look.copy(this.position).addScaledVector(aim,100);
   cam.up.copy(tangent);focal=spec.focal();
  }else{
   cam.up.set(0,1,0);this.position.fromArray(spec.position(this.offset));
   const distance=this.position.distanceTo(target),since=flight.separationTime!=null?flight.time-flight.separationTime:99;
   focal=spec.focal({height:v.height},aspect,{distance,height:Math.max(0,v.position.y),sinceSeparation:since});
   focal=Math.min(focal,spec.maxFocal??2000);
   if(spec.kind==='fixed'){this.look.fromArray(spec.look({height:v.height}));}
   else{if(cut)this.mount.reset(this.position,target);const a=this.mount.update(dt,this.position,target);this.look.copy(this.position).add(directionFromAngles(a.yaw,a.pitch));}
  }
  /* zoom is smoothed on its own, in log focal length (a zoom servo), and snaps on cuts */
  const lf=Math.log(Math.max(6,focal));this.logFocal=cut?lf:this.logFocal+(lf-this.logFocal)*(1-Math.exp(-dt/1.2));
  cam.position.copy(this.position);cam.setFocalLength(Math.exp(this.logFocal));cam.lookAt(this.look);cam.updateProjectionMatrix();
  /* the operator eases the iris to the camera's setting over ~1.5 s; a cut arrives already set */
  const ev=CAMERA_EV[name]??0;this.ev=cut?ev:this.ev+(ev-this.ev)*(1-Math.exp(-dt/1.5));
  return {shot:name,cut,focal:Math.exp(this.logFocal),ev:this.ev};
 }
}
