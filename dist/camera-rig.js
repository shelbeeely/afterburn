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
export const CAMERA_EV={padOverview:0,engineCloseup:-.7,liftoffTracker:-.3,ascentTracker:-.45,stageTracker:-.45,onboard:.2,
 boosterTracker:-.45,upperTracker:-.45,interstageOnboard:.2,mvacOnboard:.1,fairingCam:.2,droneshipCam:-.2,orbitalChase:.3};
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
 onboard:{kind:'onboard',focal:()=>20},
 /* Per-body cameras (Phase 3). Trackers are long-lens ground sites like ascentTracker, each operator
    following one body. Onboard cameras ride a body (`attach`, lengths in body heights plus metres
    beyond the skin) and either look aft or aim at a `subject` body. The droneship camera is fixed on
    the deck (position(o, deck)) and looks up at the landing zone. orbitalChase is a virtual camera
    carried in the target body's frame, so it is an onboard kind. Placements and lenses are
    illustrative choices, not real camera sites. */
 boosterTracker:{kind:'track',position:o=>[3400+o*2,6,4800],mount:{omega:2.4,maxRate:6,maxAccel:8,drift:.0003,jitter:.000012},
  focal:(v,aspect,s)=>focalForFraming(v.height*3.5,s.distance,aspect),maxFocal:4000},
 upperTracker:{kind:'track',position:o=>[2600+o*2,8,5600],mount:{omega:2.2,maxRate:6,maxAccel:8,drift:.00025,jitter:.000012},
  focal:(v,aspect,s)=>focalForFraming(v.height*4,s.distance,aspect),maxFocal:4000},
 interstageOnboard:{kind:'onboard',attach:{along:.04,out:.5,tilt:6,up:'tangent',subject:'booster',subjectAlong:.92},focal:()=>18}, /* on the upper stage's aft skirt, looking aft at the booster falling away */
 mvacOnboard:{kind:'onboard',attach:{along:.1,out:.45,tilt:18,up:'tangent'},focal:()=>16}, /* MVac nozzle and plume, Earth behind */
 fairingCam:{kind:'onboard',attach:{along:.55,out:-.3,tilt:10,up:'axis',subject:'upper',subjectAlong:.85},focal:()=>14}, /* on a fairing half, looking back at the payload stack */
 droneshipCam:{kind:'fixed',position:(o,deck=DECK)=>[deck[0]-38+o*.02,deck[1]+4,deck[2]+22],focal:()=>16,look:(v,deck=DECK)=>[deck[0],deck[1]+28,deck[2]]},
 orbitalChase:{kind:'onboard',attach:{along:-.7,out:2.4,chase:true,up:'axis'},focal:(v,aspect,s)=>focalForFraming(v.height*1.8,s.distance,aspect)}
};
/* Fallback droneship deck position (pad ENU, ~600 km downrange) when no droneship target is given. Illustrative. */
const DECK=[600000,0,0];

// Event-driven cut list (seconds of flight time) for the legacy flight object. Failures keep their own cameras in app.js.
function legacyShot(flight){
 const t=flight.time;
 if(flight.phase==='loading')return 'padOverview';
 if(flight.separationTime!==null&&flight.separationTime!==undefined){const since=t-flight.separationTime;
  if(since>-2&&since<9)return 'stageTracker';if(since>=9&&since<17)return 'onboard';return 'ascentTracker';}
 if(flight.cutoffTime!==null&&flight.cutoffTime!==undefined&&t-flight.cutoffTime>-2)return 'stageTracker';
 if(t<2.5)return 'padOverview';if(t<6.5)return 'engineCloseup';if(t<28)return 'liftoffTracker';return 'ascentTracker';
}

// ---- FlightView directing: per-body targets and split attention ----
export const MIN_SHOT=3; /* s: no cut before the current shot has run this long (unless its body is gone) */
export const SHOT_WINDOWS={interstage:6,fairing:7,entry:12,afterTouchdown:6,alternate:8}; /* s, illustrative */
const EVENT_ALIASES={
 liftoff:['liftoff'],meco:['meco','meco-1'],separation:['separation','stage-separation','stage-sep','staging'],
 ses1:['ses-1','ses1'],boostback:['boostback','boostback-start','boostback-burn'],
 fairing:['fairing','fairing-separation','fairing-sep','fairing-deploy'],entry:['entry','entry-burn'],
 landing:['landing','landing-burn'],touchdown:['touchdown','landed'],seco:['seco','seco-1'],
 payload:['payload','payload-separation','payload-sep','payload-deploy','deploy']
};
/* Earliest time of each known event in view.events: an array of {type|name|id|event, time|t} (strings are
   ignored, they carry no time) or a map {name: time}. */
export function viewEvents(view){
 const out={},ev=view?.events;if(!ev||typeof ev!=='object')return out;
 const list=Array.isArray(ev)?ev:Object.entries(ev).map(([type,v])=>({type,time:v!==null&&typeof v==='object'?v.time:v}));
 for(const e of list){
  if(!e||typeof e!=='object')continue;
  const name=String(e.type??e.name??e.id??e.event??'').toLowerCase(),time=e.time??e.t;
  if(!Number.isFinite(time))continue;
  for(const key in EVENT_ALIASES)if(EVENT_ALIASES[key].includes(name)&&!(out[key]<=time))out[key]=time;
 }
 return out;
}
const firing=b=>!!b&&(b.engines??[]).some(e=>e&&(e.mode==='mainstage'||e.mode==='ignition'||e.mode==='spinup'));
const after=(t,e)=>e!==undefined&&t>=e;
const within=(t,e,len)=>e!==undefined&&t>=e&&t<e+len;

// The shot the rules want right now, before minimum-duration holds: {shot, target (body id)}.
export function desiredShot(view){
 const t=view.time,e=viewEvents(view),bodies=view.bodies,role=r=>bodies.find(b=>b&&b.role===r);
 const stack=role('stack'),booster=role('booster'),upper=role('upper'),fairing=role('fairing-a')??role('fairing-b')??role('fairing'),/* mission-sim names both halves role 'fairing' */payload=role('payload');
 const pick=(shot,b)=>({shot,target:b?.id??null}),W=SHOT_WINDOWS;
 if(view.phase==='loading'||view.phase==='countdown'||view.phase==='prelaunch'||view.tMinus>0)return pick('padOverview',stack??booster??bodies[0]);
 if(!(booster&&upper)){
  /* stacked flight: the existing broadcast cut list, framed on the stack */
  return pick(legacyShot({time:t,phase:'flight',separationTime:null,cutoffTime:e.meco??null}),stack??upper??booster??bodies[0]);
 }
 const td=e.touchdown,boosterLow=booster.altitude!==undefined&&booster.altitude<6000;
 /* 1. landing burn to just after touchdown: the deck camera looking up */
 if((after(t,e.landing)&&!after(t,td+W.afterTouchdown))||within(t,td,W.afterTouchdown)||(e.landing===undefined&&td===undefined&&firing(booster)&&boosterLow))return pick('droneshipCam',booster);
 /* 2. orbit: chase the payload after it separates, else the upper stage after SECO */
 if(after(t,e.payload)&&payload)return pick('orbitalChase',payload);
 if(after(t,e.seco))return pick('orbitalChase',upper);
 /* 3. separation: onboard the upper stage, looking aft at the booster */
 if(e.separation!==undefined&&t<e.separation+W.interstage)return pick('interstageOnboard',upper);
 /* 4. fairing separation, from a fairing half */
 if(within(t,e.fairing,W.fairing))return fairing?pick('fairingCam',fairing):pick('upperTracker',upper);
 /* 5. entry burn */
 if(within(t,e.entry,W.entry)||(e.entry===undefined&&firing(booster)&&!boosterLow&&after(t,(e.separation??-Infinity)+60)))return pick('boosterTracker',booster);
 const upperShot=firing(upper)?'mvacOnboard':'upperTracker';
 /* 6. booster done (landed, or no longer interesting): stay with the upper stage */
 if(after(t,td+W.afterTouchdown))return pick(upperShot,upper);
 /* 7. split attention: alternate upper (SES-1 first) and booster (boostback, coast) in blocks */
 const block=Math.floor((t-(e.separation!==undefined?e.separation+W.interstage:0))/W.alternate);
 return block%2===0?pick(upperShot,upper):pick('boosterTracker',booster);
}

/* shotFor(flight) -> shot name: the legacy flight object, unchanged.
   shotFor(view, previous) -> {shot, target, since} for a FlightView (has `bodies`). `previous` is the last
   selection; it is held until it has run MIN_SHOT seconds (or its body disappears). Pure: neither input is
   written. */
export function shotFor(input,previous=null){
 if(!input||!Array.isArray(input.bodies))return legacyShot(input);
 const want=desiredShot(input),t=input.time,p=previous;
 if(p&&p.shot){
  if(p.shot===want.shot&&p.target===want.target)return p;
  const alive=p.target==null||input.bodies.some(b=>b&&b.id===p.target);
  if(alive&&t>=p.since&&t-p.since<MIN_SHOT)return p;
 }
 return {shot:want.shot,target:want.target,since:t};
}

/* Illustrative sizes per body role when a FlightView arrives without a `targets` map. */
export const ROLE_SIZE={stack:{height:70,radius:1.83},booster:{height:47.7,radius:1.83},upper:{height:14,radius:1.83},
 'fairing-a':{height:13.1,radius:2.6},'fairing-b':{height:13.1,radius:2.6},fairing:{height:13.1,radius:2.6},payload:{height:5,radius:1.8},debris:{height:3,radius:1}};
const toVector=x=>x?.isVector3?x.clone():new THREE.Vector3().fromArray(x??[0,0,0]);
/* Camera targets (id -> {position, direction, height, radius}) from FlightView bodies: direction is the body +y axis. */
export function targetsFromView(view){
 const out={};
 for(const b of view.bodies??[]){
  if(!b||b.id==null)continue;const size=ROLE_SIZE[b.role]??ROLE_SIZE.debris;
  const direction=new THREE.Vector3(0,1,0);if(b.quaternion)direction.applyQuaternion(new THREE.Quaternion().fromArray(b.quaternion));
  out[b.id]={position:toVector(b.position),direction,height:size.height,radius:size.radius,role:b.role};
 }
 return out;
}
/* A target copied into fresh vectors, so nothing downstream can write to the caller's objects. */
function readTarget(t){
 const direction=toVector(t.direction??[0,1,0]);if(direction.lengthSq()<1e-12)direction.set(0,1,0);direction.normalize();
 return {position:toVector(t.position),direction,height:t.height??10,radius:t.radius??1.83,role:t.role};
}

export class BroadcastDirector{
 constructor(camera,{seed=1}={}){this.camera=camera;camera.filmGauge=FILM_GAUGE;this.seed=seed;this.shot=null;this.target=null;this.selection=null;this.mount=null;this.logFocal=Math.log(50);this.ev=0;this.offset=0;this.position=new THREE.Vector3();this.look=new THREE.Vector3();this.lastCut=0;}
 reset(offset=0,seed=this.seed){this.offset=offset;this.seed=seed;this.shot=null;this.target=null;this.selection=null;}
 /* state: {flight | view, vehicle:{position(Vector3), direction(Vector3), height, radius}, aspect, force, targets}.
    A FlightView (has `bodies`) is directed per body: `targets` maps body id -> {position, direction, height, radius}
    (built from the view when omitted). `force` is a shot name or {shot, target}. Inputs are only read. */
 update(dt,{flight,view,vehicle,aspect,force=null,targets=null}){
  const input=view??flight;
  if(input&&Array.isArray(input.bodies))return this.updateView(dt,input,{vehicle,aspect,force,targets});
  const name=force??shotFor(flight),spec=CAMERAS[name],cut=name!==this.shot,cam=this.camera;
  const v=vehicle,target=new THREE.Vector3().copy(v.position).addScaledVector(v.direction,v.height*.6); /* upper-middle of the vehicle */
  if(cut){this.shot=name;this.target=null;this.mount=spec.kind==='track'?new TrackingMount({...spec.mount,seed:this.seed+name.length*977}):null;}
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
  return this.finish(dt,name,cut,focal);
 }
 /* zoom is smoothed on its own, in log focal length (a zoom servo), and snaps on cuts; the operator eases the
    iris to the camera's setting over ~1.5 s and a cut arrives already set */
 finish(dt,name,cut,focal){
  const cam=this.camera,lf=Math.log(Math.max(6,focal));this.logFocal=cut?lf:this.logFocal+(lf-this.logFocal)*(1-Math.exp(-dt/1.2));
  cam.position.copy(this.position);cam.setFocalLength(Math.exp(this.logFocal));cam.lookAt(this.look);cam.updateProjectionMatrix();
  const ev=CAMERA_EV[name]??0;this.ev=cut?ev:this.ev+(ev-this.ev)*(1-Math.exp(-dt/1.5));
  return {shot:name,cut,focal:Math.exp(this.logFocal),ev:this.ev};
 }
 updateView(dt,view,{vehicle,aspect,force,targets}){
  const auto=shotFor(view,this.selection);this.selection=auto;
  const sel=force==null?auto:typeof force==='string'?{shot:force,target:auto.target}:{shot:force.shot??auto.shot,target:force.target??auto.target};
  const map=targets??targetsFromView(view),raw=map[sel.target]??vehicle??Object.values(map)[0];
  if(!raw)throw new Error('BroadcastDirector: no camera target for '+sel.target);
  const name=sel.shot,spec=CAMERAS[name],cam=this.camera,v=readTarget(raw),e=viewEvents(view);
  const cut=name!==this.shot||sel.target!==this.target;
  if(cut){this.shot=name;this.target=sel.target;this.mount=spec.kind==='track'?new TrackingMount({...spec.mount,seed:this.seed+name.length*977}):null;}
  const center=v.position.clone().addScaledVector(v.direction,v.height*.6);
  let focal;
  if(spec.kind==='onboard'){
   const side=new THREE.Vector3(0,0,1).cross(v.direction);if(side.lengthSq()<1e-6)side.set(1,0,0);side.normalize();
   const tangent=new THREE.Vector3().crossVectors(v.direction,side).normalize();
   if(!spec.attach){
    /* the legacy onboard camera, on the chosen body */
    const since=e.separation!==undefined?view.time-e.separation:-1,tilt=(since>=0?35:12)*D2R;
    this.position.copy(v.position).addScaledVector(v.direction,v.height*.66).addScaledVector(side,v.radius+.6);
    const aim=v.direction.clone().negate().multiplyScalar(Math.cos(tilt)).addScaledVector(side,Math.sin(tilt));this.look.copy(this.position).addScaledVector(aim,100);
    cam.up.copy(tangent);focal=spec.focal();
   }else{
    const a=spec.attach;
    if(a.chase){
     /* virtual chase: behind and beside the body in its own frame, framed on its middle */
     this.position.copy(v.position).addScaledVector(v.direction,v.height*a.along).addScaledVector(side,v.height*a.out);
     this.look.copy(v.position).addScaledVector(v.direction,v.height*.45);
     focal=spec.focal({height:v.height},aspect,{distance:this.position.distanceTo(this.look)});
    }else{
     this.position.copy(v.position).addScaledVector(v.direction,v.height*a.along).addScaledVector(side,v.radius+a.out);
     const subjectEntry=a.subject?Object.entries(map).find(([id,b])=>id!==String(sel.target)&&b&&b.role===a.subject):null;
     if(subjectEntry){
      const s=readTarget(subjectEntry[1]);this.look.copy(s.position).addScaledVector(s.direction,s.height*(a.subjectAlong??.5));
      if(this.look.distanceToSquared(this.position)<1e-6)this.look.copy(this.position).sub(v.direction);
     }else{
      const tilt=a.tilt*D2R,aim=v.direction.clone().negate().multiplyScalar(Math.cos(tilt)).addScaledVector(side,Math.sin(tilt));
      this.look.copy(this.position).addScaledVector(aim,100);
     }
     focal=spec.focal();
    }
    cam.up.copy(a.up==='axis'?v.direction:tangent);
   }
  }else{
   cam.up.set(0,1,0);
   const deck=map.droneship?.position?toVector(map.droneship.position).toArray():undefined;
   this.position.fromArray(spec.position(this.offset,deck));
   const distance=this.position.distanceTo(center),since=e.separation!==undefined?view.time-e.separation:99;
   focal=spec.focal({height:v.height},aspect,{distance,height:Math.max(0,v.position.y),sinceSeparation:since});
   focal=Math.min(focal,spec.maxFocal??2000);
   if(spec.kind==='fixed'){this.look.fromArray(spec.look({height:v.height},deck));}
   else{if(cut)this.mount.reset(this.position,center);const m=this.mount.update(dt,this.position,center);this.look.copy(this.position).add(directionFromAngles(m.yaw,m.pitch));}
  }
  return {...this.finish(dt,name,cut,focal),target:sel.target};
 }
}
