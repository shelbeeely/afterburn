/* Leg-foot and point contact against the ground or a moving droneship deck (Phase 5).
   All stiffness, damping, crush and strength values are illustrative, not measured leg data.

   Frames. The surface is described in a local frame with z up: {height(x,y), normal(x,y), velocity(x,y),
   at?(t)}. The body passed in (a rigid-body.js body or an RK4 sub-state {r,v,q,w}) must be expressed in
   that same local frame: r is the centre-of-mass position, v its velocity, q body->local, w body rates.
   Contact points are body-frame (vehicle frame: +y toward the nose, origin at the gimbal plane); the lever
   arm is point - body.centerOfMass (default [0,0,0]).
   Outputs: force in the local frame (sum on the body, add it to the body's other local forces), moment in
   the body frame about the centre of mass. That is exactly the rigid-body.js `loads` convention when the
   body is integrated in the local frame. To use it on an ECI body the coordinator converts the state
   into the local frame first and rotates the force back (the moment needs no conversion). */
import {add,sub,scale,dot,cross,length,qrotate,qconj} from './vec.js';

/* Illustrative leg defaults (per leg). A 30 t booster sits on its legs with ~4 cm of elastic deflection;
   extension is damped harder than compression; a hard landing yields the crush core at crushForce; once the stroke is used the leg bottoms out onto
   a much stiffer structure and the load climbs toward `strength`. */
export const LEG_DEFAULTS=Object.freeze({stiffness:3e6,damping:1.5e5,reboundDamping:6e5,crushForce:6e5,stroke:0.6,bottomStiffness:3e7,strength:1.4e6,friction:0.6,tangentialStiffness:2e6,tangentialDamping:1.2e5});

export const flatGround=(z=0)=>{const s={t:0,height:()=>z,normal:()=>[0,0,1],velocity:()=>[0,0,0]};s.at=()=>s;return s;};

/* Per-leg contact state. legs: LegSpec[] ({id, footDeployed, stroke, strength, ...}) or explicit
   {id, point, ...}. A strength <= 0 means the leg is missing (it starts broken). */
export function createContacts(legs,options={}){return legs.map(l=>{const o={...LEG_DEFAULTS,...options,...(l.contact||{})};const strength=l.strength??o.strength,stroke=l.stroke??o.stroke;return {id:l.id,point:[...(l.point??l.footDeployed)],stiffness:o.stiffness,damping:o.damping,reboundDamping:o.reboundDamping??o.damping,crushForce:o.crushForce,stroke,bottomStiffness:o.bottomStiffness,strength,friction:o.friction,tangentialStiffness:o.tangentialStiffness,tangentialDamping:o.tangentialDamping,deployed:l.deployed??true,crush:0,lastPen:null,absorbed:0,broken:!(strength>0),anchor:null,load:0,normalForce:0,frictionForce:0,penetration:0,inContact:false,peakLoad:0};});}

const surfAt=(surface,t)=>surface.at&&t!=null&&t!==surface.t?surface.at(t):surface;
function kinematics(body,state,point){const com=body.centerOfMass||[0,0,0],arm=sub(point,com),q=state.q;return {arm,p:add(state.r,qrotate(q,arm)),v:add(state.v,qrotate(q,cross(state.w,arm)))};}

/* Force on one leg at a given state using the leg's committed crush and anchor. Pure. */
function legForce(c,body,state,surface,dtSinceCommit){
  const zero={force:[0,0,0],arm:null,pen:0,crush:c.crush,normal:0,friction:0,p:null,n:null,slipping:false};
  if(c.broken||!c.deployed)return zero;
  const {arm,p,v}=kinematics(body,state,c.point),h=surface.height(p[0],p[1]);
  if(!(h>-Infinity))return zero;
  const n=surface.normal(p[0],p[1]),pen=(h-p[2])*n[2];
  if(pen<=c.crush){return {...zero,arm,pen,p,n};}
  const vrel=sub(v,surface.velocity(p[0],p[1])),rate=-dot(vrel,n);
  const yieldElastic=c.crushForce/c.stiffness,crush=Math.min(c.stroke,Math.max(c.crush,pen-yieldElastic)),e=pen-crush;
  let fn=c.stiffness*e+(rate<0?c.reboundDamping:c.damping)*rate;/* stiffer damping in extension (like a shock absorber) limits elastic rebound */
  let clamped=false;if(crush<c.stroke){clamped=fn>c.crushForce;fn=Math.min(fn,c.crushForce);}
  else fn+=c.bottomStiffness*Math.max(0,e-yieldElastic);
  fn=Math.max(0,fn);
  /* regularized Coulomb: a tangential spring to an anchor on the surface plus a damper, capped at mu*N */
  const vt=sub(vrel,scale(n,dot(vrel,n)));
  let anchor=c.anchor?add(c.anchor,scale(surface.velocity(c.anchor[0],c.anchor[1]),dtSinceCommit)):p;
  const d=sub(p,anchor),dt=sub(d,scale(n,dot(d,n)));
  let ft=add(scale(dt,-c.tangentialStiffness),scale(vt,-c.tangentialDamping));const ftn=length(ft),cap=c.friction*fn;let slipping=false;
  if(ftn>cap){ft=ftn>0?scale(ft,cap/ftn):ft;slipping=true;}
  return {force:add(scale(n,fn),ft),arm,pen,crush,clamped,normal:fn,friction:Math.min(ftn,cap),p,n,slipping,dt};
}

function sumLoads(body,state,parts){let force=[0,0,0],moment=[0,0,0];const qi=qconj(state.q);for(const f of parts){if(!f.arm)continue;force=add(force,f.force);moment=add(moment,cross(f.arm,qrotate(qi,f.force)));}return {force,moment};}

/* Pure evaluation of all leg forces at `state` (default: the body itself), surface time t. */
export function contactLoads(body,contacts,surface,state=body,t=surface.t){const s=surfAt(surface,t),since=(t??0)-(surface.t??0);return sumLoads(body,state,contacts.map(c=>legForce(c,body,state,s,since)));}

/* One committed contact step at the body's current state (call once per fixed step, before integrating).
   Advances crush (energy absorbed, never released: no rebound beyond the small elastic deflection),
   moves friction anchors with the surface and on slip, and breaks any leg whose load exceeds its
   strength (that leg then carries nothing). Returns the force/moment at this instant, per-leg loads,
   newly broken leg ids, and `loads(body, state, t)` for rigid-body.js RK4 sub-states. */
export function contactStep(body,contacts,surface,dt){
  const legs=[],broken=[];
  for(const c of contacts){
    if(c.anchor&&dt>0)c.anchor=add(c.anchor,scale(surface.velocity(c.anchor[0],c.anchor[1]),dt));
    const f=legForce(c,body,body,surface,0);
    /* while the force is capped the core is yielding: it takes up the further penetration (the damper's share too) */
    if(f.clamped&&c.lastPen!=null&&f.pen>c.lastPen)f.crush=Math.min(c.stroke,Math.max(f.crush,c.crush+f.pen-c.lastPen));
    c.lastPen=f.pen>0?f.pen:null;
    if(f.crush>c.crush){c.absorbed+=c.crushForce*(f.crush-c.crush);c.crush=f.crush;}
    c.penetration=f.pen;c.inContact=f.normal>0;c.normalForce=f.normal;c.frictionForce=f.friction;c.load=length(f.force);c.peakLoad=Math.max(c.peakLoad,c.load);
    if(c.inContact){if(!c.anchor)c.anchor=[...f.p];else if(f.slipping){const dtn=length(f.dt),keep=c.tangentialStiffness>0?c.friction*f.normal/c.tangentialStiffness:0;if(dtn>keep)c.anchor=add(c.anchor,scale(f.dt,1-keep/dtn));}}
    else c.anchor=null;
    if(!c.broken&&c.load>c.strength){c.broken=true;c.anchor=null;c.inContact=false;broken.push(c.id);f.force=[0,0,0];f.arm=null;}
    legs.push({id:c.id,load:c.broken?0:c.load,normal:c.broken?0:c.normalForce,friction:c.broken?0:c.frictionForce,penetration:c.penetration,crush:c.crush,absorbed:c.absorbed,broken:c.broken,inContact:c.inContact&&!c.broken});
    f.legIndex=legs.length-1;legs[legs.length-1]._f=f;
  }
  const {force,moment}=sumLoads(body,body,legs.map(l=>l._f));for(const l of legs)delete l._f;
  const absorbed=contacts.reduce((s,c)=>s+c.absorbed,0);
  return {force,moment,legs,broken,absorbed,loads:(b,state,t)=>contactLoads(b,contacts,surface,state,t)};
}

/* Stateless point contacts (debris, hull, engine bells): penalty spring-damper normal force and
   viscously regularized Coulomb friction, no crush and no breaking. Same frames as contactLoads.
   points: body-frame points. Returns {force, moment, touching}. Pure; usable inside a loads callback. */
export const POINT_DEFAULTS=Object.freeze({stiffness:1e6,damping:1e5,friction:0.5,slipVelocity:0.05});
export function groundContact(body,points,surface=flatGround(),options={},state=body,t=surface.t){
  const o={...POINT_DEFAULTS,...options},s=surfAt(surface,t);const parts=[];let touching=0;
  for(const pt of points){const {arm,p,v}=kinematics(body,state,pt),h=s.height(p[0],p[1]);if(!(h>-Infinity))continue;const n=s.normal(p[0],p[1]),pen=(h-p[2])*n[2];if(pen<=0)continue;
    const vrel=sub(v,s.velocity(p[0],p[1])),fn=Math.max(0,o.stiffness*pen-o.damping*dot(vrel,n));if(fn<=0)continue;touching++;
    const vt=sub(vrel,scale(n,dot(vrel,n))),sp=length(vt),ft=sp>0?scale(vt,-o.friction*fn*Math.min(1,sp/o.slipVelocity)/sp):[0,0,0];
    parts.push({arm,force:add(scale(n,fn),ft)});}
  return {...sumLoads(body,state,parts),touching};
}
