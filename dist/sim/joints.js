/* Connections between part groups: hold-down clamps, stage separation, fairing, payload adapter,
   leg and grid-fin hinges. A joint is either released (commanded, as in staging) or broken (load
   above strength, as in failure); the two outcomes are never mixed. Either one splits a rigid body
   into two bodies with mass properties, linear and angular momentum conserved, plus an optional
   pusher impulse along the joint axis.

   Frames: JointSpec.position and JointSpec.axis are in the vehicle body frame (+y toward the nose).
   Side `a` of a joint is the side the axis points away from; side `b` is the side it points toward
   (for the interstage, a = booster, b = upper stage, axis +y). Loads are the reaction carried by the
   cut, acting on side b, so a thrusting booster pushing the upper stage gives positive axial load.

   All strengths in vehicle data are illustrative, not measured limits or validated FEA. */
import {add,sub,scale,dot,cross,length,normalize,mat3,mat3inverse,qrotate} from './vec.js';
import {createBody} from './rigid-body.js';

const ZERO=[0,0,0];

export function createJointStates(specs){
  return specs.map(spec=>({id:spec.id,state:'intact',load:{axial:0,shear:0,bending:0},damage:0,strengthScale:1}));
}

export function jointState(states,id){return states.find(s=>s.id===id)??null;}

/* Commanded release. Only an intact joint can be released; a broken joint stays broken.
   Returns true when the joint changed state. */
export function releaseJoint(states,id){
  const s=jointState(states,id);
  if(!s||s.state!=='intact')return false;
  s.state='released';
  s.load={axial:0,shear:0,bending:0};
  return true;
}

/* Combine part groups {mass, centerOfMass (body), inertia (9, about own CoM, body frame)} into one. */
export function combineGroups(groups){
  let mass=0,moment=[0,0,0];
  for(const g of groups){mass+=g.mass;moment=add(moment,scale(g.centerOfMass,g.mass));}
  if(!(mass>0))throw new Error('combineGroups: groups have no mass');
  const c=scale(moment,1/mass),inertia=new Array(9).fill(0);
  for(const g of groups){
    const d=sub(g.centerOfMass,c),dd=dot(d,d),I=g.inertia??new Array(9).fill(0);
    for(let i=0;i<3;i++)for(let j=0;j<3;j++)inertia[i*3+j]+=I[i*3+j]+g.mass*((i===j?dd:0)-d[i]*d[j]);
  }
  return {mass,centerOfMass:c,inertia};
}

const asSide=side=>Array.isArray(side)?combineGroups(side):side;
const externalMomentAbout=(ext,p)=>{
  if(!ext)return {force:ZERO,moment:ZERO};
  const force=ext.force??ZERO;let moment=ext.moment??ZERO;
  if(ext.point)moment=add(moment,cross(sub(ext.point,p),force));
  return {force,moment};
};

/* Reaction at a cut needed to give the part groups beyond it (side b) the motion of the rigid stack.
   Inputs (body frame):
     joint: JointSpec (position, axis)
     sideB: group list or combined {mass, centerOfMass, inertia}
     centerOfMass: CoM of the whole body
     acceleration: non-gravitational acceleration of the body CoM (specific force; uniform gravity
       loads every part equally and carries nothing across a cut)
     angularVelocity, angularAcceleration
     external: non-gravitational external load on side b only {force, moment?, point?}
       (moment about the joint position unless `point` is given, then the force acts at `point`).
   Returns {axial, shear, bending, torsion, force, moment}; force/moment are the reaction on side b
   at the joint position. axial > 0 means side a pushes side b along the axis (compression). */
export function jointLoads({joint,sideB,centerOfMass=ZERO,acceleration=ZERO,angularVelocity=ZERO,angularAcceleration=ZERO,external=null}){
  const b=asSide(sideB),p=joint.position??ZERO,n=normalize(joint.axis??[0,1,0]),w=angularVelocity,al=angularAcceleration;
  const d=sub(b.centerOfMass,centerOfMass);
  const aB=add(acceleration,add(cross(al,d),cross(w,cross(w,d))));
  const ext=externalMomentAbout(external,p);
  const force=sub(scale(aB,b.mass),ext.force);
  const Iw=mat3(b.inertia,w),Ia=mat3(b.inertia,al);
  const hdot=add(add(Ia,cross(w,Iw)),cross(sub(b.centerOfMass,p),scale(aB,b.mass)));
  const moment=sub(hdot,ext.moment);
  const axial=dot(force,n),torsion=dot(moment,n);
  return {axial,shear:length(sub(force,scale(n,axial))),bending:length(sub(moment,scale(n,torsion))),torsion,force,moment};
}

/* Utilization of a load against strength*strengthScale; components without a finite strength are ignored. */
export function utilization(load,strength,strengthScale=1){
  let u=0;
  const scaleK=Math.max(0,Number.isFinite(strengthScale)?strengthScale:1);
  for(const k of ['axial','shear','bending','torsion']){
    const s=strength?.[k],l=Math.abs(load?.[k]??0);
    if(!Number.isFinite(s)||s<0)continue;
    if(!Number.isFinite(l))return Infinity; /* a non-finite load is treated as an overload, never silently ignored */
    const cap=s*scaleK;
    u=Math.max(u,cap>0?l/cap:(l>0?Infinity:0));
  }
  return u;
}

/* Record loads (map id -> {axial, shear, bending}) on intact joints, accumulate damage as the peak
   utilization seen, and break any joint whose load exceeds its own strength*strengthScale. A joint
   with no entry in `loads` is untouched, so a clamp keeps its own strength while the shell above it
   fails. Returns the ids that broke on this call. */
export function evaluateJoints(states,specs,loads){
  const broken=[];
  for(const s of states){
    if(s.state!=='intact')continue;
    const load=loads?.[s.id];if(!load)continue;
    const spec=specs.find(j=>j.id===s.id);if(!spec)continue;
    s.load={axial:load.axial??0,shear:load.shear??0,bending:load.bending??0,torsion:load.torsion??0};
    const u=utilization(s.load,spec.strength,s.strengthScale);
    s.damage=Math.max(s.damage,u);
    if(u>1){s.state='broken';s.damage=Math.max(s.damage,1);broken.push(s.id);}
  }
  return broken;
}

/* Split a rigid body into two along a joint. groupsA / groupsB are lists of part groups
   {id, mass, centerOfMass (body frame), inertia (9, about own CoM)}, or group ids resolved from
   body.groups. The body's r/v are its CoM; the parent CoM is the combined CoM of both sides.
   Each child keeps the parent's attitude and angular rate, so momentum is conserved exactly; the
   pusher (joint.pusher {impulse N*s, axis?}) then applies equal and opposite impulses at the joint
   position: +J on side b, -J on side a, along pusher.axis (default joint.axis). */
export function splitBody(body,groupsA,groupsB,joint,{ids}={}){
  const resolve=list=>list.map(g=>typeof g==='string'?body.groups?.find(x=>x.id===g)??(()=>{throw new Error('splitBody: unknown group '+g);})():g);
  const ga=resolve(groupsA),gb=resolve(groupsB);
  const ids0=[...ga,...gb].map(g=>g.id).filter(Boolean);
  if(new Set(ids0).size!==ids0.length)throw new Error('splitBody: a group is listed on both sides');
  const A=combineGroups(ga),B=combineGroups(gb),T=combineGroups([A,B]);
  /* The two sides must account for the whole body, or mass and momentum would be created or lost. */
  if(Math.abs(T.mass-body.mass)>1e-9*body.mass)throw new Error(`splitBody: groups mass ${T.mass} != body mass ${body.mass}`);
  if(body.centerOfMass&&length(sub(T.centerOfMass,body.centerOfMass))>1e-6)throw new Error('splitBody: groups CoM does not match body.centerOfMass');
  const p=joint?.position??ZERO,axis=normalize(joint?.axis??[0,1,0]);
  const pusher=joint?.pusher,J=pusher&&pusher.impulse?scale(normalize(pusher.axis??axis),pusher.impulse):ZERO;
  const make=(side,groups,sign,id)=>{
    const d=sub(side.centerOfMass,T.centerOfMass);
    const r=add(body.r,qrotate(body.q,d));
    let v=add(body.v,qrotate(body.q,cross(body.w,d)));
    const Jside=scale(J,sign);
    v=add(v,qrotate(body.q,scale(Jside,1/side.mass)));
    /* A point-mass side (no inertia) gets a tiny isotropic inertia so it stays integrable; its rate is unchanged. */
    const pointLike=Math.abs(side.inertia.reduce((x,y)=>x+Math.abs(y),0))<1e-12;
    const inertia=pointLike?[1e-6*side.mass,0,0,0,1e-6*side.mass,0,0,0,1e-6*side.mass]:side.inertia;
    const w=pointLike?[...body.w]:add(body.w,mat3(mat3inverse(inertia),cross(sub(p,side.centerOfMass),Jside)));
    /* Children start without loads or a fixed (clamp) callback: the caller rebinds thrust, aero and clamps per child. */
    const child=createBody({id,r,v,q:body.q,w,mass:side.mass,inertia,gravity:body.useGravity});
    child.centerOfMass=[...side.centerOfMass];
    child.groups=groups.map(g=>({...g}));
    const rec={joint:joint?.id??null,axis:[...axis],cut:sub(p,side.centerOfMass)};
    child.separations={...(body.separations??{}),[rec.joint??'split']:rec};
    child.separation=rec;
    return child;
  };
  const a=make(A,ga,-1,ids?.[0]??body.id),b=make(B,gb,1,ids?.[1]??((body.id??'body')+':'+(joint?.id??'split')));
  a.separation.partner=b.id;b.separation.partner=a.id;
  return [a,b];
}

/* Separation clearance between the two faces of a split joint, measured along `axis` (bodyA's body
   frame; default the joint axis recorded by splitBody). Zero at the moment of the split, positive
   as side b moves away along the axis. `jointId` picks the split record when a body has been split
   more than once (default: each body's most recent split). Cut offsets are fixed relative to the
   CoM at split time. Bodies without split data fall back to the signed CoM offset along the axis. */
export function clearance(bodyA,bodyB,axis,jointId){
  const sa=jointId!=null?bodyA.separations?.[jointId]:bodyA.separation,sb=jointId!=null?bodyB.separations?.[jointId]:bodyB.separation;
  const n=qrotate(bodyA.q,normalize(axis??sa?.axis??[0,1,0]));
  const fa=add(bodyA.r,qrotate(bodyA.q,sa?.cut??ZERO));
  const fb=add(bodyB.r,qrotate(bodyB.q,sb?.cut??ZERO));
  return dot(sub(fb,fa),n);
}

/* Linear and angular momentum (ECI, angular about the origin) of a set of bodies, for checks. */
export function momentum(bodies){
  let P=[0,0,0],H=[0,0,0];
  for(const b of bodies){
    const p=scale(b.v,b.mass);P=add(P,p);
    const h=qrotate(b.q,mat3(b.inertia,b.w));
    H=add(H,add(h,cross(b.r,p)));
  }
  return {linear:P,angular:H};
}

