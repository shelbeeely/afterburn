/* Attitude control and actuator allocation (illustrative gains and thresholds, not flight software).
   Frames: q is body->ECI ([x,y,z,w]); body +y is the vehicle axis (nose), pitch about +z, yaw about +x,
   roll about +y. Torques are body-frame, about the centre of mass, N m.

   attitudeStep: cascaded quaternion-error loop. The angle error (shortest path) sets a rate demand
   (ka * e, clamped to maxRate per axis), the rate error sets an angular acceleration (kr * (wDes - w)),
   plus an integral trim on the angle error with a clamp and freeze-on-saturation (anti-windup).
   With ka = wn / (2 zeta) and kr = 2 zeta wn the unclamped loop is the PD law wn^2 e - 2 zeta wn w.

   allocate: maps a torque demand onto the actuators.
   - Gimbals of engines in mode 'mainstage' (per-engine thrust from EngineState.thrust). Thrust direction
     follows propulsion.js: d = Rx(yaw) Rz(pitch) [0,1,0] = [-sin p, cos p cos y, cos p sin y]; the moment is
     (position - centerOfMass) x (thrust d). Pitch/yaw come from all running engines; roll (about +y) only
     from engines on the outer ring (differential gimbal). Stuck gimbals are held at their angle and their
     moment is treated as a disturbance. Limits are gimbalRange.
   - Grid fins when qbar exceeds a threshold, with the small-deflection derivative of the aero.js lattice
     model: dF/d(delta) = qbar * area * CN * eff(mach) * axialFlow * normalize(hingeAxis x +y).
   - RCS thrusters (duty 0..1) take whatever torque the engines and fins cannot provide: roll on a single
     engine (MVac), everything when the engines are off.
   saturated is true when any axis of the delivered torque misses the demand by more than the tolerance. */
import {add,sub,scale,cross,dot,length,normalize,qmul,qconj,mat3} from '../vec.js';

const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
const DEFAULT_GAINS=Object.freeze({wn:.6,zeta:.8,ki:.2,maxRate:5*Math.PI/180,integralLimit:.2,integralZone:.035});

export function createAttitude(gains={}){
  const g={...DEFAULT_GAINS,...gains};
  return {gains:g,integral:[0,0,0],error:[0,0,0],angle:0,rateCommand:[0,0,0],saturated:false};
}

/* Rotation from the current body attitude to the target, as a body-frame rotation vector (axis * angle),
   always along the shortest path. */
export function attitudeError(q,qTarget){
  let e=qmul(qconj(q),qTarget);
  if(e[3]<0)e=[-e[0],-e[1],-e[2],-e[3]];
  const s=Math.hypot(e[0],e[1],e[2]);
  if(s<1e-12)return [2*e[0],2*e[1],2*e[2]];
  const angle=2*Math.atan2(s,e[3]);
  return [e[0]/s*angle,e[1]/s*angle,e[2]/s*angle];
}

/* Returns the body torque demand. Pass saturated (from the last allocate()) to freeze the integrator;
   otherwise ctrl.saturated, which callers may set, is used. */
export function attitudeStep(ctrl,{q,w,qTarget,dt,inertia,saturated}){
  const g=ctrl.gains,e=attitudeError(q,qTarget),angle=length(e);
  const ka=g.wn/(2*g.zeta),kr=2*g.zeta*g.wn;
  const wDes=e.map(x=>clamp(ka*x,-g.maxRate,g.maxRate));
  const frozen=saturated??ctrl.saturated;
  if(!frozen&&angle<g.integralZone&&dt>0){
    ctrl.integral=ctrl.integral.map((v,i)=>clamp(v+e[i]*dt,-g.integralLimit,g.integralLimit));
  }
  const alpha=wDes.map((x,i)=>kr*(x-w[i])+g.ki*g.wn*g.wn*ctrl.integral[i]);
  const iw=mat3(inertia,w);
  ctrl.error=e;ctrl.angle=angle;ctrl.rateCommand=wDes;
  return add(mat3(inertia,alpha),cross(w,iw));
}

const thrustDirection=([p,y])=>{const cp=Math.cos(p);return [-Math.sin(p),cp*Math.cos(y),cp*Math.sin(y)];};
/* Same transonic lattice-fin loss as aero.js finEffectiveness. */
const finEffectiveness=mach=>1-.55*Math.exp(-(((mach-1)/.22)**2));

/* 3x3 solve with a small ridge so rank-deficient axes (e.g. roll with one engine) get no command. */
function solve3(M,b){
  const tr=M[0]+M[4]+M[8],eps=Math.max(tr*1e-9,1e-30),A=[M[0]+eps,M[1],M[2],M[3],M[4]+eps,M[5],M[6],M[7],M[8]+eps];
  const [a,bb,c,d,e,f,gg,h,i]=A,C0=e*i-f*h,C1=-(d*i-f*gg),C2=d*h-e*gg,det=a*C0+bb*C1+c*C2;
  if(!(Math.abs(det)>0))return [0,0,0];
  const inv=[C0,-(bb*i-c*h),bb*f-c*e,C1,a*i-c*gg,-(a*f-c*d),C2,-(a*h-bb*gg),a*e-bb*d].map(x=>x/det);
  return mat3(inv,b);
}

/* Minimum-norm box-constrained least squares: columns cols[k] (3-vectors), bounds lo/hi.
   Free actuators are solved by the pseudo-inverse; any that exceed a bound are clamped and fixed, and the
   rest re-solved for the remainder. */
function boxedMinNorm(cols,lo,hi,target){
  const n=cols.length,u=new Array(n).fill(0),fixed=new Array(n).fill(false);
  for(let iter=0;iter<=n;iter++){
    let rem=[...target];
    for(let k=0;k<n;k++)if(fixed[k])rem=sub(rem,scale(cols[k],u[k]));
    const M=[0,0,0,0,0,0,0,0,0];
    for(let k=0;k<n;k++)if(!fixed[k]){const c=cols[k];for(let r=0;r<3;r++)for(let s=0;s<3;s++)M[r*3+s]+=c[r]*c[s];}
    const lam=solve3(M,rem);
    let violated=false;
    for(let k=0;k<n;k++)if(!fixed[k])u[k]=dot(cols[k],lam);
    for(let k=0;k<n;k++)if(!fixed[k]&&(u[k]<lo[k]||u[k]>hi[k])){u[k]=clamp(u[k],lo[k],hi[k]);fixed[k]=true;violated=true;}
    if(!violated)break;
  }
  return u;
}

/* Non-negative bounded least squares for RCS duties (projected gradient). */
function dutySolve(cols,target,iterations=200){
  const n=cols.length,d=new Array(n).fill(0);
  let L=0;for(const c of cols)L+=dot(c,c);
  if(!(L>0))return d;
  const step=1/L;
  for(let it=0;it<iterations;it++){
    let r=scale(target,-1);
    for(let k=0;k<n;k++)if(d[k])r=add(r,scale(cols[k],d[k]));
    for(let k=0;k<n;k++)d[k]=clamp(d[k]-step*dot(cols[k],r),0,1);
  }
  return d;
}

/* torque: body demand (N m). engines: EngineState[]; specs: EngineSpec[] (matched by id).
   fins: null or {specs:[FinSpec], states?:[{id, deflection, stuck, deploy}], qbar, mach?, axialFlow?, cn?, qbarMin?}.
   thrusters: null or ThrusterSpec[] (or {specs, enabled?}).
   options: {tolerance (fraction, default .05), absTolerance (N m, default 100)}. */
export function allocate(torque,{engines=[],specs=[],centerOfMass=[0,0,0],fins=null,thrusters=null,tolerance=.05,absTolerance=100}={}){
  const specById=new Map(specs.map(s=>[s.id,s]));
  const out={gimbal:{},fins:{},rcs:{},saturated:false,torque:[0,0,0],residual:[0,0,0],disturbance:[0,0,0]};
  /* Moment already produced at zero command: thrust offsets (engine out, CoM off axis) and stuck actuators. */
  let base=[0,0,0];
  const cols=[],lo=[],hi=[],slots=[];
  for(const st of engines){
    const spec=specById.get(st.id);
    if(!spec||st.mode!=='mainstage'||!(st.thrust>0))continue;
    const r=sub(spec.position,centerOfMass),T=st.thrust;
    if(st.stuck){
      const g=st.gimbal??[0,0];
      base=add(base,cross(r,scale(thrustDirection(g),T)));
      out.gimbal[st.id]=[g[0],g[1]];
      continue;
    }
    base=add(base,cross(r,[0,T,0]));
    const outer=(spec.ring??(Math.hypot(r[0],r[2])>.3?'outer':'center'))==='outer';
    /* d(moment)/d(pitch) and d/d(yaw) at zero gimbal: r x (T [-1,0,0]) and r x (T [0,0,1]). */
    const cp=cross(r,[-T,0,0]),cy=cross(r,[0,0,T]);
    if(!outer){cp[1]=0;cy[1]=0;}
    const range=spec.gimbalRange??0;
    cols.push(cp,cy);lo.push(-range,-range);hi.push(range,range);slots.push({kind:'gimbal',id:st.id,axis:0},{kind:'gimbal',id:st.id,axis:1});
    out.gimbal[st.id]=[0,0];
  }
  if(fins&&fins.specs&&(fins.qbar??0)>=(fins.qbarMin??1000)){
    const eff=fins.mach!=null?finEffectiveness(fins.mach):1,axial=fins.axialFlow??1,cn=fins.cn??3.2;
    const stateById=new Map((fins.states??[]).map(s=>[s.id,s]));
    for(const spec of fins.specs){
      const fs=stateById.get(spec.id),deploy=fs?.deploy??1;
      if(deploy<=0)continue;
      const n0=normalize(cross(normalize(spec.hingeAxis),[0,1,0]));
      const col=cross(sub(spec.position,centerOfMass),scale(n0,fins.qbar*spec.area*cn*eff*axial*deploy));
      if(fs?.stuck){base=add(base,scale(col,fs.deflection??0));out.fins[spec.id]=fs.deflection??0;continue;}
      const range=spec.range??.35;
      cols.push(col);lo.push(-range);hi.push(range);slots.push({kind:'fin',id:spec.id});out.fins[spec.id]=0;
    }
  }
  out.disturbance=base;
  const want=sub(torque,base);
  const u=cols.length?boxedMinNorm(cols,lo,hi,want):[];
  let achieved=[...base];
  u.forEach((x,k)=>{const s=slots[k];achieved=add(achieved,scale(cols[k],x));if(s.kind==='gimbal')out.gimbal[s.id][s.axis]=x;else out.fins[s.id]=x;});
  const tSpecs=Array.isArray(thrusters)?thrusters:(thrusters?.enabled===false?null:thrusters?.specs);
  if(tSpecs&&tSpecs.length){
    const rem=sub(torque,achieved);
    if(length(rem)>absTolerance*.1){
      const tcols=tSpecs.map(t=>cross(sub(t.position,centerOfMass),scale(normalize(t.direction),t.thrust)));
      const d=dutySolve(tcols,rem);
      tSpecs.forEach((t,k)=>{if(d[k]>1e-4){out.rcs[t.id]=d[k];achieved=add(achieved,scale(tcols[k],d[k]));}});
    }
  }
  out.torque=achieved;out.residual=sub(torque,achieved);
  out.saturated=out.residual.some((x,i)=>Math.abs(x)>Math.max(tolerance*Math.abs(torque[i]),absTolerance));
  return out;
}
