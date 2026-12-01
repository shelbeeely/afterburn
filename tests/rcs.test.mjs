import test from 'node:test';import assert from 'node:assert/strict';
import {createRcsState,commandRcs,stepRcs,rcsAllocate,G0} from '../dist/sim/rcs.js';
import {createBody,stepBody,angularMomentum} from '../dist/sim/rigid-body.js';
import {qmul,qconj,qrotate,qfromAxisAngle,diag,mat3,sub,scale} from '../dist/sim/vec.js';

// Local stand-in for booster/upper RCS specs (illustrative), shaped like ThrusterSpec. Booster clusters sit near
// the top of a ~41 m booster at four azimuths; each fires +x, -x, radially out and up (force on the vehicle).
const R=1.83,TOP=39;
function specs(){const out=[];
 for(const [k,a] of [0,90,180,270].entries()){const r=a*Math.PI/180,p=[R*Math.cos(r),TOP,R*Math.sin(r)];
  for(const [n,d] of [['px',[1,0,0]],['nx',[-1,0,0]],['out',[Math.cos(r),0,Math.sin(r)]],['up',[0,1,0]]])out.push({id:`b${k}-${n}`,group:'booster',position:p,direction:d,thrust:450,isp:65});}
 out.push({id:'u-1',group:'upper',position:[0,60,R],direction:[1,0,0],thrust:110,isp:68});
 return out;}
const COM=[0,15,0];

test('PWM honours the minimum impulse bit and tracks the commanded duty on average',()=>{
 const sp=specs(),st=createRcsState(sp,{booster:300,upper:0},{minOnTime:0.04}),dt=0.01;
 commandRcs(st,{'b0-px':0.05});let on=0,pulse=0;const pulses=[];
 for(let i=0;i<4000;i++){const o=stepRcs(st,sp,{dt,centerOfMass:COM});const t=st.thrusters[0];on+=t.onTime;
  if(o.firing['b0-px'])pulse+=t.onTime;else if(pulse>0){pulses.push(pulse);pulse=0;}}
 assert(pulses.length>10);for(const p of pulses)assert(p>=0.04-1e-9,`pulse ${p}`);
 assert(Math.abs(on/40-0.05)<0.0025,`average duty ${on/40}`);
 // Full duty opens at once; dropping the command closes the valve after the minimum bit.
 commandRcs(st,{'b0-px':1});assert(stepRcs(st,sp,{dt,centerOfMass:COM}).firing['b0-px']);
 commandRcs(st,{'b0-px':0});let n=0;while(stepRcs(st,sp,{dt,centerOfMass:COM}).firing['b0-px'])n++;assert(n<=4);
 // A tiny brief command followed by zero never fires (residual credit is dropped).
 const s2=createRcsState(sp,{booster:300});commandRcs(s2,{'b1-px':0.1});stepRcs(s2,sp,{dt});commandRcs(s2,{'b1-px':0});
 for(let i=0;i<50;i++)assert(!stepRcs(s2,sp,{dt}).firing['b1-px']);
});

test('force, moment and gas follow the thruster specs; a group stops when its gas is gone',()=>{
 const sp=specs(),st=createRcsState(sp,{booster:1,upper:5}),dt=0.01,mdot=450/(65*G0);
 commandRcs(st,{'b0-px':1,'u-1':1});const o=stepRcs(st,sp,{dt,centerOfMass:COM});
 assert.deepEqual(o.force.map(v=>+v.toFixed(6)),[560,0,0]);
 const arm=sub([R,TOP,0],COM);assert(Math.abs(o.moment[2]-(-arm[1]*450-45*110))<1e-6);
 assert(Math.abs(o.gasUsed.booster-mdot*dt)<1e-12);
 let t=dt;while(st.firing['b0-px']){stepRcs(st,sp,{dt,centerOfMass:COM});t+=dt;}
 assert(Math.abs(t-1/mdot)<0.02,`burned ${t}s`);assert.equal(st.gas.booster,0);assert(Math.abs(st.gasUsed.booster-1)<1e-9);
 assert(st.firing['u-1'],'the upper group keeps its own gas');
 for(let i=0;i<10;i++)assert(!stepRcs(st,sp,{dt}).firing['b0-px']);
});

test('allocation meets a feasible torque with non-negative duties and flags saturation',()=>{
 const sp=specs(),tq=[2000,500,-6000],a=rcsAllocate(tq,null,sp,COM);
 for(const d of Object.values(a.duty))assert(d>=0&&d<=1);
 assert(!a.saturated);assert(Math.hypot(...sub(a.achieved.moment,tq))<0.02*Math.hypot(...tq));
 assert(rcsAllocate([0,0,-1e7],null,sp,COM).saturated);
 const empty=rcsAllocate(tq,null,sp,COM,{gas:{booster:0}});assert(empty.saturated);assert(Object.entries(empty.duty).every(([id,d])=>!id.startsWith('b')||d===0));
 const withForce=rcsAllocate([0,0,0],[0,400,0],sp,COM);assert(!withForce.saturated);assert(Math.abs(withForce.achieved.force[1]-400)<8);
});

// Closed loop: a booster-sized rigid body in vacuum flips 180 deg in pitch with a PD loop driving rcsAllocate.
function flip(gas){
 const sp=specs(),st=createRcsState(sp,{booster:gas,upper:0}),m=25000,L=41,I=diag(m*(3*R*R+L*L)/12,m*R*R/2,m*(3*R*R+L*L)/12);
 const body=createBody({id:'booster',r:[7e6,0,0],mass:m,inertia:I,gravity:false});let out={force:[0,0,0],moment:[0,0,0]};
 body.loads=(b,s)=>({force:qrotate(s.q,out.force),moment:out.moment});
 const qt=qfromAxisAngle([0,0,1],Math.PI),dt=0.02;let H=[0,0,0],t=0,done=null;
 for(;t<200;t+=dt){
  let qe=qmul(qconj(body.q),qt);if(qe[3]<0)qe=qe.map(v=>-v);
  const ang=2*Math.acos(Math.min(1,qe[3])),s=Math.sqrt(1-qe[3]*qe[3]),axis=s>1e-9?[qe[0]/s,qe[1]/s,qe[2]/s]:[0,0,0];
  if(ang<0.02&&Math.hypot(...body.w)<0.005&&done===null)done=t;
  const wcmd=axis.map(v=>Math.max(-0.12,Math.min(0.12,0.3*ang*v)));
  const tq=mat3(I,sub(wcmd,body.w).map(v=>0.8*v));
  commandRcs(st,rcsAllocate(tq,null,sp,COM,{gas:st.gas}).duty);
  out=stepRcs(st,sp,{dt,centerOfMass:COM});
  H=H.map((v,i)=>v+qrotate(body.q,out.moment)[i]*dt);
  stepBody(body,t,dt);
 }
 const xAxis=qrotate(body.q,[0,1,0]);
 return {done,used:st.gasUsed.booster,noseY:xAxis[1],H,h:angularMomentum(body)};
}

test('closed loop: RCS flips a booster 180 degrees in vacuum, using gas; with no gas it never flips',()=>{
 const r=flip(300);
 assert(r.done!==null&&r.done<90,`flip completed at ${r.done}`);
 assert(r.noseY<-0.99,'nose points the other way');
 assert(r.used>1&&r.used<300,`gas used ${r.used}`);
 // Angular impulse equals the change in angular momentum (started at rest).
 const hn=Math.hypot(...r.H);assert(hn>0);assert(Math.hypot(...sub(r.h,r.H))<0.02*Math.max(hn,1e3),`${r.h} vs ${r.H}`);
 const dry=flip(0);
 assert.equal(dry.done,null);assert(dry.noseY>0.999,'no gas: no flip');assert.equal(dry.used,0);
});
