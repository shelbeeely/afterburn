import test from 'node:test';
import assert from 'node:assert/strict';
import {createAttitude,attitudeStep,attitudeError,allocate} from '../dist/sim/gnc/attitude.js';
import {createBody,stepBody} from '../dist/sim/rigid-body.js';
import {qfromAxisAngle,cross,sub,scale,add,diag} from '../dist/sim/vec.js';

const DEG=Math.PI/180;
/* Local stand-ins matching the propulsion.js / vehicle-f9.js contracts (illustrative numbers). */
const thrustDirection=([p,y])=>{const cp=Math.cos(p);return [-Math.sin(p),cp*Math.cos(y),cp*Math.sin(y)];};
function nineEngines(){
  const specs=[{id:'e0',position:[0,0,0],ring:'center',gimbalRange:5*DEG,gimbalRate:20*DEG}];
  for(let k=0;k<8;k++){const a=k*45*DEG;specs.push({id:`e${k+1}`,position:[1.2*Math.cos(a),0,1.2*Math.sin(a)],ring:'outer',gimbalRange:5*DEG,gimbalRate:20*DEG});}
  const states=specs.map(s=>({id:s.id,mode:'mainstage',thrust:845e3,gimbal:[0,0],gimbalCommand:[0,0],stuck:false}));
  return {specs,states};
}
const COM=[0,20,0],INERTIA=diag(2e8,1e6,2e8);
function engineMoment(states,specs,com){
  let m=[0,0,0];
  states.forEach((st,i)=>{if(st.mode!=='mainstage')return;m=add(m,cross(sub(specs[i].position,com),scale(thrustDirection(st.gimbal),st.thrust)));});
  return m;
}
function stepGimbals(states,specs,dt){
  states.forEach((st,i)=>{if(st.stuck)return;const s=specs[i];for(const a of [0,1]){const tgt=Math.max(-s.gimbalRange,Math.min(s.gimbalRange,st.gimbalCommand[a])),max=s.gimbalRate*dt;st.gimbal[a]+=Math.max(-max,Math.min(max,tgt-st.gimbal[a]));}});
}
/* Closed loop: controller + allocator at 50 Hz driving a 6-DOF body. */
function run({qTarget,seconds,disturbance=[0,0,0],setup=()=>{},noControl=false}){
  const {specs,states}=nineEngines();setup(states);
  const body=createBody({id:'stack',r:[7e6,0,0],mass:5e5,inertia:INERTIA,gravity:false,
    loads:()=>({force:[0,0,0],moment:add(engineMoment(states,specs,COM),disturbance)})});
  const ctrl=createAttitude();const dt=.02,log=[];let alloc=null,maxGimbal=0;
  for(let t=0;t<seconds;t+=dt){
    const tau=attitudeStep(ctrl,{q:body.q,w:body.w,qTarget,dt,inertia:INERTIA,saturated:alloc?.saturated});
    alloc=allocate(tau,{engines:states,specs,centerOfMass:COM});
    if(!noControl)for(const st of states)if(alloc.gimbal[st.id]&&!st.stuck)st.gimbalCommand=[...alloc.gimbal[st.id]];
    stepGimbals(states,specs,dt);stepBody(body,t,dt);
    for(const st of states)maxGimbal=Math.max(maxGimbal,Math.abs(st.gimbal[0]),Math.abs(st.gimbal[1]));
    log.push({t,att:attitudeError([0,0,0,1],body.q),err:ctrl.angle,saturated:alloc.saturated,gimbal:states.map(s=>[...s.gimbal])});
  }
  return {log,maxGimbal,states,ctrl,alloc};
}

test('attitudeError takes the shortest path and is sign-invariant in qTarget', ()=>{
  const q=[0,0,0,1],qt=qfromAxisAngle([0,0,1],30*DEG);
  const e1=attitudeError(q,qt),e2=attitudeError(q,qt.map(x=>-x));
  assert.ok(Math.abs(e1[2]-30*DEG)<1e-9);assert.deepEqual(e1.map(x=>+x.toFixed(12)),e2.map(x=>+x.toFixed(12)));
  const far=attitudeError(q,qfromAxisAngle([0,0,1],350*DEG));
  assert.ok(Math.abs(far[2]+10*DEG)<1e-9,'350 deg is a -10 deg error');
});

test('allocation signs follow the propulsion convention', ()=>{
  const {specs,states}=nineEngines();
  const a=allocate([0,0,1e6],{engines:states,specs,centerOfMass:COM});
  /* Engines below the CoM: a positive pitch (z) moment needs a negative pitch gimbal. */
  assert.ok(a.gimbal.e0[0]<0);assert.equal(a.saturated,false);
  states.forEach((s,i)=>s.gimbal=[...a.gimbal[s.id]]);
  const m=engineMoment(states,specs,COM);
  assert.ok(Math.abs(m[2]-1e6)<2e4&&Math.abs(m[0])<2e4&&Math.abs(m[1])<2e4,`moment ${m}`);
  /* Roll comes only from the outer ring. */
  const r=allocate([0,2e5,0],{engines:states.map(s=>({...s,gimbal:[0,0]})),specs,centerOfMass:COM});
  assert.ok(Math.abs(r.gimbal.e0[0])<1e-9&&Math.abs(r.gimbal.e0[1])<1e-9);
  states.forEach(s=>s.gimbal=[...r.gimbal[s.id]]);
  const mr=engineMoment(states,specs,COM);
  assert.ok(Math.abs(mr[1]-2e5)<5e3&&Math.abs(mr[0])<5e3&&Math.abs(mr[2])<5e3,`roll moment ${mr}`);
  /* Only mainstage engines are commanded. */
  const off=allocate([0,0,1e6],{engines:states.map(s=>({...s,mode:s.id==='e3'?'spinup':'mainstage'})),specs,centerOfMass:COM});
  assert.equal(off.gimbal.e3,undefined);
});

test('closed loop: a 10 degree pitch step settles with small overshoot', ()=>{
  const {log}=run({qTarget:qfromAxisAngle([0,0,1],10*DEG),seconds:30});
  const peak=Math.max(...log.map(l=>l.att[2]));
  const last=log.at(-1);
  assert.ok(peak<11*DEG,`overshoot ${(peak/DEG).toFixed(2)} deg`);
  assert.ok(Math.abs(last.att[2]-10*DEG)<.2*DEG,`final pitch ${(last.att[2]/DEG).toFixed(3)}`);
  assert.ok(Math.abs(last.att[0])<.05*DEG&&Math.abs(last.att[1])<.05*DEG,'no cross-axis coupling');
  const settle=log.findIndex((l,i)=>log.slice(i).every(m=>Math.abs(m.att[2]-10*DEG)<.5*DEG));
  assert.ok(settle>=0&&log[settle].t<20,`settles at ${log[settle]?.t}`);
});

test('closed loop: a roll command is achieved by differential gimbal on the outer ring', ()=>{
  const {log}=run({qTarget:qfromAxisAngle([0,1,0],20*DEG),seconds:30});
  const last=log.at(-1);
  assert.ok(Math.abs(last.att[1]-20*DEG)<.3*DEG,`final roll ${(last.att[1]/DEG).toFixed(3)}`);
  const mid=log[50];/* t = 1 s: rolling */
  assert.ok(Math.abs(mid.gimbal[0][0])<1e-6&&Math.abs(mid.gimbal[0][1])<1e-6,'centre engine does not roll');
  const yawSigns=mid.gimbal.slice(1).map(g=>Math.sign(g[0])+Math.sign(g[1]));
  assert.ok(yawSigns.some(s=>s>0)&&yawSigns.some(s=>s<0),'outer engines gimbal differentially');
});

test('closed loop: holds attitude with one outer engine failed (more gimbal used)', ()=>{
  const dist=[0,0,0],hold=[0,0,0,1];
  const nominal=run({qTarget:hold,seconds:20,disturbance:dist});
  const out=run({qTarget:hold,seconds:20,disturbance:dist,setup:s=>{s[1].mode='failed';s[1].thrust=0;}});
  const errOut=Math.max(...out.log.slice(-250).map(l=>l.err));
  assert.ok(errOut<.5*DEG,`engine-out hold error ${(errOut/DEG).toFixed(3)} deg`);
  const meanAbs=r=>r.log.at(-1).gimbal.flat().reduce((a,b)=>a+Math.abs(b),0);
  assert.ok(meanAbs(out)>1.5*meanAbs(nominal),`gimbal use ${meanAbs(out)} vs ${meanAbs(nominal)}`);
  assert.equal(out.log.at(-1).saturated,false);
});

test('causal: with all gimbals stuck the error grows and saturated is reported', ()=>{
  const dist=[0,0,8e5],hold=[0,0,0,1];
  const nominal=run({qTarget:hold,seconds:15,disturbance:dist});
  const stuck=run({qTarget:hold,seconds:15,disturbance:dist,setup:s=>s.forEach(e=>e.stuck=true)});
  const eNom=nominal.log.at(-1).err,eStuck=stuck.log.at(-1).err;
  assert.ok(eNom<.2*DEG,`nominal ${(eNom/DEG).toFixed(3)}`);
  assert.ok(eStuck>5*DEG&&eStuck>stuck.log[250].err,`stuck error grows: ${(eStuck/DEG).toFixed(2)} deg`);
  assert.equal(stuck.log.at(-1).saturated,true);
  assert.ok(nominal.log.slice(-100).every(l=>!l.saturated));
});

test('RCS: MVac roll from thrusters, everything from RCS with engines off', ()=>{
  const mvac={id:'mvac',position:[0,45,0],ring:'center',gimbalRange:5*DEG};
  const rcs=[0,1,2,3].map(k=>{const a=k*Math.PI/2;return {id:`r${k}`,position:[1.9*Math.cos(a),56,1.9*Math.sin(a)],direction:[-Math.sin(a),0,Math.cos(a)],thrust:110};});
  const st=[{id:'mvac',mode:'mainstage',thrust:981e3,gimbal:[0,0],stuck:false}];
  const com=[0,52,0];
  const a=allocate([1e4,-300,0],{engines:st,specs:[mvac],centerOfMass:com,thrusters:rcs});
  /* r x (T d) about +y for a tangential thruster pushing along +theta: r = 1.9 radial -> moment -1.9*110 about y. */
  assert.ok(Object.keys(a.rcs).length>0,'roll handed to RCS');
  assert.ok(Math.abs(a.torque[1]+300)<5,`roll torque ${a.torque[1]}`);
  assert.ok(Math.abs(a.torque[0]-1e4)<50,'pitch/yaw from gimbal');
  const noRcs=allocate([1e4,-300,0],{engines:st,specs:[mvac],centerOfMass:com});
  assert.equal(noRcs.saturated,true,'without RCS the roll demand is unmet');
  const off=allocate([0,-300,0],{engines:[{...st[0],mode:'off',thrust:0}],specs:[mvac],centerOfMass:com,thrusters:rcs});
  assert.deepEqual(off.gimbal,{});assert.ok(Math.abs(off.torque[1]+300)<5);
});

test('grid fins only contribute when qbar is significant; stuck fins are a disturbance', ()=>{
  const fins={specs:[{id:'f1',position:[2.3,45,0],hingeAxis:[1,0,0],area:1.5,range:.35},{id:'f2',position:[0,45,2.3],hingeAxis:[0,0,1],area:1.5,range:.35},
    {id:'f3',position:[-2.3,45,0],hingeAxis:[-1,0,0],area:1.5,range:.35},{id:'f4',position:[0,45,-2.3],hingeAxis:[0,0,-1],area:1.5,range:.35}],qbar:20e3,mach:2};
  const com=[0,20,0];
  const hi=allocate([2e5,0,-1e5],{engines:[],specs:[],centerOfMass:com,fins});
  assert.equal(hi.saturated,false);assert.ok(Math.abs(hi.torque[0]-2e5)<1e3&&Math.abs(hi.torque[2]+1e5)<1e3);
  const lo=allocate([2e5,0,0],{engines:[],specs:[],centerOfMass:com,fins:{...fins,qbar:100}});
  assert.deepEqual(lo.fins,{});assert.equal(lo.saturated,true);
  const stuck=allocate([2e5,0,0],{engines:[],specs:[],centerOfMass:com,fins:{...fins,states:fins.specs.map(f=>({id:f.id,deflection:.1,stuck:true}))}});
  assert.equal(stuck.saturated,true);assert.equal(stuck.fins.f1,.1);
});
