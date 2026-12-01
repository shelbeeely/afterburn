import test from 'node:test';
import assert from 'node:assert/strict';
import {createJointStates,jointState,releaseJoint,jointLoads,evaluateJoints,splitBody,clearance,combineGroups,momentum} from '../dist/sim/joints.js';
import {createBody,stepBody} from '../dist/sim/rigid-body.js';
import {sub,dot,length,qrotate,qfromAxisAngle} from '../dist/sim/vec.js';

/* Illustrative two-group stack (not vehicle data): booster below, upper stage above an interstage at y = 47 m. */
const cylinder=(m,r,l)=>[m*(3*r*r+l*l)/12,0,0,0,m*r*r/2,0,0,0,m*(3*r*r+l*l)/12];
const BOOSTER={id:'booster',mass:420e3,centerOfMass:[0,20,0],inertia:cylinder(420e3,1.83,42)};
const UPPER={id:'upper',mass:110e3,centerOfMass:[0,57,0],inertia:cylinder(110e3,1.83,20)};
const INTERSTAGE={id:'interstage',kind:'interstage',a:'booster',b:'upper',position:[0,47,0],axis:[0,1,0],strength:{axial:6e6,shear:1e6,bending:2e7},pusher:{impulse:4000,axis:[0,1,0]}};
const HOLDDOWN={id:'holddown-1',kind:'holddown',a:'booster',b:'pad',position:[3.5,0,0],axis:[0,1,0],strength:{axial:2e6,shear:1e6,bending:Infinity}};
const SPECS=[INTERSTAGE,HOLDDOWN];
const M=BOOSTER.mass+UPPER.mass;

/* Rigid stack in free space (gravity off so the relative motion is easy to read) with a thrust along +y through the CoM. */
function stack(thrust,extra={}){
  const T=combineGroups([BOOSTER,UPPER]);
  const body=createBody({id:'stack',r:[7e6,0,0],v:[0,7.5e3,0],q:qfromAxisAngle([0,0,1],-Math.PI/2),mass:T.mass,inertia:T.inertia,gravity:false,...extra});
  body.groups=[BOOSTER,UPPER];body.centerOfMass=T.centerOfMass;
  body.thrust=thrust;
  body.loads=b=>({force:qrotate(b.q,[0,b.thrust,0]),moment:[0,0,0]});
  return {body,T};
}
const fly=(bodies,seconds,dt=1/120)=>{for(let i=0;i<Math.round(seconds/dt);i++)for(const b of bodies)stepBody(b,i*dt,dt);};
const relErr=(a,b)=>length(sub(a,b))/Math.max(length(b),1e-30);

function interstageLoad(body,T,extra={}){
  return jointLoads({joint:INTERSTAGE,sideB:[UPPER],centerOfMass:T.centerOfMass,acceleration:[0,body.thrust/body.mass,0],angularVelocity:body.w,angularAcceleration:[0,0,0],...extra});
}

test('the interstage carries the axial load needed to accelerate the upper stage',()=>{
  const {body,T}=stack(7.6e6);fly([body],1);
  const load=interstageLoad(body,T);
  assert(Math.abs(load.axial-UPPER.mass*7.6e6/M)<1e-6,'axial = m_upper * T/M');
  assert(load.shear<1e-6&&load.bending<1e-6);
  /* A lateral side force on the upper stage shows up as shear and bending about the cut. */
  const side=interstageLoad(body,T,{external:{force:[-5e4,0,0],point:[0,60,0]}});
  assert(Math.abs(side.shear-5e4)<1e-6);assert(Math.abs(side.bending-5e4*13)<1e-3);
  /* Spin about x: centripetal acceleration of the upper-stage CoM appears as axial tension. */
  const spin=interstageLoad(body,T,{acceleration:[0,0,0],angularVelocity:[.2,0,0]});
  const c=T.centerOfMass[1],d=UPPER.centerOfMass[1]-c;
  assert(Math.abs(spin.axial-(-UPPER.mass*.04*d))<1e-6);
});

test('a joint breaks only once its load exceeds strength*strengthScale',()=>{
  const states=createJointStates(SPECS);
  const {body,T}=stack(0);let broke=null,thrust=0;
  for(let i=0;i<200&&!broke;i++){
    thrust=i*0.25e6;body.thrust=thrust;fly([body],.05);
    const load=interstageLoad(body,T);
    const ids=evaluateJoints(states,SPECS,{interstage:load,'holddown-1':{axial:1.5e6,shear:0,bending:0}});
    if(ids.length){broke={ids,load};}
    else assert(Math.abs(load.axial)<=INTERSTAGE.strength.axial,'must not break below strength');
  }
  assert(broke,'interstage should break once overloaded');
  assert.deepEqual(broke.ids,['interstage']);
  assert(broke.load.axial>INTERSTAGE.strength.axial);
  assert.equal(jointState(states,'interstage').state,'broken');
  assert(jointState(states,'interstage').damage>1);
  /* The hold-down keeps its own strength while the shell above it fails. */
  assert.equal(jointState(states,'holddown-1').state,'intact');
  assert(jointState(states,'holddown-1').damage<1);
  /* A broken joint is never turned into a commanded release. */
  assert.equal(releaseJoint(states,'interstage'),false);
  assert.equal(jointState(states,'interstage').state,'broken');
  /* A damaged joint (reduced strengthScale) breaks at a lower load. */
  const weak=createJointStates(SPECS);jointState(weak,'interstage').strengthScale=.5;
  assert.deepEqual(evaluateJoints(weak,SPECS,{interstage:{axial:3.5e6,shear:0,bending:0}}),['interstage']);
  /* Causal: with strength raised the same ramp never breaks it. */
  const strong=SPECS.map(s=>s.id==='interstage'?{...s,strength:{...s.strength,axial:1e9}}:s),ss=createJointStates(strong);
  const run=stack(0);
  for(let i=0;i<200;i++){run.body.thrust=i*0.25e6;fly([run.body],.05);assert.deepEqual(evaluateJoints(ss,strong,{interstage:interstageLoad(run.body,run.T)}),[]);}
  assert.equal(jointState(ss,'interstage').state,'intact');
});

function separate(joint,{spin=[0,0,0],seconds=3}={}){
  const {body}=stack(7.6e6,{w:spin});fly([body],2);
  const states=createJointStates([joint]);
  assert.equal(releaseJoint(states,joint.id),true);
  assert.equal(jointState(states,joint.id).state,'released');
  const before=momentum([body]);
  const [a,b]=splitBody(body,['booster'],['upper'],joint,{ids:['booster','upper']});
  const after=momentum([a,b]);
  a.loads=null;b.loads=null;
  const c0=clearance(a,b);
  const relV0=dot(sub(b.v,a.v),qrotate(a.q,[0,1,0]));
  fly([a,b],seconds);
  return {a,b,before,after,c0,c1:clearance(a,b),relV0,states};
}

test('commanded release splits the stack: pusher relative speed, momentum conserved, clearance grows',()=>{
  const {a,b,before,after,c0,c1,relV0,states}=separate(INTERSTAGE);
  assert.notEqual(jointState(states,'interstage').state,'broken');
  assert.equal(a.mass,BOOSTER.mass);assert.equal(b.mass,UPPER.mass);
  assert(relErr(after.linear,before.linear)<1e-9,'linear momentum');
  assert(relErr(after.angular,before.angular)<1e-9,'angular momentum');
  const expected=INTERSTAGE.pusher.impulse*(1/BOOSTER.mass+1/UPPER.mass);
  assert(Math.abs(relV0-expected)<1e-9*7.5e3+1e-9,'pusher-imparted relative speed');
  assert(Math.abs(c0)<1e-6);
  assert(Math.abs(c1-expected*3)<1e-6,'clearance grows at the relative speed');
  /* Each child keeps its own mass properties and groups for later splits. */
  assert.deepEqual(a.groups.map(g=>g.id),['booster']);assert.deepEqual(b.centerOfMass,UPPER.centerOfMass);
});

test('split of a tumbling stack with an off-axis pusher still conserves momentum',()=>{
  const offAxis={...INTERSTAGE,position:[1,47,.4],pusher:{impulse:9000,axis:[.1,1,-.05]}};
  const {before,after,a,b}=separate(offAxis,{spin:[.03,.2,-.05],seconds:2});
  assert(relErr(after.linear,before.linear)<1e-9);
  assert(relErr(after.angular,before.angular)<1e-9);
  assert(length(sub(a.w,b.w))>1e-4,'off-axis pusher imparts different rates');
});

test('causal: without the pusher the released bodies do not separate',()=>{
  const {pusher,...noPusher}=INTERSTAGE;
  const {c0,c1,relV0,before,after}=separate(noPusher);
  assert(Math.abs(relV0)<1e-9);
  assert(Math.abs(c1-c0)<1e-6,'no clearance without the pusher');
  assert(relErr(after.linear,before.linear)<1e-9);
});

test('release is idempotent and only applies to intact joints',()=>{
  const states=createJointStates(SPECS);
  assert.equal(releaseJoint(states,'holddown-1'),true);
  assert.equal(releaseJoint(states,'holddown-1'),false);
  assert.equal(releaseJoint(states,'missing'),false);
  assert.deepEqual(evaluateJoints(states,SPECS,{'holddown-1':{axial:1e9,shear:0,bending:0}}),[],'released joints carry no load');
  assert.equal(jointState(states,'holddown-1').state,'released');
});

test('guards: incomplete or overlapping splits throw; torsion and non-finite loads break; point-mass side splits',()=>{
  const {body}=stack(0);
  assert.throws(()=>splitBody(body,['booster'],[{...UPPER,id:'other',mass:1}],INTERSTAGE),/mass/);
  assert.throws(()=>splitBody(body,['booster','upper'],['upper'],INTERSTAGE),/both sides/);
  const tw=[{...INTERSTAGE,strength:{...INTERSTAGE.strength,torsion:1e5}}];
  assert.deepEqual(evaluateJoints(createJointStates(tw),tw,{interstage:{axial:0,shear:0,bending:0,torsion:2e5}}),['interstage']);
  assert.deepEqual(evaluateJoints(createJointStates(SPECS),SPECS,{interstage:{axial:NaN,shear:0,bending:0}}),['interstage']);
  const point={id:'upper',mass:UPPER.mass,centerOfMass:UPPER.centerOfMass};
  const pb=createBody({id:'s',r:[7e6,0,0],mass:M,inertia:combineGroups([BOOSTER,point]).inertia,gravity:false,w:[0,.1,0]});
  const [a,b]=splitBody(pb,[BOOSTER],[point],INTERSTAGE);
  assert(length(momentum([a,b]).linear)<1e-6,'linear momentum stays zero');
  const rel=b.v[1]-a.v[1],expected=INTERSTAGE.pusher.impulse*(1/BOOSTER.mass+1/UPPER.mass);
  assert(Math.abs(rel-expected)<1e-9,'pusher still separates the point-mass side');
  assert.deepEqual(b.w,pb.w);
});

test('clearance is tracked per joint after a second split',()=>{
  const {a:booster,b:upper}=separate(INTERSTAGE,{seconds:1});
  const c=clearance(booster,upper,undefined,'interstage');
  const halfA={id:'upperA',mass:UPPER.mass/2,centerOfMass:[0,57,.5],inertia:cylinder(UPPER.mass/2,1,20)};
  const halfB={id:'upperB',mass:UPPER.mass/2,centerOfMass:[0,57,-.5],inertia:cylinder(UPPER.mass/2,1,20)};
  upper.groups=[halfA,halfB];upper.centerOfMass=[0,57,0];
  const [ua]=splitBody(upper,['upperA'],['upperB'],{id:'fairing',position:[0,57,0],axis:[0,0,-1]});
  assert(Math.abs(clearance(booster,ua,undefined,'interstage')-c)<1e-6,'interstage gap survives the later split');
});
