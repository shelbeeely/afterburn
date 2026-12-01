import test from 'node:test';
import assert from 'node:assert/strict';
import {PAD_FRAME,padLocalToEcef,ecefToPadLocal,ecefToEci,ecefToEciVelocity,eciToEcef,geodeticToEcef,enuBasis} from '../dist/sim/geo.js';
import {createBody} from '../dist/sim/rigid-body.js';
import {World} from '../dist/sim/world.js';
import {MU} from '../dist/sim/gravity.js';
import {qfromAxisAngle,qrotate} from '../dist/sim/vec.js';
import {createRenderOrigin,updateOrigin,toLocal,toLocalDouble,directionToLocal,quatToLocal,staticWorldOffset,staticWorldQuaternion,originUp,PAD_RADIUS,HANDOVER} from '../dist/sim/render-origin.js';
import {buildFlightView} from '../dist/sim/view.js';

const DEG=Math.PI/180,f=Math.fround;
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);

/* Closed-loop scene: a stack clamped to the pad at legacy pad-local (0, 35, 0) and two bodies 50 m apart in a
   free 400 km orbit, all advanced by the World every step. */
const PAD_LOCAL=[3.5,35,-2];
function scene(){
  const w=new World(),padEcef=padLocalToEcef(PAD_LOCAL);
  const stack=w.add(createBody({id:'stack',r:padEcef,fixed:(body,t)=>{body.r=ecefToEci(padEcef,t);body.v=ecefToEciVelocity(padEcef,[0,0,0],t);}}));
  const r0=6378137+400e3,v0=Math.sqrt(MU/r0),inc=51.6*DEG,vel=[0,v0*Math.cos(inc),v0*Math.sin(inc)];
  const upper=w.add(createBody({id:'upper',r:[r0,0,0],v:vel,q:qfromAxisAngle([1,2,3],.7)}));
  const fairing=w.add(createBody({id:'fairing-a',r:[r0,50,0],v:vel}));
  return {w,stack,upper,fairing,padEcef};
}
const entries=s=>[{body:s.stack,role:'stack'},{body:s.upper,role:'upper'},{body:s.fairing,role:'fairing-a'}];
function snapshot(w){return JSON.stringify({time:w.time,theta0:w.theta0,events:w.events,bodies:w.bodies.map(b=>({id:b.id,r:b.r,v:b.v,q:b.q,w:b.w,mass:b.mass,inertia:b.inertia,force:b.force,moment:b.moment}))});}

test('with the pad in focus the origin is the legacy pad-local frame and the static world does not move',()=>{
  const s=scene(),o=createRenderOrigin();s.w.advance(1/120);
  updateOrigin(o,{focusEcef:s.w.ecef(s.stack)});assert.equal(o.mode,'pad');
  const off=staticWorldOffset(o);assert.deepEqual([...off],[0,0,0]);
  const sq=staticWorldQuaternion(o);assert(Math.abs(sq[3]-1)<1e-6&&Math.hypot(sq[0],sq[1],sq[2])<1e-6);
  const up=originUp(o);assert(dist(up,[0,1,0])<1e-6);
  const view=buildFlightView({world:s.w,origin:o,bodies:entries(s),focus:'stack',phase:'loading'});
  const p=view.bodies[0];assert.equal(p.id,'stack');assert(p.position instanceof Float32Array);
  assert(dist(p.position,PAD_LOCAL)<1e-3,'pad body at its legacy pad-local coordinates to 1 mm');
  for(const q of [[2000,1,-3000],[-4000,120,4000]])assert(dist(toLocal(o,padLocalToEcef(q)),q)<1e-3);
  assert(p.speed<1e-6&&p.altitude>30&&p.altitude<40);
  /* body->ECEF attitudes map body axes onto the same local directions as ECEF vectors */
  const qe=qfromAxisAngle([.3,-1,.2],1.1),ql=quatToLocal(o,qe);for(const ax of [[1,0,0],[0,1,0],[0,0,1]])assert(dist(qrotate([...ql],ax),directionToLocal(o,qrotate(qe,ax)))<1e-6);
  /* the pad ENU east and north directions are +x and -z */
  assert(dist(directionToLocal(o,PAD_FRAME.east),[1,0,0])<1e-9&&dist(directionToLocal(o,PAD_FRAME.north),[0,0,-1])<1e-9);
});

test('a body in a 400 km orbit stays float32 centimetre-precise over a revolution while its neighbour keeps a 50 m separation',()=>{
  const s=scene(),o=createRenderOrigin();let view=null,worstFocus=0,worstSep=0,worstRot=0,sawFocus=false;const alt=[Infinity,0],spd=[Infinity,0];
  for(let k=0;k<5600;k++){s.w.advance(1);if(k%10)continue;
    const e=s.w.ecef(s.upper);updateOrigin(o,{focusEcef:e});sawFocus||=o.mode==='focus';
    const prev=view;view=buildFlightView({world:s.w,origin:o,bodies:entries(s),focus:'upper'},view);if(prev)assert.equal(view,prev,'view objects are reused');
    const u=view.bodies[1],fa=view.bodies[2];
    worstFocus=Math.max(worstFocus,dist(u.position,toLocalDouble(o,e)));
    worstSep=Math.max(worstSep,Math.abs(dist(u.position,fa.position)-dist(e,s.w.ecef(s.fairing))));
    /* local attitude matches the double-precision rotation of the body axes */
    const ax=qrotate([...u.quaternion],[0,1,0]),eci=qrotate(s.upper.q,[0,1,0]),ec=eciToEcef(eci,s.w.time),dl=[0,0,0];for(let i=0;i<3;i++)dl[i]=o.matrix[3*i]*ec[0]+o.matrix[3*i+1]*ec[1]+o.matrix[3*i+2]*ec[2];
    worstRot=Math.max(worstRot,dist(ax,dl));
    alt[0]=Math.min(alt[0],u.altitude);alt[1]=Math.max(alt[1],u.altitude);spd[0]=Math.min(spd[0],u.speed);spd[1]=Math.max(spd[1],u.speed);}
  assert(alt[0]>380e3&&alt[1]<440e3,'altitude '+alt);assert(spd[0]>6500&&spd[1]<8500,'speed '+spd);
  assert(sawFocus);assert(worstFocus<.01,'focus body within 1 cm: '+worstFocus);assert(worstSep<.01,'50 m separation kept to 1 cm: '+worstSep);assert(worstRot<1e-5);
});

test('causal: without a floating origin float32 positions at 400 km are off by decimetres',()=>{
  const s=scene();let ecefSep=0,padSep=0;
  for(let k=0;k<5600;k++){s.w.advance(1);if(k%5)continue;const a=s.w.ecef(s.upper),b=s.w.ecef(s.fairing),truth=dist(a,b);
    ecefSep=Math.max(ecefSep,Math.abs(dist(a.map(f),b.map(f))-truth));
    const pa=ecefToPadLocal(a),pb=ecefToPadLocal(b);padSep=Math.max(padSep,Math.abs(dist(pa.map(f),pb.map(f))-truth));}
  /* same scene, same metric as above: ECEF cast and the legacy pad-local frame both miss the 1 cm bound by >25x */
  assert(ecefSep>.25,'ECEF cast error '+ecefSep);assert(padSep>.25,'pad-local cast error '+padSep);
});

test('switching focus never mutates World state',()=>{
  const s=scene(),o=createRenderOrigin();for(let k=0;k<600;k++)s.w.advance(1/120);
  const before=snapshot(s.w);let view=null;
  for(const id of ['stack','upper','fairing-a','stack','upper']){const body=s.w.get(id);updateOrigin(o,{focusEcef:s.w.ecef(body)});view=buildFlightView({world:s.w,origin:o,bodies:entries(s),focus:id,tMinus:-5,phase:'ascent'},view);assert.equal(view.focus,id);}
  assert.equal(snapshot(s.w),before);
  /* the camera path does not perturb the simulation: a twin world without focus changes ends identical */
  const t=scene();for(let k=0;k<600;k++)t.w.advance(1/120);for(let k=0;k<1200;k++){s.w.advance(1/120);t.w.advance(1/120);if(k%60===0){updateOrigin(o,{focusEcef:s.w.ecef(k%120?s.upper:s.stack)});buildFlightView({world:s.w,origin:o,bodies:entries(s)},view);}}
  assert.equal(snapshot(s.w),snapshot(t.w));
});

test('the pad-to-focus handover is continuous: no pop in origin position or axes',()=>{
  const o=createRenderOrigin(),up=PAD_FRAME.up,east=PAD_FRAME.east;let last=null,lastQ=null,maxJump=0,maxTurn=0;const modes=new Set();
  for(let h=0;h<=PAD_RADIUS+HANDOVER+20e3;h+=50){const focus=[0,1,2].map(i=>PAD_FRAME.origin[i]+up[i]*h*.6+east[i]*h*.8);updateOrigin(o,{focusEcef:focus});modes.add(o.mode);
    if(last){maxJump=Math.max(maxJump,dist(o.ecef,last));const d=Math.abs(o.quaternion[0]*lastQ[0]+o.quaternion[1]*lastQ[1]+o.quaternion[2]*lastQ[2]+o.quaternion[3]*lastQ[3]);maxTurn=Math.max(maxTurn,2*Math.acos(Math.min(1,d)));}
    last=[...o.ecef];lastQ=[...o.quaternion];
    const p=toLocal(o,focus);if(o.mode==='focus')assert(Math.hypot(...p)<1e-3);if(o.mode==='pad')assert(dist(p,[h*.8,h*.6,0])<1e-2);}
  assert.deepEqual([...modes],['pad','handover','focus']);
  /* 50 m focus steps move the origin by at most ~1.5 steps (smoothstep slope 1.5 over the handover band) */
  assert(maxJump<50*(1+1.5*(PAD_RADIUS+HANDOVER)/HANDOVER)+1,'origin jump '+maxJump);assert(maxTurn<1e-4,'axis turn '+maxTurn);
  /* far from the pad the axes are the ENU frame at the focus and the static world sits at (pad - origin) */
  const lat=10*DEG,lon=-40*DEG,far=geodeticToEcef(lat,lon,300e3);updateOrigin(o,{focusEcef:far});const b=enuBasis(lat,lon),pad=staticWorldOffset(o),dbl=toLocalDouble(o,PAD_FRAME.origin);
  assert(dist(pad,dbl)<1);assert(dist(originUp(o),[0,1,0])<1e-6);assert(dist(toLocal(o,[far[0]+b.east[0],far[1]+b.east[1],far[2]+b.east[2]]),[1,0,0])<1e-6);
});

test('engine, leg, fin, frost and vent views follow part states and are reused between frames',()=>{
  const s=scene(),o=createRenderOrigin();s.w.advance(1/120);updateOrigin(o,{focusEcef:s.padEcef});
  const engineSpecs=[{id:'e1',kind:'M1D',position:[0,0,0]},{id:'mvac',kind:'MVac',position:[0,45,0]}];
  const engines=[{id:'e1',mode:'mainstage',throttle:.8,gimbal:[.01,-.02],nozzle:{thrust:845e3,exitPressure:7e4,throttle:.8}},{id:'mvac',mode:'off',throttle:0,gimbal:[0,0],nozzle:{thrust:0}}];
  const tankSpecs=[{id:'lox1',bottomY:10,topY:30,radius:1.83}],tanks=[{id:'lox1',fillHeight:12,wallTemperature:90,ventMassFlow:.4}];
  const entry={body:s.stack,role:'stack',engines,engineSpecs,legs:[{angle:.2},.5],fins:[{deploy:1,deflection:.1}],tanks,tankSpecs};
  const v1=buildFlightView({world:s.w,origin:o,bodies:[entry],events:[{type:'liftoff',time:0}]});const b=v1.bodies[0];
  assert.deepEqual(Object.keys(v1).sort(),['bodies','events','focus','phase','tMinus','time']);
  assert.deepEqual(Object.keys(b).sort(),['altitude','engines','fins','frost','id','legs','mach','position','qbar','quaternion','role','speed','velocity','vents']);
  const e=b.engines[0];assert.equal(e.id,'e1');assert.equal(e.kind,'M1D');assert.equal(e.mode,'mainstage');assert.equal(e.throttle,.8);assert.deepEqual(e.gimbal,[.01,-.02]);assert.equal(e.thrust,845e3);assert.equal(b.engines[1].kind,'MVac');assert.deepEqual(b.engines[1].position,[0,45,0]);
  assert.deepEqual(b.legs,[.2,.5]);assert.deepEqual(b.fins,[{deploy:1,deflection:.1}]);assert.deepEqual(b.frost,[{tankId:'lox1',bottomY:10,fillHeight:12,wallTemperature:90}]);assert.deepEqual(b.vents,[{position:[1.83,30,0],massFlow:.4}]);
  const engineView=b.engines[0],gimbal=engineView.gimbal;engines[0].throttle=.6;engines[0].gimbal=[0,.03];tanks[0].fillHeight=11;
  const v2=buildFlightView({world:s.w,origin:o,bodies:[entry]},v1);assert.equal(v2,v1);assert.equal(v2.bodies[0],b);assert.equal(b.engines[0],engineView);assert.equal(b.engines[0].gimbal,gimbal);assert.equal(engineView.throttle,.6);assert.deepEqual(gimbal,[0,.03]);assert.equal(b.frost[0].fillHeight,11);
  /* the body position is the body-frame origin: a 20 m centre of mass above it does not move the rendered origin */
  const v3=buildFlightView({world:s.w,origin:o,bodies:[{...entry,centerOfMass:[0,20,0]}]}),com=qrotate(s.stack.q,[0,20,0]),originEcef=eciToEcef([0,1,2].map(i=>s.stack.r[i]-com[i]),s.w.time);
  assert(dist(v3.bodies[0].position,toLocalDouble(o,originEcef))<1e-3);assert(Math.abs(dist(v3.bodies[0].position,PAD_LOCAL)-20)<1e-3);
  /* qbar and Mach come from Earth-relative airspeed, including wind */
  assert(b.qbar<1e-6&&b.mach<1e-6,'calm air on a clamped stack');const w2=buildFlightView({world:s.w,origin:o,bodies:[entry],wind:()=>[34,0,0]}).bodies[0];assert(w2.qbar>500&&w2.mach>.09&&w2.mach<.11);
});
