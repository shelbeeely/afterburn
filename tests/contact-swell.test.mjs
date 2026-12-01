import test from 'node:test';import assert from 'node:assert/strict';
import {createBody,stepBody} from '../dist/sim/rigid-body.js';
import {qrotate,qfromAxisAngle,qmul,diag,add} from '../dist/sim/vec.js';
import {createContacts,contactStep,contactLoads,groundContact,flatGround,LEG_DEFAULTS} from '../dist/sim/contact.js';
import {SWELL,swellHeight,swellNormal,swellVelocity,deckMotion,deckSurface} from '../dist/sim/swell.js';

/* Closed loop: a rigid-body.js body integrated in a local z-up frame with its Earth gravity switched off
   and a constant local g added as a force (the contact module works in the surface's local frame; the
   coordinator converts to ECI). The booster is an illustrative 30 t empty first stage on four legs. */
const G=9.80665,MASS=30000,COM=[0,14,0],DT=1/120;
const LEGS=[0,1,2,3].map(i=>{const a=Math.PI/4+i*Math.PI/2;return {id:`leg-${i}`,hinge:[1.8*Math.cos(a),2,1.8*Math.sin(a)],footStowed:[1.8*Math.cos(a),20,1.8*Math.sin(a)],footDeployed:[9*Math.cos(a),-4.5,9*Math.sin(a)],deployTime:4,stroke:0.6,strength:LEG_DEFAULTS.strength};});
const ring=(y,r,n=8)=>Array.from({length:n},(_,i)=>[r*Math.cos(i*Math.PI*2/n),y,r*Math.sin(i*Math.PI*2/n)]);
const HULL=[...ring(-2.4,1.8),...ring(10,1.83),...ring(25,1.83),...ring(40,1.83)];
const UP=qfromAxisAngle([1,0,0],Math.PI/2);/* body +y -> local +z */
const axis=b=>qrotate(b.q,[0,1,0]);
const tiltOf=b=>Math.acos(Math.min(1,axis(b)[2]));

function drop({speed,surface=flatGround(),legs=LEGS,seconds=8,tilt=2*Math.PI/180,lateral=0.4,groundZ=0,onStep}={}){
  const q=qmul(qfromAxisAngle([1,0,0],tilt),qmul(UP,qfromAxisAngle([0,1,0],0.3)));/* spin 0.3 rad about the body axis, then tilt */
  /* start with the lowest foot 5 cm above the surface, falling at `speed` */
  const feet=legs.map(l=>qrotate(q,[l.footDeployed[0]-COM[0],l.footDeployed[1]-COM[1],l.footDeployed[2]-COM[2]])[2]);
  const r=[0,0,groundZ-Math.min(...feet)+0.05];
  const Ilat=MASS*(3*1.83**2+41**2)/12,Iax=MASS*1.83**2/2+4*600*81;
  const body=createBody({id:'booster',r,v:[lateral,0,-speed],q,mass:MASS,inertia:diag(Ilat,Iax,Ilat),gravity:false});
  body.centerOfMass=COM;
  const contacts=createContacts(legs);let t=0,maxTilt=0,broken=[];
  const steps=Math.round(seconds/DT);
  for(let i=0;i<steps;i++){
    const s=surface.at?surface.at(t):surface;
    const c=contactStep(body,contacts,s,DT);broken.push(...c.broken);
    body.loads=(b,state,tt)=>{const l=c.loads(b,state,tt),h=groundContact(b,HULL,s,{},state,tt);return {force:add(add(l.force,h.force),[0,0,-MASS*G]),moment:add(l.moment,h.moment)};};
    stepBody(body,t,DT);t+=DT;maxTilt=Math.max(maxTilt,tiltOf(body));onStep?.(body,contacts,t,s);
  }
  return {body,contacts,broken,maxTilt,tilt:tiltOf(body),crush:Math.max(...contacts.map(c=>c.crush)),absorbed:contacts.reduce((a,c)=>a+c.absorbed,0)};
}
const deg=x=>x*180/Math.PI;

test('swell: Gerstner height, normal and velocity are consistent and deterministic',()=>{
  for(const w of SWELL){assert.ok(Math.abs(Math.hypot(...w.direction)-1)<1e-9);assert.ok(Math.abs(w.speed-Math.sqrt(G*w.wavelength/2/Math.PI))<1e-3,'deep-water phase speed');}
  assert.ok(SWELL.reduce((s,w)=>s+w.steepness*w.amplitude*2*Math.PI/w.wavelength,0)<1,'no Gerstner loops');
  const e=1e-3;for(const [t,x,y] of [[0,0,0],[12.3,40,-17],[55,-300,210]]){
    const n=swellNormal(t,x,y),dx=(swellHeight(t,x+e,y)-swellHeight(t,x-e,y))/(2*e),dy=(swellHeight(t,x,y+e)-swellHeight(t,x,y-e))/(2*e);
    assert.ok(Math.abs(n[0]/n[2]+dx)<0.05&&Math.abs(n[1]/n[2]+dy)<0.05,'normal follows the height slope');
    assert.ok(Math.abs(Math.hypot(...n)-1)<1e-12);
    const dh=(swellHeight(t+e,x,y)-swellHeight(t-e,x,y))/(2*e);assert.ok(Math.abs(dh-swellVelocity(t,x,y))<1e-5);
  }
  assert.equal(swellHeight(7,3,4),swellHeight(7,3,4));
});

test('deck motion is a ballast-filtered response much smaller than the raw swell, with consistent rates',()=>{
  let raw=0,heave=0,pitch=0,roll=0;const e=1e-3;
  for(let t=0;t<600;t+=0.5){raw=Math.max(raw,Math.abs(swellHeight(t,0,0)));const m=deckMotion(t);heave=Math.max(heave,Math.abs(m.heave));pitch=Math.max(pitch,Math.abs(m.pitch));roll=Math.max(roll,Math.abs(m.roll));
    if(t%37===0){const a=deckMotion(t-e),b=deckMotion(t+e);assert.ok(Math.abs((b.heave-a.heave)/(2*e)-m.heaveRate)<1e-5);assert.ok(Math.abs((b.pitch-a.pitch)/(2*e)-m.pitchRate)<1e-6);assert.ok(Math.abs((b.roll-a.roll)/(2*e)-m.rollRate)<1e-6);}}
  assert.ok(raw>1,'the swell itself is over a metre');assert.ok(heave<0.4*raw,`deck heave ${heave} vs raw ${raw}`);assert.ok(heave>0.02,'deck still moves');
  assert.ok(deg(pitch)<2&&deg(roll)<2&&deg(pitch)+deg(roll)>0.02,`pitch ${deg(pitch)} roll ${deg(roll)} deg`);
  /* less ballast -> more motion */
  let light=0;for(let t=0;t<600;t+=0.5)light=Math.max(light,Math.abs(deckMotion(t,{ballast:0}).heave));assert.ok(light>heave);
  /* deck surface: plane through the heaved centre, velocity = heave rate at the centre */
  const s=deckSurface(31.4),m=s.motion;assert.ok(Math.abs(s.height(0,0)-m.heave)<1e-12);assert.ok(Math.abs(s.velocity(0,0)[2]-m.heaveRate)<1e-12);
  assert.equal(s.height(100,0),-Infinity,'off the deck');
  const nz=s.normal(0,0);assert.ok(Math.abs(s.height(10,0)-s.height(0,0)+10*nz[0]/nz[2])<1e-9);
  /* velocity of an off-centre deck point matches the finite difference of the deck plane */
  const h0=deckSurface(31.4-e).height(20,10),h1=deckSurface(31.4+e).height(20,10);assert.ok(Math.abs((h1-h0)/(2*e)-s.velocity(20,10)[2])<2e-3);
});

test('2 m/s on flat ground: settles upright on four legs without crushing',()=>{
  const r=drop({speed:2});
  assert.deepEqual(r.broken,[]);assert.ok(r.crush<0.01,`crush ${r.crush}`);
  assert.ok(deg(r.tilt)<1,`tilt ${deg(r.tilt)}`);assert.ok(Math.hypot(...r.body.v)<0.05,`still moving ${r.body.v}`);
  for(const c of r.contacts)assert.ok(c.inContact&&c.normalForce>0.1*MASS*G/4,`${c.id} carries load`);
  const total=r.contacts.reduce((s,c)=>s+c.normalForce,0);assert.ok(Math.abs(total-MASS*G)<0.02*MASS*G,'legs carry the weight');
  /* stick friction: no creep after settling */
  const x0=[...r.body.r];const r2=drop({speed:2,seconds:16});assert.ok(Math.abs(r2.body.r[0]-x0[0])<0.01);
});

test('6 m/s: legs crush, absorb the energy and do not rebound',()=>{
  let up=0;const r=drop({speed:6,onStep:b=>{up=Math.max(up,b.v[2]);}});
  assert.deepEqual(r.broken,[]);assert.ok(r.crush>0.05&&r.crush<0.9,`crush ${r.crush}`);
  const ke=0.5*MASS*(36+0.16);assert.ok(r.absorbed>0.5*ke,`absorbed ${r.absorbed} of ${ke}`);
  assert.ok(up<0.5,`rebound ${up} m/s`);assert.ok(deg(r.tilt)<3,`tilt ${deg(r.tilt)}`);assert.ok(Math.hypot(...r.body.v)<0.05);
});

test('12 m/s: a leg bottoms out and breaks, and the booster tips over',()=>{
  const r=drop({speed:12,seconds:14});
  assert.ok(r.broken.length>=1,'a leg broke');assert.ok(deg(r.tilt)>60,`tilt ${deg(r.tilt)}`);
  const leg=r.contacts.find(c=>c.id===r.broken[0]);assert.ok(Math.abs(leg.crush-leg.stroke)<1e-9,'the broken leg used its full stroke');
});

test('causal: the same gentle landing tips over with one leg missing (strength 0)',()=>{
  const legs=LEGS.map((l,i)=>i===0?{...l,strength:0}:l);
  /* tilt toward the missing leg's side so the result does not depend on a knife-edge balance */
  const r=drop({speed:2,legs,seconds:14,tilt:0});
  assert.ok(deg(r.tilt)>60,`tilt ${deg(r.tilt)}`);
  const ok=drop({speed:2,seconds:14,tilt:0});assert.ok(deg(ok.tilt)<1);
});

test('droneship: a landed booster stays on the moving deck for 60 s of swell',()=>{
  const deck=deckSurface(0);let slip=0,minLoaded=4,maxRel=0,start=null;
  const r=drop({speed:1.5,surface:deck,seconds:64,lateral:0.2,onStep:(b,cs,t,s)=>{
    if(t<4)return;const m=s.motion,n=s.normal(),a=qrotate(b.q,[0,1,0]);maxRel=Math.max(maxRel,Math.acos(Math.min(1,a[0]*n[0]+a[1]*n[1]+a[2]*n[2])));
    /* foot 0 relative to the deck point it landed on, in deck coordinates */
    const f=add(b.r,qrotate(b.q,[LEGS[0].footDeployed[0]-COM[0],LEGS[0].footDeployed[1]-COM[1],LEGS[0].footDeployed[2]-COM[2]])),rel=qrotate([-m.quaternion[0],-m.quaternion[1],-m.quaternion[2],m.quaternion[3]],[f[0]-m.center[0],f[1]-m.center[1],f[2]-m.center[2]]);
    if(!start)start=rel;slip=Math.max(slip,Math.hypot(rel[0]-start[0],rel[1]-start[1]));minLoaded=Math.min(minLoaded,cs.filter(c=>c.inContact).length);}});
  assert.deepEqual(r.broken,[]);assert.equal(minLoaded,4,'all four feet stay on the deck');
  assert.ok(slip<0.05,`foot slid ${slip} m on the deck`);assert.ok(deg(maxRel)<1,`tilt relative to deck ${deg(maxRel)}`);
  /* the deck did move under it */
  let hv=0;for(let t=4;t<64;t+=0.25)hv=Math.max(hv,Math.abs(deckMotion(t).heave));assert.ok(hv>0.05);
});
test('causal: without foot friction the same booster slides across the moving deck',()=>{
  let x0=null,slide=0;drop({speed:1.5,surface:deckSurface(0),seconds:40,lateral:0.2,legs:LEGS.map(l=>({...l,contact:{friction:0}})),onStep:(b,cs,t)=>{if(t<4)return;x0??=[...b.r];slide=Math.max(slide,Math.hypot(b.r[0]-x0[0],b.r[1]-x0[1]));}});
  assert.ok(slide>0.5,`slid only ${slide} m`);
});

test('contact forces are frame-consistent: pure loads match the committed step and push up only',()=>{
  const body=createBody({id:'b',r:[0,0,18.5-0.01],v:[0,0,-1],q:UP,mass:MASS,inertia:diag(1e6,1e5,1e6),gravity:false});body.centerOfMass=COM;
  const cs=createContacts(LEGS),pure=contactLoads(body,cs,flatGround()),step=contactStep(body,cs,flatGround(),DT);
  for(let i=0;i<3;i++){assert.ok(Math.abs(pure.force[i]-step.force[i])<1e-6);assert.ok(Math.abs(pure.moment[i]-step.moment[i])<1e-6);}
  assert.ok(step.force[2]>0&&Math.abs(step.force[0])<1e-6&&Math.abs(step.force[1])<1e-6,'symmetric legs give a pure vertical force');
  assert.ok(Math.hypot(...step.moment)<1e-3,'and no moment');
  const g=groundContact(body,[[0,-2.4,0]],flatGround(),{});assert.equal(g.touching,0);
});
