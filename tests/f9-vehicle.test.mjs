import test from 'node:test';
import assert from 'node:assert/strict';
import {createFalcon9,M1D_PROFILE,MVAC_PROFILE,M1D_PERFORMANCE,MVAC_PERFORMANCE} from '../dist/sim/vehicle-f9.js';
import {createEngineStates,commandEngines,stepEngines,nozzleAt,enginePerformance} from '../dist/sim/propulsion.js';
import {massProperties,filledTanks,fillHeight,primitiveInertia,combine} from '../dist/sim/mass.js';
import {createBody,stepBody,setMassProperties} from '../dist/sim/rigid-body.js';
import {engineState,ENGINE,VACUUM_ENGINE} from '../dist/engine.js';
import {length,sub,cross,add} from '../dist/sim/vec.js';

const v=createFalcon9();
const close=(a,b,tol,msg)=>assert(Math.abs(a-b)<=tol,`${msg??''} ${a} vs ${b}`);
const dryOf=groups=>v.parts.filter(p=>groups.includes(p.group)).reduce((s,p)=>s+p.dryMass,0);
const tankOf=id=>v.tanks.find(t=>t.id===id);

/* Leading principal minors > 0 <=> symmetric positive-definite. */
function assertSPD(I,msg){
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)close(I[i*3+j],I[j*3+i],1e-9*Math.abs(I[4]+I[0]),`${msg} symmetry`);
  const m1=I[0],m2=I[0]*I[4]-I[1]*I[3],m3=I[0]*(I[4]*I[8]-I[5]*I[7])-I[1]*(I[3]*I[8]-I[5]*I[6])+I[2]*(I[3]*I[7]-I[4]*I[6]);
  assert(m1>0&&m2>0&&m3>0,`${msg} not positive-definite`);
  /* Triangle inequality on principal moments (diagonal here). */
  assert(I[0]+I[4]>=I[8]&&I[4]+I[8]>=I[0]&&I[0]+I[8]>=I[4],`${msg} violates the triangle inequality`);
}

test('falcon 9 part tree has the contracted parts, specs and joints',()=>{
  assert.equal(v.id,'falcon9');
  assert.equal(v.geometry.height,70);assert.equal(v.geometry.diameter,3.66);assert.equal(v.geometry.stageOffset,45.5);
  const groups=new Set(v.parts.map(p=>p.group));
  for(const g of ['booster','interstage','upper','payload','fairing-a','fairing-b'])assert(groups.has(g),g);
  for(const id of ['octaweb','interstage','mvac-engine','payload-adapter','payload','fairing-a','fairing-b','booster-lox-tank','booster-rp1-tank','upper-lox-tank','upper-rp1-tank'])assert(v.parts.some(p=>p.id===id),id);
  assert.equal(v.parts.filter(p=>/^m1d-.*-engine$/.test(p.id)).length,9);
  assert.equal(new Set(v.parts.map(p=>p.id)).size,v.parts.length,'unique part ids');
  assert.deepEqual(v.tanks.map(t=>`${t.group}:${t.propellant}`).sort(),['booster:LOX','booster:RP-1','upper:LOX','upper:RP-1']);
  for(const t of v.tanks){assert(t.nominalPressure<t.ventPressure&&t.ventPressure<t.burstPressure);assert(fillHeight(t,t.capacity)<=t.topY-t.bottomY);}
  /* Public-approximation magnitudes (illustrative): booster dry ~25 t, prop ~400 t; upper dry ~4 t, prop ~110 t. */
  close(dryOf(['booster','interstage']),25000,2500,'booster dry');close(dryOf(['upper']),4000,600,'upper dry');
  close(tankOf('booster-lox').capacity+tankOf('booster-rp1').capacity,400000,1,'booster prop');
  close(tankOf('upper-lox').capacity+tankOf('upper-rp1').capacity,110000,1,'upper prop');
  const m1d=v.engines.filter(e=>e.kind==='M1D'),outer=m1d.filter(e=>e.ring==='outer');
  assert.equal(m1d.length,9);assert.equal(outer.length,8);assert.deepEqual(m1d.find(e=>e.ring==='center').position,[0,0,0]);
  for(const e of outer){close(Math.hypot(e.position[0],e.position[2]),1.2,.1,'ring radius');assert.equal(e.position[1],0);}
  for(const e of m1d){assert.equal(e.profile.count,1);assert.deepEqual(e.tanks,{fuel:'booster-rp1',oxidizer:'booster-lox'});assert(e.throttleMin>=.35&&e.throttleMin<=.6&&e.throttleMax===1);}
  const mvac=v.engines.find(e=>e.kind==='MVac');assert.equal(mvac.group,'upper');assert(mvac.position[1]>v.geometry.stageOffset);assert.equal(mvac.profile.count,1);
  const kinds=k=>v.joints.filter(j=>j.kind===k);
  assert.equal(kinds('holddown').length,4);assert(kinds('holddown').every(j=>j.b==='pad'));
  assert.equal(kinds('interstage').length,1);assert(kinds('interstage')[0].pusher.impulse>0);
  assert.equal(kinds('fairing').length,2);assert.equal(kinds('payload-adapter').length,1);assert.equal(kinds('leg').length,4);assert.equal(kinds('gridfin').length,4);
  for(const j of v.joints)for(const k of ['axial','shear','bending'])assert(j.strength[k]>0,`${j.id} ${k}`);
  assert.equal(v.fins.length,4);assert.equal(v.legs.length,4);
  for(const l of v.legs){close(length(sub(l.footStowed,l.hinge)),length(sub(l.footDeployed,l.hinge)),1e-9,'rigid leg');assert(l.footDeployed[1]<-2.8,'deployed feet below the nozzles');}
  assert(v.thrusters.some(t=>t.group==='booster')&&v.thrusters.some(t=>t.group==='upper'));
  for(const t of v.thrusters)close(length(t.direction),1,1e-12,'thruster direction');
  assert(v.gasBudget.booster>0&&v.gasBudget.upper>0);
});

/* Exhaust visuals keep the nozzle model: each engine's `nozzle` is engineState() on its count-1 profile, exactly as
   before the simulation performance table existed, and the nine profiles still add up to the lumped visual cluster. */
test('per-engine nozzle output is unchanged engineState: the performance table only moves sim thrust and flow',()=>{
  for(const [p,t] of [[101325,10],[101325,1.3],[30000,30],[500,60]]){
    const lumped=engineState(p,t,Infinity,true,ENGINE),m1d=v.engines.filter(e=>e.kind==='M1D');
    const sum=m1d.reduce((s,e)=>s+engineState(p,t,Infinity,true,e.profile).thrust,0),flow=m1d.reduce((s,e)=>s+engineState(p,t,Infinity,true,e.profile).massFlow,0);
    assert(Math.abs(sum/lumped.thrust-1)<.01,`nozzle thrust at ${p} Pa`);assert(Math.abs(flow/lumped.massFlow-1)<.01,'nozzle mass flow');
  }
  assert(Math.abs(engineState(0,10,Infinity,true,MVAC_PROFILE).thrust/engineState(0,10,Infinity,true,VACUUM_ENGINE).thrust-1)<1e-9);
  assert.equal(M1D_PROFILE.count,1);
  /* Same engines stepped with and without the performance table: identical nozzle fields, different sim thrust. */
  const specs=v.engines,bare=specs.map(({performance,...e})=>e);
  for(const pa of [101325,30000,0]){
    const a=createEngineStates(specs),b=createEngineStates(bare);
    for(const st of [a,b])commandEngines(st,{start:specs.map(e=>e.id),throttle:.8});
    for(let i=0;i<120*8;i++){stepEngines(a,specs,{dt:1/120,ambientPressure:pa});stepEngines(b,bare,{dt:1/120,ambientPressure:pa});}
    for(let i=0;i<a.length;i++){
      assert.equal(a[i].mode,'mainstage');assert.deepEqual(a[i].nozzle,b[i].nozzle,`${a[i].id} nozzle at ${pa} Pa`);
      assert.deepEqual(a[i].nozzle,nozzleAt(specs[i].profile,a[i].throttle,pa),'nozzle is engineState at the chamber fraction');
      assert.equal(b[i].thrust,b[i].nozzle.thrust);assert.notEqual(a[i].thrust,a[i].nozzle.thrust,'sim thrust comes from the table');
    }
  }
  /* Symmetric cluster at zero gimbal: no net moment about the axis CoM. */
  const full=massProperties(v.parts,filledTanks(v),v),T=1e6;let moment=[0,0,0];
  for(const e of v.engines.filter(e=>e.kind==='M1D'))moment=add(moment,cross(sub(e.position,full.centerOfMass),[0,T,0]));
  assert(length(moment)<1e-3);
});

test('sim thrust and Isp follow the illustrative performance table at sea level and in vacuum',()=>{
  const m1d=v.engines.find(e=>e.kind==='M1D'),mvac=v.engines.find(e=>e.kind==='MVac');
  assert.equal(m1d.performance,M1D_PERFORMANCE);assert.equal(mvac.performance,MVAC_PERFORMANCE);
  assert(v.engines.filter(e=>e.kind==='M1D').every(e=>e.performance===M1D_PERFORMANCE));
  const sl=enginePerformance(m1d,1,101325),vac=enginePerformance(m1d,1,0);
  close(sl.thrust,M1D_PERFORMANCE.seaLevelThrust,1e-6,'M1D SL thrust');close(vac.thrust,M1D_PERFORMANCE.vacuumThrust,1e-6,'M1D vac thrust');
  close(vac.specificImpulse,M1D_PERFORMANCE.vacuumIsp,1e-9,'M1D vac Isp');close(sl.specificImpulse,M1D_PERFORMANCE.seaLevelIsp,.5,'M1D SL Isp');
  close(sl.massFlow,vac.massFlow,1e-9,'fixed mass flow');
  const mv=enginePerformance(mvac,1,0);close(mv.thrust,981e3,1e-6,'MVac vac thrust');close(mv.specificImpulse,348,1e-9,'MVac vac Isp');
  /* Public approximations, rounded (illustrative): M1D ~845 kN SL / 914-981 kN vac, 282/311 s; MVac ~981 kN, 348 s. */
  assert(M1D_PERFORMANCE.vacuumThrust>=914e3&&M1D_PERFORMANCE.vacuumThrust<=981e3);
  /* Linear in ambient pressure and in throttle; the stepped engine reports the same numbers. */
  close(enginePerformance(m1d,1,50662.5).thrust,(sl.thrust+vac.thrust)/2,1e-6,'half pressure');
  close(enginePerformance(m1d,.6,0).massFlow,.6*vac.massFlow,1e-9,'throttled flow');
  const st=createEngineStates([m1d]);commandEngines(st,{start:[m1d.id],throttle:1});
  for(let i=0;i<120*8;i++)stepEngines(st,[m1d],{dt:1/120,ambientPressure:101325});
  const k=st[0].throttle,e=enginePerformance(m1d,k,101325);
  close(st[0].thrust,e.thrust,1e-6,'stepped thrust');close(st[0].massFlow,e.massFlow,1e-9,'stepped flow');close(k,1,1e-3);
});

test('primitive inertias agree with brute-force discretisation',()=>{
  /* A propellant column as 4000 thin disks. */
  const t=tankOf('booster-lox'),m=150000,h=fillHeight(t,m),n=4000,slices=[];
  for(let i=0;i<n;i++)slices.push({mass:m/n,position:[0,t.bottomY+(i+.5)*h/n,0],inertia:{kind:'cylinder',radius:t.radius,length:0}});
  const brute=combine(slices),fast=massProperties([{id:'x',group:'booster',dryMass:0,position:[0,0,0],inertia:{kind:'point'}}],[{id:t.id,mass:m}],[t]);
  close(fast.mass,m,1e-6);close(fast.centerOfMass[1],brute.centerOfMass[1],1e-9);
  for(let i=0;i<9;i++)close(fast.inertia[i],brute.inertia[i],1e-6*brute.inertia[0]);
  /* A half shell as 3600 axial lines around the arc. */
  const r=2.6,L=12.7,M=950,k=3600,lines=[];
  for(let i=0;i<k;i++){const a=Math.PI*(i+.5)/k;lines.push({mass:M/k,position:[r*Math.cos(a),0,r*Math.sin(a)],inertia:{kind:'box',size:[0,L,0]}});}
  const b=combine(lines),half=primitiveInertia(M,{kind:'shell',radius:r,length:L,half:'+z'});
  close(b.centerOfMass[2],2*r/Math.PI,1e-6);for(let i=0;i<9;i++)close(half[i],b.inertia[i],1e-5*b.inertia[0]);
});

/* Drain both stages' tanks at the engines' mixture ratio, booster first, checking every step. */
test('draining the tanks moves mass and CoM exactly as the removed propellant dictates',()=>{
  const states=filledTanks(v),byId=Object.fromEntries(states.map(s=>[s.id,s])),dry=dryOf(v.parts.map(p=>p.group));
  const flow=engineState(101325,10,Infinity,true,M1D_PROFILE).massFlow*9,dt=1;
  let prev=massProperties(v.parts,states,v),steps=0,cmMoves=0;
  const full=prev;
  close(full.mass,dry+states.reduce((s,x)=>s+x.mass,0),1e-6,'liftoff mass');
  assert(full.mass>540000&&full.mass<570000,'liftoff mass ~550 t');
  for(const [fuel,ox,rate] of [['booster-rp1','booster-lox',flow],['upper-rp1','upper-lox',flow/10]]){
    const mr=v.engines.find(e=>e.tanks.fuel===fuel).mixtureRatio;
    while(byId[fuel].mass>0&&byId[ox].mass>0){
      /* Removed slabs: from each liquid surface down by the mass drawn this step. */
      const removed=[];
      for(const [id,share] of [[fuel,1/(1+mr)],[ox,mr/(1+mr)]]){
        const t=tankOf(id),s=byId[id],h0=fillHeight(t,s.mass),dm=Math.min(s.mass,rate*share*dt);s.mass-=dm;const h1=fillHeight(t,s.mass);
        removed.push({dm,y:t.bottomY+(h0+h1)/2});
      }
      const mp=massProperties(v.parts,states,v),dm=removed.reduce((s,x)=>s+x.dm,0),yr=removed.reduce((s,x)=>s+x.dm*x.y,0)/dm;
      close(mp.mass,dry+states.reduce((s,x)=>s+x.mass,0),1e-6,'mass = parts + propellant');
      /* Exact CoM bookkeeping: removing dm at height yr from mass M at ycm. */
      const expected=(prev.mass*prev.centerOfMass[1]-dm*yr)/(prev.mass-dm);
      close(mp.centerOfMass[1],expected,1e-9,'CoM shift');
      if(Math.abs(mp.centerOfMass[1]-prev.centerOfMass[1])>1e-6){cmMoves++;assert.equal(Math.sign(mp.centerOfMass[1]-prev.centerOfMass[1]),-Math.sign(yr-prev.centerOfMass[1]),'CoM moves away from removed mass');}
      close(mp.centerOfMass[0],0,1e-9);close(mp.centerOfMass[2],0,1e-9);
      assertSPD(mp.inertia,`step ${steps}`);
      prev=mp;steps++;
    }
  }
  assert(steps>100&&cmMoves>steps*.9);
  const empty=massProperties(v.parts,[],v);close(prev.mass,empty.mass,1,'drained to dry');
  /* Booster burnout pulls the CoM well up the stack, and lateral inertia falls by an order of magnitude. */
  assert(empty.centerOfMass[1]>full.centerOfMass[1]+2);assert(empty.inertia[8]<full.inertia[8]);
  /* Split bodies only count their own groups' tanks. */
  const upperParts=v.parts.filter(p=>['upper','payload','fairing-a','fairing-b'].includes(p.group));
  close(massProperties(upperParts,filledTanks(v),v).mass,dryOf(['upper','payload','fairing-a','fairing-b'])+110000,1e-6,'upper body');
});

test('mass properties drive a rigid body: pure pitch torque gives alpha = torque / I',()=>{
  const torque=2e6;
  const spin=(fraction)=>{
    const mp=massProperties(v.parts,filledTanks(v,fraction),v);
    const b=createBody({id:'f9',r:[7e6,0,0],mass:mp.mass,inertia:mp.inertia,gravity:false,loads:()=>({force:[0,0,0],moment:[0,0,torque]})});
    const dt=1/120,n=240;for(let i=0;i<n;i++)stepBody(b,i*dt,dt);
    close(b.w[2],torque/mp.inertia[8]*n*dt,1e-9*Math.abs(b.w[2]),'pitch rate');close(b.w[0],0,1e-12);close(b.w[1],0,1e-12);
    return b.w[2];
  };
  const wFull=spin(1),wHalf=spin(.5),wDry=spin(0);
  assert(wHalf>wFull&&wDry>wHalf,'lighter vehicle pitches faster under the same torque');

  /* Closed loop: nine engines' mass flow drains the booster tanks while a constant pitch torque acts;
     the body's mass properties are refreshed from the part tree every step. */
  const states=filledTanks(v),byId=Object.fromEntries(states.map(s=>[s.id,s])),mr=v.engines[0].mixtureRatio;
  let mp=massProperties(v.parts,states,v);
  const b=createBody({id:'f9',r:[7e6,0,0],mass:mp.mass,inertia:mp.inertia,gravity:false,loads:()=>({force:[0,0,0],moment:[0,0,torque]})});
  const dt=1/120;let t=0,expected=0;const I0=mp.inertia[8];
  for(let i=0;i<120*30;i++){
    expected+=torque/mp.inertia[8]*dt;stepBody(b,t,dt);t+=dt;
    const flow=v.engines.filter(e=>e.group==='booster').reduce((s,e)=>s+engineState(101325,t,Infinity,true,e.profile).massFlow,0);
    byId['booster-rp1'].mass-=flow*dt/(1+mr);byId['booster-lox'].mass-=flow*dt*mr/(1+mr);
    mp=massProperties(v.parts,states,v);setMassProperties(b,mp.mass,mp.inertia);
  }
  close(b.w[2],expected,1e-9*expected,'integrated pitch rate follows the changing inertia');
  assert(b.w[2]>torque/I0*t*1.01,'draining propellant lowers inertia and raises the pitch rate');
});
