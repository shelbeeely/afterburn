/* Unit #27 pools: memory-stable pools, event ring, snapshot store and vector scratch helpers.
   Closed loop: a 600 s World keeps spawning and despawning debris through the body pool, logs events into the
   ring and snapshots every 10 s. A child process run with --expose-gc samples the heap after GC; the pooled
   loop stays flat, the naive loop (fresh bodies, unbounded event arrays) grows. */
import test from 'node:test';
import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import {World} from '../dist/sim/world.js';
import {createBody} from '../dist/sim/rigid-body.js';
import * as V from '../dist/sim/vec.js';
import {vec3,createPool,createBodyPool,createEventRing,createSnapshotStore,BODY_STRIDE} from '../dist/sim/pools.js';

const R=6378137+400e3,DT=0.1,DURATION=600,CAP=64,MAX_BODIES=CAP+1;
/* mulberry32 with packable state (no Math.random). */
const makeRng=seed=>{const r={s:seed>>>0,next(){let t=(r.s=(r.s+0x6D2B79F5)>>>0);t=Math.imul(t^(t>>>15),t|1);t^=t+Math.imul(t^(t>>>7),t|61);return ((t^(t>>>14))>>>0)/4294967296;}};return r;};
const drag=(body,state)=>({force:V.scale(state.v,-0.02*body.mass/(1+body.mass)),moment:V.scale(state.w,-0.001)});

/* Build the mission loop. mode 'pooled' uses the pools; 'naive' allocates fresh bodies and keeps every event. */
function createMission(mode,seed=7){
  const world=new World(),rng=makeRng(seed),st={counter:0,steps:0,maxPool:0,maxBodies:0,maxRing:0};
  const vehicle=world.add(createBody({id:'vehicle',r:[R,0,0],v:[0,7670,0],w:[0.01,0.02,-0.005],mass:2000,inertia:V.diag(800,300,800)}));
  world.events.length=0;
  const pool=mode==='pooled'?createBodyPool(CAP,{overflow:'reuse-oldest',onEvict:b=>world.remove(b.id)}):null;
  const ring=mode==='pooled'?createEventRing(4096):null;
  const extraSize=3+MAX_BODIES,snaps=createSnapshotStore({stateSize:2+MAX_BODIES*BODY_STRIDE+extraSize,interval:10,capacity:64,maxIds:300});
  const init={id:'',r:[0,0,0],v:[0,0,0],q:[0,0,0,1],w:[0,0,0],mass:1,inertia:[1,0,0,0,1,0,0,0,1],loads:drag,data:0};
  const ids=Array.from({length:256},(_,i)=>'debris-'+i);
  const spawn=t=>{
    const id=ids[st.counter++%256],m=5+rng.next()*50,ix=m*(0.5+rng.next()),iy=m*(0.5+rng.next());
    init.id=id;vec3.setTo(init.r,(rng.next()-.5)*40,(rng.next()-.5)*40,(rng.next()-.5)*40);vec3.addTo(init.r,init.r,vehicle.r);
    vec3.setTo(init.v,(rng.next()-.5)*6,(rng.next()-.5)*6,(rng.next()-.5)*6);vec3.addTo(init.v,init.v,vehicle.v);
    vec3.setTo(init.w,rng.next()-.5,rng.next()-.5,rng.next()-.5);init.mass=m;init.inertia[0]=ix;init.inertia[4]=iy;init.inertia[8]=ix;init.data=t+1+rng.next()*4;
    const b=pool?pool.acquire(init):Object.assign(createBody(init),{data:init.data});world.add(b);
  };
  world.controllers.push((w,dt)=>{
    const t=w.time;
    for(let i=w.bodies.length-1;i>=0;i--){const b=w.bodies[i];if(b!==vehicle&&b.data<=t){w.remove(b.id);if(pool)pool.release(b);}}
    spawn(t);spawn(t);
  });
  const pack=(buf,o,w)=>{buf[o++]=rng.s;buf[o++]=st.counter;buf[o++]=st.steps;for(const b of w.bodies)buf[o++]=b===vehicle?0:b.data;return o;};
  const unpack=(buf,o,w)=>{rng.s=buf[o++];st.counter=buf[o++];st.steps=buf[o++];for(const b of w.bodies)if(b!==vehicle)b.data=buf[o++];else o++;};
  world.observers.push(w=>{
    if(ring){for(const e of w.events)ring.push(e.type,e.time,e.body,0);w.events.length=0;}
    /* naive: world.events is never drained, so it is the unbounded event array. */
    st.steps++;if(pool)snaps.maybeSave(w,pack);
    if(pool)st.maxPool=Math.max(st.maxPool,pool.size);st.maxBodies=Math.max(st.maxBodies,w.bodies.length);if(ring)st.maxRing=Math.max(st.maxRing,ring.size);
  });
  snaps.save(world,pack);
  const step=()=>world.advance(DT);
  const restore=(slot,{extra=true}={})=>snaps.restore(world,slot,{
    onRemove:b=>{if(b!==vehicle&&pool.isLive(b))pool.release(b);},
    bodyFor:id=>id==='vehicle'?vehicle:pool.acquire({id}),
    unpackExtra:extra?unpack:null});
  return {world,vehicle,pool,ring,snaps,st,step,restore};
}
const stateOf=world=>{const out=[];for(const b of world.bodies)out.push(b.id,...b.r,...b.v,...b.q,...b.w,b.mass,...b.inertia);return out;};

/* Child mode: run one mission and report heap samples after GC every 60 s of sim time. */
if(process.env.POOLS_CHILD){
  const m=createMission(process.env.POOLS_CHILD),samples=[],n=Math.round(DURATION/DT);
  for(let i=1;i<=n;i++){m.step();if(i%600===0){globalThis.gc();globalThis.gc();samples.push(process.memoryUsage().heapUsed);}}
  process.stdout.write(JSON.stringify({samples,st:m.st,pool:m.pool&&{size:m.pool.size,evicted:m.pool.evicted},ring:m.ring&&{size:m.ring.size,dropped:m.ring.dropped},events:m.world.events.length}));
}else{
  const runChild=mode=>{const r=spawnSync(process.execPath,['--expose-gc',fileURLToPath(import.meta.url)],{env:{...process.env,POOLS_CHILD:mode},encoding:'utf8',maxBuffer:1<<20});
    assert.equal(r.status,0,r.stderr);return JSON.parse(r.stdout);};
  const MB=1024*1024;

  test('600 s pooled mission keeps the heap flat and pools within capacity; naive allocation grows',()=>{
    const pooled=runChild('pooled'),naive=runChild('naive');
    const p=pooled.samples,q=naive.samples,spread=Math.max(...p.slice(1))-Math.min(...p.slice(1));
    console.log('pooled heap MB',p.map(x=>(x/MB).toFixed(2)).join(' '),'| naive heap MB',q.map(x=>(x/MB).toFixed(2)).join(' '));
    assert.equal(p.length,10);
    assert.ok(pooled.st.maxPool<=CAP&&pooled.st.maxBodies<=MAX_BODIES,'pool and world stay within capacity');
    assert.ok(pooled.st.maxRing<=4096&&pooled.ring.dropped>0,'ring wraps instead of growing');
    assert.ok(pooled.pool.evicted>0,'overflow policy exercised');
    assert.equal(pooled.events,0);
    assert.ok(spread<0.5*MB,'pooled heap spread after warm-up '+(spread/MB).toFixed(2)+' MB');
    assert.ok(p[p.length-1]-p[1]<0.25*MB,'no growth trend in the pooled loop');
    /* Causal: naive allocation keeps every event object and grows steadily. */
    assert.ok(q[q.length-1]-q[1]>1*MB,'naive heap grew '+((q[q.length-1]-q[1])/MB).toFixed(2)+' MB');
    assert.ok(q.every((x,i)=>i===0||x>q[i-1]),'naive heap grows monotonically');
  });

  test('snapshot restore then re-advance reproduces the trajectory bit for bit',()=>{
    const m=createMission('pooled'),n=Math.round(DURATION/DT),trace=new Float64Array(n+1);
    for(let i=1;i<=n;i++){m.step();trace[i]=m.vehicle.r[0]+m.world.bodies.length;}
    const final=stateOf(m.world),finalTime=m.world.time;
    assert.equal(m.snaps.size,61);
    const slot=m.snaps.seek(305.5);
    assert.ok(Math.abs(m.snaps.time(slot)-300)<1e-6,'nearest snapshot before 305.5 s is the 300 s one');
    assert.equal(m.snaps.seek(-1),-1);
    m.restore(slot);m.snaps.truncateAfter(m.world.time);
    assert.ok(m.pool.size===m.world.bodies.length-1,'pool holds exactly the restored debris');
    for(let i=m.st.steps+1;i<=n;i++){m.step();assert.ok(Object.is(trace[i],m.vehicle.r[0]+m.world.bodies.length),'step '+i);}
    assert.equal(m.world.time,finalTime);
    const again=stateOf(m.world);assert.equal(again.length,final.length);
    for(let i=0;i<final.length;i++)assert.ok(Object.is(again[i],final[i]),'state element '+i);
    /* Causal: restoring bodies without the controller's extra state (rng, counters, lifetimes) diverges. */
    m.restore(m.snaps.seek(300),{extra:false});for(let i=3001;i<=n;i++)m.step();
    assert.notDeepEqual(stateOf(m.world),final);
  });

  test('a failed snapshot save never leaves a half-written snapshot visible',()=>{
    const w=new World();w.add(createBody({id:'x',r:[R,0,0]}));const snaps=createSnapshotStore({stateSize:2+BODY_STRIDE+1,capacity:2});
    snaps.save(w);w.time=10;snaps.save(w);w.time=20;
    assert.throws(()=>snaps.save(w,(buf,o)=>{throw new Error('pack failed');}),/pack failed/);
    assert.equal(snaps.seek(25),snaps.seek(10));assert.equal(snaps.time(snaps.seek(25)),10);
    w.add(createBody({id:'y',r:[R,0,0]}));assert.throws(()=>snaps.save(w),/too small/);assert.equal(snaps.time(snaps.seek(25)),10);
    w.remove('y');snaps.save(w);assert.equal(snaps.time(snaps.seek(25)),20);assert.equal(snaps.size,2);
    assert.deepEqual(vec3.qnormalizeTo([0,0,0,0],[0,0,0,0]),[0,0,0,1]);
  });

  test('reused bodies carry no stale fields',()=>{
    const pool=createBodyPool(1);
    const a=pool.acquire({id:'a',r:[1,2,3],v:[4,5,6],q:[0,0,1,0],w:[1,1,1],mass:9,inertia:V.diag(2,3,4),loads:drag,gravity:false,fixed:()=>{},data:{x:1}});
    a.extra=42;a.force=[9,9,9];a.r=[7,7,7];
    pool.release(a);const b=pool.acquire({id:'b',r:[1,0,0]});
    assert.equal(b,a);assert.equal(b.extra,undefined);assert.equal(b.data,null);assert.equal(b.loads,null);assert.equal(b.fixed,null);assert.equal(b.useGravity,true);
    assert.deepEqual(b.r,[1,0,0]);assert.deepEqual(b.v,[0,0,0]);assert.deepEqual(b.q,[0,0,0,1]);assert.deepEqual(b.w,[0,0,0]);assert.equal(b.mass,1);
    assert.deepEqual(b.inertia,V.diag(1,1,1));assert.deepEqual(b.inverseInertia,V.mat3inverse(V.diag(1,1,1)));assert.deepEqual(b.force,[0,0,0]);
    const ref=createBody({id:'b',r:[1,0,0]});assert.deepEqual(Object.keys(b).filter(k=>k!=='data').sort(),Object.keys(ref).sort());
    const c=pool.acquire({id:'c',r:[0,0,0],inertia:V.diag(2,3,4)});assert.equal(c,null,'refuse policy returns null at capacity');assert.equal(pool.refused,1);
    pool.release(b);b.mass=3;pool.acquire({id:'c',r:[0,0,0],inertia:[2,.1,0,.1,3,0,0,0,4]});assert.deepEqual(b.inverseInertia,V.mat3inverse([2,.1,0,.1,3,0,0,0,4]));
  });

  test('generic pool: capacity, eviction order and release checks',()=>{
    let made=0;const evicted=[];
    const pool=createPool(()=>({n:++made,v:0}),(it,init)=>{it.v=init;},3,{overflow:'reuse-oldest',onEvict:it=>evicted.push(it.v)});
    assert.equal(made,3);const a=pool.acquire(1),b=pool.acquire(2);pool.acquire(3);
    assert.equal(pool.oldest(),a);const d=pool.acquire(4);assert.equal(d,a);assert.deepEqual(evicted,[1]);assert.equal(pool.oldest(),b);
    const order=[];pool.forEachLive(it=>order.push(it.v));assert.deepEqual(order,[2,3,4]);
    pool.release(b);assert.throws(()=>pool.release(b),/twice/);assert.throws(()=>pool.release({}),/belong/);
    assert.equal(pool.size,2);pool.releaseAll();assert.equal(pool.size,0);assert.equal(made,3);
    assert.throws(()=>createPool(()=>({}),()=>{},2,{overflow:'grow'}),/overflow/);
  });

  test('event ring wraps oldest-first and bounds its string table',()=>{
    const ring=createEventRing(3,{maxStrings:4});
    for(let i=0;i<5;i++)ring.push(i<3?'a':'b'+i,i,'s',i*10);
    assert.equal(ring.size,3);assert.equal(ring.dropped,2);assert.equal(ring.total,5);
    const seen=[];ring.forEach((t,type,subject,v)=>seen.push([t,type,subject,v]));
    assert.deepEqual(seen,[[2,'a','s',20],[3,'(overflow)','s',30],[4,'(overflow)','s',40]],'a full string table maps new names to (overflow)');
    assert.deepEqual([...ring].map(e=>e.time),[2,3,4]);
    ring.clear();assert.equal(ring.size,0);assert.equal(ring.get(0),null);
  });

  test('vec3 scratch helpers match vec.js bit for bit and tolerate aliasing',()=>{
    const rng=makeRng(3),r=()=>rng.next()*4-2;
    for(let n=0;n<200;n++){
      const a=[r(),r(),r()],b=[r(),r(),r()],q=V.qnormalize([r(),r(),r(),r()]),p=V.qnormalize([r(),r(),r(),r()]),m=[r(),r(),r(),r(),r(),r(),r(),r(),r()],k=r(),o=[0,0,0],o4=[0,0,0,0],o9=new Array(9);
      assert.deepEqual(vec3.addTo(o,a,b),V.add(a,b));assert.deepEqual(vec3.subTo(o,a,b),V.sub(a,b));assert.deepEqual(vec3.scaleTo(o,a,k),V.scale(a,k));
      assert.deepEqual(vec3.axpyTo(o,k,a,b),V.axpy(k,a,b));assert.deepEqual(vec3.crossTo(o,a,b),V.cross(a,b));assert.deepEqual(vec3.normalizeTo(o,a),V.normalize(a));
      assert.deepEqual(vec3.qrotateTo(o,q,a),V.qrotate(q,a));assert.deepEqual(vec3.qmulTo(o4,q,p),V.qmul(q,p));assert.deepEqual(vec3.qnormalizeTo(o4,[...q]),V.qnormalize(q));
      assert.deepEqual(vec3.mat3To(o,m,a),V.mat3(m,a));assert.deepEqual(vec3.mat3inverseTo(o9,m),V.mat3inverse(m));assert.deepEqual(vec3.qconjTo(o4,q),V.qconj(q));
      const x=[...a];assert.deepEqual(vec3.crossTo(x,x,b),V.cross(a,b));const y=[...a];assert.deepEqual(vec3.qrotateTo(y,q,y),V.qrotate(q,a));const z=[...q];assert.deepEqual(vec3.qmulTo(z,z,p),V.qmul(q,p));
    }
  });
}
