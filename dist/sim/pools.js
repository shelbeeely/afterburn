/* Memory-stable building blocks for long multi-burn missions and replay scrubbing.
   Everything here preallocates at construction and then runs without growing the heap:
   - createPool: generic object pool with a hard capacity and an explicit overflow policy.
   - createBodyPool: pool of rigid bodies shaped exactly like createBody() (rigid-body.js).
   - createEventRing: fixed-size event log (typed columns + bounded string table).
   - createSnapshotStore: fixed-size Float64Array world snapshots every `interval` seconds for seeking.
   - vec3: allocation-free `...To(out, ...)` vector/quaternion/matrix helpers with vec.js conventions.
   Pure modules: no globals, no Math.random. */
import {createBody} from './rigid-body.js';

/* ---------- allocation-free vector helpers ----------
   Same conventions as vec.js (vectors [x,y,z], quaternions [x,y,z,w], row-major mat3 of 9). Every helper
   writes into `out` and returns it; `out` may alias any input (inputs are read into locals first).
   qrotateTo/qmulTo/mat3To/mat3inverseTo use the same operation order as vec.js, so they are bit-identical. */
export const vec3={
  setTo(out,x,y,z){out[0]=x;out[1]=y;out[2]=z;return out;},
  copyTo(out,a){out[0]=a[0];out[1]=a[1];out[2]=a[2];return out;},
  zeroTo(out){out[0]=0;out[1]=0;out[2]=0;return out;},
  addTo(out,a,b){out[0]=a[0]+b[0];out[1]=a[1]+b[1];out[2]=a[2]+b[2];return out;},
  subTo(out,a,b){out[0]=a[0]-b[0];out[1]=a[1]-b[1];out[2]=a[2]-b[2];return out;},
  scaleTo(out,a,k){out[0]=a[0]*k;out[1]=a[1]*k;out[2]=a[2]*k;return out;},
  /* out = k*x + y (vec.js axpy). */
  axpyTo(out,k,x,y){out[0]=k*x[0]+y[0];out[1]=k*x[1]+y[1];out[2]=k*x[2]+y[2];return out;},
  crossTo(out,a,b){const x=a[1]*b[2]-a[2]*b[1],y=a[2]*b[0]-a[0]*b[2],z=a[0]*b[1]-a[1]*b[0];out[0]=x;out[1]=y;out[2]=z;return out;},
  dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];},
  length(a){return Math.hypot(a[0],a[1],a[2]);},
  normalizeTo(out,a){const l=Math.hypot(a[0],a[1],a[2]);if(l>0){const k=1/l;out[0]=a[0]*k;out[1]=a[1]*k;out[2]=a[2]*k;}else{out[0]=0;out[1]=0;out[2]=0;}return out;},
  qcopyTo(out,q){out[0]=q[0];out[1]=q[1];out[2]=q[2];out[3]=q[3];return out;},
  qconjTo(out,q){out[0]=-q[0];out[1]=-q[1];out[2]=-q[2];out[3]=q[3];return out;},
  qmulTo(out,a,b){const x=a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],y=a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],z=a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],w=a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2];out[0]=x;out[1]=y;out[2]=z;out[3]=w;return out;},
  qnormalizeTo(out,q){const l=Math.hypot(q[0],q[1],q[2],q[3]);if(!(l>0)){out[0]=0;out[1]=0;out[2]=0;out[3]=1;return out;}out[0]=q[0]/l;out[1]=q[1]/l;out[2]=q[2]/l;out[3]=q[3]/l;return out;},
  /* Rotate v by q (body -> parent when q is body->parent), as vec.js qrotate. */
  qrotateTo(out,q,v){const ux=q[0],uy=q[1],uz=q[2],w=q[3],vx=v[0],vy=v[1],vz=v[2];
    const tx=(uy*vz-uz*vy)*2,ty=(uz*vx-ux*vz)*2,tz=(ux*vy-uy*vx)*2;
    out[0]=vx+(tx*w+(uy*tz-uz*ty));out[1]=vy+(ty*w+(uz*tx-ux*tz));out[2]=vz+(tz*w+(ux*ty-uy*tx));return out;},
  mat3To(out,m,v){const x=v[0],y=v[1],z=v[2];out[0]=m[0]*x+m[1]*y+m[2]*z;out[1]=m[3]*x+m[4]*y+m[5]*z;out[2]=m[6]*x+m[7]*y+m[8]*z;return out;},
  mat3copyTo(out,m){for(let i=0;i<9;i++)out[i]=m[i];return out;},
  /* Same arithmetic as vec.js mat3inverse; `out` must not alias `m`. */
  mat3inverseTo(out,m){const a=m[0],b=m[1],c=m[2],d=m[3],e=m[4],f=m[5],g=m[6],h=m[7],i=m[8],A=e*i-f*h,B=-(d*i-f*g),C=d*h-e*g,det=a*A+b*B+c*C;
    if(Math.abs(det)<1e-300)throw new Error('singular inertia');const k=1/det;
    out[0]=A*k;out[1]=-(b*i-c*h)*k;out[2]=(b*f-c*e)*k;out[3]=B*k;out[4]=(a*i-c*g)*k;out[5]=-(a*f-c*d)*k;out[6]=C*k;out[7]=-(a*h-b*g)*k;out[8]=(a*e-b*d)*k;return out;},
};

/* ---------- generic pool ----------
   createPool(factory, reset, capacity, {overflow, onEvict})
   - factory(index) builds one item; all `capacity` items are built up front, so the pool never allocates later.
   - acquire(init) takes a free item, calls reset(item, init) (reset-on-reuse: every acquire reinitialises), and
     returns it. Acquisition order is tracked so `oldest()` is O(1).
   - Overflow policy when every item is live:
       'refuse' (default): acquire returns null and `refused` counts it; the caller decides what to drop.
       'reuse-oldest': the longest-held live item is evicted (onEvict(item) runs first so the owner can unlink
       it, e.g. remove it from a World), then reset and returned as the newest item; `evicted` counts it.
   - release(item) returns it to the free list; releasing an item that is not live throws (double release). */
export function createPool(factory,reset,capacity,{overflow='refuse',onEvict=null}={}){
  if(!(capacity>0)||!Number.isInteger(capacity))throw new Error('pool capacity must be a positive integer');
  if(overflow!=='refuse'&&overflow!=='reuse-oldest')throw new Error('unknown overflow policy '+overflow);
  const items=new Array(capacity),index=new Map(),free=new Int32Array(capacity),prev=new Int32Array(capacity).fill(-1),next=new Int32Array(capacity).fill(-1),live=new Uint8Array(capacity);
  for(let i=0;i<capacity;i++){const it=factory(i);if(it===null||typeof it!=='object')throw new Error('pool factory must return an object');items[i]=it;index.set(it,i);free[i]=capacity-1-i;}
  let freeCount=capacity,head=-1,tail=-1;
  const unlink=i=>{const p=prev[i],n=next[i];if(p>=0)next[p]=n;else head=n;if(n>=0)prev[n]=p;else tail=p;prev[i]=-1;next[i]=-1;};
  const linkTail=i=>{prev[i]=tail;next[i]=-1;if(tail>=0)next[tail]=i;else head=i;tail=i;};
  const pool={capacity,overflow,refused:0,evicted:0,
    get size(){return capacity-freeCount;},
    get available(){return freeCount;},
    acquire(init){let i;
      if(freeCount>0){i=free[--freeCount];live[i]=1;}
      else if(overflow==='reuse-oldest'){i=head;unlink(i);pool.evicted++;if(onEvict)onEvict(items[i]);}
      else{pool.refused++;return null;}
      linkTail(i);const it=items[i];reset(it,init);return it;},
    release(it){const i=index.get(it);if(i===undefined)throw new Error('item does not belong to this pool');if(!live[i])throw new Error('item released twice');live[i]=0;unlink(i);free[freeCount++]=i;},
    isLive(it){const i=index.get(it);return i!==undefined&&live[i]===1;},
    oldest(){return head>=0?items[head]:null;},
    /* Live items oldest -> newest, allocation-free. fn may not acquire/release during the walk. */
    forEachLive(fn){for(let i=head;i>=0;i=next[i])fn(items[i]);},
    releaseAll(){while(head>=0)pool.release(items[head]);},
  };
  return pool;
}

/* ---------- rigid-body pool ----------
   Bodies are built with createBody(), so they have exactly its fields. Reset re-initialises every field —
   id, r, v, q, w, mass, inertia, inverseInertia (recomputed with vec.js arithmetic), loads, useGravity, fixed,
   force, moment — in place, and deletes any other own property a previous user attached, so a reused body
   carries nothing stale. `init` takes createBody()'s options ({id, r, v, q, w, mass, inertia, loads,
   gravity, fixed}); an extra `data` value is stored as body.data (null otherwise). */
const BODY_KEYS=new Set(['id','r','v','q','w','mass','inertia','inverseInertia','loads','useGravity','fixed','force','moment','data']);
const ZERO3=Object.freeze([0,0,0]),IDQ=Object.freeze([0,0,0,1]),EYE=Object.freeze([1,0,0,0,1,0,0,0,1]);
/* stepBody replaces r/v/q/w with fresh arrays; make sure each field is a writable array of the right length. */
const ensure=(body,key,n)=>{const a=body[key];if(!Array.isArray(a)||a.length!==n)body[key]=new Array(n).fill(0);return body[key];};
export function resetBody(body,init={}){
  for(const k of Object.keys(body))if(!BODY_KEYS.has(k))delete body[k];
  body.id=init.id??body.id;
  vec3.copyTo(ensure(body,'r',3),init.r??ZERO3);vec3.copyTo(ensure(body,'v',3),init.v??ZERO3);
  vec3.qcopyTo(ensure(body,'q',4),init.q??IDQ);vec3.copyTo(ensure(body,'w',3),init.w??ZERO3);
  body.mass=init.mass??1;
  vec3.mat3copyTo(ensure(body,'inertia',9),init.inertia??EYE);vec3.mat3inverseTo(ensure(body,'inverseInertia',9),body.inertia);
  body.loads=init.loads??null;body.useGravity=init.gravity??true;body.fixed=init.fixed??null;
  vec3.zeroTo(ensure(body,'force',3));vec3.zeroTo(ensure(body,'moment',3));body.data=init.data??null;
  return body;
}
export function createBodyPool(capacity,{overflow='refuse',onEvict=null,idPrefix='pooled-'}={}){
  return createPool(i=>{const b=createBody({id:idPrefix+i,r:[0,0,0]});b.data=null;return b;},resetBody,capacity,{overflow,onEvict});
}

/* ---------- event ring ----------
   Fixed-size log of {time, type, subject, value}. type and subject are strings interned in a bounded string
   table (maxStrings entries; code 0 is '' and code 1 is '(overflow)', used once the table is full so the ring
   never grows). When full, the oldest entry is overwritten (`dropped` counts them). Iteration is
   oldest -> newest. */
export function createEventRing(capacity,{maxStrings=256}={}){
  if(!(capacity>0)||!Number.isInteger(capacity))throw new Error('ring capacity must be a positive integer');
  const time=new Float64Array(capacity),value=new Float64Array(capacity),type=new Int32Array(capacity),subject=new Int32Array(capacity);
  const strings=new Array(maxStrings).fill(''),codes=new Map([['',0],['(overflow)',1]]);strings[1]='(overflow)';
  let nStrings=2,start=0,count=0;
  const ring={capacity,total:0,dropped:0,
    get size(){return count;},
    intern(s){if(s===undefined||s===null)return 0;let c=codes.get(s);if(c!==undefined)return c;if(nStrings>=maxStrings)return 1;c=nStrings++;strings[c]=s;codes.set(s,c);return c;},
    string(code){return strings[code]??'';},
    push(typeName,t,subjectName=null,v=0){let slot;if(count<capacity){slot=(start+count)%capacity;count++;}else{slot=start;start=(start+1)%capacity;ring.dropped++;}
      time[slot]=t;type[slot]=ring.intern(typeName);subject[slot]=ring.intern(subjectName);value[slot]=v;ring.total++;return slot;},
    /* i-th entry counted from the oldest, written into `out` (allocation-free). */
    get(i,out={}){if(i<0||i>=count)return null;const s=(start+i)%capacity;out.time=time[s];out.type=strings[type[s]];out.subject=strings[subject[s]];out.value=value[s];return out;},
    forEach(fn){for(let i=0;i<count;i++){const s=(start+i)%capacity;fn(time[s],strings[type[s]],strings[subject[s]],value[s],i);}},
    clear(){start=0;count=0;},
    *[Symbol.iterator](){for(let i=0;i<count;i++)yield ring.get(i);},
  };
  return ring;
}

/* ---------- world snapshots ----------
   createSnapshotStore({stateSize, interval=10, capacity, maxIds})
   Each snapshot is one Float64Array(stateSize) slot, preallocated; the ring keeps the newest `capacity`.
   Layout: [time, bodyCount, per body: idCode, r(3), v(3), q(4), w(3), mass, inertia(9)] (BODY_STRIDE=24
   doubles), then the caller's extra state starting right after the bodies. Body ids are interned in a bounded
   table (maxIds; saving an id beyond it throws, so pooled debris should reuse a bounded id set).
   - due(time) / maybeSave(world, packExtra): save when time reaches the next multiple of `interval`.
   - save(world, packExtra): packExtra(buf, offset, world) writes extra doubles and returns the new offset.
   - seek(t): slot of the newest snapshot with time <= t (nearest before), or -1.
   - restore(world, slot, {bodyFor, onRemove, unpackExtra}): every current world body goes to onRemove(body)
     (e.g. release pooled debris), then for each saved body bodyFor(id) supplies an object, its state is
     written in place (inverseInertia recomputed, force/moment zeroed) and world.bodies is rebuilt in saved
     order; world.time is restored and unpackExtra(buf, offset, world) restores controller state. */
export const BODY_STRIDE=24;
export function createSnapshotStore({stateSize,interval=10,capacity,maxIds=1024}){
  if(!(stateSize>=2)||!(capacity>0))throw new Error('snapshot store needs stateSize and capacity');
  const slots=Array.from({length:capacity},()=>new Float64Array(stateSize)),times=new Float64Array(capacity).fill(NaN);
  const ids=[],codes=new Map();let start=0,count=0,nextTime=0;
  const code=id=>{let c=codes.get(id);if(c!==undefined)return c;if(ids.length>=maxIds)throw new Error('snapshot id table full');c=ids.length;ids.push(id);codes.set(id,c);return c;};
  const store={stateSize,interval,capacity,
    get size(){return count;},
    due(t){return t>=nextTime-1e-9;},
    save(world,packExtra=null){const bodies=world.bodies;if(2+bodies.length*BODY_STRIDE>stateSize)throw new Error('snapshot stateSize too small for '+bodies.length+' bodies');
      for(const b of bodies)code(b.id);
      /* The slot is committed only after the write succeeds; a throwing packExtra leaves it marked empty. */
      const full=count>=capacity,slot=full?start:(start+count)%capacity,buf=slots[slot];times[slot]=NaN;
      buf[0]=world.time;buf[1]=bodies.length;let o=2;
      for(const b of bodies){buf[o++]=code(b.id);for(let k=0;k<3;k++)buf[o++]=b.r[k];for(let k=0;k<3;k++)buf[o++]=b.v[k];for(let k=0;k<4;k++)buf[o++]=b.q[k];for(let k=0;k<3;k++)buf[o++]=b.w[k];buf[o++]=b.mass;for(let k=0;k<9;k++)buf[o++]=b.inertia[k];}
      if(packExtra){o=packExtra(buf,o,world);if(!(o<=stateSize))throw new Error('snapshot extra state overflows stateSize');}
      if(full)start=(start+1)%capacity;else count++;times[slot]=world.time;nextTime=(Math.floor(world.time/interval+1e-9)+1)*interval;return slot;},
    maybeSave(world,packExtra=null){return store.due(world.time)?store.save(world,packExtra):-1;},
    seek(t){let best=-1,bt=-Infinity;for(let i=0;i<count;i++){const s=(start+i)%capacity;if(times[s]<=t&&times[s]>bt){bt=times[s];best=s;}}return best;},
    time(slot){return times[slot];},
    buffer(slot){return slots[slot];},
    restore(world,slot,{bodyFor,onRemove=null,unpackExtra=null}){if(slot<0||slot>=capacity||Number.isNaN(times[slot]))throw new Error('no snapshot in slot '+slot);
      const buf=slots[slot];if(onRemove)for(const b of world.bodies)onRemove(b);world.bodies.length=0;
      const n=buf[1];let o=2;
      for(let j=0;j<n;j++){const id=ids[buf[o++]],b=bodyFor(id,world);if(!b)throw new Error('bodyFor returned nothing for '+id);b.id=id;
        const r=ensure(b,'r',3),v=ensure(b,'v',3),q=ensure(b,'q',4),w=ensure(b,'w',3),I=ensure(b,'inertia',9);
        for(let k=0;k<3;k++)r[k]=buf[o++];for(let k=0;k<3;k++)v[k]=buf[o++];for(let k=0;k<4;k++)q[k]=buf[o++];for(let k=0;k<3;k++)w[k]=buf[o++];b.mass=buf[o++];for(let k=0;k<9;k++)I[k]=buf[o++];
        vec3.mat3inverseTo(ensure(b,'inverseInertia',9),I);vec3.zeroTo(ensure(b,'force',3));vec3.zeroTo(ensure(b,'moment',3));world.bodies.push(b);}
      world.time=buf[0];if(unpackExtra)unpackExtra(buf,o,world);nextTime=(Math.floor(world.time/interval+1e-9)+1)*interval;return world;},
    /* Drop snapshots newer than t (after a seek, the re-simulated future replaces them). */
    truncateAfter(t){while(count>0){const s=(start+count-1)%capacity;if(times[s]>t){times[s]=NaN;count--;}else break;}nextTime=count>0?(Math.floor(times[(start+count-1)%capacity]/interval+1e-9)+1)*interval:0;},
  };
  return store;
}
