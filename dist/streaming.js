/* World sector streaming scheduler. Pure logic: it decides which world sectors (pad/GSE detail, coastal terrain
   tiles, downrange ocean tiles, landing zones, horizon stand-ins) should be resident and calls the supplied
   load/unload hooks. Interest is the union of the camera vicinity, every tracked vehicle (booster and upper stage
   at once, never only the camera), each vehicle's predicted ground track (lookahead distance scales with speed)
   and any camera-cut pin from jumpTo(). Positions are ECEF metres (doubles); sectors may be given in ECEF or as
   geodetic latitude/longitude (radians) via dist/sim/geo.js.

   Sector: {id, kind:'pad'|'coastal'|'ocean'|'landing'|'horizon', center:[x,y,z] | latitude+longitude(+height),
            radius (footprint, m), levels:[{bytes, range}] (index 0 = most detailed, smallest range)}
            or a single {bytes, range}. A level is wanted when the distance from an interest point to the
            footprint is within its range. 'horizon' sectors (or always:true) stay resident at their coarsest level.
   load(sector, level, levelIndex) -> Promise<handle>; unload(handle, sector, levelIndex).
   Byte costs and ranges are whatever the caller supplies; the defaults below are illustrative tuning values. */
import {geodeticToEcef,WGS84} from './sim/geo.js';

const GM=3.986004418e14;
export const STREAMING_DEFAULTS=Object.freeze({
 leadTime:40,          /* s of predicted flight to prefetch along; lookahead distance = speed * leadTime */
 sampleSpacing:2000,   /* m between prefetch samples along a predicted path */
 maxSamples:64,        /* per tracked vehicle */
 prefetchSlack:2000,   /* m added to level ranges for prefetch samples (camera offset, prediction error) */
 prefetchSlackFraction:.1,
 distanceScale:1000,   /* m per priority second: distance cost against time-to-arrival */
 evictDistanceScale:1000,
 downgradeAfter:20,    /* s a finer-than-needed level is kept before a coarser replacement is requested */
 idleUnload:90,        /* s an unneeded, unpinned sector stays resident before it is unloaded anyway */
 retryDelay:2,         /* s after a failed load */
 jumpRadius:0,         /* extra pinned vicinity radius around a jumpTo target */
 prefetch:true,
});
const PRIO_ALWAYS=-1e12,PRIO_PIN=-1e9,PRIO_DOWNGRADE=1e9;

function normalizeSector(s){
 if(!s||s.id==null)throw new Error('sector needs an id');
 const center=s.center?[+s.center[0],+s.center[1],+s.center[2]]:geodeticToEcef(s.latitude,s.longitude,s.height||0);
 if(!center.every(Number.isFinite))throw new Error(`sector ${s.id} has no finite position`);
 const raw=s.levels&&s.levels.length?s.levels:[{bytes:s.bytes,range:s.range}];
 const levels=raw.map(l=>({bytes:Math.max(0,+l.bytes||0),range:l.range==null?Infinity:+l.range}));
 for(let i=1;i<levels.length;i++)if(!(levels[i].range>=levels[i-1].range))throw new Error(`sector ${s.id} levels must widen in range`);
 return {id:s.id,kind:s.kind||'tile',center,radius:Math.max(0,+s.radius||0),levels,always:s.kind==='horizon'||!!s.always,source:s};
}

export function createStreamer({sectors,load,unload,budget={},...options}){
 if(typeof load!=='function'||typeof unload!=='function')throw new Error('createStreamer needs load and unload');
 const o={...STREAMING_DEFAULTS,...options};
 const budgetBytes=budget.bytes??Infinity,concurrent=Math.max(1,budget.concurrent??4);
 const entries=sectors.map(s=>{const sector=normalizeSector(s);const last=sector.levels.length-1;
  const finite=sector.levels.filter(l=>Number.isFinite(l.range)).map(l=>l.range);
  return {sector,maxRange:finite.length===sector.levels.length?Math.max(...finite):Infinity,coarsest:last,
   level:-1,handle:undefined,loading:-1,target:-1,need:-1,currentNeed:-1,prio:Infinity,qprio:Infinity,nearest:Infinity,
   lastNeeded:-Infinity,finerSince:-1,retryAt:-Infinity,missing:false,pinned:false,token:0,evictScore:0};});
 const byId=new Map(entries.map(e=>[e.sector.id,e]));
 if(byId.size!==entries.length)throw new Error('sector ids must be unique');
 const alwaysBytes=entries.reduce((s,e)=>s+(e.sector.always?e.sector.levels[e.coarsest].bytes:0),0);
 if(alwaysBytes>budgetBytes)throw new Error('horizon stand-ins alone exceed the streaming budget');

 /* Interest points live in growable typed pools: capacity grows to the working-set size, then stays put. */
 let cap=0,px,py,pz,peta,pcur,ppin;const grow=n=>{if(n<=cap)return;let c=Math.max(16,cap);while(c<n)c*=2;
  const nx=new Float64Array(c),ny=new Float64Array(c),nz=new Float64Array(c),ne=new Float64Array(c),nc=new Uint8Array(c),np=new Uint8Array(c);
  if(cap){nx.set(px);ny.set(py);nz.set(pz);ne.set(peta);nc.set(pcur);np.set(ppin);}px=nx;py=ny;pz=nz;peta=ne;pcur=nc;ppin=np;cap=c;};
 grow(16);
 let count=0;const push=(x,y,z,eta,current,pin)=>{grow(count+1);px[count]=x;py[count]=y;pz[count]=z;peta[count]=eta;pcur[count]=current?1:0;ppin[count]=pin?1:0;count++;};

 const queue=[],candidates=[],byQueue=(a,b)=>a.qprio-b.qprio,byEvict=(a,b)=>b.evictScore-a.evictScore;
 const pin={active:false,x:0,y:0,z:0,radius:0,id:0};
 const focus=new Float64Array(3);let hasFocus=false,focusSlot=-1;
 let now=0,resident=0,reserved=0,inflight=0,disposed=false;
 const stats={residentBytes:0,reservedBytes:0,budgetBytes,pending:0,queued:0,residentCount:0,requests:0,loads:0,unloads:0,evictions:0,downgrades:0,failures:0,misses:0,detailMisses:0,missing:0,peakResidentBytes:0,peakPending:0};

 function doUnload(e){if(e.level<0)return;const bytes=e.sector.levels[e.level].bytes,h=e.handle,lvl=e.level;e.level=-1;e.handle=undefined;e.finerSince=-1;resident-=bytes;stats.unloads++;
  try{unload(h,e.sector.source,lvl);}catch{stats.failures++;}}

 /* Required level for a point at distance d: finest level whose (possibly slackened) range covers d. */
 function levelFor(e,d,slack){const L=e.sector.levels;for(let i=0;i<L.length;i++){const r=L[i].range;if(d<=(slack?r*(1+o.prefetchSlackFraction)+o.prefetchSlack:r))return i;}return -1;}

 function gather(input){
  count=0;focusSlot=-1;
  if(input.focus){focus[0]=input.focus[0];focus[1]=input.focus[1];focus[2]=input.focus[2];hasFocus=true;}
  if(hasFocus){focusSlot=0;push(focus[0],focus[1],focus[2],0,true,false);}
  for(const v of input.tracked||[]){const r=v.position;if(!r)continue;push(r[0],r[1],r[2],0,true,false);
   if(o.prefetch)predict(v);}
  if(pin.active)push(pin.x,pin.y,pin.z,0,false,true);
 }
 /* Samples along the predicted path: the vehicle's own predictedPath ([{t, position}], t in s ahead) or a
    ballistic extrapolation under point-mass gravity, cut at the ellipsoid surface. */
 function predict(v){
  const r=v.position,vel=v.velocity||[0,0,0],speed=Math.hypot(vel[0],vel[1],vel[2]);
  const path=v.predictedPath;
  let horizon=o.leadTime;
  if(path&&path.length){horizon=Math.min(horizon,path[path.length-1].t);}
  const dist=speed*horizon;if(!(horizon>0)||!(dist>0))return;
  const n=Math.min(o.maxSamples,Math.max(1,Math.ceil(dist/o.sampleSpacing)));
  if(path&&path.length){let j=0;for(let k=1;k<=n;k++){const t=horizon*k/n;while(j<path.length-1&&path[j+1].t<t)j++;
    const a=path[j],b=path[Math.min(j+1,path.length-1)];let x,y,z;
    if(t<=a.t||b===a){x=a.position[0];y=a.position[1];z=a.position[2];}
    else{const f=(t-a.t)/(b.t-a.t);x=a.position[0]+(b.position[0]-a.position[0])*f;y=a.position[1]+(b.position[1]-a.position[1])*f;z=a.position[2]+(b.position[2]-a.position[2])*f;}
    if(j===0&&t<a.t){const f=t/a.t;x=r[0]+(a.position[0]-r[0])*f;y=r[1]+(a.position[1]-r[1])*f;z=r[2]+(a.position[2]-r[2])*f;}
    push(x,y,z,t,false,false);}return;}
  const rr=Math.hypot(r[0],r[1],r[2]);if(!(rr>0))return;const g=-GM/(rr*rr*rr);
  for(let k=1;k<=n;k++){const t=horizon*k/n,h=.5*g*t*t;let x=r[0]+vel[0]*t+r[0]*h,y=r[1]+vel[1]*t+r[1]*h,z=r[2]+vel[2]*t+r[2]*h;
   const m=Math.hypot(x,y,z),s=z/m,surface=WGS84.a*(1-WGS84.f*s*s);
   if(m<surface){const f=surface/m;push(x*f,y*f,z*f,t,false,false);break;}
   push(x,y,z,t,false,false);}
 }

 function evaluate(){
  for(const e of entries){e.need=-1;e.currentNeed=-1;e.prio=Infinity;e.nearest=Infinity;e.pinned=false;}
  for(let k=0;k<count;k++){const x=px[k],y=py[k],z=pz[k],eta=peta[k],cur=pcur[k]===1,isPin=ppin[k]===1;
   const slack=!cur&&!isPin,reach=isPin?pin.radius:0;
   for(const e of entries){const c=e.sector.center;let d=Math.hypot(x-c[0],y-c[1],z-c[2])-e.sector.radius-reach;if(d<0)d=0;
    if((cur||isPin)&&d<e.nearest)e.nearest=d;
    if(d>e.maxRange*(1+o.prefetchSlackFraction)+o.prefetchSlack)continue;
    const i=levelFor(e,d,slack);if(i<0)continue;
    if(e.need<0||i<e.need)e.need=i;
    if(cur&&(e.currentNeed<0||i<e.currentNeed))e.currentNeed=i;
    const p=(isPin?PRIO_PIN:eta)+d/o.distanceScale;if(p<e.prio)e.prio=p;
    if(isPin)e.pinned=true;}}
  let missing=0;
  for(const e of entries){
   if(e.sector.always){if(e.need<0)e.need=e.coarsest;if(e.level<0)e.prio=PRIO_ALWAYS;}
   if(e.need>=0)e.lastNeeded=now;
   if(e.level>=0&&e.need>=0&&e.level<e.need){if(e.finerSince<0)e.finerSince=now;}else e.finerSince=-1;
   if(e.currentNeed>=0){const ok=e.level>=0&&e.level<=e.currentNeed;
    if(!ok){missing++;if(!e.missing){e.missing=true;if(e.level<0)stats.misses++;else stats.detailMisses++;}}else e.missing=false;}
   else e.missing=false;}
  stats.missing=missing;
 }

 function reserve(bytes,requester){
  if(resident+reserved+bytes<=budgetBytes)return true;
  candidates.length=0;let free=0;
  for(const e of entries){if(e===requester||e.level<0||e.loading>=0||e.pinned||e.sector.always||e.need>=0)continue;
   e.evictScore=(now-e.lastNeeded)+e.nearest/o.evictDistanceScale;candidates.push(e);free+=e.sector.levels[e.level].bytes;}
  if(resident+reserved+bytes-free>budgetBytes)return false;/* evicting everything evictable would not make room: keep it all */
  candidates.sort(byEvict);
  for(const e of candidates){if(resident+reserved+bytes<=budgetBytes)break;doUnload(e);stats.evictions++;}
  return resident+reserved+bytes<=budgetBytes;
 }

 function issue(e,target){
  const sector=e.sector,bytes=sector.levels[target].bytes,token=++e.token;
  e.loading=target;reserved+=bytes;inflight++;stats.requests++;
  let p;try{p=Promise.resolve(load(sector.source,sector.levels[target],target));}catch(err){p=Promise.reject(err);}
  p.then(handle=>{
   if(token!==e.token)return;inflight--;reserved-=bytes;e.loading=-1;
   if(disposed){try{unload(handle,sector.source,target);}catch{}return;}
   const downgrade=e.level>=0&&target>e.level;if(downgrade)stats.downgrades++;
   doUnload(e);e.level=target;e.handle=handle;resident+=bytes;stats.loads++;
   if(e.need>=0)e.lastNeeded=now;refresh();dispatch();
  },()=>{
   if(token!==e.token)return;inflight--;reserved-=bytes;e.loading=-1;stats.failures++;e.retryAt=now+o.retryDelay;refresh();if(!disposed)dispatch();
  });
 }

 function dispatch(){
  if(disposed)return;
  queue.length=0;
  for(const e of entries){if(e.loading>=0||now<e.retryAt||e.need<0)continue;
   if(e.level<0||e.level>e.need){e.target=e.need;e.qprio=e.prio;queue.push(e);}
   else if(e.level<e.need&&e.finerSince>=0&&now-e.finerSince>=o.downgradeAfter&&!e.pinned){e.target=e.need;e.qprio=PRIO_DOWNGRADE+e.nearest/o.distanceScale;queue.push(e);}}
  queue.sort(byQueue);
  let queued=0;
  for(const e of queue){if(inflight>=concurrent){queued++;continue;}
   const bytes=e.sector.levels[e.target].bytes;
   /* A finer swap needs room for both levels until the new one lands; a downgrade frees bytes afterwards. */
   if(!reserve(bytes,e)){queued++;continue;}
   issue(e,e.target);}
  stats.queued=queued;refresh();
 }

 function idle(){
  for(const e of entries){if(e.level<0||e.loading>=0||e.need>=0||e.pinned||e.sector.always)continue;
   if(now-e.lastNeeded>o.idleUnload)doUnload(e);}
 }

 function refresh(){stats.residentBytes=resident;stats.reservedBytes=reserved;stats.pending=inflight;
  let n=0;for(const e of entries)if(e.level>=0)n++;stats.residentCount=n;
  if(resident>stats.peakResidentBytes)stats.peakResidentBytes=resident;if(inflight>stats.peakPending)stats.peakPending=inflight;}

 return {
  /* One scheduling pass. focus: camera position (ECEF); tracked: [{id, position, velocity, predictedPath?}]. */
  update(input={}){if(disposed)return stats;now+=Math.max(0,input.dt||0);gather(input);evaluate();idle();dispatch();return stats;},
  /* Camera cut: pin the target vicinity, load it immediately at top priority. Replaces the previous jump pin. */
  jumpTo(target,{radius=o.jumpRadius}={}){
   const p=Array.isArray(target)||ArrayBuffer.isView(target)?target:target.position??geodeticToEcef(target.latitude,target.longitude,target.height||0);
   pin.active=true;pin.x=p[0];pin.y=p[1];pin.z=p[2];pin.radius=Math.max(0,radius);pin.id++;
   focus[0]=p[0];focus[1]=p[1];focus[2]=p[2];hasFocus=true;
   /* Re-evaluate with the previous tracked samples kept: only the focus and pin change. */
   let w=0;for(let k=0;k<count;k++){if(ppin[k]||k===focusSlot)continue;px[w]=px[k];py[w]=py[k];pz[w]=pz[k];peta[w]=peta[k];pcur[w]=pcur[k];ppin[w]=0;w++;}count=w;
   focusSlot=count;push(p[0],p[1],p[2],0,true,false);push(p[0],p[1],p[2],0,false,true);
   evaluate();dispatch();return pin.id;},
  unpin(id){if(id==null||id===pin.id)pin.active=false;},
  stats(){refresh();return stats;},
  isResident(id,level){const e=byId.get(id);if(!e||e.level<0)return false;return level==null||e.level<=level;},
  residentLevel(id){return byId.get(id)?.level??-1;},
  neededLevel(id){return byId.get(id)?.need??-1;},
  /* Coverage at an arbitrary point: how many sectors it needs and how many are resident at that detail. Reuses one object. */
  coverage:(()=>{const out={needed:0,satisfied:0,missingId:null};return position=>{out.needed=0;out.satisfied=0;out.missingId=null;
   for(const e of entries){const c=e.sector.center;let d=Math.hypot(position[0]-c[0],position[1]-c[1],position[2]-c[2])-e.sector.radius;if(d<0)d=0;
    const i=levelFor(e,d,false);if(i<0)continue;out.needed++;if(e.level>=0&&e.level<=i)out.satisfied++;else if(out.missingId==null)out.missingId=e.sector.id;}return out;};})(),
  /* Typed-pool capacity (interest points) plus scratch array lengths, for allocation-growth checks. */
  capacity(){return {points:cap,queue:queue.length,candidates:candidates.length};},
  get time(){return now;},
  /* Unload everything; loads still in flight are unloaded as they arrive. */
  dispose(){disposed=true;for(const e of entries)doUnload(e);refresh();},
 };
}
