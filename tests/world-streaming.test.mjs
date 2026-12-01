import test from 'node:test';import assert from 'node:assert/strict';
import {createStreamer} from '../dist/streaming.js';
import {PAD_FRAME,enuToEcef,enuDirection,ecefToGeodetic,geodeticToEcef} from '../dist/sim/geo.js';

/* Closed loop: a simulated Falcon 9-like ascent (point masses under point-mass gravity in ECEF, illustrative
   accelerations) with an ASDS booster return drives the streamer, while fake async loaders resolve after a
   simulated latency. Sector sizes and ranges are illustrative test values, not asset measurements. */
const GM=3.986004418e14,MB=1<<20,DEG=Math.PI/180,AZ=70*DEG;
const norm=a=>{const l=Math.hypot(...a);return a.map(x=>x/l);};
const surface=p=>{const g=ecefToGeodetic(p);return geodeticToEcef(g.latitude,g.longitude,0);};
const padEnu=(e,n)=>surface(enuToEcef(PAD_FRAME,[e,n,0]));
const downrange=(s,lateral=0)=>padEnu(s*Math.sin(AZ)+lateral*Math.cos(AZ),s*Math.cos(AZ)-lateral*Math.sin(AZ));
const altitude=p=>ecefToGeodetic(p).height;
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);

/* Pre-simulate the mission at 10 Hz: stack ascent, MECO/separation at 150 s, upper stage burn, booster
   ballistic coast with drag and a landing burn. The droneship sits where the booster comes down. */
function simulateMission(){
 const dt=.1,dr0=enuDirection(PAD_FRAME,[Math.sin(AZ),Math.cos(AZ),0]);
 const frame=r=>{const u=norm(r),k=dr0[0]*u[0]+dr0[1]*u[1]+dr0[2]*u[2];return {u,h:norm([dr0[0]-k*u[0],dr0[1]-k*u[1],dr0[2]-k*u[2]])};};
 const grav=r=>{const m=Math.hypot(...r),k=-GM/(m*m*m);return r.map(x=>x*k);};
 const step=(b,acc)=>{for(let i=0;i<3;i++){b.v[i]+=acc[i]*dt;b.r[i]+=b.v[i]*dt;}};
 const stack={r:enuToEcef(PAD_FRAME,[0,0,60]),v:[0,0,0]},frames=[];let booster=null,upper=null,landed=null;
 for(let i=0;i<=7000;i++){const t=i*dt;
  if(t<150){const {u,h}=frame(stack.r),pitch=t<8?0:Math.min(72*DEG,(t-8)*.6*DEG),a=13+.11*t,g=grav(stack.r);
   step(stack,[0,1,2].map(j=>g[j]+a*(Math.cos(pitch)*u[j]+Math.sin(pitch)*h[j])));}
  else{
   if(!booster){booster={r:[...stack.r],v:[...stack.v]};upper={r:[...stack.r],v:[...stack.v]};}
   if(!landed){const alt=altitude(booster.r),g=grav(booster.r),sp=Math.hypot(...booster.v),rho=1.225*Math.exp(-Math.max(0,alt)/8500);
    const acc=g.map((x,j)=>x-3e-4*rho*sp*booster.v[j]);
    if(alt<3000&&sp>1){const k=sp*sp/(2*Math.max(alt,1));for(let j=0;j<3;j++)acc[j]=g[j]*0-k*booster.v[j]/sp;}
    step(booster,acc);if(altitude(booster.r)<=0.5||(alt<3000&&Math.hypot(...booster.v)<1)){landed=t;booster.v=[0,0,0];booster.r=surface(booster.r);}}
   if(t>=153&&t<520){const {u,h}=frame(upper.r),g=grav(upper.r),a=9+.04*(t-153),pitch=84*DEG;step(upper,[0,1,2].map(j=>g[j]+a*(Math.cos(pitch)*u[j]+Math.sin(pitch)*h[j])));}
   else step(upper,grav(upper.r));}
  frames.push({t,stack:booster?null:{r:[...stack.r],v:[...stack.v]},booster:booster&&{r:[...booster.r],v:[...booster.v]},upper:upper&&{r:[...upper.r],v:[...upper.v]},landed:landed!=null});
  if(landed!=null&&t>landed+20)break;}
 return {frames,landed,asds:booster.r,dt};
}
const MISSION=simulateMission();

function buildSectors(asds){
 const s=[{id:'horizon',kind:'horizon',center:PAD_FRAME.origin,levels:[{bytes:2*MB,range:Infinity}]},
  {id:'pad',kind:'pad',center:padEnu(0,0),radius:800,levels:[{bytes:20*MB,range:4000},{bytes:3*MB,range:40000}]},
  {id:'lz',kind:'landing',center:padEnu(3000,-9000),radius:200,levels:[{bytes:12*MB,range:5000},{bytes:2*MB,range:60000}]},
  {id:'asds',kind:'landing',center:asds,radius:150,levels:[{bytes:16*MB,range:6000},{bytes:2*MB,range:200000}]}];
 for(let i=-2;i<=2;i++)for(let j=-2;j<=2;j++)s.push({id:`coast:${i},${j}`,kind:'coastal',center:padEnu(i*10000,j*10000),radius:7071,levels:[{bytes:6*MB,range:6000},{bytes:.75*MB,range:60000}]});
 for(let k=1;k<=26;k++)for(const lane of [-1,0,1])s.push({id:`ocean:${k},${lane}`,kind:'ocean',center:downrange(k*30000,lane*30000),radius:21213,levels:[{bytes:3*MB,range:8000},{bytes:Math.round(.4*MB),range:150000}]});
 return s;
}

function fakeLoader(latency){
 const waiting=[];const L={clock:0,inflight:0,maxInflight:0,bytes:0,maxBytes:0,order:[],unloaded:[],live:new Set(),
  load(sector,level,index){L.inflight++;L.maxInflight=Math.max(L.maxInflight,L.inflight);L.order.push(`${sector.id}@${index}`);
   return new Promise(res=>waiting.push({at:L.clock+latency,go(){L.inflight--;const h={id:sector.id,index,bytes:level.bytes};L.bytes+=h.bytes;L.maxBytes=Math.max(L.maxBytes,L.bytes);L.live.add(h);res(h);}}));},
  unload(h){assert(L.live.delete(h),'unload of a handle that is not live');L.bytes-=h.bytes;L.unloaded.push(`${h.id}@${h.index}`);},
  async advance(dt){L.clock+=dt;for(let i=0;i<waiting.length;){if(waiting[i].at<=L.clock+1e-9){waiting[i].go();waiting.splice(i,1);}else i++;}await new Promise(r=>setImmediate(r));}};
 return L;
}
const offset=(r,m=300)=>{const e=enuDirection(PAD_FRAME,[1,0,0]);return [r[0]+e[0]*m,r[1]+e[1]*m,r[2]+e[2]*m];};

async function runMission({latency=1.5,budget=128*MB,concurrent=3,...options}={}){
 const loader=fakeLoader(latency),sectors=buildSectors(MISSION.asds);
 const streamer=createStreamer({sectors,load:loader.load,unload:loader.unload,budget:{bytes:budget,concurrent},...options});
 const first=MISSION.frames[0],dt=MISSION.dt;
 /* Preparation behind the transition: settle at the pad before counting misses. */
 for(let i=0;i<400;i++){const st=streamer.update({focus:offset(first.stack.r),tracked:[{id:'stack',position:first.stack.r,velocity:first.stack.v}],dt});await loader.advance(dt);if(st.pending===0&&st.queued===0&&st.missing===0)break;}
 const base=streamer.stats().misses,baseDetail=streamer.stats().detailMisses;
 const log={concurrentChecks:0,asdsResidentAt:null,boosterArrive:null,padUnloadedAt:null,overBudget:0,bothCovered:0,bothChecked:0};
 for(const f of MISSION.frames){
  const tracked=f.stack?[{id:'stack',position:f.stack.r,velocity:f.stack.v}]:[{id:'booster',position:f.booster.r,velocity:f.booster.v},{id:'upper',position:f.upper.r,velocity:f.upper.v}];
  const cam=f.stack?f.stack.r:f.booster.r;
  const st=streamer.update({focus:offset(cam),tracked,dt});
  if(st.residentBytes+st.reservedBytes>budget||loader.bytes>budget)log.overBudget++;
  if(f.booster&&!f.landed){/* both vehicle vicinities must be resident at the same time */
   const b=streamer.coverage(f.booster.r),bn=b.needed,bs=b.satisfied,u=streamer.coverage(f.upper.r);
   if(bn>1&&u.needed>1){log.bothChecked++;if(bs===bn&&u.satisfied===u.needed)log.bothCovered++;}}
  if(log.asdsResidentAt==null&&streamer.isResident('asds',0))log.asdsResidentAt=f.t;
  if(log.boosterArrive==null&&f.booster&&dist(f.booster.r,MISSION.asds)<6150)log.boosterArrive=f.t;
  if(f.t<5&&streamer.isResident('pad',0))log.padDetailAtLiftoff=true;
  if(log.padDetailAtLiftoff&&log.padUnloadedAt==null&&!streamer.isResident('pad',0))log.padUnloadedAt=f.t;
  await loader.advance(dt);}
 const st=streamer.stats();
 return {streamer,loader,stats:st,misses:st.misses-base,detailMisses:st.detailMisses-baseDetail,log};
}

test('mission closed loop: both vehicles resident, droneship prefetched, budget held, pad detail released',async()=>{
 assert(MISSION.landed>300&&MISSION.landed<700,`booster lands at ${MISSION.landed}`);
 const asdsRange=dist(MISSION.asds,downrange(0));assert(asdsRange>300e3,`ASDS ${asdsRange/1e3} km downrange`);
 const {misses,detailMisses,log,stats,loader,streamer}=await runMission();
 assert.equal(log.overBudget,0,'resident + reserved bytes never exceed the budget');
 assert(loader.maxBytes<=128*MB&&stats.peakResidentBytes<=128*MB);
 assert(loader.maxInflight<=3,'requests are bounded');
 assert(log.bothChecked>100,`booster and upper stage both needed sectors (${log.bothChecked})`);
 assert.equal(log.bothCovered,log.bothChecked,'booster and upper-stage vicinities stay resident concurrently');
 assert(log.asdsResidentAt!=null&&log.boosterArrive!=null&&log.asdsResidentAt<log.boosterArrive-5,`ASDS detail resident at ${log.asdsResidentAt}s, booster arrives ${log.boosterArrive}s`);
 assert.equal(misses,0,'no needed sector was missing when the camera or a vehicle arrived');
 assert.equal(detailMisses,0,'and never at too coarse a level');
 /* Pad detail (4 km range) is held through liftoff and released only after the vehicles have left its vicinity. */
 assert(log.padDetailAtLiftoff&&log.padUnloadedAt!=null&&log.padUnloadedAt>30,`pad detail released after leaving the pad (${log.padUnloadedAt})`);
 assert(!streamer.isResident('pad'),'no pad sector resident at the end of the booster return');
 assert(stats.evictions+stats.unloads>0);
});

test('causal: without prefetch the fast booster outruns loading',async()=>{
 const off=await runMission({prefetch:false});
 assert(off.misses+off.detailMisses>0,'disabling prefetch produces misses');
});

test('a camera jump to the droneship loads it first and pins it',async()=>{
 const loader=fakeLoader(1),sectors=buildSectors(MISSION.asds);
 const streamer=createStreamer({sectors,load:loader.load,unload:loader.unload,budget:{bytes:40*MB,concurrent:2}});
 const pad=MISSION.frames[0].stack.r;
 streamer.update({focus:pad,tracked:[{id:'stack',position:pad,velocity:[0,0,0]}],dt:.1});
 assert(loader.order.length===2,'pad loads are in flight');
 const before=loader.order.length;
 streamer.jumpTo(MISSION.asds);
 for(let i=0;i<30;i++){await loader.advance(.1);streamer.update({focus:MISSION.asds,tracked:[{id:'stack',position:pad,velocity:[0,0,0]}],dt:.1});if(streamer.isResident('asds',0))break;}
 assert.equal(loader.order[before],'asds@0','the droneship detail is the first request after the cut');
 assert(streamer.isResident('asds',0),'droneship resident within the loader latency');
 /* Pinned: filling the budget from the pad side never evicts it while the pin holds. */
 for(let i=0;i<200;i++){streamer.update({focus:pad,tracked:[{id:'stack',position:pad,velocity:[0,0,0]}],dt:.5});await loader.advance(.5);}
 assert(streamer.isResident('asds',0),'pinned droneship survives budget pressure');
 assert(streamer.stats().residentBytes<=40*MB);
 streamer.unpin();
 for(let i=0;i<400;i++){streamer.update({focus:pad,tracked:[{id:'stack',position:pad,velocity:[0,0,0]}],dt:.5});await loader.advance(.5);}
 assert(!streamer.isResident('asds',0),'released once unpinned and idle');
 assert(streamer.isResident('horizon'),'horizon stand-in always resident');
});

test('steady updates do not grow scheduler pools',async()=>{
 const loader=fakeLoader(.5),streamer=createStreamer({sectors:buildSectors(MISSION.asds),load:loader.load,unload:loader.unload,budget:{bytes:72*MB,concurrent:3}});
 const f=MISSION.frames[2000],tracked=[{id:'booster',position:f.booster.r,velocity:f.booster.v},{id:'upper',position:f.upper.r,velocity:f.upper.v}];
 for(let i=0;i<50;i++){streamer.update({focus:f.booster.r,tracked,dt:.1});await loader.advance(.1);}
 const cap=streamer.capacity().points;
 for(let i=0;i<500;i++){streamer.update({focus:f.booster.r,tracked,dt:.1});await loader.advance(.1);}
 assert.equal(streamer.capacity().points,cap);
 streamer.dispose();assert.equal(loader.bytes,0,'dispose unloads everything');
});

test('sector validation and geodetic footprints',()=>{
 const ok=createStreamer({sectors:[{id:'a',kind:'coastal',latitude:28.6*DEG,longitude:-80.6*DEG,bytes:1,range:10}],load:async()=>1,unload(){}});
 assert.equal(ok.residentLevel('a'),-1);
 assert.throws(()=>createStreamer({sectors:[{id:'a',center:[0,0,0],levels:[{bytes:1,range:10},{bytes:1,range:5}]}],load:async()=>1,unload(){}}),/widen/);
 assert.throws(()=>createStreamer({sectors:[{id:'h',kind:'horizon',center:[0,0,0],bytes:10}],load:async()=>1,unload(){},budget:{bytes:5}}),/horizon/);
});
