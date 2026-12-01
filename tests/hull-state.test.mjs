import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {gunzipSync} from 'node:zlib';
import * as T from '../dist/vendor/three.webgpu.js';
import {createHullState,updateHullState,forkHullState,hullCoverage,hullRow,HULL_WIDTH,HULL_HEIGHT} from '../dist/hull-state.js';
import {ventEmitters,legacyVentView,condensatePuffs,LEGACY_VENT_FLOW} from '../dist/vent-emitters.js';
import {CryoFrost} from '../dist/cryo-frost.js';
import {Falcon9Model,decodeFalconGeometry,FALCON_BODY_ORIGIN_Y} from '../dist/falcon9-asset.js';

/* Local stand-ins for unit 1 tank/engine specs (contract shapes only; values illustrative). */
const TANK_SPECS=[
 {id:'b-lox',group:'booster',propellant:'LOX',capacity:287000,density:1141,radius:1.83,bottomY:22,topY:40,nominalPressure:3.4e5,ventPressure:3.8e5,burstPressure:6e5},
 {id:'b-rp1',group:'booster',propellant:'RP-1',capacity:123000,density:810,radius:1.83,bottomY:4,topY:20,nominalPressure:3.4e5,ventPressure:3.8e5,burstPressure:6e5},
 {id:'u-lox',group:'upper',propellant:'LOX',capacity:75000,density:1141,radius:1.83,bottomY:50,topY:58,nominalPressure:3.4e5,ventPressure:3.8e5,burstPressure:6e5}
];
const tank=(id,o={})=>({id,mass:0,temperature:90,ullagePressure:3.4e5,wallTemperature:288,fillFraction:0,fillHeight:0,ventMassFlow:0,leakArea:0,leakMassFlow:0,...o});
const engines=(mode,throttle=1,kind='M1D',n=9)=>Array.from({length:n},(_,i)=>({id:kind+i,kind,mode,throttle,gimbal:[0,0],position:[0,0,0]}));
const body=(o={})=>({id:'stack',role:'stack',position:[0,0,0],quaternion:[0,0,0,1],velocity:[0,0,0],altitude:0,speed:0,qbar:0,mach:0,engines:[],legs:[],fins:[],frost:[],vents:[],...o});
const run=(h,input,seconds,dt=.1)=>{for(let t=0;t<seconds;t+=dt)updateHullState(h,input,dt);return h;};

test('soot grows only while engines run, and retro burns soot higher up the barrel',()=>{
 const h=createHullState('booster');
 run(h,{body:body(),engines:engines('off',0)},30);
 assert.equal(hullCoverage(h,'soot'),0,'no soot with engines off');
 run(h,{body:body(),engines:engines('chill',0)},30);
 assert.equal(hullCoverage(h,'soot'),0,'no soot during chill');
 run(h,{body:body({speed:50,velocity:[0,50,0]}),engines:engines('mainstage')},20);
 const lit=hullCoverage(h,'soot',0,3),high=hullCoverage(h,'soot',20,40);
 assert(lit>.2,'base soot while running '+lit);
 assert(high<lit*.1,'ascent soot stays near the base');
 const snapshot=h.data.slice();
 run(h,{body:body(),engines:engines('shutdown',0)},30);
 assert.deepEqual(h.data,snapshot,'soot neither grows nor fades after shutdown');
 /* Upper-stage engines do not soot the booster. */
 const clean=run(createHullState('booster'),{body:body(),engines:engines('mainstage',1,'MVac',1)},20);
 assert.equal(hullCoverage(clean,'soot'),0);
 /* Entry burn: tail-first (velocity against +y) with engines running reaches far higher and heats the base. */
 const entry=createHullState('booster');
 run(entry,{body:body({speed:1300,velocity:[0,-1300,0],qbar:30000,altitude:45000}),engines:engines('mainstage',1,'M1D',3)},20);
 assert(hullCoverage(entry,'soot',20,40)>high*3+.05,'entry burn soots the barrel');
 assert(hullCoverage(entry,'heat',0,6)>.1,'entry heating tints the base');
 assert.equal(hullCoverage(h,'heat'),0,'ascent burn does not tint');
});

test('leak streaks appear only with leakMassFlow > 0 and run aft from the leak',()=>{
 const h=createHullState('upper');
 run(h,{body:body(),tanks:[tank('u-lox',{fillHeight:6})],tankSpecs:TANK_SPECS},30);
 assert.equal(hullCoverage(h,'leak'),0,'no streak without a leak');
 run(h,{body:body(),tanks:[tank('u-lox',{fillHeight:6,leakMassFlow:1.5,leakY:55})],tankSpecs:TANK_SPECS},10);
 assert(hullCoverage(h,'leak',46,55)>.01,'streak below the leak');
 assert.equal(hullCoverage(h,'leak',56,66),0,'nothing above the leak');
 /* A streak is local in angle (not a full ring). */
 const r=hullRow(h,53);let lit=0;for(let c=0;c<h.width;c++)if(h.data[(r*h.width+c)*4+2]>20)lit++;
 assert(lit>0&&lit<h.width/3,'streak is narrow: '+lit);
 /* LOX streaks evaporate once the leak stops. */
 run(h,{body:body(),tanks:[tank('u-lox',{fillHeight:6})],tankSpecs:TANK_SPECS},300);
 assert(hullCoverage(h,'leak')<.002);
});

test('status texture is compact, mipmapped and uploads only changed rows',()=>{
 const h=createHullState('booster');
 assert.equal(h.texture.image.width,HULL_WIDTH);assert.equal(h.texture.image.height,HULL_HEIGHT);
 assert.equal(h.data.length,HULL_WIDTH*HULL_HEIGHT*4);
 assert(h.texture.generateMipmaps);assert.equal(h.texture.minFilter,T.LinearMipmapLinearFilter);assert.equal(h.texture.wrapS,T.RepeatWrapping);
 const v0=h.texture.version;
 updateHullState(h,{body:body()},.1);
 assert.equal(h.dirtyRows,0);assert.equal(h.texture.version,v0,'no upload when nothing changed');
 const lox=tank('b-lox',{fillHeight:4,leakMassFlow:.5,leakY:26});
 updateHullState(h,{body:body(),tanks:[lox],tankSpecs:TANK_SPECS},1);
 assert(h.dirtyRows>0&&h.texture.version>v0);
 const lo=hullRow(h,26-(1+6*.5)),hi=hullRow(h,26);
 for(let r=0;r<h.height;r++)if(h.rowDirty[r])assert(r>=lo&&r<=hi,'dirty row '+r+' outside the leak streak');
 assert(h.dirtyRows<=hi-lo+1&&h.dirtyRows<h.height/4);
 /* Uploads are rate-limited but never lost. */
 const v1=h.texture.version;updateHullState(h,{body:body(),tanks:[lox],tankSpecs:TANK_SPECS},.02);
 assert.equal(h.texture.version,v1);assert(h.pending);
 updateHullState(h,{body:body(),tanks:[lox],tankSpecs:TANK_SPECS},.1);assert(h.texture.version>v1);
});

test('a detached part keeps its own map',()=>{
 const h=run(createHullState('booster'),{body:body(),engines:engines('mainstage')},10);
 const piece=forkHullState(h,{id:'booster-debris'});
 assert(piece.detached);assert.deepEqual(piece.data,h.data);assert.notEqual(piece.texture,h.texture);
 run(h,{body:body(),engines:engines('mainstage')},10);
 assert.notDeepEqual(piece.data,h.data,'the parent keeps evolving independently');
 run(piece,{body:body(),scorch:[{y:20,angle:1,rate:.5,width:3}]},4);
 assert(hullCoverage(piece,'soot',18,24)>hullCoverage(h,'soot',18,24),'fire exposure scorches the detached piece');
});

test('vent emitters follow vent mass flow and body pose',()=>{
 const view={bodies:[body({id:'stack',position:[10,0,0],quaternion:[0,0,Math.SQRT1_2,Math.SQRT1_2],vents:[{position:[1.8,40,0],massFlow:2},{position:[0,60,1.8],massFlow:.5},{position:[1,1,0],massFlow:0}]})]};
 const out=ventEmitters(view);
 assert.equal(out.length,2,'zero-flow vents emit nothing');
 assert(Math.abs(out[0].rate/out[1].rate-4)<1e-9,'rate proportional to mass flow');
 /* 90 deg about +z maps body +y to -x and body +x to +y. */
 assert(Math.abs(out[0].position[0]-(10-40))<1e-9&&Math.abs(out[0].position[1]-1.8)<1e-9);
 assert(Math.abs(out[0].direction[1]-1)<1e-9,'radially outward vent');
 assert(out[0].temperature>0&&out[0].temperature<200);
 const again=ventEmitters({bodies:[body({vents:[{position:[1.8,40,0],massFlow:1}]})]},out);
 assert.equal(again,out);assert.equal(again.length,1);
 assert(Math.abs(again[0].rate/out.length-again[0].rate)<1e-9);
 assert.deepEqual(ventEmitters({bodies:[]}),[]);
});

test('closed loop: stand-in tanks and engines drive leak, soot and vent emitters; frost stays out of the map',()=>{
 /* Stand-in for unit 1 tanks: LOX boil-off vents during loading; a leak opens in flight. */
 const spec=TANK_SPECS[0],s=tank('b-lox',{fillHeight:18,wallTemperature:92}),h=createHullState('booster'),dt=.25;let emitted=0,t=0,phase='loading';const eng=engines('off',0);
 const step=()=>{
  const ascending=phase==='ascent',v=ascending?Math.min(300,(t-600)*15):0;
  s.ventMassFlow=ascending?0:.8;s.leakMassFlow=ascending&&t>630?.6:0;
  for(const e of eng){e.mode=ascending?'mainstage':'off';e.throttle=ascending?1:0;}
  const b=body({speed:v,velocity:[0,v,0],altitude:ascending?v*v/30:0,engines:eng,vents:[{position:[1.83,spec.topY,0],massFlow:s.ventMassFlow}]});
  updateHullState(h,{body:b,tanks:[s],tankSpecs:TANK_SPECS},dt);emitted+=ventEmitters({bodies:[b]}).reduce((a,e)=>a+e.rate*dt,0);t+=dt;
 };
 while(t<600)step();
 assert(emitted>100,'boil-off vents produced particles');assert.equal(hullCoverage(h,'soot'),0);assert.equal(hullCoverage(h,'leak'),0);
 phase='ascent';const ventBefore=emitted;while(t<660)step();
 assert.equal(emitted,ventBefore,'no venting once the vents close');
 assert(hullCoverage(h,'soot',0,4)>.2,'base soot during ascent');
 assert(hullCoverage(h,'leak',spec.bottomY-8,spec.bottomY)>0,'leak streak below the tank');
 assert.equal(hullCoverage(h,'frost'),0,'frost channel stays empty: cryo-frost.js owns frost');
});

test('vent condensate: one path driven by vent mass flow, humidity sets the look',()=>{
 const def={id:'falcon9',height:70},rngOf=seed=>{let x=seed;return ()=>((x=Math.imul(x^x>>>15,2246822519)+1>>>0)/4294967296);};
 const quiet=ventEmitters(legacyVentView(def,{phase:'loading',tankTemperature:250}));
 assert.equal(quiet.length,0,'warm tanks do not vent');
 const view=legacyVentView(def,{phase:'loading',tankTemperature:120}),em=ventEmitters(view);
 assert.equal(em.length,2);assert.deepEqual(view.bodies[0].vents.map(v=>v.position[1]),[41.5,51.8]);
 assert.equal(ventEmitters(legacyVentView(def,{phase:'flight',tankTemperature:120})).length,0,'no loading vents in flight');
 const puffs=(hum,flow=1)=>{const rng=rngOf(7),out=[];const e=ventEmitters(view).map(x=>({...x,rate:x.rate*flow}));for(let k=0;k<400;k++)condensatePuffs(e,.033,{humidity:hum,wind:5,rng},(p,v,size,life)=>out.push({p,v,size,life}));return out;};
 const humid=puffs(.9),dry=puffs(.3),half=puffs(.9,.5);
 assert(humid.length>dry.length*2,'humid air condenses more');
 assert(Math.abs(half.length/humid.length-.5)<.08,'puff count follows mass flow');
 const avg=(a,f)=>a.reduce((s,x)=>s+f(x),0)/a.length;
 assert(avg(humid,x=>x.size)>avg(dry,x=>x.size)&&avg(humid,x=>x.life)>avg(dry,x=>x.life));
 assert(humid.every(x=>x.v[1]<0),'cold condensate sinks');
 assert(humid.every(x=>Math.abs(Math.hypot(x.p[0],x.p[2])-1.9)<1e-9),'puffs start on the vent band');
 /* Calibrated to the previous look: about 2.2*humidity puffs per vent per 33 ms frame. */
 assert(Math.abs(humid.length/400/2/(2.2*.9)-1)<.15,'per-vent puffs per frame');assert(LEGACY_VENT_FLOW>0);
});
test('Falcon paint binds the status map in object space alongside cryo-frost frost',()=>{
 const root=new URL('../dist/assets/falcon9/',import.meta.url),meta=JSON.parse(fs.readFileSync(new URL('model.json',root))),bytes=new Uint8Array(gunzipSync(fs.readFileSync(new URL('model.bin.gz',root)))),lods=decodeFalconGeometry(meta,bytes);
 /* The shell UVs contain mirrored islands (both triangle windings), which is why the map is not UV-based. */
 const paint=lods[0].find(b=>b.stage===0&&b.material===0).geometry,u=paint.attributes.uv,ix=paint.index.array;let pos=0,neg=0;
 for(let t=0;t<ix.length;t+=3){const [a,b,c]=[ix[t],ix[t+1],ix[t+2]];const s=(u.getX(b)-u.getX(a))*(u.getY(c)-u.getY(a))-(u.getY(b)-u.getY(a))*(u.getX(c)-u.getX(a));if(s>1e-12)pos++;else if(s<-1e-12)neg++;}
 assert(pos>0&&neg>0,'asset shell UVs are mirrored');
 const maps=Array.from({length:3},()=>new T.DataTexture(new Uint8Array(4).fill(255),1,1));
 const model=new Falcon9Model({meta,lods,maps,materials:Array(6).fill(new T.MeshStandardMaterial())},[new T.Group(),new T.Group()]);
 const camera=new T.PerspectiveCamera(40,.66,1,100000);camera.position.set(0,22,35);
 const cryo=new CryoFrost();cryo.reset('falcon9',{humidity:.9,temperature:295});for(let i=0;i<200;i++)cryo.update({phase:'loading',time:-600,tankTemperature:90,stages:[{propellant:1},{propellant:1}],stagePropellant:[.6,.6]},1);
 model.setFrost(cryo);assert(model.frostSections[0][1].value.w>.1,'frost still comes from cryo-frost.js through setFrost');
 const b=createHullState('booster'),up=createHullState('upper');
 model.setHullState(0,b);model.setHullState(1,up);
 assert.equal(model.hullInputs[0].map.value,b.texture);assert.equal(model.hullInputs[0].on.value,1);
 assert(Math.abs(model.hullInputs[0].range.value.x-(b.stage.bottom+FALCON_BODY_ORIGIN_Y))<1e-9);
 assert(Math.abs(model.hullInputs[1].range.value.y-(up.stage.top+FALCON_BODY_ORIGIN_Y-meta.stageOffset))<1e-9);
 /* Ranges cover the painted shells of each stage in stage-local coordinates. */
 for(const [stage,range] of [[0,model.hullInputs[0].range.value],[1,model.hullInputs[1].range.value]]){const g=lods[0].find(x=>x.stage===stage&&x.material===0).geometry;g.computeBoundingBox();assert(range.x<=g.boundingBox.min.y+.01&&range.y>=g.boundingBox.max.y-.01,'stage '+stage+' shell inside map range');}
 model.setHullState(0,null);assert.equal(model.hullInputs[0].on.value,0);assert.notEqual(model.hullInputs[0].map.value,b.texture);
 model.dispose();
});
