import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as T from '../dist/vendor/three.webgpu.js';
import {SWELL,swellHeight,swellSlope,swellUniform,oceanUniform,OCEAN_DEFAULTS,angularFrequency,waveNumber} from '../dist/ocean-params.js';
import {createDroneship,poseDroneship,droneshipMotion,DRONESHIP} from '../dist/droneship.js';

const wgsl=fs.readFileSync(new URL('../dist/gpu/final.wgsl',import.meta.url),'utf8');
const pipeline=fs.readFileSync(new URL('../dist/webgpu-pipeline.js',import.meta.url),'utf8');

// WGSL uniform layout for the Frame struct: byte offset of each field (vec4/mat4/array<vec4> only).
function frameLayout(src){
 const body=src.match(/struct Frame\s*\{([\s\S]*?)\};/)[1].replace(/\/\*[\s\S]*?\*\//g,'');
 const size={vec4f:16,mat4x4f:64};let offset=0;const fields={};
 for(const [,name,type]of body.matchAll(/(\w+)\s*:\s*(array<\w+,\d+>|\w+)/g)){const arr=type.match(/^array<(\w+),(\d+)>$/);
  const bytes=arr?size[arr[1]]*Number(arr[2]):size[type];assert(bytes,`unknown field type ${type}`);fields[name]=offset;offset+=bytes;}
 return {fields,size:offset};
}

test('final.wgsl shades an analytic ocean only for empty depth, with a toggle, no reflection pass',()=>{
 assert.match(wgsl,/fn oceanHit\(ray:vec3f\)->f32\{/);assert.match(wgsl,/fn ocean\(ray:vec3f,t:f32\)->vec3f\{/);
 assert.match(wgsl,/if\(u\.ocean\.x<\.5\|\|ray\.y>=0\.\)\{return -1\.;\}/,'ocean.x disables it');
 assert.match(wgsl,/if\(center>\.999999\)\{let seaT=oceanHit\(ray\);if\(seaT>0\.\)\{col\+=ocean\(ray,seaT\);\}else\{col\+=sky\(ray\);\}\}/,'hooked into the far-depth branch only');
 const body=wgsl.slice(wgsl.indexOf('fn ocean(ray'),wgsl.indexOf('fn linearDepth'));
 for(const term of ['sky(r)','hazeTransmittance(ray,t)','fresnel','glint','u.swell[i]','u.swellOmega[i]','u.swellQ[i]'])assert(body.includes(term),term);
 assert.doesNotMatch(wgsl,/planarReflection|reflectionTexture/);
});

test('the pipeline packs ocean and swell at the offsets the WGSL Frame struct declares',()=>{
 const {fields,size}=frameLayout(wgsl);
 assert.equal(fields.ocean,84*4);assert.equal(fields.swell,88*4);assert.equal(fields.swellOmega,104*4);assert.equal(fields.swellQ,108*4);assert.equal(size,448);
 assert.match(pipeline,/this\.finalBuffer=d\.createBuffer\(\{size:448,/);assert.match(pipeline,/const f=new Float32Array\(112\);/);
 assert.match(pipeline,/f\.set\(oc\?\(oc\.toArray\?oc\.toArray\(\):oc\):OCEAN_DEFAULT,84\);/);
 assert.match(pipeline,/f\.set\(u\.swell\?\.value\?\?SWELL_PACKED,88\);/);
 assert.match(pipeline,/import \{oceanUniform,swellUniform\} from '\.\/ocean-params\.js';/);
 // The hand-built Frame in the pixels validator must match the struct size or its bind group fails.
 assert.match(fs.readFileSync(new URL('./webgpu.pixels.mjs',import.meta.url),'utf8'),/createBuffer\(\{size:448,/);
});

test('swell uniform packing matches the shared table and the deep-water dispersion the shader uses',()=>{
 const u=swellUniform();assert.equal(u.length,24);
 SWELL.forEach((w,i)=>{const k=Math.hypot(u[i*4],u[i*4+1]);assert(Math.abs(k-waveNumber(w))<1e-6);
  assert(Math.abs(u[i*4]/k-w.direction[0])<1e-6&&Math.abs(u[i*4+1]/k-w.direction[1])<1e-6);assert(Math.abs(Math.hypot(...w.direction)-1)<1e-9);
  assert(Math.abs(u[i*4+2]-w.amplitude)<1e-6);assert(Math.abs(u[16+i]-angularFrequency(w))<1e-5);assert(Math.abs(u[20+i]-w.steepness)<1e-6);
  assert(Math.abs(angularFrequency(w)-Math.sqrt(9.80665*k))<1e-3,'speed is the deep-water phase speed');});
 assert.deepEqual(oceanUniform(),[1,OCEAN_DEFAULTS.steepness,OCEAN_DEFAULTS.coastX,0]);assert.equal(oceanUniform({enabled:false})[0],0);
 // Height is bounded by the amplitude sum and the analytic slope matches a finite difference.
 const total=SWELL.reduce((a,w)=>a+w.amplitude,0);
 for(const [t,x,y]of [[0,0,0],[12.5,300,-80],[61,-4200,950]]){const h=swellHeight(t,x,y);assert(Math.abs(h)<=total+1e-9);
  const e=.01,[sx,sy]=swellSlope(t,x,y);assert(Math.abs(sx-(swellHeight(t,x+e,y)-swellHeight(t,x-e,y))/(2*e))<1e-4);assert(Math.abs(sy-(swellHeight(t,x,y+e)-swellHeight(t,x,y-e))/(2*e))<1e-4);}
 // Waves travel: the crest of the longest wave moves at c = omega / k.
 const w=SWELL[0],c=angularFrequency(w)/waveNumber(w),one=[w];const d=w.direction;
 assert(Math.abs(swellHeight(0,0,0,one)-swellHeight(10,10*c*d[0],10*c*d[1],one))<1e-9);
});

// CPU twin of oceanHit's ray/sphere root (same expressions), to check horizon and curvature behaviour.
function seaHit(eyeY,rayY){const R=6371000,h=eyeY,b=rayY*(R+h),c=h*(2*R+h),disc=b*b-c;return rayY>=0||h<=0||disc<0?-1:c/(-b+Math.sqrt(disc));}
test('sea intersection curves with Earth radius: rays above the dip miss, steep rays match the flat plane',()=>{
 for(const h of [500,5000,11000]){const dip=Math.acos(6371000/(6371000+h));
  assert.equal(seaHit(h,-Math.sin(dip*.9)),-1,'just above the geometric horizon misses');
  const t=seaHit(h,-Math.sin(dip*1.1));assert(t>0&&t<Math.sqrt(2*6371000*h)*1.05,'just below hits near the horizon distance');
  const steep=seaHit(h,-.5);assert(steep>h/.5&&(steep-h/.5)/(h/.5)<.005,'steep rays agree with y = 0, slightly further as the sea curves away');}
 assert.equal(seaHit(-1,-.5),-1,'below sea level never shades');
});

test('droneship builds with sane bounds, a landing target on the deck and no stray names',()=>{
 const ship=createDroneship();ship.updateMatrixWorld(true);const box=new T.Box3().setFromObject(ship),s=box.getSize(new T.Vector3());
 assert(Math.abs(s.x-DRONESHIP.length)<DRONESHIP.length*.05,`length ${s.x}`);assert(Math.abs(s.z-(DRONESHIP.beam+2*DRONESHIP.wing))<1,`beam ${s.z}`);
 assert(box.min.y<-DRONESHIP.draft+.5&&box.min.y>-DRONESHIP.draft-.5,'keel at the draft');assert(box.max.y<DRONESHIP.depth-DRONESHIP.draft+8,'only low superstructure');
 const target=ship.getObjectByName('landing-target'),deckY=ship.userData.deckHeight;assert(target);
 const tb=new T.Box3().setFromObject(target);assert(tb.min.y>=deckY-1e-6&&tb.max.y<deckY+.1,'target sits on the deck');assert(tb.getSize(new T.Vector3()).x>=2*DRONESHIP.targetRadius-1e-6);
 let meshes=0;ship.traverse(o=>{if(o.isMesh){meshes++;const p=o.geometry.attributes.position.array;assert(p.every(Number.isFinite),o.name);}});assert(meshes>8&&meshes<40,`${meshes} meshes`);
});

test('poseDroneship applies heave, pitch and roll to the motion node only',()=>{
 const ship=createDroneship();ship.position.set(1000,0,-2000);ship.rotation.y=.3;
 poseDroneship(ship,{heave:.8,pitch:.05,roll:.03});ship.updateMatrixWorld(true);
 assert.deepEqual(ship.position.toArray(),[1000,0,-2000],'placement untouched');assert.equal(ship.rotation.y,.3);
 const m=ship.userData.motion,bow=new T.Vector3(40,0,0).applyMatrix4(m.matrix),stbd=new T.Vector3(0,0,20).applyMatrix4(m.matrix);
 assert(bow.y>.8,'positive pitch raises the bow');assert(stbd.y<.8,'positive roll lowers starboard');assert.equal(m.position.y,.8);
 poseDroneship(ship,{});assert.equal(m.position.y,0);assert.equal(m.rotation.x,0);
 // Swell-driven motion stays small and is ballast-damped relative to the surface slope.
 let maxPitch=0,maxRoll=0,maxHeave=0;for(let t=0;t<120;t+=.5){const d=droneshipMotion(t,{east:60000,north:-20000,heading:.4});maxPitch=Math.max(maxPitch,Math.abs(d.pitch));maxRoll=Math.max(maxRoll,Math.abs(d.roll));maxHeave=Math.max(maxHeave,Math.abs(d.heave));}
 assert(maxHeave>.05&&maxHeave<2,`heave ${maxHeave}`);assert(maxPitch>1e-4&&maxPitch<.06,`pitch ${maxPitch}`);assert(maxRoll>1e-4&&maxRoll<.08,`roll ${maxRoll}`);
});
