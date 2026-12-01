import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as THREE from '../dist/vendor/three.webgpu.js';
import {weatherPresets,skyParameters,skyPresetIndex,skyUniforms,SKY_MODEL} from '../dist/atmosphere.js';
const read=f=>fs.readFileSync(new URL('../dist/'+f,import.meta.url),'utf8');
const luts=read('gpu/sky-luts.wgsl'),final=read('gpu/final.wgsl'),pipeline=read('webgpu-pipeline.js');
const fields=(code)=>code.match(/struct Atmo\s*\{([^}]*)\}/)[1].replace(/\/\/[^\n]*/g,'').split(/[,;\n]/).map(s=>s.trim()).filter(Boolean).map(s=>s.split(':')[0].trim());

test('every weather preset maps to aerosol density, Mie g, ozone and a radiance gain',()=>{
  for(const w of weatherPresets){const p=skyParameters(w);
    assert(Math.abs(p.aerosol-w.haze*SKY_MODEL.aerosolColumn)<1e-12,w.name+': aerosol extinction follows the preset haze');
    assert(p.mieG>.6&&p.mieG<.9,w.name+': forward-scattering aerosol phase');
    assert(p.aerosolAlbedo>.85&&p.aerosolAlbedo<=1,w.name);assert(p.ozone>.5&&p.ozone<2,w.name);assert(p.gain>0,w.name);
    assert.equal(p.tint.length,3);for(const t of [p.tint,p.tintTop])assert(t.length===3&&t.every(v=>v>=.5&&v<=1.6),w.name+': tint only nudges the physical sky');}
  const by=n=>skyParameters(weatherPresets.find(w=>w.name===n));
  assert(by('marine layer').aerosol>by('clear afternoon').aerosol,'marine layer is hazier');
  assert(by('night').gain<by('clear afternoon').gain*.2,'night sky stays dark');
  assert(by('twilight').ozone>=by('clear afternoon').ozone,'ozone keeps the twilight zenith blue');
  const clear=by('clear afternoon');assert(clear.tintTop[2]>clear.tintTop[0],'clear zenith keeps its deep blue');assert(skyParameters({}).tint.every(v=>v===1),'no preset colours, no tint');
  const marine=by('marine layer').tintTop;assert(marine[2]<marine[0],'grey marine horizon desaturates the blue');
});

test('the pipeline recognises each preset from its composite colours',()=>{
  weatherPresets.forEach((w,i)=>{const top=new THREE.Color().setHex(w.top).getHex(),horizon=new THREE.Color().setHex(w.horizon).getHex();assert.equal(skyPresetIndex(top,horizon),i,w.name);});
  assert.equal(skyPresetIndex(0x123456,0x654321),-1);
  const fallback=skyParameters({haze:3e-4});assert(Math.abs(fallback.aerosol-3e-4*SKY_MODEL.aerosolColumn)<1e-12);
});

test('Atmo uniforms pack the camera altitude, normalised sun and spectral aerosol',()=>{
  const p=skyParameters(weatherPresets[1]),a=skyUniforms(p,{sunDirection:[0,2,0],sunColor:[1,.5,.25],altitude:123456,aerosolHeight:1500});
  assert.equal(a.length,fields(luts).length*4,'one vec4 per struct field');
  assert.deepEqual([...a.subarray(0,4)].map(v=>+v.toFixed(3)),[0,1,0,123456]);
  assert(Math.abs(a[8]-p.aerosol*p.aerosolAlbedo)<1e-9&&Math.abs(a[9]-p.aerosol)<1e-9&&a[10]===1500&&Math.abs(a[11]-p.mieG)<1e-6);
  const l=.2126+.7152*.5+.0722*.25;assert(Math.abs(a[16]-l*p.gain)<1e-5&&a[16]===a[18],'neutral sun of the preset brightness x gain (LUTs redden it)');
  assert.equal(a[23],SKY_MODEL.planetRadius);assert.equal(a[27],SKY_MODEL.thickness);
  assert(a[30]>a[29]&&a[29]>a[28]&&Math.abs(a[29]-1)<1e-6,'aerosol scatters blue more than red (Angstrom)');
  assert(a[6]>a[5]&&a[5]>a[4],'Rayleigh scattering rises toward blue');
});

test('LUT shader entry points, sizes and the shared struct',()=>{
  for(const e of ['transmittanceLUT','multiScatterLUT','skyViewLUT'])assert.match(luts,new RegExp('@compute @workgroup_size\\(8,8\\) fn '+e+'\\('),e);
  assert.deepEqual(fields(luts),fields(final),'final.wgsl mirrors the Atmo struct');
  assert.deepEqual(fields(luts),['sun','rayleigh','mie','ozone','light','ground','tint','aerosol','tintTop']);
  for(const [name,size,groups] of [['sky-transmittance','[256,64]','(32,8)'],['sky-multiscatter','[32,32]','(4,4)'],['sky-view','[192,108]','(24,14)']]){assert(pipeline.includes("lut('"+name+"',"+size+")"),name);assert(pipeline.includes('dispatchWorkgroups'+groups),name+' dispatch covers the texture');}
  assert(pipeline.includes('size:144')&&pipeline.includes("this.profiler.pass('sky-view')")&&pipeline.includes("this.profiler.pass('sky-luts')"),'GPU timer entries for the sky passes');
  assert(/key!==this\.skyKey/.test(pipeline),'transmittance/multiple-scattering LUTs rebuild only when the atmosphere changes');
  assert(/altitude:camera\.position\.y/.test(pipeline),'sky follows the camera altitude');
});

test('composite keeps sky/haze signatures and drives them by camera altitude',()=>{
  assert.match(final,/fn sky\(ray:vec3f\)->vec3f\{/);assert.match(final,/fn hazeTransmittance\(ray:vec3f,distance:f32\)->f32\{/);assert.match(final,/fn hazeColor\(ray:vec3f\)->vec3f\{/);
  for(const b of [15,16,17])assert.match(final,new RegExp('@binding\\('+b+'\\)'));
  for(const b of [15,16,17])assert(pipeline.includes('{binding:'+b+',resource:'),'composite bind group has binding '+b);
  const sky=final.slice(final.indexOf('fn skyAltitude'),final.indexOf('fn flow('));
  assert(sky.includes('u.eyeTime.y')&&!sky.includes('sunColorHigh'),'no vehicle-altitude darkening; camera altitude only');
  assert(!/u\.top\.rgb|u\.horizon\.rgb/.test(final.slice(final.indexOf('fn sky('),final.indexOf('fn flow('))),'gradient sky removed');
});
