import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
const load=n=>JSON.parse(fs.readFileSync(new URL('../dist/gpu/'+n+'.json',import.meta.url),'utf8'));
// The GLSL->WGSL transpiler once emitted `vec3f(/* unsupported texture op: textureSize */)`,
// a zero vector. bankUV() then clamped every steam lookup to +-infinity, so the main view
// sampled one atlas corner instead of the offline Mantaflow steam bank.
test('compiled WGSL modules contain no untranslated GLSL operations',()=>{
 for(const name of ['volume','exhaust']){const {code}=load(name);assert.doesNotMatch(code,/unsupported/,name);assert.doesNotMatch(code,/\btextureSize\b/,name);}
});
test('steam bank atlas lookups derive their tile size from the bound texture',()=>{
 const {code}=load('volume');const calls=[...code.matchAll(/bankUV\(([^;]*?)\/ vec3f\( 2\., 3\., 2\. \)/g)].map(m=>m[1]);
 assert(calls.length>=4,'expected density and light bank lookups');
 for(const c of calls)assert.match(c,/textureDimensions\((smokeVolume|smokeLight), 0\)/);
});
// The light cache once used raw texture density (missing cloudDensity's 2.4 gain), so clouds
// self-shadowed ~2.4x too weakly, and stored tau/12 linearly in RGBA8 (~20 visible levels).
test('light-cache extinction and encoding match the view march',async()=>{
 const atmo=fs.readFileSync(new URL('../dist/atmosphere.js',import.meta.url),'utf8');
 const light=fs.readFileSync(new URL('../dist/gpu/density-light.wgsl',import.meta.url),'utf8');
 const {LIGHT_CLOUD_SIGMA}=await import('../dist/webgpu-pipeline.js');
 const gain=Number(/float cloudDensity\(vec3 p\)\{[^}]*\*([\d.]+);\}/.exec(atmo)[1]);
 const sigma=Number(/sigma=smoke\?\.14:([\d.]+);/.exec(atmo)[1]);
 assert(Math.abs(LIGHT_CLOUD_SIGMA-sigma*gain)<1e-9,'cloud light sigma must equal view sigma x density gain');
 assert.match(light,/sqrt\(min\(16\.,optical\)\/16\.\)/);assert.match(light,/sqrt\(min\(16\.,engine\)\/16\.\)/);
 assert.match(atmo,/optical=cached\.r\*cached\.r\*16\./);assert.match(atmo,/cached\.g\*cached\.g\*16\./);
 const {code}=load('volume');assert.match(code,/\( cached\.r \* cached\.r \) \* 16\./);
});
// Thick steam/cloud looked flat grey: only single scattering plus a weak .2 multiple term,
// and engine light crossed steam with 35% of its optical depth (tinting the whole bank).
test('volume lighting uses multiple-scattering octaves and full engine-light extinction',()=>{
 const atmo=fs.readFileSync(new URL('../dist/atmosphere.js',import.meta.url),'utf8');
 assert.match(atmo,/multiple=\.5\*exp\(-optical\*\.5\)[^;]*\+\.25\*exp\(-optical\*\.25\)[^;]*\+\.125\*exp\(-optical\*\.125\);/);
 assert.match(atmo,/engineDepth=cached\.g\*cached\.g\*16\.\*smokeOpacity;/);assert.doesNotMatch(atmo,/\*\.35\*smokeOpacity/);
});
// exp(-|raw depth delta|*3000) on standard perspective depth (near 1, far 200 km) weighted a
// 1 km rocket against the sky at ~0.05 and at 10 km ~0.74, so clouds bled over silhouettes.
test('volume upsampling weights neighbours by relative linear depth with a nearest fallback',()=>{
 const f=fs.readFileSync(new URL('../dist/gpu/final.wgsl',import.meta.url),'utf8');
 assert.doesNotMatch(f,/\*3000\./);assert.match(f,/fn linearDepth\(d:f32\)->f32/);
 assert.match(f,/exp\(-relative\*8\.\)/);assert.match(f,/select\(nearest,sum\/max\(weights,1\.e-6\),weights>\.02\)/);
 const raw=z=>(1/1-1/z)/(1/1-1/200000),rel=(a,b)=>Math.abs(a-b)/Math.min(a,b);
 assert(Math.exp(-Math.abs(raw(10000)-1)*3000)>.7,'documented old leak');assert(Math.exp(-rel(10000,1e7)*8)<1e-3);
});
// Shock cells were a fixed 2.4-6.4 m whatever the nozzle, still drawn in vacuum, and
// over-expanded sea-level jets never necked. Keep the pressure-driven structure.
test('exhaust shock cells scale with the jet and need ambient air; over-expanded jets neck',async()=>{
 const src=fs.readFileSync(new URL('../dist/exhaust.js',import.meta.url),'utf8');
 assert.match(src,/cellLength=clamp\(1\.22\*2\.\*nozzleRadius\*matched\*sqrt\(max\(\.25,exitMach\*exitMach-1\.\)\)/);
 assert.match(src,/neck=pressureRatio<1\.\?mix\(1\.,matched/);assert.match(src,/smoothstep\(\.02,\.25,ambient\)/);
 const {code,fields}=load('exhaust');for(const n of ['exitMach','ambient'])assert(fields.some(f=>f.name===n),n);assert.match(code,/uniforms\.ambient/);
 const {engineState}=await import('../dist/engine.js');const {FLEET}=await import('../dist/fleet-data.js');
 const e=engineState(FLEET[0].stages?.[0]?.engine??FLEET[0].engine,1,101325);assert(Number.isFinite(e.exitMach)&&e.exitMach>1,'engine state supplies exit Mach');
});
// The failure bake has axis-aligned wavelet-turbulence streaks and late smoke fills its solver
// box; sampled directly they rendered as straight horizontal/vertical spikes and flat box sides.
test('failure fluid lookups are noise-warped and eroded near the solver walls',()=>{
 const f=fs.readFileSync(new URL('../dist/gpu/failure.wgsl',import.meta.url),'utf8');
 assert.match(f,/@binding\(4\) var detail:texture_3d<f32>;/);assert.match(f,/let warped=uv\+\(n\.rgb-\.5\)\*\.05;/);
 assert.match(f,/bankUV\(warped,frame\)/);assert.match(f,/bankUV\(warped,min\(11\.,floor\(frame\)\+1\.\)\)/);assert.doesNotMatch(f,/smoothstep\(0\.,\.08,/);
 const p=fs.readFileSync(new URL('../dist/webgpu-pipeline.js',import.meta.url),'utf8');assert.match(p,/\{binding:4,resource:this\.texture3D\(u\.detailVolume\.value\)\},\{binding:5,resource:this\.sampler\}/);
});
