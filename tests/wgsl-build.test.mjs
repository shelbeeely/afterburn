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
