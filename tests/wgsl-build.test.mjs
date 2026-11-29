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
