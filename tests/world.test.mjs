import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';
import * as T from '../dist/vendor/three.webgpu.js';import {buildWorld} from '../dist/scene-world.js';
// The lagoon/ocean and their planar reflection were removed to save the mirrored scene render.
// Removing the water meshes alone would have exposed the terrain's -8 m basins and a horizon gap.
test('the world has no water or reflection and no sunken basins where the water was',()=>{
 const scene=new T.Scene(),world=buildWorld(scene);assert.equal(world.waters,undefined);assert.equal(world.waterMaterial,undefined);
 let lowest=Infinity,far=null;scene.traverse(o=>{if(!o.isMesh||!o.geometry?.attributes?.position)return;const p=o.geometry.attributes.position;o.updateMatrixWorld(true);const v=new T.Vector3();
  if(o.geometry.parameters?.width>=100000){far=o;return;}
  if(o.geometry.parameters?.width>=3000)for(let i=0;i<p.count;i++){v.fromBufferAttribute(p,i).applyMatrix4(o.matrixWorld);if(Math.abs(v.x)<9000&&Math.abs(v.z)<9000)lowest=Math.min(lowest,v.y);}});
 assert(lowest>=-4.001,`terrain dips to ${lowest} m`);assert(far,'far ground fills the horizon');
 for(const f of fs.readdirSync(new URL('../dist/',import.meta.url)).filter(f=>f.endsWith('.js')))assert.doesNotMatch(fs.readFileSync(new URL('../dist/'+f,import.meta.url),'utf8'),/planar-reflection|PlanarReflection/,f);
 assert.doesNotMatch(fs.readFileSync(new URL('../dist/gpu/final.wgsl',import.meta.url),'utf8'),/planarReflection/);
});
