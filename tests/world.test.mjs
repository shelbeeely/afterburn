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
// The shadow map once covered only +-150 m around the pad (nothing beyond cast shadows) and was
// redrawn every frame. It now follows the camera's view and redraws only when its fit moves, while
// the vehicle or debris is low, plus one clearing redraw.
test('sun shadow redraws only when its camera fit moves or the vehicle is near the ground',()=>{
 const src=fs.readFileSync(new URL('../dist/app.js',import.meta.url),'utf8');
 assert.match(src,/const refit=fitSunShadow\(sun,sky\.uniforms\.sunDirection\.value,camera\.position,look,shadowFit\);if\(refit\|\|shadowLive\|\|shadowWasLive\)sun\.shadow\.needsUpdate=true;/);
 assert.doesNotMatch(src,/if\(running&&flight\.phase!=='loading'\)sun\.shadow\.needsUpdate=true;/);
 assert.doesNotMatch(src,/left:-150,right:150/,'no fixed pad-only frustum');
});
test('camera-fitted shadow focus stays near the view and snaps to whole texels',async()=>{
 const {shadowFocus,snapToTexels,fitSunShadow,SUN_SHADOW}=await import('../dist/sun-shadow.js');
 const cam=new T.Vector3(180,20,330),look=new T.Vector3(0,40,0),f=shadowFocus(cam,look);
 assert.equal(f.y,0);assert(f.distanceTo(new T.Vector3(cam.x,0,cam.z))<=SUN_SHADOW.halfSize*.8+1e-6,'camera foreground inside the map');
 const sun=new T.Vector3(-.45,.65,-.5),texel=2*SUN_SHADOW.halfSize/2048,a=snapToTexels(f,sun,texel),b=snapToTexels(f.clone().add(new T.Vector3(texel*.2,0,0)),sun,texel);
 assert(a.distanceTo(b)<texel*.75,'sub-texel motion does not move the frustum');
 const light=new T.DirectionalLight();light.shadow.mapSize.set(2048,2048);const state={};
 assert(fitSunShadow(light,sun,cam,look,state));assert(!fitSunShadow(light,sun,cam,look,state),'no refit without movement');
 assert(fitSunShadow(light,sun,new T.Vector3(400,20,330),look,state),'refit when the view moves');
 assert(light.target.position.distanceTo(new T.Vector3(400,0,330))<SUN_SHADOW.halfSize,'map follows the camera beyond the old pad box');
});
