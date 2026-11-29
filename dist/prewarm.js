import {engineState} from './engine.js';
// Draw the real pipelines behind the opaque transition, without advancing the flight.
export async function prewarmLaunch({renderer,target,scene,camera,fleet,flight,post,padSmoke,pools,compositor,twilight,failureFx}){
 if(!renderer.compileAsync)return;
 await Promise.all([fleet.ready,padSmoke.ready,failureFx?.ready,post.uniforms.detailVolume.value.userData?.ready]);
 if(failureFx?.volumeError)throw new Error('Fire simulation could not load. Reload to retry.');
 fleet.prepareDamage?.();
 failureFx?.prepareVehicle(fleet);
 padSmoke.fitDevice?.(renderer.backend.device.limits.maxTextureDimension3D);
 post.uniforms.smokeFrames.value=padSmoke.bank?.frames??1;post.uniforms.smokeSeconds.value=padSmoke.bank?.seconds??18;
 renderer.setRenderTarget(target);if(fleet.falconModel){for(let level=0;level<3;level++){fleet.falconModel.setDetail(level);await renderer.compileAsync(scene,camera);renderer.render(scene,camera);}}await renderer.compileAsync(scene,camera);
 renderer.render(scene,camera);renderer.setRenderTarget(null);
 post.uniforms.eye.value.copy(camera.position);camera.updateMatrixWorld();
 fleet.update(flight,camera,0,twilight);
 try{
  for(const e of fleet.exhausts){const profile=e.sideIndex===undefined?fleet.definition.stages[e.stageIndex].engine:fleet.definition.sides[e.sideIndex].engine;e.update(engineState(101325,3,1,true,profile),camera,3,twilight);}
  // Exercise density, lighting and particle branches as well as the emissive pass.
  if(!padSmoke.bank){padSmoke.bytes.fill(64);padSmoke.texture.needsUpdate=true;}post.uniforms.smokeFrame.value=(padSmoke.bank?.frames??1)*.5;post.uniforms.smokeOpacity.value=1;post.uniforms.engineGlow.value=1;
  for(const pool of pools){pool.life[0]=1;pool.opacity[0]=.5;pool.p.set([0,30,0]);pool.sizes[0]=8;pool.colors.set([1,.6,.3]);}
  fleet.fractures?.preview();await renderer.compileAsync(scene,camera);failureFx?.preview();compositor.render(scene,camera,performance.now(),null);await renderer.backend.device.queue.onSubmittedWorkDone();
 }finally{
  fleet.fractures?.resetPreview();failureFx?.reset();padSmoke.reset();post.uniforms.smokeFrame.value=0;post.uniforms.smokeOpacity.value=padSmoke.opacity;for(const pool of pools)pool.clear();post.uniforms.engineGlow.value=0;fleet.update(flight,camera,0,twilight);
 }
 // Finish on the restored idle scene; no warmup plume survives the fade-in.
 compositor.render(scene,camera,performance.now(),null);await renderer.backend.device.queue.onSubmittedWorkDone();
}
