// Sun shadow map fitted to what the camera is looking at, instead of a fixed box around the pad.
// The focus is a ground point between the camera and its look target; the orthographic shadow
// frustum is centred there and snapped to whole shadow texels in light space so edges do not crawl
// as the camera moves. Returns whether the map needs redrawing.
import * as THREE from './vendor/three.webgpu.js';
export const SUN_SHADOW={halfSize:450,depth:4000,distance:1800};
const lightRight=new THREE.Vector3(),lightUp=new THREE.Vector3(),focus=new THREE.Vector3();

export function shadowFocus(cameraPosition,look,out=new THREE.Vector3()){
 // Weight toward the look target but keep the foreground near the camera inside the map.
 out.copy(look).lerp(cameraPosition,.35);out.y=0;
 const reach=SUN_SHADOW.halfSize*.8,dx=out.x-cameraPosition.x,dz=out.z-cameraPosition.z,d=Math.hypot(dx,dz);
 if(d>reach){out.x=cameraPosition.x+dx/d*reach;out.z=cameraPosition.z+dz/d*reach;}
 return out;
}
export function snapToTexels(center,sunDirection,texel,out=new THREE.Vector3()){
 const dir=sunDirection.clone().normalize();
 lightRight.set(0,1,0).cross(dir);if(lightRight.lengthSq()<1e-6)lightRight.set(1,0,0);lightRight.normalize();
 lightUp.copy(dir).cross(lightRight).normalize();
 const r=Math.round(center.dot(lightRight)/texel)*texel,u=Math.round(center.dot(lightUp)/texel)*texel,f=center.dot(dir);
 return out.copy(lightRight).multiplyScalar(r).addScaledVector(lightUp,u).addScaledVector(dir,f);
}
export function fitSunShadow(sun,sunDirection,cameraPosition,look,state={}){
 const size=sun.shadow.mapSize.x,texel=2*SUN_SHADOW.halfSize/size;
 shadowFocus(cameraPosition,look,focus);const center=snapToTexels(focus,sunDirection,texel);
 const moved=!state.center||state.center.distanceTo(center)>texel*.5||!state.sun||state.sun.distanceTo(sunDirection)>1e-4;
 if(moved){
  const cam=sun.shadow.camera,h=SUN_SHADOW.halfSize;Object.assign(cam,{left:-h,right:h,top:h,bottom:-h,near:1,far:SUN_SHADOW.depth});cam.updateProjectionMatrix();
  sun.target.position.copy(center);sun.position.copy(center).addScaledVector(sunDirection.clone().normalize(),SUN_SHADOW.distance);
  sun.target.updateMatrixWorld();sun.updateMatrixWorld();state.center=center.clone();state.sun=sunDirection.clone();
 }
 return moved;
}
