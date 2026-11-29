import * as THREE from './vendor/three.webgpu.js';
// Keep the nozzle path open: a solid launch-mount box enclosed the ignition flame.
export function launchPad(scene,concrete,dark){
 const group=new THREE.Group();scene.add(group);
 function box(w,h,d,x,y,z,material){const m=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),material);m.position.set(x,y,z);m.castShadow=m.receiveShadow=true;group.add(m);return m;}
 // Two decks leave a 24 m wide flame channel through the pad.
 for(const side of [-1,1])box(63,2,150,side*43.5,2,0,concrete);
 for(const x of [-5.5,5.5])for(const z of [-5,5])box(1,7,1,x,6,z,dark);
 for(const z of [-5.5,5.5])box(13,1,1,0,9,z,dark);
 // Trench walls, rather than an opaque block in the exhaust path.
 for(const x of [-13,13])box(2,5,65,x,4,-40,dark);
 return group;
}
