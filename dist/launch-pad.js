import * as THREE from './vendor/three.webgpu.js';
import {concreteMaterial,paintedSteelMaterial,bareSteelMaterial,rubberMaterial,gratingMaterial,refractoryMaterial} from './pad-materials.js';
// Launch pad at real scale: two bevelled concrete decks either side of an open 24 m flame channel,
// a steel launch mount, trench walls lined with darker refractory concrete, deluge pipes, edge
// kerbs and guard rails. Keep the nozzle path open: a solid launch-mount box enclosed the ignition
// flame. Dimensions are representative of large pads, not a survey of a specific site.

// Box with rounded (bevelled) edges so edges catch highlights instead of reading as CG primitives.
export function bevelBox(w,h,d,r=.08,segments=2){
 r=Math.min(r,w*.45,h*.45,d*.45);const s=new THREE.Shape(),x=w/2-r,z=d/2-r;
 s.moveTo(-x,-z);s.lineTo(x,-z);s.lineTo(x,z);s.lineTo(-x,z);s.lineTo(-x,-z);
 const g=new THREE.ExtrudeGeometry(s,{depth:h-2*r,bevelEnabled:true,bevelThickness:r,bevelSize:r,bevelSegments:segments,curveSegments:1});
 g.rotateX(-Math.PI/2);g.translate(0,-(h-2*r)/2,0);g.computeVertexNormals();return g;
}

export function launchPad(scene,concrete=concreteMaterial(),steel=paintedSteelMaterial(0x6d7276,{rust:.35,gloss:.5}),{bare=bareSteelMaterial(),rubber=rubberMaterial(),grating=gratingMaterial(),refractory=refractoryMaterial()}={}){
 const group=new THREE.Group();scene.add(group);
 // Static parts are merged per material: a few draw calls instead of hundreds.
 const batches=new Map(),placement=new THREE.Matrix4();
 function add(geometry,material,x,y,z){placement.makeTranslation(x,y,z);const g=(geometry.index?geometry.toNonIndexed():geometry).applyMatrix4(placement);g.deleteAttribute('uv');if(!batches.has(material))batches.set(material,[]);batches.get(material).push(g);}
 const box=(w,h,d,x,y,z,material,r=.06)=>add(bevelBox(w,h,d,r),material,x,y,z);
 const pipe=(radius,length,x,y,z,material,axis='z')=>{const g=new THREE.CylinderGeometry(radius,radius,length,12,1);if(axis==='z')g.rotateX(Math.PI/2);else if(axis==='x')g.rotateZ(Math.PI/2);return add(g,material,x,y,z);};
 // Two decks leave a 24 m wide flame channel through the pad.
 for(const side of [-1,1]){
  box(63,2,150,side*43.5,2,0,concrete,.25);
  // Raised kerb along the channel edge, guard rail and deluge headers.
  box(.6,.5,150,side*12.3,3.25,0,concrete,.1);
  for(let z=-72;z<=72;z+=3)box(.08,1.1,.08,side*13.1,3.55,z,bare,.02);
  pipe(.04,150,side*13.1,4.05,0,bare);pipe(.04,150,side*13.1,3.6,0,bare);
  pipe(.3,150,side*14.2,3.3,0,steel);pipe(.18,150,side*15.1,3.18,0,bare);
  for(let z=-70;z<=70;z+=10)box(.9,.5,.4,side*14.2,3.25,z,steel,.04);
  // Cable trays and service vaults on the deck.
  box(1.2,.25,90,side*22,3.12,-10,grating,.03);
  for(const z of [-50,-20,25,55])box(3,.18,3,side*30,3.06,z,steel,.05);
 }
 // Launch mount: four steel pedestals with hold-down fittings and ring beams.
 for(const x of [-5.5,5.5])for(const z of [-5,5]){
  box(1,7,1,x,6,z,steel,.05);
  box(1.6,.4,1.6,x,2.7,z,steel,.05);
  box(.7,.5,.7,x,9.6,z,steel,.04);
  box(.5,.18,.5,x,9.95,z,rubber,.03);
 }
 for(const z of [-5.5,5.5])box(13,1,1,0,9,z,steel,.06);
 for(const x of [-5.5,5.5])box(.6,.6,11,x,8.7,0,steel,.05);
 // Umbilical hose bundle from the mount to the deck.
 for(let i=0;i<3;i++)pipe(.12,9.5,-7+i*.3,3.4,-8.5,rubber);
 // Trench walls, lined with darker refractory concrete, rather than an opaque block in the exhaust path.
 for(const x of [-13,13]){box(2,5,65,x,4,-40,refractory,.12);box(.3,4.6,64,x-Math.sign(x)*1.1,3.8,-40,refractory,.05);}
 for(const [material,list] of batches){
  let count=0;for(const g of list)count+=g.attributes.position.count;
  const position=new Float32Array(count*3),normal=new Float32Array(count*3);let o=0;
  for(const g of list){position.set(g.attributes.position.array,o*3);normal.set(g.attributes.normal.array,o*3);o+=g.attributes.position.count;g.dispose();}
  const merged=new THREE.BufferGeometry();merged.setAttribute('position',new THREE.BufferAttribute(position,3));merged.setAttribute('normal',new THREE.BufferAttribute(normal,3));merged.computeBoundingSphere();
  const mesh=new THREE.Mesh(merged,material);mesh.castShadow=mesh.receiveShadow=true;group.add(mesh);
 }
 return group;
}
