import {positionPad} from './world-frame.js';
import * as THREE from './vendor/three.webgpu.js';
import {positionWorld,mix,color,mx_fractal_noise_float,mx_noise_float,mx_worley_noise_float,bumpMap,cameraPosition,smoothstep,clamp,float,vec3,uniform,texture3D,exp,max,normalize} from './vendor/three.tsl.js';
import {launchPad} from './launch-pad.js';
import {loadGantry} from './pad-gantry.js';
import {foliageCards} from './foliage-cards.js';
import {satelliteTerrain} from './satellite-terrain.js';
import {createEarth} from './earth.js';
import {concreteMaterial,paintedSteelMaterial,whitePaintMaterial,bareSteelMaterial,asphaltMaterial,claddingMaterial} from './pad-materials.js';
function rngSeed(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};}
export function buildWorld(scene,{decodeImage=null}={}){
const satellite=satelliteTerrain({decode:decodeImage});const earth=createEarth(scene,{satellite,decode:decodeImage});
const before=new Set(scene.children);
function noise(x,z){return Math.sin(x*.013+Math.sin(z*.009))*Math.cos(z*.017)*.5+Math.sin(x*.053+z*.039)*.18;}
// Dry coastal land everywhere: the former lagoon and ocean basins were removed with the
// planar reflection, so the terrain must not keep their sunken floors.
function surface(x,z){return Math.max(-4,1+noise(x,z)*2+Math.sin(x*.0008+z*.0004)*2);}
// Coastal terrain and scrubland horizon.
const geo=new THREE.PlaneGeometry(18000,18000,200,200);geo.rotateX(-Math.PI/2);const a=geo.attributes.position,col=[];const r0=rngSeed(123);
for(let i=0;i<a.count;i++){const x=a.getX(i),z=a.getZ(i);a.setY(i,surface(x,z));const wet=noise(x*.3,z*.3),c=new THREE.Color().setHSL(.19+wet*.04,.14+wet*.06,.16+r0()*.08);col.push(c.r,c.g,c.b);}geo.setAttribute('color',new THREE.Float32BufferAttribute(col,3));geo.computeVertexNormals();/* Florida coastal ground, built in layers:
   landscape (~300 m) patches of scrub, dry grass, sand and damp soil; meso (~30 m) variation; bush
   clumps (~3 m, cellular noise) with dark gaps where shrubs shade each other; fine grain faded with
   distance so it does not shimmer. Colours are authored approximations, not a photo scan. */
const terrainMaterial=new THREE.MeshStandardNodeMaterial({roughness:.95});terrainMaterial.name="terrain";
{const P=positionPad.mul(vec3(1,0,1));
 const macro=mx_fractal_noise_float(P.mul(.0035),4),meso=mx_fractal_noise_float(P.mul(.03),3),fine=mx_fractal_noise_float(P.mul(.22),2);
 const clump=mx_worley_noise_float(P.mul(.38)),far=clamp(positionWorld.distance(cameraPosition).div(420),0,1),near=float(1).sub(far);
 const scrub=smoothstep(-.4,.08,macro.add(meso.mul(.45))),sand=smoothstep(.32,.62,macro.mul(-.9).add(meso.mul(.55)).add(fine.mul(.15))),damp=smoothstep(.25,.55,meso.mul(-1).add(macro.mul(.3)));
 const grass=mix(color(0x58593a),color(0x6f6c45),fine.mul(.5).add(.5)),bush=mix(color(0x1c2615),color(0x34401f),meso.mul(.5).add(.5));
 /* canopy mottling (~12 m): crowns and shadowed hollows of scrub, visible from hundreds of metres */
 const canopy=mx_fractal_noise_float(P.mul(.085),3);
 let ground=mix(grass,bush,scrub);ground=mix(ground,color(0x3b3627),damp.mul(.55));ground=mix(ground,mix(color(0xa89a74),color(0xc2b48e),fine.mul(.5).add(.5)),sand);
 /* clump shading: gaps between shrubs are darker (self-shadowing), strongest in scrub */
 const gaps=mix(float(1),smoothstep(0.,.55,clump).mul(.55).add(.55),scrub.mul(near.mul(.7).add(.3)));
 const grain=mix(float(1),mx_noise_float(P.mul(2.7),.18,1).mul(mx_noise_float(P.mul(9.5),.08,1)),near);
 const mottle=mix(float(1),smoothstep(-.35,.35,canopy).mul(.55).add(.65),scrub),procedural=ground.mul(gaps).mul(grain).mul(mottle);
 /* Satellite imagery (Sentinel-2, 10-40 m) gives the real layout and colour; the procedural layers add the
    sub-pixel detail a 10 m texel cannot (clump shading, grain), normalised so they modulate rather than
    tint. Water (NDWI) takes the imagery as is, glossy and flat. */
 const water=satellite.water.mul(satellite.coverage),detail=gaps.mul(grain).mul(mottle).div(.82);
 const imagery=mix(satellite.colour.mul(detail),satellite.colour,water);
 terrainMaterial.colorNode=mix(procedural,imagery,satellite.coverage);terrainMaterial.userData.baseColor=terrainMaterial.colorNode;
 terrainMaterial.roughnessNode=mix(mix(float(.97),float(.88),sand),float(.12),water);
 terrainMaterial.normalNode=bumpMap(clump.mul(scrub).mul(.9).add(fine.mul(.35)).add(mx_noise_float(P.mul(2.1),.25,0).mul(near)).mul(float(1).sub(water)),.35);}const terrain=new THREE.Mesh(geo,terrainMaterial);const keep=[];for(let i=0;i<geo.index.count;i+=3){const ids=[geo.index.getX(i),geo.index.getX(i+1),geo.index.getX(i+2)];if(ids.every(j=>Math.abs(a.getX(j))<1400&&a.getZ(j)>-900&&a.getZ(j)<1900))continue;keep.push(...ids);}geo.setIndex(keep);const localGeo=new THREE.PlaneGeometry(3000,3000,256,256);localGeo.rotateX(-Math.PI/2);localGeo.translate(0,0,500);for(let i=0;i<localGeo.attributes.position.count;i++){const v=localGeo.attributes.position;v.setY(i,surface(v.getX(i),v.getZ(i)));}localGeo.computeVertexNormals();const patch=new THREE.Mesh(localGeo,terrainMaterial);patch.receiveShadow=true;scene.add(patch);terrain.receiveShadow=true;scene.add(terrain);
// Low-detail far ground fills the horizon beyond the 18 km terrain; fog blends the seam.
const farGround=new THREE.Mesh(new THREE.PlaneGeometry(160000,160000,1,1),terrainMaterial);farGround.rotation.x=-Math.PI/2;farGround.position.y=-6;scene.add(farGround);
let cardsReady=Promise.resolve(false);const flatGround=[terrain,patch,farGround];
/* Vegetation: instanced shrub clumps near the pad and a mangrove-like canopy belt toward the horizon,
   clustered by a patch field so scrub and open ground alternate. Low-poly jittered domes with colour
   and size variation; authored approximations, not scanned plants. */
{const rv=rngSeed(457),patch=(x,z)=>Math.sin(x*.0061+Math.sin(z*.0043)*1.7)*Math.cos(z*.0057+x*.0011)+Math.sin(x*.021+z*.017)*.35;
 const dome=new THREE.IcosahedronGeometry(1,1),pos=dome.attributes.position;for(let i=0;i<pos.count;i++){const y=pos.getY(i),k=1+(rv()-.5)*.35;pos.setXYZ(i,pos.getX(i)*k,Math.max(-.15,y)*k,pos.getZ(i)*k);}dome.computeVertexNormals();
 const foliage=new THREE.MeshStandardNodeMaterial({roughness:.92,metalness:0});foliage.name="foliage";
 const cards=foliageCards();cardsReady=cards.ready;
 const place=(count,minR,maxR,size,height,threshold,palette,clear,card=false)=>{const mesh=new THREE.InstancedMesh(card?cards.geometry:dome,card?cards.material:foliage,count),m=new THREE.Matrix4(),q=new THREE.Quaternion(),c=new THREE.Color(),variant=new Float32Array(count);let n=0,tries=0;
  while(n<count&&tries<count*40){tries++;const a=rv()*Math.PI*2,r=minR+Math.sqrt(rv())*(maxR-minR),x=Math.cos(a)*r,z=Math.sin(a)*r;if(patch(x,z)<threshold||clear(x,z))continue;
   const w=size*(.55+rv()*.9),h=w*height*(.7+rv()*.6);q.setFromAxisAngle(new THREE.Vector3(0,1,0),rv()*6.28);
   if(card){/* card atlas frames a 2.2 m square with the plant's base 18% up */const sc=w*1.5;m.compose(new THREE.Vector3(x,surface(x,z)-sc*cards.groundV,z),q,new THREE.Vector3(sc,sc*(.85+rv()*.3),sc));variant[n]=Math.floor(rv()*cards.variants);const k=.8+rv()*.4;c.setRGB(k*(.95+rv()*.1),k,k*(.9+rv()*.1));}
   else{m.compose(new THREE.Vector3(x,surface(x,z)-h*.12,z),q,new THREE.Vector3(w,h,w*(.75+rv()*.5)));c.setHex(palette[Math.floor(rv()*palette.length)]).multiplyScalar(.75+rv()*.45);}
   mesh.setMatrixAt(n,m);mesh.setColorAt(n,c);n++;}
  if(card)mesh.geometry=cards.geometry.clone(),mesh.geometry.setAttribute('cardVariant',new THREE.InstancedBufferAttribute(variant,1));
  mesh.count=n;mesh.castShadow=true;mesh.receiveShadow=true;scene.add(mesh);
  /* once the satellite water masks load, drop plants that landed in lagoons or the ocean */
  satellite.ready.then(ok=>{if(!ok)return;const zero=new THREE.Matrix4().makeScale(0,0,0),p=new THREE.Vector3();for(let i=0;i<mesh.count;i++){mesh.getMatrixAt(i,m);p.setFromMatrixPosition(m);if(satellite.waterAt(p.x,p.z)>.5)mesh.setMatrixAt(i,zero);}mesh.instanceMatrix.needsUpdate=true;});
  return mesh;};
 const padClear=(x,z)=>Math.abs(x)<90&&z>-120&&z<200||Math.abs(x+100)<26&&z>-200&&z<1600||Math.abs(z-45)<22&&x>-430&&x<-60||x>-260&&x<-120&&z>-140&&z<-40;
 flatGround.push(place(12000,60,1300,3,.62,-.55,[0x1f2b17,0x2c3a20,0x3a4826,0x46502c,0x2f3a24],padClear,true));
 flatGround.push(place(1400,2500,8500,9,.75,-.05,[0x223019,0x2c3a20,0x354326,0x2a3322],()=>false));}
const concrete=concreteMaterial(),steel=paintedSteelMaterial(0x6d7276,{rust:.35,gloss:.5}),asphalt=asphaltMaterial(),cladding=claddingMaterial();
function box(w,h,d,x,y,z,mat=concrete){const m=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),mat);m.position.set(x,y,z);m.castShadow=true;m.receiveShadow=true;scene.add(m);return m;}
launchPad(scene,concrete,steel);box(20,1,1700,-100,1,680,asphalt);box(320,1,16,-250,1,45,asphalt);
/* Launch tower: NASA LC-39 service structures (real geometry), loaded asynchronously. */
const ready=Promise.all([loadGantry(scene).catch(error=>{console.warn(error.message);return null;}),cardsReady,satellite.ready,earth.ready]).then(([tower])=>tower);
/* Propellant storage as at the real pads: insulated spheres on leg rings (LH2 ~20 m, LOX ~16 m), with a
   girth weld, equator walkway and ladder. */
{const white=whitePaintMaterial(),bare=bareSteelMaterial();
 for(const [x,z,r] of [[-185,-110,10],[-150,-95,8]]){
  const sphere=new THREE.Mesh(new THREE.SphereGeometry(r,64,32),white);sphere.position.set(x,r+5,z);sphere.castShadow=sphere.receiveShadow=true;scene.add(sphere);
  const seam=new THREE.Mesh(new THREE.TorusGeometry(r*1.002,.06,6,96),bare);seam.rotation.x=Math.PI/2;seam.position.copy(sphere.position);scene.add(seam);
  const walk=new THREE.Mesh(new THREE.TorusGeometry(r+.9,.12,6,96),steel);walk.rotation.x=Math.PI/2;walk.position.copy(sphere.position).y+=.9;walk.castShadow=true;scene.add(walk);
  for(let i=0;i<10;i++){const a=i/10*Math.PI*2,leg=new THREE.Mesh(new THREE.CylinderGeometry(.35,.4,r+5,10),steel);leg.position.set(x+Math.cos(a)*r*.82,(r+5)/2,z+Math.sin(a)*r*.82);leg.castShadow=leg.receiveShadow=true;scene.add(leg);}
  const ladder=new THREE.Mesh(new THREE.BoxGeometry(.7,r*2+5,.12),steel);ladder.position.set(x+r+.6,(r*2+5)/2,z);ladder.castShadow=true;scene.add(ladder);}}
box(65,12,28,-220,7,100,cladding);box(35,9,22,-170,5.5,150,cladding);

const practicalLights=[-35,25].map(x=>{const l=new THREE.PointLight(0xffd1a0,0,160);l.position.set(x,25,25);scene.add(l);return l;});/* Cloud shadows on the landscape: trace each ground point toward the sun into the cloud layer and
   darken by the cloud field's coverage there (two heights through the layer). The field spans 16 km
   horizontally and wraps. */
const cloudBase=uniform(900);
function setCloudShadow(field,sunDirection){
 const sun=uniform(sunDirection),p=positionPad,s=normalize(sun),rise=max(s.y,float(.08));
 const at=h=>{const q=p.add(s.mul(h.sub(p.y).div(rise)));return texture3D(field,vec3(q.x.div(16000).add(.5),h.div(4500),q.z.div(16000).add(.5))).r;};
 const optical=at(cloudBase.add(250)).add(at(cloudBase.add(900))).mul(3.2);
 const shadow=exp(optical.negate()).mul(.78).add(.22);
 terrainMaterial.colorNode=terrainMaterial.userData.baseColor.mul(shadow);terrainMaterial.needsUpdate=true;
}
/* Static world objects, for pre-rendered plate shots (dist/plates.js): hidden while a plate shows
   them, with ground meshes kept as invisible catchers of the vehicle's live shadow. */
/* exactly what buildWorld built (snapshot at return, plus the tower when it loads): never the vehicle,
   exhaust or effects that the app adds to the scene afterwards */
const built=new Set(scene.children.filter(o=>!before.has(o)&&!o.isLight&&!['plate-dome','earth','earth-atmosphere'].includes(o.name))); /* the globe's visibility belongs to its altitude switch */ready.then(tower=>{if(tower)built.add(tower);});
const staticObjects=()=>[...built];
const catcherMaterial=new THREE.ShadowNodeMaterial({opacity:.55});catcherMaterial.depthWrite=false;catcherMaterial.polygonOffset=true;catcherMaterial.polygonOffsetFactor=-1;
let catchers=null;
function setPlateMode(on){
 const objects=staticObjects();
 if(on&&!catchers){catchers=[];for(const root of objects)root.traverse(o=>{if(o.isMesh&&!o.isInstancedMesh&&['terrain','concrete','refractory','asphalt'].includes(o.material?.name)){const c=new THREE.Mesh(o.geometry,catcherMaterial);c.matrixAutoUpdate=false;o.updateWorldMatrix(true,false);c.matrix.copy(o.matrixWorld);c.receiveShadow=true;c.castShadow=false;c.name='plate-catcher';catchers.push(c);}});catchers.forEach(c=>scene.add(c));}
 for(const o of objects)if(o.name!=='plate-catcher')o.visible=!on;
 if(catchers)for(const c of catchers)c.visible=on;
}
/* Above ~12 km the planet replaces the flat local ground (dist/earth.js). */
let globeOn=false;
/* farAway: the floating origin has moved the static world far from the camera (app.js culls it); the globe stays. */let farAway=false;function setCameraAltitude(y,sunDirection,far=false){const on=earth.update(y,sunDirection);if(on!==globeOn||far!==farAway){globeOn=on;farAway=far;for(const o of flatGround)o.visible=!on&&!far;}return on;}
return {practicalLights,setCloudShadow,cloudBase,ready,setPlateMode,setCameraAltitude,earth};
}
export function skyEnvironment(weather){const w=128,h=64,data=new Uint16Array(w*h*4),top=new THREE.Color(weather.top),horizon=new THREE.Color(weather.horizon),sun=new THREE.Color(weather.sun),sd=new THREE.Vector3().fromArray(weather.sunDir).normalize();for(let y=0;y<h;y++)for(let x=0;x<w;x++){const phi=x/w*Math.PI*2,theta=(1-y/h)*Math.PI,dy=Math.cos(theta),dir=new THREE.Vector3(Math.sin(theta)*Math.cos(phi),dy,Math.sin(theta)*Math.sin(phi));const c=dy<0?new THREE.Color(.025,.035,.02):horizon.clone().lerp(top,Math.pow(dy,.3));const highlight=Math.pow(Math.max(0,dir.dot(sd)),2000)*8;c.r+=sun.r*highlight;c.g+=sun.g*highlight;c.b+=sun.b*highlight;const i=(y*w+x)*4;data[i]=THREE.DataUtils.toHalfFloat(c.r);data[i+1]=THREE.DataUtils.toHalfFloat(c.g);data[i+2]=THREE.DataUtils.toHalfFloat(c.b);data[i+3]=THREE.DataUtils.toHalfFloat(1);}const texture=new THREE.DataTexture(data,w,h,THREE.RGBAFormat,THREE.HalfFloatType);texture.mapping=THREE.EquirectangularReflectionMapping;texture.needsUpdate=true;return texture;}
