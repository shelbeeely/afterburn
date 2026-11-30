// Pre-rendered ground plates (scripts/plates/bake-plates.py): path-traced views of the static launch
// site from fixed shot positions, composited under the live simulation. A "plate dome" around the
// shot position samples the plate's radiance and writes the plate's real depth, so the vehicle,
// exhaust, steam, clouds and fire occlude and are occluded exactly as against live geometry. Live
// fire and plume lights relight the plate from its albedo and normal; the static meshes stay in the
// scene only as invisible catchers for the vehicle's live shadow.
import * as THREE from './vendor/three.webgpu.js';
import {Fn,If,Discard,positionWorld,normalize,vec2,vec3,vec4,float,uniform,texture,atan,asin,dot,max,clamp,pow,exp2,cameraViewMatrix,cameraNear,cameraFar,viewZToPerspectiveDepth,length,uniformArray,log2} from './vendor/three.tsl.js';

// Bake projection (verified by ray casts in the bake): longitude left->right over [lon0,lon1] about the
// shot's horizontal forward F, latitude bottom->top over [lat0,lat1]; right R = F x up = (-fz,0,fx).
export function plateBasis(manifest){const [fx,fz]=manifest.forward,n=Math.hypot(fx,fz);return {F:[fx/n,0,fz/n],R:[-fz/n,0,fx/n]};}
export function plateUV(direction,manifest){
 const {F,R}=plateBasis(manifest),[x,y,z]=direction,l=Math.hypot(x,y,z),d=[x/l,y/l,z/l];
 const lon=Math.atan2(d[0]*R[0]+d[2]*R[2],d[0]*F[0]+d[2]*F[2])*180/Math.PI,lat=Math.asin(Math.max(-1,Math.min(1,d[1])))*180/Math.PI;
 return [(lon-manifest.lon[0])/(manifest.lon[1]-manifest.lon[0]),(lat-manifest.lat[0])/(manifest.lat[1]-manifest.lat[0])];
}
export function plateDirection(u,v,manifest){
 const {F,R}=plateBasis(manifest),lon=(manifest.lon[0]+u*(manifest.lon[1]-manifest.lon[0]))*Math.PI/180,lat=(manifest.lat[0]+v*(manifest.lat[1]-manifest.lat[0]))*Math.PI/180;
 return [0,1,2].map(i=>R[i]*Math.sin(lon)*Math.cos(lat)+(i===1?Math.sin(lat):0)+F[i]*Math.cos(lon)*Math.cos(lat));
}
// Depth is radial distance, log-encoded in 16 bits split over red (high byte) and green (low byte).
export function decodePlateDepth(r8,g8,manifest){const q=(r8*256+g8)/65535;return manifest.near*Math.pow(manifest.far/manifest.near,q);}
export function encodePlateDepth(distance,manifest){const q=Math.round(Math.log2(distance/manifest.near)/Math.log2(manifest.far/manifest.near)*65535);return [q>>8,q&255];}

// Plate radiance to live scene units. The bake's sun and sky are physical while the live scene's
// lights are authored, so this factor makes sunlit white paint on the plate (storage tanks) match the
// live vehicle's sunlit white body in the same frame (measured from frames, see README). The live sun
// is itself dim relative to its sky; this matches the composite, not photometric truth.
export const PLATE_CALIBRATION=1.1;
const MAX_LIGHTS=4;

export class PlateLayer{
 /* decode(url,manifest) -> Texture: optional, for environments without image decoding (Node tests). */
 constructor(scene,{decode=null}={}){
  this.scene=scene;this.decode=decode;this.loader=new THREE.TextureLoader();this.cache=new Map();this.active=null;this.dome=null;
  this.u={origin:uniform(new THREE.Vector3()),F:uniform(new THREE.Vector3(1,0,0)),R:uniform(new THREE.Vector3(0,0,1)),lon:uniform(new THREE.Vector2()),lat:uniform(new THREE.Vector2()),
   scale:uniform(1),near:uniform(.5),far:uniform(2e5),lightPos:uniformArray(Array.from({length:MAX_LIGHTS},()=>new THREE.Vector4()),'vec4'),lightColor:uniformArray(Array.from({length:MAX_LIGHTS},()=>new THREE.Vector4()),'vec4')};
  this.textures={beauty:new THREE.Texture(),depth:new THREE.Texture(),albedo:new THREE.Texture(),normal:new THREE.Texture()};
  this.dome=new THREE.Mesh(new THREE.SphereGeometry(40,48,24),this.material());this.dome.frustumCulled=false;this.dome.renderOrder=-10;this.dome.visible=false;this.dome.name='plate-dome';scene.add(this.dome);
 }
 material(){
  const u=this.u,t=this.textures,m=new THREE.MeshBasicNodeMaterial({side:THREE.BackSide,depthWrite:true,depthTest:true});
  const dir=normalize(positionWorld.sub(u.origin));
  const lon=atan(dot(dir,u.R),dot(dir,u.F)),lat=asin(clamp(dir.y,-1,1));
  const uv=vec2(lon.sub(u.lon.x).div(u.lon.y.sub(u.lon.x)),lat.sub(u.lat.x).div(u.lat.y.sub(u.lat.x)));
  const beauty=texture(t.beauty,uv),d8=texture(t.depth,uv),albedoTex=texture(t.albedo,uv),normalTex=texture(t.normal,uv);this.nodes={beauty,depth:d8,albedo:albedoTex,normal:normalTex};
  const distance=u.near.mul(exp2(d8.r.mul(255*256).add(d8.g.mul(255)).div(65535).mul(log2(u.far.div(u.near)))));
  const world=u.origin.add(dir.mul(distance));
  m.colorNode=Fn(()=>{
   If(uv.x.lessThan(0).or(uv.x.greaterThan(1)).or(uv.y.lessThan(0)).or(uv.y.greaterThan(1)).or(beauty.a.lessThan(.5)),()=>{Discard();});
   const albedo=pow(albedoTex.rgb,vec3(2.2)),n=normalize(normalTex.rgb.mul(2).sub(1));
   const lit=vec3(0).toVar();
   for(let i=0;i<MAX_LIGHTS;i++){
    const lp=u.lightPos.element(i),lc=u.lightColor.element(i),L=lp.xyz.sub(world),dl=length(L);
    /* Three.js point light: physical inverse square with a smooth cutoff at its distance */
    const window=pow(clamp(float(1).sub(pow(dl.div(max(lp.w,1)),4)),0,1),2),att=window.div(max(dl.mul(dl),.01));
    lit.addAssign(lc.rgb.mul(att).mul(max(dot(n,L.div(max(dl,1e-3))),0)));
   }
   return vec4(beauty.rgb.div(u.scale).mul(PLATE_CALIBRATION).add(albedo.mul(lit).mul(1/Math.PI)),1);
  })();
  const viewZ=cameraViewMatrix.mul(vec4(world,1)).z;
  m.depthNode=viewZToPerspectiveDepth(viewZ,cameraNear,cameraFar);
  m.fog=false;m.toneMapped=false;return m;
 }
 async load(url){
  if(this.cache.has(url))return this.cache.get(url);
  const promise=(async()=>{
   const manifest=await (await fetch(url)).json(),base=new URL('.',url);
   const tex=async(name,srgb,nearest)=>{const href=new URL(manifest.files[name],base).href,t=this.decode?await this.decode(href,manifest):await this.loader.loadAsync(href);t.colorSpace=srgb?THREE.SRGBColorSpace:THREE.NoColorSpace;t.generateMipmaps=!nearest;t.premultiplyAlpha=false;
    if(nearest){t.minFilter=t.magFilter=THREE.NearestFilter;}else{t.minFilter=THREE.LinearMipmapLinearFilter;t.magFilter=THREE.LinearFilter;}t.wrapS=t.wrapT=THREE.ClampToEdgeWrapping;t.needsUpdate=true;return t;};
   const [beauty,depth,albedo,normal]=await Promise.all([tex('beauty',true,false),tex('depth',false,true),tex('albedo',false,false),tex('normal',false,false)]);
   return {url,manifest,beauty,depth,albedo,normal};
  })();
  this.cache.set(url,promise);promise.catch(()=>this.cache.delete(url));return promise;
 }
 // Show a loaded plate (or null to return to live geometry).
 use(plate){
  this.active=plate;this.dome.visible=!!plate;if(!plate)return;
  const m=plate.manifest,{F,R}=plateBasis(m),u=this.u;
  for(const k of ['beauty','depth','albedo','normal'])this.nodes[k].value=plate[k];
  u.origin.value.fromArray(m.origin);u.F.value.fromArray(F);u.R.value.fromArray(R);u.lon.value.set(m.lon[0]*Math.PI/180,m.lon[1]*Math.PI/180);u.lat.value.set(m.lat[0]*Math.PI/180,m.lat[1]*Math.PI/180);
  u.scale.value=m.scale;u.near.value=m.near;u.far.value=m.far;this.dome.position.fromArray(m.origin);
 }
 // Live lights that relight the plate (plume glow, failure fire). Up to four.
 setLights(lights){
  const v=new THREE.Vector3();for(let i=0;i<MAX_LIGHTS;i++){const l=lights[i],p=this.u.lightPos.array[i],c=this.u.lightColor.array[i];
   if(l&&l.visible!==false&&l.intensity>0){l.getWorldPosition(v);p.set(v.x,v.y,v.z,l.distance||1e6);c.set(l.color.r*l.intensity,l.color.g*l.intensity,l.color.b*l.intensity,0);}else{p.set(0,-1e6,0,1);c.set(0,0,0,0);}}
 }
}
