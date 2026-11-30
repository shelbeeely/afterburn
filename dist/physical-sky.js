// Physically based sky and aerial perspective from @takram/three-atmosphere (vendored, dist/vendor/takram):
// precomputed atmospheric scattering (Bruneton, with Hillaire's multiple-scattering LUT). Applied as a
// full-screen pass over the scene render target (colour + depth): it attenuates and in-scatters light
// along every view ray, including pre-rendered plates, and draws the sky where nothing was rendered.
// The final composite then adds clouds, steam, exhaust and fire on top.
// Units: the library normalises the Sun's illuminance to ~1; the live scene's sun is LIVE_SUN (lighting.js).
// The pass converts our radiance into its units and back (`scale`), so in-scattered light and sky sit at
// the same level as the scene the Sun lights.
import * as THREE from './vendor/three.webgpu.js';
import {texture,context,uniform} from './vendor/three.tsl.js';

const D2R=Math.PI/180;
// World (x east, y up, z south) to the library's local frame (x north, y up, z east).
const WORLD_TO_NUE=new THREE.Matrix4().set(0,0,-1,0, 0,1,0,0, 1,0,0,0, 0,0,0,1);

export class PhysicalSky{
 static async create(renderer,{site=[-80.6041,28.6083],altitude=3}={}){
  const [A,G]=await Promise.all([import('./vendor/takram/atmosphere/webgpu.js'),import('./vendor/takram/geospatial/index.js')]);
  const sky=new PhysicalSky(renderer,A,G,site,altitude);await sky.warm();return sky;
 }
 constructor(renderer,A,G,site,altitude){
  this.renderer=renderer;this.enabled=true;this.night=false;this.scale=uniform(5);this.A=A;
  const ctx=this.context=new A.AtmosphereContext();
  renderer.contextNode=context({...renderer.contextNode.value,getAtmosphere:()=>ctx});
  const ecef=new G.Geodetic(site[0]*D2R,site[1]*D2R,altitude).toECEF(),nue=G.Ellipsoid.WGS84.getNorthUpEastFrame(ecef,new THREE.Matrix4());
  ctx.matrixWorldToECEF.value.multiplyMatrices(nue,WORLD_TO_NUE);
  this.passes=new Map(); /* one full-screen pass per source target (the scene target, plus a small probe target) */
  this.target=new THREE.RenderTarget(1,1,{type:THREE.HalfFloatType,depthBuffer:false});
  this.probe=new THREE.RenderTarget(8,8,{type:THREE.HalfFloatType});this.probe.depthTexture=new THREE.DepthTexture(8,8);this.probe.depthTexture.type=THREE.FloatType;
  this.probeOut=new THREE.RenderTarget(8,8,{type:THREE.HalfFloatType,depthBuffer:false});
 }
 // The library computes its lookup tables (transmittance, scattering, irradiance) in idle-time steps after
 // the first pass that uses them; until then the sky reads empty tables and draws black. Run the probe
 // pass once and wait for the tables, so the first real frame already has a sky.
 async warm(timeout=4000){
  this.probeSky(new THREE.Vector3(0,1,0),new THREE.Vector3(0,1,0));
  const lut=this.context.lutNode,end=Date.now()+timeout;
  while(lut&&(lut.updating||lut.version!==lut.currentVersion)&&Date.now()<end)await new Promise(r=>setTimeout(r,16));
 }
 // Sun (and moon, at night) as world-space directions toward them; `sunIlluminance` is the live sun level.
 setLight(sunDirection,sunIlluminance,{night=false}={}){
  this.night=night;this.scale.value=Math.max(.05,sunIlluminance)*1.15; /* ~1/transmittance: the live sun is measured at the ground */
  if(sunDirection)this.setSun(sunDirection);
 }
 setSun(sunDirection){
  if(!(sunDirection.lengthSq()>0))return;const m=this.context.matrixWorldToECEF.value,dir=sunDirection.clone().normalize();
  if(this.night){
   /* the night preset lights the scene with moonlight from `sunDirection`; the Sun itself is well below the horizon */
   this.context.moonDirectionECEF?.value.copy(dir).transformDirection(m);
   this.context.sunDirectionECEF.value.set(-dir.x,-Math.abs(dir.y)-.5,-dir.z).normalize().transformDirection(m);
  }else this.context.sunDirectionECEF.value.copy(dir).transformDirection(m);
 }
 pass(source){
  let quad=this.passes.get(source);
  if(!quad){
   if(this.passes.size>2){for(const [k,q] of this.passes)if(k!==this.probe){q.material.dispose();this.passes.delete(k);}} /* the scene target was resized */
   quad=new THREE.QuadMesh(new THREE.MeshBasicNodeMaterial());
   quad.material.colorNode=this.A.aerialPerspective(texture(source.texture).div(this.scale),texture(source.depthTexture)).mul(this.scale);
   this.passes.set(source,quad);
  }
  return quad;
 }
 draw(camera,source,output){
  const r=this.renderer,previous=r.getRenderTarget(),cam=this.context.camera;
  this.context.camera=camera;r.setRenderTarget(output);this.pass(source).render(r);r.setRenderTarget(previous);this.context.camera=cam;
 }
 // Sky only, looking along `dir`, into the 8x8 probe output.
 probeSky(dir,sun){
  const r=this.renderer,previous=r.getRenderTarget(),cam=this.probeCamera??=new THREE.PerspectiveCamera(20,1,1,1e5);
  if(sun)this.setSun(sun);
  r.setRenderTarget(this.probe);r.clear();r.setRenderTarget(previous); /* depth 1 everywhere: all sky */
  cam.position.set(0,0,0);cam.up.set(0,1,0);cam.lookAt(dir);cam.updateMatrixWorld();
  this.draw(cam,this.probe,this.probeOut);return this.probeOut;
 }
 // Sky radiance at the zenith and near the horizon (in scene units, linear), measured from the pass itself.
 // Clouds, steam and smoke take their sky-dome fill from these, so shaded sides of volumes are lit by
 // the same sky that is drawn behind them. Call after setLight; the sun is fixed for a launch.
 async skyColors(sunDirection){
  const n=8,sun=sunDirection.clone().normalize(),out={},away=new THREE.Vector3(-sun.x,0,-sun.z);
  if(away.lengthSq()<1e-6)away.set(1,0,0);away.normalize();
  for(const [name,dir] of [['top',new THREE.Vector3(away.x*.02,1,away.z*.02)],['horizon',away.clone().setY(.09)]]){
   const px=await this.renderer.readRenderTargetPixelsAsync(this.probeSky(dir,sun),0,0,n,n);
   const c=new THREE.Color(0,0,0),half=px instanceof Uint16Array?THREE.DataUtils.fromHalfFloat:v=>v;
   for(let k=0;k<n*n;k++){c.r+=half(px[k*4]);c.g+=half(px[k*4+1]);c.b+=half(px[k*4+2]);}
   out[name]=c.multiplyScalar(1/(n*n));
  }
  return out;
 }
 // Run over the scene target; returns the target holding scene + atmosphere.
 render(camera,source,sunDirection=null){
  if(sunDirection)this.setSun(sunDirection); /* the frame's sun, every render */
  if(this.target.width!==source.width||this.target.height!==source.height)this.target.setSize(source.width,source.height);
  this.draw(camera,source,this.target);return this.target;
 }
}
