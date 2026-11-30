// Atmosphere integration check (vendored @takram/three-atmosphere on Three.js r187, Dawn/Vulkan): renders a scene into a
// render target, then aerial perspective + sky as a full-screen pass over its colour and depth (the shape of the app pipeline).
// MODE=target (default for validate:atmosphere), sky, pass; SCALE multiplies the output; OUT writes RGBA.
import fs from 'node:fs';import {create,globals} from 'webgpu';Object.assign(globalThis,globals);globalThis.VideoFrame=class{};globalThis.self=globalThis;globalThis.requestAnimationFrame=()=>0;globalThis.cancelAnimationFrame=()=>{};globalThis.ProgressEvent??=class extends Event{constructor(t,o={}){super(t);Object.assign(this,o);}};const realFetch=globalThis.fetch;globalThis.fetch=async(u,o)=>{const href=typeof u==='string'?u:(u.url??String(u));console.log('FETCH',href);const url=new URL(href,'file:///');if(url.protocol==='file:')return new Response(fs.readFileSync(url));return realFetch(u,o);};
const gpu=create(['backend=vulkan']);Object.defineProperty(globalThis,'navigator',{value:{gpu},configurable:true});
const adapter=await gpu.requestAdapter();const device=await adapter.requestDevice({requiredLimits:{maxStorageBuffersInFragmentStage:adapter.limits.maxStorageBuffersInFragmentStage??0}});const errors=[];device.addEventListener('uncapturederror',e=>errors.push(e.error.message));
const T=await import('/home/user/afterburn/dist/vendor/three.webgpu.js');const TSL=await import('/home/user/afterburn/dist/vendor/three.tsl.js');
const A=await import('/home/user/afterburn/dist/vendor/takram/atmosphere/webgpu.js');const G=await import('/home/user/afterburn/dist/vendor/takram/geospatial/index.js');
const W=480,H=320;const context={configure(c){this.config=c},getCurrentTexture(){this.last??=device.createTexture({size:[W,H],format:this.config.format,usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.COPY_SRC|GPUTextureUsage.TEXTURE_BINDING});return this.last;}};
const canvas={width:W,height:H,style:{},addEventListener(){},removeEventListener(){},getContext:()=>context};
const renderer=new T.WebGPURenderer({canvas,context,device,antialias:false});await renderer.init();renderer.setSize(W,H);
const atmosphereContext=new A.AtmosphereContext();
renderer.contextNode=TSL.context({...renderer.contextNode.value,getAtmosphere:()=>atmosphereContext});
if(!process.env.NOLIGHT)renderer.library.addLight(A.AtmosphereLightNode,A.AtmosphereLight);
// Site frame: LC-39A, our world x east / y up / z south -> their world x north / y up / z east.
const [lon,lat]=[-80.6041,28.6083];const ecef=new G.Geodetic(G.radians(lon),G.radians(lat),5).toECEF();
const nue=G.Ellipsoid.WGS84.getNorthUpEastFrame(ecef,new T.Matrix4());
const oursToNUE=new T.Matrix4().set(0,0,-1,0, 0,1,0,0, 1,0,0,0, 0,0,0,1); // x_n=-z, y_u=y, z_e=x
atmosphereContext.matrixWorldToECEF.value.multiplyMatrices(nue,oursToNUE);
const sunWorld=new T.Vector3(...(process.env.SUN??'-.45,.65,-.5').split(',').map(Number)).normalize();
atmosphereContext.sunDirectionECEF.value.copy(sunWorld).transformDirection(atmosphereContext.matrixWorldToECEF.value);
const scene=new T.Scene();const camera=new T.PerspectiveCamera(40,W/H,1,Number(process.env.FAR??1e6));camera.position.set(180,20,330);camera.lookAt(0,30,0);atmosphereContext.camera=camera;
if(!process.env.NOLIGHT){const light=new A.AtmosphereLight();scene.add(light);}else{const l=new T.DirectionalLight(0xffffff,5);l.position.copy(sunWorld).multiplyScalar(100);scene.add(l);}
const ground=new T.Mesh(new T.PlaneGeometry(40000,40000),new T.MeshStandardNodeMaterial({color:0x2a3320,roughness:1}));ground.rotation.x=-Math.PI/2;scene.add(ground);
const box=new T.Mesh(new T.BoxGeometry(20,80,20),new T.MeshStandardNodeMaterial({color:0xdddddd,roughness:.5}));box.position.set(0,40,0);scene.add(box);
let pipeline=null;
if(process.env.MODE==='target'){/* our pipeline's shape: scene -> render target (colour + depth), then aerial perspective as a full-screen pass over those textures */
 const rt=new T.RenderTarget(W,H,{type:T.HalfFloatType});rt.depthTexture=new T.DepthTexture(W,H);rt.depthTexture.type=T.FloatType;
 const quad=new T.QuadMesh(new T.MeshBasicNodeMaterial());quad.material.colorNode=A.aerialPerspective(TSL.texture(rt.texture),TSL.texture(rt.depthTexture)).mul(Number(process.env.SCALE??1));
 const out2=new T.RenderTarget(W,H,{type:T.HalfFloatType,depthBuffer:false}),blit=new T.QuadMesh(new T.MeshBasicNodeMaterial());blit.material.colorNode=TSL.texture(out2.texture);
 for(let i=0;i<4;i++){renderer.setRenderTarget(rt);renderer.render(scene,camera);if(process.env.INTO_RT){renderer.setRenderTarget(out2);quad.render(renderer);renderer.setRenderTarget(null);blit.render(renderer);}else{renderer.setRenderTarget(null);quad.render(renderer);}await device.queue.onSubmittedWorkDone();}}
else if(process.env.MODE==='sky'){scene.backgroundNode=A.skyBackground();for(let i=0;i<4;i++){renderer.render(scene,camera);await device.queue.onSubmittedWorkDone();}}
else{if(process.env.BG)scene.backgroundNode=A.skyBackground();const passNode=TSL.pass(scene,camera,{samples:0});pipeline=new T.RenderPipeline(renderer);
pipeline.outputNode=process.env.MODE==='pass'?passNode.getTextureNode('output'):A.aerialPerspective(passNode.getTextureNode('output'),passNode.getTextureNode('depth')).mul(Number(process.env.SCALE??1));
for(let i=0;i<4;i++){pipeline.render();await device.queue.onSubmittedWorkDone();}}
await device.queue.onSubmittedWorkDone();
const row=Math.ceil(W*4/256)*256,buf=device.createBuffer({size:row*H,usage:GPUBufferUsage.COPY_DST|GPUBufferUsage.MAP_READ}),enc=device.createCommandEncoder();
enc.copyTextureToBuffer({texture:context.last},{buffer:buf,bytesPerRow:row,rowsPerImage:H},[W,H]);device.queue.submit([enc.finish()]);await buf.mapAsync(GPUMapMode.READ);
const raw=new Uint8Array(buf.getMappedRange()),out=new Uint8Array(W*H*4);for(let y=0;y<H;y++)out.set(raw.subarray(y*row,y*row+W*4),y*W*4);
if(context.config.format.startsWith('bgra'))for(let k=0;k<out.length;k+=4){const b=out[k];out[k]=out[k+2];out[k+2]=b;}
fs.writeFileSync(process.env.OUT??'/tmp/claude-0/-home-user-afterburn/3eaf3820-21ef-5a29-9deb-1d7762cd05e7/scratchpad/atmo.rgba',out);
console.log({format:context.config.format,errors:errors.slice(0,5),sample:[...out.subarray((10*W+240)*4,(10*W+240)*4+4)],mid:[...out.subarray((150*W+60)*4,(150*W+60)*4+4)],box:[...out.subarray((140*W+240)*4,(140*W+240)*4+4)],ground:[...out.subarray((300*W+240)*4,(300*W+240)*4+4)]});
const px=(x,y)=>{const k=(y*W+x)*4;return .2126*out[k]+.7152*out[k+1]+.0722*out[k+2];};
if(errors.length)throw new Error('GPU errors: '+errors.join('\n'));
if(!(px(240,10)>20))throw new Error('Atmosphere sky not rendered');if(!(px(240,300)>15))throw new Error('Ground not lit through the aerial perspective pass');
if(!(px(60,160)>px(240,10)))throw new Error('Sky should brighten toward the horizon (scattering)');
console.log('PASS: vendored atmosphere renders sky and aerial perspective over a render target on Three.js r187.');
device.destroy();process.exit();
