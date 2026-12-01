// Raster close-ups of the procedural Falcon 9 hero parts (dist/falcon9-parts.js). Needs a Vulkan adapter
// (lavapipe works). Run: node tests/webgpu.f9-parts.mjs ; set AFTERBURN_FRAME_OUTPUT=<dir> to dump .rgba
// frames (convert with python3 scripts/frames/topng.py <dir>). Not part of npm test.
import fs from 'node:fs';import {create,globals} from 'webgpu';Object.assign(globalThis,globals);globalThis.VideoFrame=class{};globalThis.self=globalThis;globalThis.requestAnimationFrame=()=>0;globalThis.cancelAnimationFrame=()=>{};const gpu=create(['backend=vulkan']);Object.defineProperty(globalThis,'navigator',{value:{gpu},configurable:true});const adapter=await gpu.requestAdapter();if(!adapter)throw new Error('Rendering Vulkan adapter required');const device=await adapter.requestDevice();const errors=[];device.addEventListener('uncapturederror',e=>errors.push(e.error.message));
import * as T from '../dist/vendor/three.webgpu.js';import {skyEnvironment} from '../dist/scene-world.js';import {weatherPresets} from '../dist/atmosphere.js';
import {createFalcon9Parts,LEG_DEPLOYED_ANGLE,ENGINE_IDS,PARTS_GEOMETRY as P} from '../dist/falcon9-parts.js';
const W=640,H=960,context={configure(c){this.config=c;},getCurrentTexture(){this.last=device.createTexture({size:[W,H],format:this.config.format,usage:GPUTextureUsage.RENDER_ATTACHMENT|GPUTextureUsage.COPY_SRC});return this.last;}},canvas={width:W,height:H,style:{},addEventListener(){},removeEventListener(){},getContext:()=>context};
const renderer=new T.WebGPURenderer({canvas,context,device,antialias:false});await renderer.init();renderer.setSize(W,H);renderer.toneMapping=T.ACESFilmicToneMapping;renderer.outputColorSpace=T.SRGBColorSpace;renderer.shadowMap.enabled=true;
const scene=new T.Scene();scene.background=new T.Color(0x71879b);scene.environment=skyEnvironment(weatherPresets[1]);const sun=new T.DirectionalLight(0xffedd7,3.2);sun.position.set(-30,60,35);sun.castShadow=true;sun.shadow.normalBias=.05;sun.shadow.mapSize.set(2048,2048);Object.assign(sun.shadow.camera,{left:-14,right:14,top:40,bottom:-40,near:1,far:200});scene.add(sun,new T.HemisphereLight(0xd7e9ff,0x302c25,1.1));
/* plain hull proxies so the parts read in context (the real hull asset is not loaded here) */
const hull=new T.MeshStandardMaterial({color:0xe2e6e8,roughness:.5,metalness:.05}),octa=new T.MeshStandardMaterial({color:0x22262a,roughness:.7,metalness:.4});
const cyl=(r,y0,y1,m)=>{const g=new T.Mesh(new T.CylinderGeometry(r,r,y1-y0,96),m);g.position.y=(y0+y1)/2;g.castShadow=g.receiveShadow=true;scene.add(g);};
cyl(1.83,.45,41.2,hull);cyl(1.83,.25,.45,octa);cyl(1.83,46.35,57.3,hull);
const parts=createFalcon9Parts();for(const g of Object.values(parts.groups))scene.add(g);parts.setDetail(0);
const view={legs:[1,1,1,1].map(()=>LEG_DEPLOYED_ANGLE),fins:[0,1,2,3].map(k=>({deploy:1,deflection:k===0?.25:0})),engines:[...ENGINE_IDS.map((id,i)=>({id,gimbal:i===3?[.06,0]:[0,0]})),{id:'mvac',kind:'MVac',gimbal:[0,0]}]};
parts.pose(view);
const camera=new T.PerspectiveCamera(48,W/H,.05,2000);
async function capture(name,pos,look,setup){setup?.();camera.position.fromArray(pos);camera.lookAt(...look);camera.updateMatrixWorld();await renderer.compileAsync(scene,camera);renderer.render(scene,camera);await device.queue.onSubmittedWorkDone();
  const row=Math.ceil(W*4/256)*256,buffer=device.createBuffer({size:row*H,usage:GPUBufferUsage.COPY_DST|GPUBufferUsage.MAP_READ}),encoder=device.createCommandEncoder();encoder.copyTextureToBuffer({texture:context.last},{buffer,bytesPerRow:row,rowsPerImage:H},[W,H]);device.queue.submit([encoder.finish()]);await buffer.mapAsync(GPUMapMode.READ);const raw=new Uint8Array(buffer.getMappedRange()),out=new Uint8Array(W*H*4);for(let y=0;y<H;y++)out.set(raw.subarray(y*row,y*row+W*4),y*W*4);buffer.unmap();buffer.destroy();if(context.config.format.startsWith('bgra'))for(let i=0;i<out.length;i+=4){const a=out[i];out[i]=out[i+2];out[i+2]=a;}
  if(process.env.AFTERBURN_FRAME_OUTPUT){fs.mkdirSync(process.env.AFTERBURN_FRAME_OUTPUT,{recursive:true});fs.writeFileSync(process.env.AFTERBURN_FRAME_OUTPUT+'/parts-'+name+'.rgba',out);}
  let variation=0;for(let y=0;y<H;y++)for(let x=Math.floor(W*.2);x<W*.8;x++){const i=(y*W+x)*4;if(Math.abs(out[i]-out[0])+Math.abs(out[i+1]-out[1])+Math.abs(out[i+2]-out[2])>30)variation++;}
  if(variation<5000||errors.length)throw new Error('Empty / invalid parts view: '+JSON.stringify({name,variation,errors}));console.log({name,variation,errors});}
await capture('engines-legs',[4.5,-3.8,6],[0,-1,0]);
await capture('gridfin',[4.2,42.2,3.2],[2.3,40.2,0]);
await capture('interstage-mvac',[4.5,43,5],[0,44,0],()=>{parts.groups.interstage.visible=false;});
await capture('fairing-seam',[6,63,1.2],[0,62.5,0],()=>{parts.groups.interstage.visible=true;});
parts.setDetail(2);await capture('lod2-engines',[4.5,-3.8,6],[0,-1,0]);
device.destroy();process.exit();
