// Live fluid solver behaviour on a real compute backend (lavapipe/Vulkan). The null backend
// executes nothing, so it is rejected as evidence. Checks physical tendencies, not accuracy.
import fs from 'node:fs';import {create,globals} from 'webgpu';
Object.assign(globalThis,globals);
const gpu=create(['backend='+(process.env.AFTERBURN_WEBGPU_BACKEND??'vulkan')]);
const adapter=await gpu.requestAdapter();if(!adapter)throw new Error('A compute-capable Vulkan adapter is required for fluid tests.');
const device=await adapter.requestDevice();const errors=[];device.addEventListener('uncapturederror',e=>errors.push(e.error.message));
const {FluidSim}=await import('../dist/fluid-sim.js');
const code=fs.readFileSync(new URL('../dist/gpu/fluid.wgsl',import.meta.url),'utf8');
const N=32,extent=64,sim=new FluidSim(device,code,N);
const half=h=>{const s=h>>15?-1:1,e=(h>>10)&31,m=h&1023;return e===0?s*m*2**-24:e===31?(m?NaN:s*Infinity):s*(1+m/1024)*2**(e-15);};
async function read(texture,n=N){
 const row=n*8,buffer=device.createBuffer({size:row*n*n,usage:GPUBufferUsage.COPY_DST|GPUBufferUsage.MAP_READ}),e=device.createCommandEncoder();
 e.copyTextureToBuffer({texture},{buffer,bytesPerRow:row,rowsPerImage:n},[n,n,n]);device.queue.submit([e.finish()]);
 await buffer.mapAsync(GPUMapMode.READ);const u16=new Uint16Array(buffer.getMappedRange().slice(0));buffer.unmap();buffer.destroy();
 const out=new Float32Array(u16.length);for(let i=0;i<u16.length;i++)out[i]=half(u16[i]);return out;
}
// Scalars live on the fine grid; centroids are reported in coarse-cell units.
const F=()=>sim.fineDims[0],cell=i=>{const n=F(),k=N/n,c=i>>2,x=c%n,y=Math.floor(c/n)%n,z=Math.floor(c/n/n);return [x*k,y*k,z*k];};
function stats(f){let mass=0,cy=0,spread=0,flame=0,fuel=0,heat=0,finite=true;
 for(let i=0;i<f.length;i+=4){if(![f[i],f[i+1],f[i+2],f[i+3]].every(Number.isFinite))finite=false;const [x,y,z]=cell(i);mass+=f[i];cy+=f[i]*y;spread+=f[i]*Math.hypot(x-N/2,z-N/2);flame=Math.max(flame,f[i+1]);fuel+=f[i+3];heat+=f[i+2];}
 return {mass,cy:cy/Math.max(1e-9,mass),spread:spread/Math.max(1e-9,mass),flame,fuel,heat,finite};}
async function run(config,seconds,sourceSeconds=seconds,dt=1/30){
 sim.configure(config);const sources=config.sources;let first=null;
 for(let t=0;t<seconds;t+=dt){if(t>=sourceSeconds)sim.setSources([]);const e=device.createCommandEncoder();sim.step(e,dt,[0,0,0]);device.queue.submit([e.finish()]);
  if(first===null&&t+dt>=Math.min(.5,seconds)){await device.queue.onSubmittedWorkDone();first=stats(await read(sim.field,F()));}}
 await device.queue.onSubmittedWorkDone();sim.setSources(sources);return {first,last:stats(await read(sim.field,F())),vel:await read(sim.vel[0])};
}
const centre=[extent/2,20,extent/2],base={origin:[0,0,0],extent,floor:true};
const results={};
// 1. Hot smoke rises.
results.hot=await run({...base,sources:[{position:centre,radius:5,smoke:2,heat:3}]},3,.6);
if(!(results.hot.last.cy>results.hot.first.cy+2))throw new Error('Hot gas did not rise: '+JSON.stringify({first:results.hot.first,last:results.hot.last,errors:errors.slice(0,3)}));
// 2. Cold dense vapour sinks and spreads along the ground (no flame, inert).
results.cold=await run({...base,params:{buoyancy:9},sources:[{position:centre,radius:5,smoke:2,heat:-2}]},4,.6);
if(!(results.cold.last.cy<results.cold.first.cy-2&&results.cold.last.spread>results.cold.first.spread))throw new Error('Cold vapour did not sink and spread: '+JSON.stringify({first:results.cold.first,last:results.cold.last,errors:errors.slice(0,3)}));
if(results.cold.last.flame>1e-4)throw new Error('Inert cold vapour produced flame');
// 3. Fuel without ignition does not burn; with an ignition kernel it burns, heats and makes soot.
results.unlit=await run({...base,sources:[{position:centre,radius:5,fuel:3}]},1.5,.5);
if(results.unlit.last.flame>1e-4||results.unlit.last.fuel<.5)throw new Error('Unignited fuel burned: '+JSON.stringify(results.unlit.last));
results.lit=await run({...base,sources:[{position:centre,radius:5,fuel:3,heat:1.5,outward:6}]},1.5,.5);
if(!(results.lit.last.flame>.2&&results.lit.last.fuel<results.unlit.last.fuel*.7&&results.lit.last.mass>results.unlit.last.mass))throw new Error('Ignited fuel did not burn: '+JSON.stringify({lit:results.lit.last,unlit:results.unlit.last}));
// 4. Pressure projection leaves a nearly divergence-free velocity field.
{const v=results.lit.vel,idx=(x,y,z)=>4*(x+N*(y+N*z));let div=0,grad=0,count=0;
 for(let z=1;z<N-1;z++)for(let y=1;y<N-1;y++)for(let x=1;x<N-1;x++){const dx=(v[idx(x+1,y,z)]-v[idx(x-1,y,z)]),dy=(v[idx(x,y+1,z)+1]-v[idx(x,y-1,z)+1]),dz=(v[idx(x,y,z+1)+2]-v[idx(x,y,z-1)+2]);div+=Math.abs(dx+dy+dz);grad+=Math.abs(dx)+Math.abs(dy)+Math.abs(dz);count++;}
 results.divergenceRatio=div/Math.max(1e-9,grad);if(!(results.divergenceRatio<.25))throw new Error('Velocity remained strongly divergent: '+results.divergenceRatio);}
// 5. Everything finite, no validation errors.
for(const [k,r] of Object.entries(results))if(r.last&&!r.last.finite)throw new Error('Non-finite field in '+k);
if(errors.length)throw new Error(errors.join('\n'));
console.log(JSON.stringify({hot:[results.hot.first.cy,results.hot.last.cy],cold:[results.cold.first.cy,results.cold.last.cy,results.cold.first.spread,results.cold.last.spread],lit:results.lit.last,divergenceRatio:results.divergenceRatio}));
console.log('PASS: live fluid solver: hot gas rises, cold vapour sinks and spreads, fuel burns only when ignited, projection removes divergence.');
device.destroy();process.exit();
