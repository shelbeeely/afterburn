// Drives gpu/fluid.wgsl: a live Eulerian gas solver for failure fireballs, leaks and cold vapour.
// The output scalar texture uses the offline bank's channel layout (smoke, flame, heat, fuel), so the
// failure renderer samples either source. See fluid.wgsl for the model and its limits.
const SOURCE_COUNT=4,UNIFORM_BYTES=128+SOURCE_COUNT*48;
export const FLUID_DEFAULTS=Object.freeze({
 buoyancy:9,smokeWeight:.15,flameGain:2.5,vorticity:2.2,ignition:.25,burnRate:1.6,heatPerFuel:2.2,sootPerFuel:.9,
 smokeLoss:.025,cooling:.22,flameDecay:4,warming:.35,windRelax:.08,jacobi:22,hypergolic:0,oxidizerAir:1.2,flameSpeed:15
});
// Grid size follows the adaptive quality level; the solver only runs while an event is active.
export function fluidGridSize(volumeScale=.5){return volumeScale<.4?48:volumeScale<.58?64:80;}

export class FluidSim{
 constructor(device,code,size=64){
  this.device=device;this.module=device.createShaderModule({label:'fluid',code});this.size=0;
  const tex=(b,type='float')=>({binding:b,visibility:GPUShaderStage.COMPUTE,texture:{sampleType:type,viewDimension:'3d'}});
  const store=(b,format)=>({binding:b,visibility:GPUShaderStage.COMPUTE,storageTexture:{access:'write-only',format,viewDimension:'3d'}});
  const ubo={binding:0,visibility:GPUShaderStage.COMPUTE,buffer:{type:'uniform'}};
  const layouts={
   clear:[ubo,store(4,'rgba16float'),store(5,'rgba16float')],
   advect:[ubo,tex(1),tex(2),{binding:3,visibility:GPUShaderStage.COMPUTE,sampler:{type:'filtering'}},store(4,'rgba16float'),store(5,'rgba16float')],
   vorticity:[ubo,tex(1),store(4,'rgba16float')],
   divergence:[ubo,tex(1),store(6,'r32float')],
   jacobi:[ubo,tex(7,'unfilterable-float'),tex(8,'unfilterable-float'),store(9,'r32float')],
   project:[ubo,tex(1),tex(7,'unfilterable-float'),store(4,'rgba16float')]
  };
  this.layouts={};this.pipelines={};
  for(const [name,entries] of Object.entries(layouts)){
   const layout=device.createBindGroupLayout({label:'fluid-'+name,entries});this.layouts[name]=layout;
   this.pipelines[name]=device.createComputePipeline({label:'fluid-'+name,layout:device.createPipelineLayout({bindGroupLayouts:[layout]}),compute:{module:this.module,entryPoint:name}});
  }
  this.sampler=device.createSampler({minFilter:'linear',magFilter:'linear',addressModeU:'clamp-to-edge',addressModeV:'clamp-to-edge',addressModeW:'clamp-to-edge'});
  // One uniform buffer per sub-step: queue writes all land before the encoded passes run.
  this.uniforms=[];
  this.data=new Float32Array(UNIFORM_BYTES/4);
  this.params={...FLUID_DEFAULTS};this.sources=[];this.active=false;this.time=0;
  this.resize(size);
 }
 // size: N for an N^3 grid, or [nx, ny, nz] for a box of cubic cells.
 resize(size){
  const dims=Array.isArray(size)?size.slice():[size,size,size];
  if(this.dims&&dims.join()===this.dims.join())return;this.dims=dims;this.size=dims[0];for(const t of this.textures??[])t.destroy();
  const d=this.device,make=(format,label)=>d.createTexture({label,size:dims,dimension:'3d',format,usage:GPUTextureUsage.STORAGE_BINDING|GPUTextureUsage.TEXTURE_BINDING|GPUTextureUsage.COPY_SRC});
  this.vel=[make('rgba16float','fluid-vel-a'),make('rgba16float','fluid-vel-b')];
  this.scal=[make('rgba16float','fluid-scal-a'),make('rgba16float','fluid-scal-b')];
  this.pressure=[make('r32float','fluid-p-a'),make('r32float','fluid-p-b')];this.div=make('r32float','fluid-div');
  this.textures=[...this.vel,...this.scal,...this.pressure,this.div];this.cleared=false;
 }
 get bytes(){return this.dims[0]*this.dims[1]*this.dims[2]*(8*4+4*3);}
 // Domain: world-space cube [origin, origin+extent]; floor=true when its bottom face is the ground.
 // extent: cube edge (m); or size: [sx, sy, sz] metres matching the grid's aspect.
 configure({origin,extent,size,floor=true,params={},sources=[]}){
  this.origin=origin.slice();this.extent=extent??size[0];this.boxSize=size??[extent,extent,extent];this.floor=floor;this.params={...FLUID_DEFAULTS,...params};this.sources=sources.slice(0,SOURCE_COUNT);
  this.active=true;this.cleared=false;this.time=0;
 }
 setSources(sources){this.sources=sources.slice(0,SOURCE_COUNT);}
 stop(){this.active=false;}
uniformSlot(i){while(this.uniforms.length<=i)this.uniforms.push(this.device.createBuffer({size:UNIFORM_BYTES,usage:GPUBufferUsage.UNIFORM|GPUBufferUsage.COPY_DST}));return this.uniforms[i];}
 write(dt,wind=[0,0,0],slot=0){
  const f=this.data,p=this.params,[nx,ny,nz]=this.dims;f.fill(0);
  f.set([nx,ny,nz,this.boxSize[0]/nx],0);f.set([dt,this.time,0,0],4);f.set([...this.origin,this.floor?1:0],8);f.set([...wind,p.windRelax],12);
  f.set([p.buoyancy,p.smokeWeight,p.flameGain,p.vorticity],16);f.set([p.ignition,p.burnRate,p.heatPerFuel,p.sootPerFuel],20);
  f.set([p.smokeLoss,p.cooling,p.flameDecay,p.warming],24);f.set([p.hypergolic?1:0,p.oxidizerAir,p.flameSpeed,0],28);
  this.sources.forEach((s,i)=>{const o=32+i*12;f.set([...s.position,Math.max(1e-3,s.radius)],o);f.set([s.fuel??0,s.smoke??0,s.heat??0,s.outward??0],o+4);f.set([...(s.velocity??[0,0,0]),s.oxidizer??0],o+8);});
  this.device.queue.writeBuffer(this.uniformSlot(slot),0,f);
 }
 group(name,entries){return this.device.createBindGroup({layout:this.layouts[name],entries:entries.map(([binding,resource])=>({binding,resource:resource.createView?resource.createView():resource}))});}
 dispatch(encoder,name,entries,profiler){
  const pass=encoder.beginComputePass(profiler?.pass?.('fluid-'+name)??{});pass.setPipeline(this.pipelines[name]);pass.setBindGroup(0,this.group(name,entries));
  pass.dispatchWorkgroups(...this.dims.map(n=>Math.ceil(n/4)));pass.end();
 }
 // One solver step. Semi-Lagrangian advection is unconditionally stable; dt is still capped.
 step(encoder,dt,wind,profiler,slot=0){
  if(!this.active)return false;dt=Math.min(Math.max(dt,0),1/20);this.time+=dt;
  const u={buffer:this.uniformSlot(slot)};
  this.write(dt,wind,slot);
  if(!this.cleared){this.dispatch(encoder,'clear',[[0,u],[4,this.vel[0]],[5,this.scal[0]]]);this.cleared=true;}
  const [v0,v1]=this.vel,[s0,s1]=this.scal;
  this.dispatch(encoder,'advect',[[0,u],[1,v0],[2,s0],[3,this.sampler],[4,v1],[5,s1]],profiler);
  this.dispatch(encoder,'vorticity',[[0,u],[1,v1],[4,v0]],profiler);
  this.dispatch(encoder,'divergence',[[0,u],[1,v0],[6,this.div]],profiler);
  for(let i=0;i<this.params.jacobi;i++)this.dispatch(encoder,'jacobi',[[0,u],[7,this.pressure[i%2]],[8,this.div],[9,this.pressure[(i+1)%2]]]);
  this.dispatch(encoder,'project',[[0,u],[1,v0],[7,this.pressure[this.params.jacobi%2]],[4,v1]],profiler);
  this.vel=[v1,v0];this.scal=[s1,s0];return true;
 }
 // Catch the solver up to an event's simulated time in sub-steps of at most 1/20 s, taking the
 // event's sources at each sub-step. Long gaps (stalls, sparse test captures) are bounded.
 advance(encoder,target,sourcesAt,wind,profiler,maxSteps=24){
  if(!this.active)return 0;let steps=0;
  if(target-this.time>maxSteps/20)this.time=target-maxSteps/20;
  while(this.time<target-1e-6&&steps<maxSteps){const dt=Math.min(1/20,target-this.time);this.setSources(sourcesAt(this.time+dt));this.step(encoder,dt,wind,steps?null:profiler,steps);steps++;}
  return steps;
 }
 // Current scalar field for rendering (smoke, flame, heat, fuel).
 get field(){return this.scal[0];}
 destroy(){for(const t of this.textures)t.destroy();for(const b of this.uniforms)b.destroy();}
}
