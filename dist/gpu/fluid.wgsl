// Live Eulerian gas solver for failure events (fireballs, leaks, cold vapour).
// Fields in world metres (coarse velocity grid, fine scalar grid):
//   vel  rgba16float  xyz velocity (m/s), w released oxidizer (LOX/NTO) concentration
//   scal rgba16float  r smoke/vapour density, g flame (0..1), b heat (render units, <0 = cold), a fuel
// The scalar layout matches the offline Mantaflow bank (smoke, flame, heat/3, fuel) so the
// failure renderer can sample either. This is a reduced-order solver: semi-Lagrangian
// advection, Boussinesq buoyancy (hot rises, cold dense vapour sinks), vorticity confinement,
// a single-step fuel+air combustion closure and a Jacobi pressure projection. It is not a
// validated combustion or cryogenic-flow model.
struct Source{pos:vec4f,rates:vec4f,vel:vec4f};
// pos: xyz world m, w radius m. rates: fuel/s, smoke/s, heat/s (negative = cold), outward m/s.
// vel: xyz directed velocity m/s, w oxidizer/s. A source is active when its radius > 0.
//
// Two resolutions (wavelet-turbulence style): velocity, oxidizer, buoyancy and the pressure solve run
// on the coarse grid; the visible scalars (smoke, flame, heat, fuel) advect, burn and render on a
// finer grid driven by the trilinearly interpolated coarse velocity. Fine scalars use MacCormack
// advection (forward pass, backward error correction, local min/max limiter) to keep small features
// that plain semi-Lagrangian advection would blur away within a few frames.
struct P{
 grid:vec4f,    // coarse nx, ny, nz cells, cell size m (cubic cells; the domain may be a box)
 fine:vec4f,    // fine scalar grid nx, ny, nz, cell size m (same domain)
 clock:vec4f,   // dt s, time s
 origin:vec4f,  // world origin of cell (0,0,0) corner; w: floor (1 = solid ground at y=0 face)
 wind:vec4f,    // xyz ambient wind m/s, w relaxation toward wind 1/s
 buoy:vec4f,    // x heat buoyancy m/s^2 per heat unit, y smoke weight, z flame gain (per fuel/s), w vorticity epsilon
 burn:vec4f,    // x ignition heat, y burn rate 1/s, z heat per fuel, w soot per fuel
 decay:vec4f,   // x smoke loss 1/s, y heat cooling 1/s, z flame decay 1/s, w cold-vapour warming 1/s
 mix:vec4f,     // x hypergolic (1: fuel+oxidizer ignite on contact), y oxidizer air-equivalence, z turbulent flame speed m/s, w sub-grid turbulence
 src:array<Source,4>
};
@group(0) @binding(0) var<uniform> u:P;
@group(0) @binding(1) var velIn:texture_3d<f32>;
@group(0) @binding(2) var scalIn:texture_3d<f32>;
@group(0) @binding(3) var linearSampler:sampler;
@group(0) @binding(4) var velOut:texture_storage_3d<rgba16float,write>;
@group(0) @binding(5) var scalOut:texture_storage_3d<rgba16float,write>;
@group(0) @binding(6) var divOut:texture_storage_3d<r32float,write>;
@group(0) @binding(7) var pIn:texture_3d<f32>;
@group(0) @binding(8) var divIn:texture_3d<f32>;
@group(0) @binding(9) var pOut:texture_storage_3d<r32float,write>;
@group(0) @binding(10) var hatIn:texture_3d<f32>;
@group(0) @binding(11) var noise:texture_3d<f32>;
@group(0) @binding(12) var repeatSampler:sampler;

fn dims()->vec3i{return vec3i(u.grid.xyz);}
fn fdims()->vec3i{return vec3i(u.fine.xyz);}
fn inside(c:vec3i)->bool{return all(c>=vec3i(0))&&all(c<dims());}
fn insideF(c:vec3i)->bool{return all(c>=vec3i(0))&&all(c<fdims());}
fn edge(c:vec3i)->vec3i{return clamp(c,vec3i(0),dims()-vec3i(1));}
fn edgeF(c:vec3i)->vec3i{return clamp(c,vec3i(0),fdims()-vec3i(1));}
fn vel(c:vec3i)->vec3f{
 // Open sides and top extrapolate; a solid floor reflects vertical motion.
 var q=c;if(u.origin.w>.5&&q.y<0){return textureLoad(velIn,edge(vec3i(q.x,0,q.z)),0).xyz*vec3f(1.,-1.,1.);}
 return textureLoad(velIn,edge(q),0).xyz;
}
fn oxidizer(c:vec3i)->f32{return textureLoad(velIn,c,0).w;}
fn airFraction(fuel:f32,smoke:f32,ox:f32)->f32{return clamp(1.-fuel*.6-smoke*.25+ox*u.mix.y,.12,1.);}
fn burnAmount(fuel:f32,smoke:f32,heat:f32,ox:f32,dt:f32)->f32{
 let lit=heat>u.burn.x||(u.mix.x>.5&&ox>.02);
 return select(0.,fuel*(1.-exp(-u.burn.y*airFraction(fuel,smoke,ox)*dt)),lit&&fuel>0.);
}
// Fine-grid velocity: interpolated coarse flow plus procedural sub-grid eddies (wavelet-turbulence
// style) whose strength follows the local resolved speed, so small-scale rolling appears where the
// flow is energetic. Two octaves of tileable noise, scrolled in time.
fn fineVelocity(centre:vec3f)->vec4f{
 let F=vec3f(fdims());let vs=textureSampleLevel(velIn,linearSampler,centre/F,0.);
 let p=centre/6.;let t=u.clock.y;
 let a=textureSampleLevel(noise,repeatSampler,p/32.+vec3f(0.,-t*.05,t*.02),0.).xyz-.5;
 let b=textureSampleLevel(noise,repeatSampler,p/13.+vec3f(t*.07,-t*.11,0.),0.).xyz-.5;
 let amplitude=u.mix.w*(length(vs.xyz)+1.5);
 return vec4f(vs.xyz+(a*.65+b*.35)*2.*amplitude,vs.w);
}
fn sourceWeight(src:Source,p:vec3f,cell:f32)->f32{let d=p-src.pos.xyz;let r=max(src.pos.w,cell);return exp(-dot(d,d)/(r*r));}

@compute @workgroup_size(4,4,4) fn clear(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);
 if(insideF(c)){textureStore(scalOut,c,vec4f(0.));}
 if(inside(c)){textureStore(velOut,c,vec4f(0.));}
}

// Coarse velocity step: advection, source momentum, buoyancy from the fine scalars, wind relaxation.
@compute @workgroup_size(4,4,4) fn advect(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!inside(c)){return;}
 let N=vec3f(dims());let cell=u.grid.w;let dt=u.clock.x;
 let centre=vec3f(c)+.5;let p=u.origin.xyz+centre*cell;
 var v=textureLoad(velIn,c,0).xyz;
 let back=(centre-v*dt/cell)/N;
 let vs=textureSampleLevel(velIn,linearSampler,back,0.);v=vs.xyz;var ox=max(vs.w,0.);
 // Fine scalars averaged over this coarse cell by trilinear filtering at its centre.
 let s=textureSampleLevel(scalIn,linearSampler,centre/N,0.);
 for(var i=0;i<4;i++){
  let src=u.src[i];if(src.pos.w<=0.){continue;}
  let w=sourceWeight(src,p,cell);if(w<.002){continue;}
  ox+=src.vel.w*w*dt;
  let d=p-src.pos.xyz;let radial=select(vec3f(0.),normalize(d),dot(d,d)>1e-6)*src.rates.w;
  v=mix(v,radial+src.vel.xyz,clamp(w*dt*8.,0.,1.));
 }
 // Oxidizer is consumed where the fine field burns (estimated from the cell average).
 ox=max(0.,ox-burnAmount(s.a,s.r,s.b,ox,dt)*.5)*exp(-.05*dt);
 // Boussinesq buoyancy: positive heat rises, negative (cold, dense) vapour sinks.
 v.y+=(u.buoy.x*s.b-u.buoy.y*s.r)*dt;
 v+=(u.wind.xyz-v)*clamp(u.wind.w*dt,0.,1.);
 if(u.origin.w>.5&&c.y==0){v.y=max(v.y,0.);}
 textureStore(velOut,c,vec4f(v,ox));
}

// Fine scalar step 1: semi-Lagrangian prediction (the MacCormack "hat" field).
@compute @workgroup_size(4,4,4) fn scalarAdvect(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!insideF(c)){return;}
 let F=vec3f(fdims());let centre=vec3f(c)+.5;
 let v=fineVelocity(centre).xyz;
 textureStore(scalOut,c,textureSampleLevel(scalIn,linearSampler,(centre-v*u.clock.x/u.fine.w)/F,0.));
}

// Fine scalar step 2: MacCormack correction with a min/max limiter, then sources and combustion.
@compute @workgroup_size(4,4,4) fn scalarCorrect(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!insideF(c)){return;}
 let F=vec3f(fdims());let cell=u.fine.w;let dt=u.clock.x;
 let centre=vec3f(c)+.5;let p=u.origin.xyz+centre*cell;
 let vs=fineVelocity(centre);let v=vs.xyz;let ox=max(vs.w,0.);
 let hat=textureLoad(hatIn,c,0);
 let ahead=textureSampleLevel(hatIn,linearSampler,(centre+v*dt/cell)/F,0.);
 var s=hat+.5*(textureLoad(scalIn,c,0)-ahead);
 // Limiter: stay within the values the back-traced point was interpolated from.
 let back=centre-v*dt/cell-.5;let b=vec3i(floor(back));
 var lo=vec4f(1e9);var hi=vec4f(-1e9);
 for(var k=0;k<8;k++){let q=textureLoad(scalIn,edgeF(b+vec3i(k&1,(k>>1)&1,(k>>2)&1)),0);lo=min(lo,q);hi=max(hi,q);}
 s=clamp(s,lo,hi);
 var smoke=s.r;var flame=s.g;var heat=s.b;var fuel=s.a;
 // Flame propagation through a fuel-air mixture: a fuel-laden cell ignites when burning gas lies
 // within one flame-speed step (S*dt) of it, so the front crosses premixed vapour at the turbulent
 // flame speed independent of grid resolution (explicit diffusion would be capped by stability).
 if(fuel>.02&&u.mix.z>0.){
  let reach=u.mix.z*dt/cell;var nearHeat=0.;
  for(var a=0;a<3;a++){var o=vec3f(0.);o[a]=reach;nearHeat=max(nearHeat,max(textureSampleLevel(scalIn,linearSampler,(centre+o)/F,0.).b,textureSampleLevel(scalIn,linearSampler,(centre-o)/F,0.).b));}
  if(nearHeat>u.burn.x*2.){heat=max(heat,u.burn.x*1.05);}
 }
 // Sources: released propellant, vapour or a pressure-vessel burst.
 for(var i=0;i<4;i++){
  let src=u.src[i];if(src.pos.w<=0.){continue;}
  let w=sourceWeight(src,p,cell);if(w<.002){continue;}
  fuel+=src.rates.x*w*dt;smoke+=src.rates.y*w*dt;heat+=src.rates.z*w*dt;
 }
 // Fuel burns once local heat exceeds ignition; burning releases heat, soot and visible flame.
 // Mixing-limited closure: a dense fuel/soot core is oxygen-starved, so it burns at its edges
 // where air is entrained and its interior makes soot, as in fuel-rich propellant fireballs.
 // Released oxidizer (a ruptured LOX tank, or NTO) premixes with the fuel; hypergolic pairs
 // ignite on contact without an ignition source.
 let burned=burnAmount(fuel,smoke,heat,ox,dt);
 if(burned>0.){fuel-=burned;heat=max(heat,u.burn.x)+burned*u.burn.z;smoke+=burned*u.burn.w;}
 flame=max(flame*exp(-u.decay.z*dt),clamp(burned/max(dt,1e-4)*u.buoy.z,0.,1.));
 smoke*=exp(-u.decay.x*dt);
 heat=select(heat*exp(-u.decay.w*dt),heat*exp(-u.decay.y*dt),heat>0.);
 heat=min(heat,3.);
 textureStore(scalOut,c,vec4f(max(smoke,0.),clamp(flame,0.,1.),heat,max(fuel,0.)));
}

fn curl(c:vec3i)->vec3f{
 let h=2.*u.grid.w;
 let dx=(vel(c+vec3i(1,0,0))-vel(c-vec3i(1,0,0)))/h;
 let dy=(vel(c+vec3i(0,1,0))-vel(c-vec3i(0,1,0)))/h;
 let dz=(vel(c+vec3i(0,0,1))-vel(c-vec3i(0,0,1)))/h;
 return vec3f(dy.z-dz.y,dz.x-dx.z,dx.y-dy.x);
}
// Vorticity confinement restores small-scale rolling lost to numerical diffusion.
@compute @workgroup_size(4,4,4) fn vorticity(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!inside(c)){return;}
 let w=curl(c);
 let g=vec3f(length(curl(c+vec3i(1,0,0)))-length(curl(c-vec3i(1,0,0))),length(curl(c+vec3i(0,1,0)))-length(curl(c-vec3i(0,1,0))),length(curl(c+vec3i(0,0,1)))-length(curl(c-vec3i(0,0,1))));
 var v=vel(c);
 if(dot(g,g)>1e-12){v+=u.buoy.w*u.grid.w*cross(normalize(g),w)*u.clock.x;}
 textureStore(velOut,c,vec4f(v,oxidizer(c)));
}

@compute @workgroup_size(4,4,4) fn divergence(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!inside(c)){return;}
 let h=2.*u.grid.w;
 let d=(vel(c+vec3i(1,0,0)).x-vel(c-vec3i(1,0,0)).x+vel(c+vec3i(0,1,0)).y-vel(c-vec3i(0,1,0)).y+vel(c+vec3i(0,0,1)).z-vel(c-vec3i(0,0,1)).z)/h;
 textureStore(divOut,c,vec4f(d,0.,0.,0.));
}

fn pressure(c:vec3i,centre:f32)->f32{
 // Floor: zero normal gradient. Open sides/top: ambient (zero) pressure.
 if(u.origin.w>.5&&c.y<0){return centre;}
 if(!inside(c)){return 0.;}
 return textureLoad(pIn,c,0).r;
}
@compute @workgroup_size(4,4,4) fn jacobi(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!inside(c)){return;}
 let centre=textureLoad(pIn,c,0).r;let h=u.grid.w;
 let sum=pressure(c+vec3i(1,0,0),centre)+pressure(c-vec3i(1,0,0),centre)+pressure(c+vec3i(0,1,0),centre)+pressure(c-vec3i(0,1,0),centre)+pressure(c+vec3i(0,0,1),centre)+pressure(c-vec3i(0,0,1),centre);
 textureStore(pOut,c,vec4f((sum-textureLoad(divIn,c,0).r*h*h)/6.,0.,0.,0.));
}

@compute @workgroup_size(4,4,4) fn project(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!inside(c)){return;}
 let centre=textureLoad(pIn,c,0).r;let h=2.*u.grid.w;
 let grad=vec3f(pressure(c+vec3i(1,0,0),centre)-pressure(c-vec3i(1,0,0),centre),pressure(c+vec3i(0,1,0),centre)-pressure(c-vec3i(0,1,0),centre),pressure(c+vec3i(0,0,1),centre)-pressure(c-vec3i(0,0,1),centre))/h;
 var v=textureLoad(velIn,c,0).xyz-grad;
 if(u.origin.w>.5&&c.y==0){v.y=max(v.y,0.);}
 textureStore(velOut,c,vec4f(v,oxidizer(c)));
}
