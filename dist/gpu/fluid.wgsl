// Live Eulerian gas solver for failure events (fireballs, leaks, cold vapour).
// Fields on an N^3 grid in world metres:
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
struct P{
 grid:vec4f,    // nx, ny, nz cells, cell size m (cubic cells; the domain may be a box)
 clock:vec4f,   // dt s, time s
 origin:vec4f,  // world origin of cell (0,0,0) corner; w: floor (1 = solid ground at y=0 face)
 wind:vec4f,    // xyz ambient wind m/s, w relaxation toward wind 1/s
 buoy:vec4f,    // x heat buoyancy m/s^2 per heat unit, y smoke weight, z flame gain (per fuel/s), w vorticity epsilon
 burn:vec4f,    // x ignition heat, y burn rate 1/s, z heat per fuel, w soot per fuel
 decay:vec4f,   // x smoke loss 1/s, y heat cooling 1/s, z flame decay 1/s, w cold-vapour warming 1/s
 mix:vec4f,     // x hypergolic (1: fuel+oxidizer ignite on contact), y oxidizer air-equivalence, z turbulent flame speed m/s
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

fn dims()->vec3i{return vec3i(u.grid.xyz);}
fn inside(c:vec3i)->bool{return all(c>=vec3i(0))&&all(c<dims());}
fn edge(c:vec3i)->vec3i{return clamp(c,vec3i(0),dims()-vec3i(1));}
fn vel(c:vec3i)->vec3f{
 // Open sides and top extrapolate; a solid floor reflects vertical motion.
 var q=c;if(u.origin.w>.5&&q.y<0){return textureLoad(velIn,edge(vec3i(q.x,0,q.z)),0).xyz*vec3f(1.,-1.,1.);}
 return textureLoad(velIn,edge(q),0).xyz;
}
fn oxidizer(c:vec3i)->f32{return textureLoad(velIn,c,0).w;}

@compute @workgroup_size(4,4,4) fn clear(@builtin(global_invocation_id) id:vec3u){
 if(!inside(vec3i(id))){return;}
 textureStore(velOut,vec3i(id),vec4f(0.));textureStore(scalOut,vec3i(id),vec4f(0.));
}

@compute @workgroup_size(4,4,4) fn advect(@builtin(global_invocation_id) id:vec3u){
 let c=vec3i(id);if(!inside(c)){return;}
 let N=vec3f(dims());let cell=u.grid.w;let dt=u.clock.x;
 let centre=vec3f(c)+.5;let p=u.origin.xyz+centre*cell;
 var v=textureLoad(velIn,c,0).xyz;
 // Back-trace in grid units and sample the previous state (trilinear, clamped at the walls).
 let back=(centre-v*dt/cell)/N;
 let vs=textureSampleLevel(velIn,linearSampler,back,0.);v=vs.xyz;var ox=max(vs.w,0.);
 var s=textureSampleLevel(scalIn,linearSampler,back,0.);
 var smoke=s.r;var flame=s.g;var heat=s.b;var fuel=s.a;
 // Flame propagation through a fuel-air mixture: heat diffuses into fuel-laden cells with a
 // turbulent diffusivity S*cell, so a front crosses premixed vapour at roughly the flame speed.
 if(fuel>.02&&u.mix.z>0.){
  let k=min(1./6.,u.mix.z*cell*dt/(cell*cell));
  var lap=-6.*textureLoad(scalIn,c,0).b;
  for(var a=0;a<3;a++){var o=vec3i(0);o[a]=1;lap+=textureLoad(scalIn,edge(c+o),0).b+textureLoad(scalIn,edge(c-o),0).b;}
  heat=max(heat,heat+k*lap);
 }
 // Sources: released propellant, vapour or a pressure-vessel burst impulse.
 for(var i=0;i<4;i++){
  let src=u.src[i];if(src.pos.w<=0.){continue;}
  let d=p-src.pos.xyz;let r=max(src.pos.w,cell);let w=exp(-dot(d,d)/(r*r));
  if(w<.002){continue;}
  fuel+=src.rates.x*w*dt;smoke+=src.rates.y*w*dt;heat+=src.rates.z*w*dt;ox+=src.vel.w*w*dt;
  let radial=select(vec3f(0.),normalize(d),dot(d,d)>1e-6)*src.rates.w;
  v=mix(v,radial+src.vel.xyz,clamp(w*dt*8.,0.,1.));
 }
 // Fuel burns once local heat exceeds ignition; burning releases heat, soot and visible flame.
 // Mixing-limited closure: a dense fuel/soot core is oxygen-starved, so it burns at its edges
 // where air is entrained and its interior makes soot, as in fuel-rich propellant fireballs.
 // Released oxidizer (a ruptured LOX tank, or NTO) premixes with the fuel and is consumed by burning;
 // hypergolic pairs ignite on contact without an ignition source.
 var burned=0.;
 let air=clamp(1.-fuel*.6-smoke*.25+ox*u.mix.y,.12,1.);
 let lit=heat>u.burn.x||(u.mix.x>.5&&ox>.02);
 if(lit&&fuel>0.){burned=fuel*(1.-exp(-u.burn.y*air*dt));fuel-=burned;ox=max(0.,ox-burned*.5);heat=max(heat,u.burn.x)+burned*u.burn.z;smoke+=burned*u.burn.w;}
 ox*=exp(-.05*dt);
 flame=max(flame*exp(-u.decay.z*dt),clamp(burned/max(dt,1e-4)*u.buoy.z,0.,1.));
 smoke*=exp(-u.decay.x*dt);
 heat=select(heat*exp(-u.decay.w*dt),heat*exp(-u.decay.y*dt),heat>0.);
 heat=min(heat,3.);
 // Boussinesq buoyancy: positive heat rises, negative (cold, dense) vapour sinks.
 v.y+=(u.buoy.x*heat-u.buoy.y*smoke)*dt;
 v+=(u.wind.xyz-v)*clamp(u.wind.w*dt,0.,1.);
 if(u.origin.w>.5&&c.y==0){v.y=max(v.y,0.);}
  textureStore(velOut,c,vec4f(v,ox));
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
