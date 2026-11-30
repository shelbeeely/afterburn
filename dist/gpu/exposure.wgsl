// Camera auto-exposure response to bright emitters (fireballs, ignition plumes).
// One workgroup samples the HDR emissive layer (exhaust + failure fire) on a coarse grid and eases
// a stored exposure multiplier toward a target: real cameras stop down within a fraction of a
// second when a fireball fills the frame and recover over a second or two. Nothing is read back
// to the CPU; the final composite reads the multiplier from the storage buffer.
struct Params{dt:f32,strength:f32,darken:f32,recover:f32};
@group(0) @binding(0) var<uniform> u:Params;
@group(0) @binding(1) var emissive:texture_2d<f32>;
@group(0) @binding(2) var<storage,read_write> state:vec4f; // x exposure multiplier, y measured emissive coverage
const HIGHLIGHT=4.;
var<workgroup> partial:array<f32,64>;
var<workgroup> hot:array<f32,64>;
@compute @workgroup_size(64) fn main(@builtin(local_invocation_index) i:u32){
 let dims=vec2f(textureDimensions(emissive));var sum=0.;var bright=0.;
 // 64 threads x 16 samples = a 32 x 32 grid over the frame, centre-weighted like a camera meter.
 for(var k=0u;k<16u;k++){
  let cell=i*16u+k;let g=vec2f(f32(cell%32u),f32(cell/32u));let uv=(g+.5)/32.;
  let c=textureLoad(emissive,vec2i(uv*dims),0).rgb;let lum=dot(max(c,vec3f(0.)),vec3f(.2126,.7152,.0722));
  let weight=1.-.5*min(1.,length(uv-.5)*1.6);
  sum+=log2(1.+lum)*weight;
  // Highlight protection: samples hot enough to clip pull exposure down further, as a camera
  // meter does so a fireball keeps its coloured rim instead of burning out to white.
  bright+=smoothstep(2.,8.,lum)*weight;
 }
 partial[i]=sum;hot[i]=bright;workgroupBarrier();
 for(var stride=32u;stride>0u;stride/=2u){if(i<stride){partial[i]+=partial[i+stride];hot[i]+=hot[i+stride];}workgroupBarrier();}
 if(i==0u){
  let coverage=partial[0]/(1024.*.8);let highlights=hot[0]/(1024.*.8);
  let aim=1./(1.+u.strength*coverage+HIGHLIGHT*highlights);
  var exposure=state.x;if(exposure<=0.||exposure>1.){exposure=1.;}
  // Stop down quickly, open up slowly.
  let rate=select(u.recover,u.darken,aim<exposure);
  exposure=mix(aim,exposure,exp(-u.dt*rate));
  state=vec4f(clamp(exposure,.05,1.),coverage,0.,0.);
 }
}
