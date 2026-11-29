// Optical-depth cache: all twelve baked fluid states are lit once per weather.
// Optical depths are stored as sqrt(tau/16) in RGBA8: fine steps where direct light is
// visible (tau<2) while dense cores still reach tau=16 for multiple-scattering darkening.
// sunSigma.w carries the same extinction scale the view march applies to this medium.
struct Params{sizeKind:vec4u,sunSigma:vec4f,origin:vec4f,extent:vec4f,wind:vec4f};
@group(0) @binding(0) var<uniform> u:Params;
@group(0) @binding(1) var density:texture_3d<f32>;
@group(0) @binding(2) var linearSampler:sampler;
@group(0) @binding(3) var light:texture_storage_3d<rgba8unorm,write>;
var<private> frame:f32;
var<private> worldOrigin:vec3f;
fn sampleDensity(p:vec3f)->f32{
 var uv=(p-worldOrigin)/u.extent.xyz;
 if(uv.y<0.||uv.y>1.){return 0.;}
 if(u.sizeKind.w>0u&&any(abs(uv-.5)>vec3f(.5))){return 0.;}
 if(u.sizeKind.w==2u){let tile=vec3f(frame-2.*floor(frame/2.),floor(frame/2.)-3.*floor(frame/6.),floor(frame/6.));let size=vec3f(textureDimensions(density))/vec3f(2.,3.,2.);uv=(clamp(uv,.5/size,vec3f(1.)-.5/size)+tile)/vec3f(2.,3.,2.);}
 let raw=textureSampleLevel(density,linearSampler,uv,0.).r;
 // Steam uses the view march's threshold remap so shadowing matches visible density.
 let base=select(raw,max(0.,(raw-.06)/.94),u.sizeKind.w>0u);
 return base*u.sunSigma.w;
}
@compute @workgroup_size(4,4,4) fn main(@builtin(global_invocation_id) id:vec3u){
 let size=u.sizeKind.xyz;let dims=textureDimensions(light);if(any(id>=dims)){return;}
 var local=id;frame=0.;worldOrigin=u.origin.xyz;
 if(u.sizeKind.w==2u){let tile=id/size;frame=f32(tile.x+tile.y*2u+tile.z*6u);local=id%size;let drift=u.wind.x*frame/max(1.,u.extent.w-1.)*u.wind.z*.14;worldOrigin+=vec3f(drift,0.,drift*.2);}
 let p=worldOrigin+(vec3f(local)+.5)/vec3f(size)*u.extent.xyz;
 if(sampleDensity(p)<.00005){textureStore(light,vec3i(id),vec4f(0.,0.,1.,1.));return;}
 var optical=0.;var distance=0.;var step=select(80.,8.,u.sizeKind.w>0u);
 for(var j=0;j<18;j++){optical+=sampleDensity(p+u.sunSigma.xyz*(distance+step*.5))*step;distance+=step;step*=1.35;if(optical>16.){break;}}
 var engine=0.;var visibility=1.;
 if(u.sizeKind.w>0u){let delta=vec3f(0.,14.,0.)-p;let step=length(delta)/8.;for(var j=0;j<8;j++){engine+=sampleDensity(p+delta*(f32(j)+.5)/8.)*step;}
 var dirs=array<vec3f,5>(vec3f(0.,1.,0.),vec3f(.707,.707,0.),vec3f(-.707,.707,0.),vec3f(0.,.707,.707),vec3f(0.,.707,-.707));visibility=0.;
 for(var k=0;k<5;k++){var depth=0.;var step=3.;var distance=0.;for(var j=0;j<6;j++){depth+=sampleDensity(p+dirs[k]*(distance+step*.5))*step;distance+=step;step*=2.;if(depth>9.){break;}}visibility+=exp(-depth)/5.;}}
 textureStore(light,vec3i(id),vec4f(sqrt(min(16.,optical)/16.),sqrt(min(16.,engine)/16.),visibility,1.));
}
