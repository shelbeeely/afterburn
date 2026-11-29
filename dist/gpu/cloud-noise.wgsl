// Tileable cloud noise baked once at startup (128^3 RGBA8), after the approach used for real-time
// cumulus (Schneider, "The real-time volumetric cloudscapes of Horizon Zero Dawn", 2015):
//   r  Perlin-Worley: Perlin fbm remapped by inverted Worley fbm -> billowy, connected cauliflower shapes
//   g  Worley fbm, low frequency    } erosion detail for cloud edges at
//   b  Worley fbm, medium frequency } increasing frequency
//   a  Worley fbm, high frequency   }
@group(0) @binding(0) var output:texture_storage_3d<rgba8unorm,write>;
const SIZE=128.;
fn hash3(p:vec3f)->vec3f{
 var q=vec3f(dot(p,vec3f(127.1,311.7,74.7)),dot(p,vec3f(269.5,183.3,246.1)),dot(p,vec3f(113.5,271.9,124.6)));
 return fract(sin(q)*43758.5453123);
}
// Periodic gradient noise with period `period` cells.
fn perlin(p:vec3f,period:f32)->f32{
 let i=floor(p);let f=fract(p);let u=f*f*f*(f*(f*6.-15.)+10.);
 var n=0.;
 for(var k=0;k<8;k++){
  let o=vec3f(f32(k&1),f32((k>>1)&1),f32((k>>2)&1));
  let g=normalize(hash3((i+o)%period)*2.-1.);
  let w=mix(1.-u,u,o);
  n+=dot(g,f-o)*w.x*w.y*w.z;
 }
 return n*.5+.5;
}
// Periodic Worley (distance to nearest feature point), inverted so cells are bright blobs.
fn worley(p:vec3f,period:f32)->f32{
 let i=floor(p);let f=fract(p);var d=1.e9;
 for(var z=-1;z<=1;z++){for(var y=-1;y<=1;y++){for(var x=-1;x<=1;x++){
  let o=vec3f(f32(x),f32(y),f32(z));let c=(i+o+period)%period;
  let r=o+hash3(c)-f;d=min(d,dot(r,r));
 }}}
 return 1.-clamp(sqrt(d),0.,1.);
}
fn worleyFbm(p:vec3f,period:f32)->f32{return worley(p,period)*.625+worley(p*2.,period*2.)*.25+worley(p*4.,period*4.)*.125;}
fn remap(v:f32,a:f32,b:f32,c:f32,d:f32)->f32{return c+(v-a)/(b-a)*(d-c);}
@compute @workgroup_size(4,4,4) fn main(@builtin(global_invocation_id) id:vec3u){
 if(any(id>=vec3u(128u))){return;}
 let uv=(vec3f(id)+.5)/SIZE;
 var pfbm=0.;var amp=.5;var freq=4.;
 for(var o=0;o<4;o++){pfbm+=amp*perlin(uv*freq,freq);amp*=.5;freq*=2.;}
 pfbm=clamp(pfbm*1.1-.05,0.,1.);
 let w4=worleyFbm(uv*4.,4.);
 let perlinWorley=clamp(remap(pfbm,w4-1.,1.,0.,1.),0.,1.);
 textureStore(output,vec3i(id),vec4f(perlinWorley,worleyFbm(uv*6.,6.),worleyFbm(uv*12.,12.),worleyFbm(uv*24.,24.)));
}
