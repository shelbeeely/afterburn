// Bounded ray march through twelve fluid-simulated smoke / flame / heat snapshots.
struct Frame{inverseProjection:mat4x4f,cameraWorld:mat4x4f,eyeAge:vec4f,originRadius:vec4f,info:vec4f,sunDir:vec4f,sunColor:vec4f,look:vec4f,domain:vec4f,tint:vec4f};
// tint: smoke colour from the fuel mix (orange-brown NO2 for hypergolic propellants; white otherwise).
// look: x soot weight, y smoke albedo scale, z flame radiance scale (fuel mix; see fireball.js),
//       w = 1 when `density` is the live fluid solver field rather than the offline bank.
// domain: live solver world origin (xyz) and cube extent (w), metres.
@group(0) @binding(0) var<uniform> u:Frame;
@group(0) @binding(1) var density:texture_3d<f32>;
@group(0) @binding(2) var linearSampler:sampler;
@group(0) @binding(3) var depth:texture_depth_2d;
@group(0) @binding(4) var detail:texture_3d<f32>;
@group(0) @binding(5) var repeatSampler:sampler;
struct V{@builtin(position) p:vec4f,@location(0) uv:vec2f};
@vertex fn vs(@builtin(vertex_index) i:u32)->V{var a=array<vec2f,3>(vec2f(-1.,-1.),vec2f(3.,-1.),vec2f(-1.,3.));var o:V;o.p=vec4f(a[i],0.,1.);o.uv=vec2f(a[i].x*.5+.5,.5-a[i].y*.5);return o;}
// Twelve true Mantaflow states in a 2 x 3 x 2 atlas. Clamp within each
// tile so hardware filtering never mixes neighboring animation states.
fn bankUV(uv:vec3f,f:f32)->vec3f{
 let frame=floor(f);let tile=vec3f(frame%2.,floor(frame/2.)%3.,floor(frame/6.));
 let tiles=vec3f(2.,3.,2.);let halfTexel=tiles/vec3f(textureDimensions(density))*.5;
 return (clamp(uv,halfTexel,vec3f(1.)-halfTexel)+tile)/tiles;
}
// More of the fixed atlas budget is allocated to the reaction phase. The
// caller's timeline stays uniform; these source-frame knots preserve its timing.
fn frameIndex(frame:f32)->f32{
 let source=3.+clamp(frame,0.,11.)*(93./11.);
 let knots=array<f32,12>(3.,6.,10.,14.,19.,25.,32.,40.,52.,66.,81.,96.);
 for(var i=0u;i<11u;i++){if(source<=knots[i+1u]){return f32(i)+(source-knots[i])/(knots[i+1u]-knots[i]);}}
 return 11.;
}
fn live()->bool{return u.look.w>.5;}
// Live solver: the field already evolves in time, so sample it directly. The same detail-noise
// warp adds sub-cell structure; only a narrow band fades at the domain walls.
fn liveField(uv:vec3f)->vec3f{
 if(any(abs(uv-.5)>vec3f(.5))){return vec3f(0.);}
 // Two noise octaves: one warps the lookup by ~1.5 cells, the other erodes thin smoke into
 // billows (the cloud march does the same). This adds sub-cell detail; the grid sets the flow.
 let n=textureSampleLevel(detail,repeatSampler,uv*6.+vec3f(0.,-u.eyeAge.w*.03,0.),0.);
 let m=textureSampleLevel(detail,repeatSampler,uv*17.+n.rgb*.4,0.);
 // Third octave at roughly the fine grid's cell scale (~1/128 of the domain) for filament edges.
 let q=textureSampleLevel(detail,repeatSampler,uv*46.+m.rgb*.3,0.);
 let wall=min(min(min(uv.x,uv.y),uv.z),min(min(1.-uv.x,1.-uv.y),1.-uv.z));
 let boundary=smoothstep(0.,.06,wall+(n.a-.5)*.04);
 var s=max(vec3f(0.),textureSampleLevel(density,linearSampler,clamp(uv+(n.rgb-.5)*.02+(m.rgb-.5)*.006+(q.rgb-.5)*.003,vec3f(0.),vec3f(1.)),0.).rgb);
 let billow=mix(mix(m.g,n.r,.4),q.g,.3);
 s.r=max(0.,s.r-(1.-billow)*.35*(1.-min(1.,s.r)))*mix(.75,1.25,m.b);
 // The reaction zone is cellular too: modulate flame and heat with the same billows.
 s.g*=mix(.45,1.35,billow);s.b*=mix(.7,1.15,billow);
 return boundary*s;
}
fn field(uv:vec3f,clockFrame:f32)->vec3f{
 if(any(abs(uv-.5)>vec3f(.5))||textureDimensions(density).x==1u){return vec3f(0.);}
 let frame=frameIndex(clockFrame);
 // One tileable 3D detail-noise fetch (the texture the cloud/steam march uses) does two jobs:
 // - warps the lookup by ~2 voxels, curling the bake's axis-aligned wavelet-turbulence streaks
 //   (a solver grid artifact visible as straight horizontal/vertical spikes) into filaments;
 // - erodes a wide boundary band, because late smoke fills the solver box and an 8% linear
 //   fade left flat box sides and tops.
 let n=textureSampleLevel(detail,repeatSampler,uv*4.+vec3f(0.,-clockFrame*.02,0.),0.);
 let warped=uv+(n.rgb-.5)*.05;
 let wall=min(min(min(uv.x,uv.y),uv.z),min(min(1.-uv.x,1.-uv.y),1.-uv.z));
 let boundary=smoothstep(0.,.24,wall+(n.a-.5)*.2);
 return boundary*mix(textureSampleLevel(density,linearSampler,bankUV(warped,frame),0.).rgb,
 textureSampleLevel(density,linearSampler,bankUV(warped,min(11.,floor(frame)+1.)),0.).rgb,fract(frame));
}
fn combine(a:vec3f,b:vec3f)->vec3f{
 let flame=a.g+b.g;return vec3f(a.r+b.r,flame,(a.b*a.g+b.b*b.g)/max(.00001,flame));
}
fn arrivalTime()->f32{return sqrt(2.*max(0.,u.info.w-6.)/9.80665);}
fn groundCenter()->vec3f{return vec3f(u.originRadius.x,20.,u.originRadius.z);}
fn at(p:vec3f)->vec3f{
 if(live()){var s=liveField((p-u.domain.xyz)/u.domain.w);if(u.eyeAge.w<0.){s.g=0.;}return s;}
 let age=max(0.,u.eyeAge.w);let pressure=u.sunColor.w>.5;
 let primary=select(u.originRadius.w*2.,mix(.446,.738,smoothstep(0.,.35,age))*u.originRadius.w,pressure);
 let local=(p-u.originRadius.xyz)/primary;let a=abs(u.info.z)*.173;
 let uv=vec3f(local.x*cos(a)-local.z*sin(a),local.y,local.x*sin(a)+local.z*cos(a))+.5;
 var sample=field(uv,clamp(u.info.x,0.,11.));
 if(pressure){
  let release=u.info.w;let arrival=arrivalTime();let front=max(6.,release-4.903325*age*age);
  // A continuous stretched fluid volume represents the descending fuel sheet;
  // its lower boundary follows gravity from the fixed rupture height.
  if(age>.15&&age<arrival+.7){
   let center=vec3f(u.originRadius.x,(release+front)*.5,u.originRadius.z);
   let span=max(40.,(release-front+12.)*2.2);
   let spillUV=(p-center)/vec3f(46.,span,46.)+.5;
   sample=combine(sample,field(spillUV,clamp(age*11./9.,0.,11.)));
  }
  if(age>=arrival){
   let groundAge=age-arrival;let localGround=(p-groundCenter())/vec3f(280.,200.,280.);
   let angle=a+1.7;let groundUV=vec3f(localGround.x*cos(angle)-localGround.z*sin(angle),localGround.y,localGround.x*sin(angle)+localGround.z*cos(angle))+.5;
   var ground=field(groundUV,clamp(.6+groundAge*11./9.,0.,11.));
   // Preserve optical thickness when the same 96 m source is stretched over
   // a 280 m apron; otherwise its rim hides the whole reaction region.
   ground.r*=96./280.;sample=combine(sample,ground);
  }
 }
 if(u.eyeAge.w<0.){sample.g=0.;}return sample;
}
fn effectRange(ray:vec3f)->vec2f{
 let pressure=u.sunColor.w>.5&&!live();let age=max(0.,u.eyeAge.w);
 let extent=select(vec3f(u.originRadius.w*1.415,u.originRadius.w,u.originRadius.w*1.415),vec3f(max(68.,u.originRadius.w*.523)),pressure);
 var low=u.originRadius.xyz-extent;var high=u.originRadius.xyz+extent;
 if(pressure){
  low.y=min(low.y,0.);high.y=max(high.y,u.info.w+40.);
  if(age>=arrivalTime()){low=min(low,groundCenter()-vec3f(200.,100.,200.));high=max(high,groundCenter()+vec3f(200.,100.,200.));}
 }
 if(live()){low=u.domain.xyz;high=u.domain.xyz+vec3f(u.domain.w);}
 low.y=max(0.,low.y);var near=0.;var far=100000.;
 for(var axis=0;axis<3;axis++){
  if(abs(ray[axis])<.000001){if(u.eyeAge[axis]<low[axis]||u.eyeAge[axis]>high[axis]){return vec2f(1.,0.);}}
  else{let a=(low[axis]-u.eyeAge[axis])/ray[axis];let b=(high[axis]-u.eyeAge[axis])/ray[axis];near=max(near,min(a,b));far=min(far,max(a,b));}
 }
 return vec2f(near,far);
}
struct Out{@location(0) smoke:vec4f,@location(1) fire:vec4f};
fn fireColor(flame:f32,temperature:f32)->vec3f{
 let hot=smoothstep(.16,.86,temperature);
 let core=smoothstep(.35,.78,flame)*smoothstep(.55,.9,temperature);
 var color=mix(vec3f(1.,.025,.001),vec3f(1.,.32,.018),hot);
 return mix(color,vec3f(1.,.96,.82),core);
}
@fragment fn fs(v:V)->Out{
 var out:Out;out.smoke=vec4f(0.,0.,0.,1.);out.fire=vec4f(0.,0.,0.,65504.);
 if(u.info.y<.001){return out;}
 let q=u.inverseProjection*vec4f(v.uv.x*2.-1.,1.-v.uv.y*2.,1.,1.);
 let ray=normalize((u.cameraWorld*vec4f(normalize(q.xyz/q.w),0.)).xyz);
 let bounds=effectRange(ray);var near=bounds.x;var far=bounds.y;
 if(far<=near){return out;}
 let dims=vec2i(textureDimensions(depth));let xy=clamp(vec2i(v.uv*vec2f(dims)),vec2i(0),dims-vec2i(1));
 let z=textureLoad(depth,xy,0);
 if(z<.999999){let p=u.inverseProjection*vec4f(v.uv.x*2.-1.,1.-v.uv.y*2.,z,1.);far=min(far,length(p.xyz/p.w));}
 if(u.sunDir.w>.5){let side=u.eyeAge.y+.8;if(side<0.){if(ray.y<=.00001){return out;}near=max(near,-side/ray.y);}else if(ray.y<-.00001){far=min(far,-side/ray.y);}}
 if(far<=near){return out;}
 let baseStep=(far-near)/40.;var step=baseStep;var t=near;var trans=1.;
 var smoke=vec3f(0.);var fire=vec3f(0.);var weight=0.;var weightedDistance=0.;
 let flash=1.+2.*exp(-max(0.,u.eyeAge.w)*25.);
 // Stable interleaved sampling breaks coherent marching rings without animated noise.
 let jitter=.15+.7*fract(52.9829189*fract(v.p.x*.06711056+v.p.y*.00583715));
 for(var i=0;i<128;i++){
  if(t>=far){break;}
  let remaining=f32(128-i);step=min(max(step,(far-t)/remaining),far-t);
  let distance=t+step*jitter;let p=u.eyeAge.xyz+ray*distance;let d=at(p);
  let fine=select(2.5,1.2,u.sunColor.w>.5);
  let refined=max(fine,(far-t)/max(1.,remaining-1.));
  if(d.r>.002&&remaining>1.&&step>refined*1.5){step=refined;continue;}
  // Emission-absorption model. Soot inside the reaction zone is incandescent: it is what makes
  // a hydrocarbon flame luminous, so it emits and absorbs as flame rather than shading as dark
  // smoke. Only soot outside the hot zone is cold smoke that absorbs and scatters sunlight.
  // Flame and heat remain the actual fluid fields, with no added heat patches.
  let flame=max(0.,d.g-.04);let hot=smoothstep(.1,.95,d.b);
  // Only soot in strongly reacting, hot gas is incandescent; cooler soot stays as dark lanes.
  let hotZone=smoothstep(.1,.45,flame)*smoothstep(.45,1.2,d.b);
  let soot=max(0.,d.r-d.g*.2)*u.look.x;
  let sigma=(d.r*.18+pow(soot,.7)*.4*smoothstep(.004,.04,d.r))*u.info.y*(1.-hotZone);
  let alpha=1.-exp(-sigma*step);
  let gasAlpha=1.-exp(-flame*.45*step*u.info.y);
  if(alpha>.0001||gasAlpha>.0001){
   let sunNear=at(p+u.sunDir.xyz*6.);let sunFar=at(p+u.sunDir.xyz*18.);
   let shadow=exp(-sunNear.r*8.-sunFar.r*12.);
   let warm=d.g*pow(d.b,3.);
   var shade=(vec3f(.018,.019,.022)+u.sunColor.rgb*(.012+.24*shadow))*u.look.y*u.tint.rgb*clamp(.85+(d.r-sunNear.r)*3.,.25,1.35)+vec3f(.6,.08,.004)*warm;
   if(u.eyeAge.w<0.){shade=vec3f(.32,.38,.45)+u.sunColor.rgb*(.1+.3*shadow);}
   smoke+=trans*alpha*shade;
   let core=smoothstep(.35,.78,d.g)*smoothstep(.55,.9,d.b);
   // Thermal emission scales roughly with T^4 (illustrative mapping of solver heat to ~900-2250 K;
   // entrained-air fireballs mostly radiate at 1300-1600 K, hotter only in the initial core),
   // so small temperature differences give the strong hot-pocket / cool-lane contrast of real fireballs.
   let kelvin=900.+450.*clamp(d.b,0.,3.);let thermal=pow(kelvin/1800.,4.);
   let radiance=(40.+30.*core)*pow(flame,.8)*thermal*flash*u.look.z;
   // Luminous gas also absorbs (L = B(1-e^-tau)): an optically thick fireball shows its outer
   // layers instead of summing every metre, so brightness does not grow with fireball size.
   let contribution=trans*gasAlpha*fireColor(d.g,d.b)*radiance;
   fire+=contribution;let lum=dot(contribution,vec3f(.2126,.7152,.0722));
   weightedDistance+=distance*lum;weight+=lum;trans*=(1.-alpha)*(1.-gasAlpha);
   if(trans<.006){break;}
  }
  t+=step;step=select(min(baseStep,step*1.8),min(baseStep,fine),d.r>.002);
 }
 out.smoke=vec4f(smoke,trans);
 out.fire=vec4f(fire,select(65504.,weightedDistance/max(.00001,weight),weight>.00001));return out;
}
