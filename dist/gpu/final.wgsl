struct Frame { inverseProjection:mat4x4f,cameraWorld:mat4x4f,eyeTime:vec4f,sunDirExposure:vec4f,sunColorHigh:vec4f,top:vec4f,horizon:vec4f,viewport:vec4f,steam:vec4f,previousViewProjection:mat4x4f,haze:vec4f /* x extinction at sea level (1/m), y aerosol scale height (m), z failure style, w shutter/frame time */,failureOrigin:vec4f,ocean:vec4f /* x enable, y Gerstner steepness, z coastline x (m, ocean east of it), w sea level y (m) */,swell:array<vec4f,4> /* per wave: kEast, kNorth, amplitude (m), phase; same table as ocean-params.js / sim/swell.js */,swellOmega:vec4f /* angular frequency per wave */,swellQ:vec4f /* Gerstner steepness per wave */ };
@group(0) @binding(0) var<uniform> u:Frame;
@group(0) @binding(1) var scene:texture_2d<f32>;
@group(0) @binding(2) var volumes:texture_2d<f32>;
@group(0) @binding(3) var depth:texture_depth_2d;
@group(0) @binding(4) var linearSampler:sampler;
@group(0) @binding(5) var exhaustLayer:texture_2d<f32>;
@group(0) @binding(6) var cloudDensity:texture_3d<f32>;
@group(0) @binding(7) var smokeDensity:texture_3d<f32>;
@group(0) @binding(8) var detailVolume:texture_3d<f32>;
@group(0) @binding(9) var detailSampler:sampler;
@group(0) @binding(10) var mediumSampler:sampler;
@group(0) @binding(11) var bloomPyramid:texture_2d<f32>;
@group(0) @binding(13) var failureLayer:texture_2d<f32>;
// Camera auto-exposure multiplier from gpu/exposure.wgsl (1 = base exposure).
@group(0) @binding(14) var<storage,read> adapt:vec4f;
struct V{@builtin(position) p:vec4f,@location(0) uv:vec2f};
@vertex fn vs(@builtin(vertex_index) i:u32)->V{var a=array<vec2f,3>(vec2f(-1.,-1.),vec2f(3.,-1.),vec2f(-1.,3.));var o:V;o.p=vec4f(a[i],0.,1.);o.uv=vec2f(a[i].x*.5+.5,.5-a[i].y*.5);return o;}
fn sky(ray:vec3f)->vec3f{let elevation=max(0.,ray.y);var c=mix(u.horizon.rgb,u.top.rgb,pow(elevation,.3));let s=max(0.,dot(ray,u.sunDirExposure.xyz));c+=u.sunColorHigh.rgb*(pow(s,12.)*.16+pow(s,1200.)*3.+pow(s,100.)*.18);return mix(c,u.top.rgb*.22,u.sunColorHigh.w*.8);}
fn flow(p:vec3f,scale:f32)->vec3f{return (p-vec3f(u.top.w,0.,u.top.w*.2)*u.eyeTime.w)*scale+vec3f(u.horizon.w*.13,u.horizon.w*.071,u.horizon.w*.21);}
fn bankUV(uv:vec3f,frame:f32)->vec3f{let f=floor(frame);let tile=vec3f(f-2.*floor(f/2.),floor(f/2.)-3.*floor(f/6.),floor(f/6.));let size=vec3f(textureDimensions(smokeDensity))/vec3f(2.,3.,2.);return (clamp(uv,.5/size,vec3f(1.)-.5/size)+tile)/vec3f(2.,3.,2.);}
fn steamAt(uv:vec3f)->f32{if(u.steam.y<1.5){return textureSampleLevel(smokeDensity,mediumSampler,uv,0.).r;}let f=min(u.steam.x,u.steam.y-1.);return mix(textureSampleLevel(smokeDensity,mediumSampler,bankUV(uv,f),0.).r,textureSampleLevel(smokeDensity,mediumSampler,bankUV(uv,min(floor(f)+1.,u.steam.y-1.)),0.).r,fract(f));}
fn cloudOpticalDensity(p:vec3f)->f32{var density=0.;if(p.y>100.&&p.y<4500.){let warp=textureSampleLevel(detailVolume,detailSampler,flow(p,.00065),2.).rgb-.5;let uv=vec3f(p.x/16000.+.5,p.y/4500.,p.z/16000.+.5)+warp*vec3f(.012,.025,.012);let base=textureSampleLevel(cloudDensity,mediumSampler,uv,0.).r;let detail=textureSampleLevel(detailVolume,detailSampler,flow(p,.003),2.);let fine=textureSampleLevel(detailVolume,detailSampler,flow(p,.012),3.).b;let erosion=(1.-mix(detail.g,detail.r,.35))*.14+(1.-fine)*.035;density+=max(0.,base-erosion*(1.-base))*2.4*.012*(1.-smoothstep(24000.,60000.,length(p-u.eyeTime.xyz)));}
return density;}
fn steamOpticalDensity(p:vec3f)->f32{var density=0.;let drift=u.steam.w;let uv=(p-vec3f(drift,0.,drift*.2)-vec3f(-200.,0.,-200.))/vec3f(400.,150.,400.);if(u.steam.z>.001&&all(uv>=vec3f(0.))&&all(uv<=vec3f(1.))){let warp=textureSampleLevel(detailVolume,detailSampler,flow(p,.008),1.).rgb-.5;let base=max(0.,(steamAt(uv+warp*vec3f(.018,.045,.018))-.06)/.94);let detail=textureSampleLevel(detailVolume,detailSampler,flow(p+vec3f(0.,-u.eyeTime.w*1.6,0.),.028),2.);let fine=textureSampleLevel(detailVolume,detailSampler,flow(p+vec3f(0.,-u.eyeTime.w*2.,0.),.0644),3.).r;let erosion=(1.-detail.g)*.43+(1.-fine)*.09;let edge=smoothstep(0.,.025,uv.x)*smoothstep(0.,.025,uv.z)*smoothstep(0.,.015,uv.y)*(1.-smoothstep(.9,1.,uv.y));density+=max(0.,base-erosion*(1.-min(.8,base)*.55))*edge*mix(.8,1.12,detail.g)*u.steam.z*.14;}return density;}
// Integrate the actual medium intervals. Uniform samples over a long camera
// ray can entirely skip a shallow steam layer in front of a distant engine.
fn mediumRange(ray:vec3f,lo:vec3f,hi:vec3f,distance:f32)->vec2f{
 let epsilon=select(vec3f(.00001),vec3f(-.00001),ray<vec3f(0.));let safe=select(epsilon,ray,abs(ray)>vec3f(.00001));
 let a=(lo-u.eyeTime.xyz)/safe;let b=(hi-u.eyeTime.xyz)/safe;
 let n=min(a,b);let f=max(a,b);
 return vec2f(max(0.,max(n.x,max(n.y,n.z))),min(distance,min(f.x,min(f.y,f.z))));
}
fn foregroundTransmittance(ray:vec3f,distance:f32)->f32{
 let length=min(max(0.,distance),60000.);var optical=0.;
 let cloud=mediumRange(ray,vec3f(-80000.,100.,-80000.),vec3f(80000.,4500.,80000.),length);
 if(cloud.y>cloud.x){let step=(cloud.y-cloud.x)/24.;for(var i=0;i<24;i++){optical+=cloudOpticalDensity(u.eyeTime.xyz+ray*(cloud.x+(f32(i)+.5)*step))*step;if(optical>7.){return 0.;}}}
 if(u.steam.z>.001){let drift=vec3f(u.steam.w,0.,u.steam.w*.2);let steam=mediumRange(ray,vec3f(-200.,0.,-200.)+drift,vec3f(200.,150.,200.)+drift,length);
 if(steam.y>steam.x){let step=(steam.y-steam.x)/12.;for(var i=0;i<12;i++){optical+=steamOpticalDensity(u.eyeTime.xyz+ray*(steam.x+(f32(i)+.5)*step))*step;if(optical>7.){return 0.;}}}}
 return exp(-optical);
}
// Linear view distance for depth-aware upsampling. Raw perspective depth compresses
// everything beyond a few km into a tiny range, which let clouds bleed over silhouettes.
// Display tone curve. The ACES fit is applied to luminance so moderately bright colours (the orange outer
// flame, fire-lit smoke) keep their hue instead of drifting to yellow-white channel by channel; only
// near clipping does it blend to the per-channel curve, so the hottest exhaust core still burns out
// to white like a camera sensor while the structure around it survives.
fn acesCurve(x:vec3f)->vec3f{return clamp((x*(2.51*x+.03))/(x*(2.43*x+.59)+.14),vec3f(0.),vec3f(1.));}
fn filmic(c:vec3f)->vec3f{let L=max(dot(c,vec3f(.2126,.7152,.0722)),1.e-5);let Lt=acesCurve(vec3f(L)).x;let huePreserving=c*(Lt/L);let perChannel=acesCurve(c);
 /* half per-channel keeps the mid-tone saturation of sky and foliage; near clipping it goes fully per-channel */
 let clipToWhite=max(.45,smoothstep(.72,1.,Lt));return clamp(mix(huePreserving,perChannel,clipToWhite),vec3f(0.),vec3f(1.));}
// Aerial perspective: transmittance through an exponential aerosol layer between the eye and a point
// `distance` along `ray`, and the light scattered in (the sky in that direction, flattened toward the
// horizon, so haze takes on the sky's colour and brightens toward the sun). Grows with viewing distance
// and thins with altitude; long-lens shots of a distant vehicle are veiled, nearby pad shots barely.
fn hazeTransmittance(ray:vec3f,distance:f32)->f32{
 let H=max(u.haze.y,100.);let h0=max(u.eyeTime.y,0.);let h1=max(u.eyeTime.y+ray.y*distance,0.);let dh=h1-h0;
 let layer=select(H*(exp(-h0/H)-exp(-h1/H))/dh,exp(-h0/H),abs(dh)<1.);return exp(-u.haze.x*distance*max(layer,0.));}
// Heat shimmer: refractive deflection (radians) of light through hot exhaust gas and through the warm
// turbulent layer near the ground. Expressed as angles and converted to pixels with the lens's field of
// view, so the same physical shimmer is barely visible on a wide lens and obvious on a long one.
fn shimmer(uv:vec2f,ray:vec3f)->vec2f{
 let t=u.eyeTime.w;let radPerPixel=2.*u.inverseProjection[1][1]/max(u.viewport.y,1.);
 let hot=textureSampleLevel(bloomPyramid,linearSampler,uv,3.).rgb;let gas=clamp(dot(hot,vec3f(.3,.5,.2))*.6,0.,1.); /* soft region around bright exhaust */
 let ground=1.-smoothstep(.0,.035,abs(ray.y)); /* ground-level heat haze along grazing rays */
 let p=uv*u.viewport.xy*radPerPixel/.00035; /* noise in angle space (cells ~0.02 deg): turbulence looks larger through longer lenses */
 let n=vec2f(sin(p.y*7.3+t*9.+sin(p.x*5.1-t*3.)),cos(p.x*6.7-t*7.+sin(p.y*4.3+t*5.)))+.5*vec2f(sin(p.y*17.+t*21.),cos(p.x*15.-t*19.));
 let deflection=(gas*1.4e-4+ground*4.e-5)*n; /* radians: ~30 arcsec in hot gas, ~8 arcsec in near-ground haze */
 return deflection/max(radPerPixel,1.e-7)/vec2f(max(u.viewport.x,1.),max(u.viewport.y,1.));}
fn hazeColor(ray:vec3f)->vec3f{return sky(normalize(vec3f(ray.x,max(ray.y,0.)*.25+.02,ray.z)));}
// Analytic sea (no reflection pass, no second scene render). Where the depth buffer is empty and the view ray
// meets the sea surface (a sphere of Earth radius through y = sea level, so distant and high views curve to the
// horizon), shade the sum of the same Gerstner swell that moves the droneship deck: Fresnel blend of the sky
// in the reflected direction, a sun glint whose width grows with the sub-pixel wave slopes, deep-water colour,
// and the existing aerial haze. Waves smaller than the pixel footprint fade from the normal into roughness.
const EARTH_R=6371000.;
fn oceanHit(ray:vec3f)->f32{
 if(u.ocean.x<.5||ray.y>=0.){return -1.;}
 let h=u.eyeTime.y-u.ocean.w;if(h<=0.){return -1.;}
 let b=ray.y*(EARTH_R+h);let c=h*(2.*EARTH_R+h);let disc=b*b-c;if(disc<0.){return -1.;}
 let t=c/(-b+sqrt(disc)); /* nearer root of t^2+2bt+c=0, written to stay precise in f32 */
 let p=u.eyeTime.xyz+ray*t;
 return select(-1.,t,p.x>u.ocean.z);}
fn ocean(ray:vec3f,t:f32)->vec3f{
 let p=u.eyeTime.xyz+ray*t;let en=vec2f(p.x,-p.z); /* ENU east/north from render x east, z south */
 let up=normalize(vec3f(p.x-u.eyeTime.x,p.y-u.ocean.w+EARTH_R,p.z-u.eyeTime.z)); /* sphere normal under the hit */
 let radPerPixel=2.*u.inverseProjection[1][1]/max(u.viewport.y,1.);
 let footprint=t*radPerPixel/max(abs(dot(ray,up)),.015); /* metres covered by one pixel along the surface */
 var slope=vec2f(0.);var lift=0.;var variance=.0015;
 for(var i=0;i<4;i++){let w=u.swell[i];let k=length(w.xy);if(k<=0.){continue;}let lambda=6.2831853/k;
  let keep=1.-smoothstep(lambda*.25,lambda*.5,footprint); /* resolved fraction of this wave */
  let f=dot(w.xy,en)-u.swellOmega[i]*u.eyeTime.w+w.w;let ka=k*w.z; /* height A*cos(f), as swellHeight */
  slope-=w.xy/k*ka*sin(f)*keep;lift+=u.ocean.y*u.swellQ[i]*ka*cos(f)*keep;variance+=ka*ka*.5*(1.-keep);}
 let nLocal=normalize(vec3f(-slope.x,1.-lift,slope.y)); /* north slope maps to -z */
 let n=normalize(nLocal+(up-vec3f(0.,1.,0.))*nLocal.y);
 let v=-ray;let nv=max(dot(n,v),.001);
 var r=reflect(ray,n);if(dot(r,up)<.002){r=normalize(r+up*(.002-dot(r,up)));}
 let fresnel=.02+.98*pow(1.-nv,5.);
 let sun=u.sunDirExposure.xyz;let sunUp=max(dot(sun,up),0.);
 let deep=vec3f(.006,.03,.045)*(dot(u.top.rgb,vec3f(.33))*2.+u.sunColorHigh.rgb*sunUp*.35);
 let hv=normalize(sun+v);let nh=max(dot(n,hv),.001);let nl=max(dot(n,sun),0.);let a2=max(variance,.0015);
 let tan2=(1.-nh*nh)/(nh*nh);let beckmann=exp(-tan2/a2)/(3.14159*a2*nh*nh*nh*nh);
 let glint=u.sunColorHigh.rgb*min(beckmann*(.02+.98*pow(1.-max(dot(hv,v),0.),5.))*nl/(4.*nv)*.08,60.);
 let surface=mix(deep,sky(r),fresnel)+glint;
 let T=hazeTransmittance(ray,t);let seaRay=normalize(vec3f(ray.x,0.,ray.z));
 return surface*T+hazeColor(seaRay)*(1.-T);}
fn linearDepth(d:f32)->f32{if(d>.999999){return 1.e7;}let p=u.inverseProjection*vec4f(0.,0.,d,1.);return -p.z/p.w;}
@fragment fn fs(v:V)->@location(0) vec4f{let dims=vec2i(textureDimensions(depth));let xy=clamp(vec2i(v.uv*vec2f(dims)),vec2i(0),dims-vec2i(1));let center=textureLoad(depth,xy,0);let q=u.inverseProjection*vec4f(v.uv.x*2.-1.,1.-v.uv.y*2.,1.,1.);let ray=normalize((u.cameraWorld*vec4f(normalize(q.xyz/q.w),0.)).xyz);let distortedUV=clamp(v.uv+shimmer(v.uv,ray),vec2f(0.),vec2f(1.));var col=textureSampleLevel(scene,linearSampler,distortedUV,0.).rgb;
 /* Shutter motion blur from camera movement: reproject this pixel with last frame's view-projection and
    integrate the scene along the motion covered while the shutter was open (exposure / frame time). */
 if(center<=.999999&&u.haze.w>0.){let along=linearDepth(center)/max(dot(ray,-(u.cameraWorld*vec4f(0.,0.,1.,0.)).xyz),.05);let prev=u.previousViewProjection*vec4f(u.eyeTime.xyz+ray*along,1.);
  if(prev.w>0.){let prevUV=vec2f(prev.x/prev.w*.5+.5,.5-prev.y/prev.w*.5);var blur=(v.uv-prevUV)*u.haze.w;let px=length(blur*u.viewport.xy);
   if(px>.75){blur*=min(1.,48./px);var acc=vec3f(0.);for(var i=0;i<8;i++){acc+=textureSampleLevel(scene,linearSampler,clamp(distortedUV+blur*((f32(i)+.5)/8.-.5),vec2f(0.),vec2f(1.)),0.).rgb;}col=acc/8.;}}}if(center>.999999){let seaT=oceanHit(ray);if(seaT>0.){col+=ocean(ray,seaT);}else{col+=sky(ray);}}else{let along=linearDepth(center)/max(dot(ray,-(u.cameraWorld*vec4f(0.,0.,1.,0.)).xyz),.05);let T=hazeTransmittance(ray,along);col=col*T+hazeColor(ray)*(1.-T);}let vd=vec2i(textureDimensions(volumes));let grid=v.uv*vec2f(vd)-.5;let base=vec2i(floor(grid));let fraction=fract(grid);var sum=vec4f(0.);var weights=0.;let centerZ=linearDepth(center);var nearest=vec4f(0.,0.,0.,1.);var nearestError=1.e30;for(var y=0;y<2;y++){for(var x=0;x<2;x++){let coord=clamp(base+vec2i(x,y),vec2i(0),vd-vec2i(1));let uv=(vec2f(coord)+.5)/vec2f(vd);let neighbor=textureLoad(depth,clamp(vec2i(uv*vec2f(dims)),vec2i(0),dims-vec2i(1)),0);let neighborZ=linearDepth(neighbor);let relative=abs(neighborZ-centerZ)/max(1.,min(neighborZ,centerZ));let sample=textureLoad(volumes,coord,0);if(relative<nearestError){nearestError=relative;nearest=sample;}let w=select(1.-fraction.x,fraction.x,x==1)*select(1.-fraction.y,fraction.y,y==1)*exp(-relative*8.);sum+=sample*w;weights+=w;}}let volume=select(nearest,sum/max(weights,1.e-6),weights>.02);col=col*volume.a+volume.rgb;let blast=textureSampleLevel(failureLayer,linearSampler,v.uv,0.);if(u.failureOrigin.w>1.&&blast.a<.9999){let attenuation=foregroundTransmittance(ray,length(u.failureOrigin.xyz-u.eyeTime.xyz));col=col*mix(1.,blast.a,attenuation)+blast.rgb*attenuation;}let fx=textureSampleLevel(exhaustLayer,linearSampler,v.uv,0.);if(max(fx.r,max(fx.g,fx.b))>.0001){col+=fx.rgb*foregroundTransmittance(ray,fx.a)*hazeTransmittance(ray,fx.a);}var bloom=vec3f(0.);for(var i=0;i<4;i++){let angle=f32(i)*1.570796;let sampleUV=v.uv+vec2f(cos(angle),sin(angle))*2./vec2f(dims);bloom+=max(vec3f(0.),textureSampleLevel(scene,linearSampler,sampleUV,0.).rgb-vec3f(1.))*.035;let glow=textureSampleLevel(exhaustLayer,linearSampler,sampleUV,0.);if(max(glow.r,max(glow.g,glow.b))>1.){bloom+=max(vec3f(0.),glow.rgb-vec3f(1.))*foregroundTransmittance(ray,glow.a)*.045;}}for(var level=0;level<4;level++){let glow=textureSampleLevel(bloomPyramid,linearSampler,v.uv,f32(level));if(max(glow.r,max(glow.g,glow.b))>.001){bloom+=glow.rgb*foregroundTransmittance(ray,glow.a)*(.06+f32(level)*.035);}}col+=bloom*select(1.,.18,u.failureOrigin.w>1.);col*=u.sunDirExposure.w*select(1.,adapt.x,adapt.x>0.)*(1.-.12*pow(length(v.uv-.5)*1.3,2.));col=filmic(col);return vec4f(pow(col,vec3f(1./2.2)),1.);}
