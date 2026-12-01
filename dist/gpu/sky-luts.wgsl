// Physically based sky after Hillaire 2020, "A Scalable and Production Ready Sky and Atmosphere
// Rendering Technique": transmittance LUT (256x64) and multiple-scattering LUT (32x32), recomputed only
// when the weather/atmosphere parameters change, and a sky-view LUT (192x108) recomputed every frame for
// the camera altitude. Radiance is per unit sun illuminance; the composite multiplies by the sun colour.
// Coefficients are standard Earth-like values plus per-weather aerosol; illustrative, not measured.
// The same Atmo struct and the transmittance/sky-view parameterisations are mirrored in final.wgsl.
struct Atmo {
  sun:vec4f,      // xyz world sun direction (y up), w camera altitude above the pad (m)
  rayleigh:vec4f, // rgb Rayleigh scattering at sea level (1/m), w scale height (m)
  mie:vec4f,      // x aerosol scattering, y aerosol extinction (1/m), z scale height (m), w phase g
  ozone:vec4f,    // rgb ozone absorption at the layer peak (1/m), w peak altitude (m)
  light:vec4f,    // rgb sun illuminance in scene units, w sun angular radius (rad)
  ground:vec4f,   // rgb ground albedo, w planet radius (m)
  tint:vec4f,     // rgb weather tint at the horizon, w atmosphere thickness (m)
  aerosol:vec4f,  // rgb aerosol spectral factor (Angstrom), w unused
  tintTop:vec4f,  // rgb weather tint toward the zenith (composite only)
};
@group(0) @binding(0) var<uniform> atmo:Atmo;
@group(0) @binding(1) var lutSampler:sampler;
@group(0) @binding(2) var transmittanceTex:texture_2d<f32>;
@group(0) @binding(3) var multiScatterTex:texture_2d<f32>;
@group(0) @binding(4) var outTransmittance:texture_storage_2d<rgba16float,write>;
@group(0) @binding(5) var outMultiScatter:texture_storage_2d<rgba16float,write>;
@group(0) @binding(6) var outSkyView:texture_storage_2d<rgba16float,write>;

const PI=3.14159265;

fn Rg()->f32{return atmo.ground.w;}
fn Htop()->f32{return atmo.tint.w;}
fn Rt()->f32{return atmo.ground.w+atmo.tint.w;}

// Densities of the Rayleigh, aerosol and ozone (tent) layers at altitude h.
fn density(h:f32)->vec3f{
  let hh=max(h,0.);
  return vec3f(exp(-hh/atmo.rayleigh.w),exp(-hh/atmo.mie.z),max(0.,1.-abs(hh-atmo.ozone.w)/15000.));
}
fn scattering(d:vec3f)->vec3f{return atmo.rayleigh.rgb*d.x+atmo.mie.x*atmo.aerosol.rgb*d.y;}
fn extinction(d:vec3f)->vec3f{return atmo.rayleigh.rgb*d.x+atmo.mie.y*atmo.aerosol.rgb*d.y+atmo.ozone.rgb*d.z;}

// Ray/sphere distances written with altitudes so that differences of Earth radii stay exact in f32.
fn distTop(h:f32,mu:f32)->f32{let r=Rg()+h;let disc=(Htop()-h)*(Rt()+r)+r*r*mu*mu;return max(0.,-r*mu+sqrt(max(disc,0.)));}
fn distGround(h:f32,mu:f32)->f32{
  if(mu>=0.){return -1.;}
  let r=Rg()+h;let disc=r*r*mu*mu-h*(r+Rg());
  if(disc<0.){return -1.;}
  return max(0.,-r*mu-sqrt(disc));
}
// Altitude after travelling s along a ray that starts at altitude h with zenith cosine mu.
fn altAlong(h:f32,mu:f32,s:f32)->f32{let r=Rg()+h;let q=s*s+2.*r*s*mu;return h+q/(sqrt(max(r*r+q,0.))+r);}
// Zenith cosine of the same ray at that point (the local vertical rotates along a curved planet).
fn muAlong(h:f32,mu:f32,s:f32)->f32{let r=Rg()+h;return (r*mu+s)/(Rg()+altAlong(h,mu,s));}

// Bruneton transmittance parameterisation.
fn transmittanceUV(h:f32,mu:f32)->vec2f{
  let hh=clamp(h,0.,Htop());let r=Rg()+hh;
  let H=sqrt(Htop()*(Rt()+Rg()));let rho=sqrt(hh*(r+Rg()));
  let d=distTop(hh,mu);let dmin=Htop()-hh;let dmax=rho+H;
  return vec2f((d-dmin)/max(dmax-dmin,1.),rho/H);
}
fn transmittanceAt(h:f32,mu:f32)->vec3f{return textureSampleLevel(transmittanceTex,lutSampler,transmittanceUV(h,mu),0.).rgb;}
/* texel centres hold the LUT end values (sub-UV), so ground level and cosSun=+-1 are exact */
fn multiScatterAt(h:f32,cosSun:f32)->vec3f{let x=vec2f(cosSun*.5+.5,clamp(h/Htop(),0.,1.));return textureSampleLevel(multiScatterTex,lutSampler,(x*31.+.5)/32.,0.).rgb;}

fn rayleighPhase(c:f32)->f32{return 3./(16.*PI)*(1.+c*c);}
fn miePhase(c:f32)->f32{let g=atmo.mie.w;let g2=g*g;return 3./(8.*PI)*((1.-g2)*(1.+c*c))/((2.+g2)*pow(max(1.+g2-2.*g*c,1.e-4),1.5));}

@compute @workgroup_size(8,8) fn transmittanceLUT(@builtin(global_invocation_id) id:vec3u){
  let size=textureDimensions(outTransmittance);if(any(id.xy>=size)){return;}
  let uv=(vec2f(id.xy)+.5)/vec2f(size);
  let H=sqrt(Htop()*(Rt()+Rg()));let rho=H*uv.y;let r=sqrt(rho*rho+Rg()*Rg());let h=rho*rho/(r+Rg());
  let dmin=Htop()-h;let dmax=rho+H;let d=dmin+uv.x*(dmax-dmin);
  let mu=select(clamp(((Htop()-h)*(Rt()+r)-d*d)/(2.*r*d),-1.,1.),1.,d<=0.);
  let steps=40;let dt=d/f32(steps);var depth=vec3f(0.);
  for(var i=0;i<steps;i++){depth+=extinction(density(altAlong(h,mu,(f32(i)+.5)*dt)))*dt;}
  textureStore(outTransmittance,id.xy,vec4f(exp(-depth),1.));
}

@compute @workgroup_size(8,8) fn multiScatterLUT(@builtin(global_invocation_id) id:vec3u){
  let size=textureDimensions(outMultiScatter);if(any(id.xy>=size)){return;}
  let uv=vec2f(id.xy)/vec2f(size-vec2u(1u));
  let cosSun=uv.x*2.-1.;let h=max(uv.y*Htop(),10.);
  let sun=vec3f(sqrt(max(0.,1.-cosSun*cosSun)),cosSun,0.);let origin=vec3f(0.,Rg()+h,0.);
  let N=64;let steps=20;var L2=vec3f(0.);var fms=vec3f(0.);
  for(var i=0;i<N;i++){
    let z=1.-(2.*f32(i)+1.)/f32(N);let phi=f32(i)*2.39996323;let s=sqrt(max(0.,1.-z*z));
    let dir=vec3f(s*cos(phi),z,s*sin(phi));let mu=dir.y;
    let ground=distGround(h,mu);let tMax=select(distTop(h,mu),ground,ground>=0.);let dt=tMax/f32(steps);
    var T=vec3f(1.);var L=vec3f(0.);var f=vec3f(0.);
    for(var j=0;j<steps;j++){
      let t=(f32(j)+.5)*dt;let hs=altAlong(h,mu,t);let up=normalize(origin+dir*t);let cs=dot(up,sun);
      let dens=density(hs);let scat=scattering(dens);let ext=max(extinction(dens),vec3f(1.e-12));let sampleT=exp(-ext*dt);
      let lit=transmittanceAt(hs,cs)*select(1.,0.,distGround(hs,cs)>=0.);
      let S=scat*lit/(4.*PI);
      L+=T*(S-S*sampleT)/ext;f+=T*(scat-scat*sampleT)/ext;T*=sampleT;
    }
    if(ground>=0.){let up=normalize(origin+dir*ground);let cs=dot(up,sun);L+=T*transmittanceAt(0.,cs)*max(cs,0.)*atmo.ground.rgb/PI;}
    L2+=L/f32(N);fms+=f/f32(N);
  }
  textureStore(outMultiScatter,id.xy,vec4f(L2/max(vec3f(1.)-fms,vec3f(.01)),1.));
}

// Sky-view LUT: x = azimuth from the sun (dense toward the sun), y = view zenith (dense at the horizon,
// which sits at the true horizon dip for the camera altitude, so the limb is resolved from orbit).
// rgb = in-scattered radiance per unit sun illuminance; a = path transmittance (green) to ground or space.
@compute @workgroup_size(8,8) fn skyViewLUT(@builtin(global_invocation_id) id:vec3u){
  let size=textureDimensions(outSkyView);if(any(id.xy>=size)){return;}
  let uv=(vec2f(id.xy)+.5)/vec2f(size);
  let h0=max(atmo.sun.w,10.);let r0=Rg()+h0;
  let vHorizon=sqrt(h0*(r0+Rg()));let beta=acos(clamp(vHorizon/r0,-1.,1.));let zh=PI-beta;
  var zen:f32;
  if(uv.y<.5){var c=1.-2.*uv.y;c=1.-c*c;zen=zh*c;}else{let c=uv.y*2.-1.;zen=zh+beta*c*c;}
  let ca=uv.x*uv.x;let cosAz=-(ca*2.-1.);let sinAz=sqrt(max(0.,1.-cosAz*cosAz));
  let sy=clamp(atmo.sun.y/max(length(atmo.sun.xyz),1.e-6),-1.,1.);let sun=vec3f(sqrt(max(0.,1.-sy*sy)),sy,0.);
  let dir=vec3f(sin(zen)*cosAz,cos(zen),sin(zen)*sinAz);
  var h=h0;var mu=dir.y;var origin=vec3f(0.,r0,0.);
  if(h0>Htop()){
    /* above the atmosphere: start where the ray enters it, or see black space */
    let disc=(Htop()-h0)*(Rt()+r0)+r0*r0*mu*mu;let t0=-r0*mu-sqrt(max(disc,0.));
    if(disc<0.||t0<0.){textureStore(outSkyView,id.xy,vec4f(0.,0.,0.,1.));return;}
    mu=clamp((r0*mu+t0)/Rt(),-1.,1.);h=Htop();origin+=dir*t0;
  }
  /* march in the camera's frame: altitude and local vertical follow the curved planet */
  let d=dir;
  let ground=distGround(h,mu);let tMax=select(distTop(h,mu),ground,ground>=0.);
  let c=dot(d,sun);let pr=rayleighPhase(c);let pm=miePhase(c);
  let steps=32;var T=vec3f(1.);var L=vec3f(0.);var t0=0.;
  for(var i=0;i<steps;i++){
    let a=(f32(i)+1.)/f32(steps);let t1=tMax*a*a;let dt=t1-t0;let t=.5*(t0+t1);t0=t1;
    let hs=altAlong(h,mu,t);let up=normalize(origin+d*t);let cs=dot(up,sun);
    let dens=density(hs);let ext=max(extinction(dens),vec3f(1.e-12));let sampleT=exp(-ext*dt);
    let lit=transmittanceAt(hs,cs)*select(1.,0.,distGround(hs,cs)>=0.);
    let S=(atmo.rayleigh.rgb*dens.x*pr+atmo.mie.x*atmo.aerosol.rgb*dens.y*pm)*lit+scattering(dens)*multiScatterAt(hs,cs);
    L+=T*(S-S*sampleT)/ext;T*=sampleT;
  }
  textureStore(outSkyView,id.xy,vec4f(L,T.g));
}
