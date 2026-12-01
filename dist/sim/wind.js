/* Seeded wind profile in local ENU (east, north, up), m/s. Illustrative model, not measured climatology:
   - surface wind from weather.wind (m/s at 10 m) with a log-law boundary layer and Ekman-like veer,
   - a jet-stream peak at ~10.5-14 km whose direction differs from the surface wind (directional shear),
   - decay above ~20 km,
   - Dryden-like gusts: a fixed sum of sinusoids per axis whose amplitudes follow the Dryden spectra, so the
     field is deterministic from the rng, continuous in time and altitude, and needs no per-step state.
   createWind consumes a fixed number of rng draws in a fixed order, so callers should give it its own
   named stream (rngStreams(seed)('wind')); other streams are unaffected. */
const TAU=Math.PI*2,DEG=Math.PI/180;
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
const smooth=x=>{const t=clamp(x,0,1);return t*t*(3-2*t);};
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
/* Azimuth convention: radians clockwise from north, direction the air moves TOWARD. */
const horizontal=(speed,az)=>[speed*Math.sin(az),speed*Math.cos(az)];
const Z0=.03,REF=10,BL=600,GUST_TERMS=10;
/* Normalised Dryden spectra (shape only) over angular frequency w for time scale T. */
const drydenU=(w,T)=>T/(1+(T*w)**2);
const drydenW=(w,T)=>T*(1+3*(T*w)**2)/(1+(T*w)**2)**2;
function gustBank(rng,T,shape){const lo=Math.log(.01),hi=Math.log(4),terms=[];let total=0;for(let k=0;k<GUST_TERMS;k++){const w=Math.exp(lo+(hi-lo)*(k+.2+.6*rng())/GUST_TERMS),dw=w*(hi-lo)/GUST_TERMS,weight=shape(w,T)*dw;total+=weight;terms.push({w,phase:TAU*rng(),kappa:w/(15+20*rng()),weight});}for(const t of terms)t.amplitude=Math.sqrt(2*t.weight/total);return terms;}
/* Unit-variance gust signal for one axis. */
const gustSignal=(terms,h,t)=>{let s=0;for(const g of terms)s+=g.amplitude*Math.sin(g.w*t+g.kappa*h+g.phase);return s;};
export function createWind(rng,weather={}){
  const surface=Math.max(0,weather.wind??8);
  /* Fixed draw order: surface azimuth, veer, jet speed, jet altitude, jet width, jet azimuth, gust banks. */
  const drawnAzimuth=TAU*rng(),surfaceAzimuth=Number.isFinite(weather.windAzimuth)?weather.windAzimuth:drawnAzimuth;
  const veer=(10+20*rng())*DEG;
  const jetSpeed=20+45*rng(),jetAltitude=10500+3500*rng(),jetWidth=2500+1500*rng();
  const jetAzimuth=Math.PI/2+(rng()-.5)*1.6; /* westerly tendency: jet blows toward east +/- ~45 deg */
  const banks={u:gustBank(rng,4,drydenU),v:gustBank(rng,4,drydenU),w:gustBank(rng,2,drydenW)};
  const params=Object.freeze({surface,surfaceAzimuth,veer,jetSpeed,jetAltitude,jetWidth,jetAzimuth,z0:Z0,boundaryLayer:BL});
  const logLaw=h=>Math.log((h+Z0)/Z0)/Math.log((REF+Z0)/Z0);
  /* Mean (gust-free) wind at altitude h (m), ENU. */
  function meanAt(altitude){
    const h=Math.max(0,altitude);
    const baseSpeed=surface*logLaw(Math.min(h,BL))*Math.exp(-Math.max(0,h-BL)/6000);
    const baseAz=surfaceAzimuth+veer*smooth(h/BL);
    const z=(h-jetAltitude)/jetWidth,jet=jetSpeed*Math.exp(-.5*z*z)*Math.min(1,h/BL);
    const decay=Math.exp(-Math.max(0,h-20000)/5000);
    const b=horizontal(baseSpeed,baseAz),j=horizontal(jet,jetAzimuth);
    return [(b[0]+j[0])*decay,(b[1]+j[1])*decay,0];
  }
  /* Gust standard deviation (m/s) per axis at altitude h. */
  function gustSigma(altitude){
    const h=Math.max(0,altitude),m=meanAt(h),speed=Math.hypot(m[0],m[1]);
    const z=(h-jetAltitude)/jetWidth,decay=Math.exp(-Math.max(0,h-20000)/5000);
    const horizontalSigma=(.12*speed*Math.exp(-Math.max(0,h-BL)/2000)+.5*smooth(h/BL)+.04*jetSpeed*Math.exp(-.5*z*z))*decay;
    return {u:horizontalSigma,v:horizontalSigma,w:horizontalSigma*.6*smooth(h/50)};
  }
  function windAt(altitude,t=0){
    const h=Math.max(0,altitude),m=meanAt(h),speed=Math.hypot(m[0],m[1]),sigma=gustSigma(h);
    /* Gust axes: along the mean wind, horizontal cross-wind, vertical. */
    const az=speed>1e-6?Math.atan2(m[0],m[1]):surfaceAzimuth,along=[Math.sin(az),Math.cos(az)],cross=[along[1],-along[0]];
    const gu=sigma.u*gustSignal(banks.u,h,t),gv=sigma.v*gustSignal(banks.v,h,t),gw=sigma.w*gustSignal(banks.w,h,t);
    return [m[0]+gu*along[0]+gv*cross[0],m[1]+gu*along[1]+gv*cross[1],gw];
  }
  return {windAt,meanAt,gustSigma,params};
}
/* Azimuth (toward) and horizontal speed of an ENU wind vector, for HUD/telemetry. */
export function windHeading(enu){return {speed:Math.hypot(enu[0],enu[1]),azimuth:wrap(Math.atan2(enu[0],enu[1]))};}
