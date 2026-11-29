// Launch-pad steam for the live fluid solver. Engine exhaust deflected through the flame trench,
// plus deluge water flashed to steam around the mount, enters as warm, moist, buoyant vapour.
// The grid matches the steam renderer's fixed 400 x 150 x 400 m domain (smokeUV in atmosphere.js).
// Injection geometry follows the CPU fallback in pad-smoke.js; rates scale with engine mass flow
// and fade as the vehicle climbs. Rates are illustrative, not measured deluge or plume data.
export const STEAM_DOMAIN={origin:[-200,0,-200],size:[400,150,400],dims:[64,24,64]};
export const STEAM_PARAMS={buoyancy:6,smokeWeight:.03,smokeLoss:.01,cooling:.07,vorticity:3.4,windRelax:.06,flameSpeed:0,jacobi:20};
const NOMINAL_MASS_FLOW=2600; // kg/s, roughly a nine-engine kerosene first stage at full throttle

export function steamStrength(flight){
 if(!flight||flight.phase==='loading'||flight.failure||flight.stage!==0)return 0;
 const flow=Math.min(4,Math.max(.3,(flight.engine?.massFlow??0)/NOMINAL_MASS_FLOW));
 return (flight.engine?.throttle??0)*Math.exp(-(flight.height??0)/75)*flow;
}

// Strength history for one launch, so solver sub-steps and a fresh replay use the strength at
// each moment rather than the current one.
export class SteamHistory{
 constructor(){this.samples=[];}
 record(t,strength){let last=this.samples.at(-1);if(last&&t<last[0]){this.samples=[];last=undefined;}if(!last||t-last[0]>=1/30)this.samples.push([t,strength]);else last[1]=strength;}
 at(t,fallback=0){const s=this.samples;if(!s.length)return fallback;if(t<=s[0][0])return s[0][1];if(t>=s.at(-1)[0])return s.at(-1)[1];
  let lo=0,hi=s.length-1;while(hi-lo>1){const m=(lo+hi)>>1;if(s[m][0]<=t)lo=m;else hi=m;}const [t0,a]=s[lo],[t1,b]=s[hi];return a+(b-a)*(t-t0)/Math.max(1e-6,t1-t0);}
}
function sourcesFor(S){const jet=Math.sqrt(S);return S>.002?[
  // Flame-trench exit: exhaust and flashed deluge water leave horizontally.
  {position:[0,12,-55],radius:22,smoke:2.6*S,heat:1.5*S,velocity:[0,4,-38*jet]},
  // Deluge steam boiling off around the mount on both sides.
  {position:[-40,9,0],radius:18,smoke:1.1*S,heat:1.1*S,velocity:[-22*jet,3,0]},
  {position:[40,9,0],radius:18,smoke:1.1*S,heat:1.1*S,velocity:[22*jet,3,0]},
  // Plume impingement on the pad directly below the vehicle.
  {position:[0,6,0],radius:16,smoke:1.2*S,heat:.9*S,outward:20*jet}
 ]:[];}
export function steamPlan(flight,weather,key,clock,history=null){
 const S=steamStrength(flight),heading=flight.heading??0,wind=weather?.wind??0;
 history?.record(clock,S);
 // Colder, drier days show denser condensation; failure fade comes from the caller.
 const visibility=Math.max(.55,Math.min(1.3,1+(288-(weather?.temperature??288))*.012))*(flight.failure?Math.exp(-Math.max(0,flight.failure.age)/2.2):1);
 return {key,origin:STEAM_DOMAIN.origin,size:STEAM_DOMAIN.size,floor:true,params:STEAM_PARAMS,time:clock,
  wind:[wind*Math.cos(heading),0,wind*Math.sin(heading)],sourcesAt:t=>sourcesFor(history?history.at(t,S):S),active:flight.phase!=='loading'&&clock<90,opacity:visibility};
}
