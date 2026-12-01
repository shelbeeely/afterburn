/* Ascent guidance (illustrative gains and limits). Guidance only returns a thrust direction (ECI unit),
   a throttle command and a cutoff flag: the trajectory comes from whatever integrates the vehicle.
   Stage 1: vertical rise, pitch kick at a target air-relative speed in the launch azimuth, then a
   gravity turn along the air-relative velocity (zero angle of attack) with a throttle bucket commanded
   from a predicted q-bar. Stage 2: linear-tangent steering with a predicted time-to-go (a simplified
   two-dimensional PEG plus an out-of-plane channel), re-solved at 1 Hz, cutoff on target energy.
   A GTO-like target adds a coast after SECO-1 and an apogee-raising SES-2 at the next equator crossing. */
import {MU,R_EQ} from '../gravity.js';
import {OMEGA_EARTH,PAD} from '../geo.js';
import {add,cross,dot,length,normalize,scale,sub} from '../vec.js';
import {orbitalElements,orbitEnergy,visViva} from '../orbit.js';
const G0=9.80665;
export const ASCENT_DEFAULTS=Object.freeze({
  kickSpeed:45,          /* m/s air-relative: start of the pitch kick */
  kickAngle:3.2*Math.PI/180, /* tilt from vertical held until the air-relative velocity catches up */
  qbarLimit:32e3,        /* Pa */
  qbarHorizon:8,         /* s of q-bar prediction */
  qbarGain:2.5,
  throttleMin:.4,throttleMax:1,
  accelerationLimit:Infinity, /* m/s^2 of thrust acceleration; Infinity disables */
  stage2Isp:348,         /* s, used until the mass flow has been observed */
  solveInterval:1,       /* s between PEG re-solves */
  freezeTime:4,          /* s of time-to-go below which PEG stops re-solving */
  coastMinimum:300,      /* s of coast before SES-2 may be requested (GTO) */
});
/* Launch azimuth (radians from north) for an inclination from a latitude. Returns the inertial azimuth
   and the azimuth relative to the rotating Earth at the given orbital speed. Inclinations below the
   latitude are unreachable without a dogleg; they clamp to due east. */
export function launchAzimuth(inclination,latitude=PAD.latitude,orbitSpeed=7800){
  const ratio=Math.cos(inclination)/Math.cos(latitude),inertial=Math.asin(Math.max(-1,Math.min(1,ratio)));
  const surface=OMEGA_EARTH*R_EQ*Math.cos(latitude),east=orbitSpeed*Math.sin(inertial)-surface,north=orbitSpeed*Math.cos(inertial);
  return {inertial,rotating:Math.atan2(east,north),reachableInclination:Math.max(inclination,Math.abs(latitude))};
}
const localFrame=r=>{const up=normalize(r);let east=cross([0,0,1],up);if(length(east)<1e-9)east=[0,1,0];east=normalize(east);return {up,east,north:cross(up,east)};};
const headingDir=(f,az)=>add(scale(f.north,Math.cos(az)),scale(f.east,Math.sin(az)));
export function createAscent(target,options={}){
  const o={...ASCENT_DEFAULTS,...options};
  const rp=R_EQ+target.perigeeAltitude,ra=R_EQ+Math.max(target.apogeeAltitude,target.perigeeAltitude);
  const az=launchAzimuth(target.inclination,options.latitude??PAD.latitude,visViva(rp,rp,ra));
  return {target,options:o,azimuth:az,phase:'vertical',stage:1,
    insertion:{radius:rp,speed:visViva(rp,rp,ra),energy:orbitEnergy(rp,ra)},
    planeNormal:null,lastT:null,lastQ:0,qRate:0,lastMass:null,ve:o.stage2Isp*G0,
    peg:null,cutoffTime:null,burn:1,events:[]};
}
/* Orbit plane fixed in inertial space at the first call: it contains the launch position and has the
   reachable inclination (northeast branch). */
function planeAt(g,r){const f=localFrame(r);return normalize(cross(f.up,headingDir(f,g.azimuth.inertial)));}
function stage1(g,s){
  const o=g.options,f=localFrame(s.r),air=s.airVelocity??sub(s.v,cross([0,0,OMEGA_EARTH],s.r)),airSpeed=length(air);
  let direction=f.up;
  if(g.phase==='vertical'&&airSpeed>=o.kickSpeed){g.phase='kick';g.events.push({type:'pitch-kick',t:s.t});}
  if(g.phase==='kick'){
    const heading=headingDir(f,g.azimuth.rotating);direction=normalize(add(scale(f.up,Math.cos(o.kickAngle)),scale(heading,Math.sin(o.kickAngle))));
    const tilt=Math.acos(Math.max(-1,Math.min(1,dot(normalize(air),f.up))));
    if(tilt>=o.kickAngle&&dot(air,heading)>0){g.phase='gravity-turn';g.events.push({type:'gravity-turn',t:s.t});}
  }
  if(g.phase==='gravity-turn')direction=airSpeed>1?scale(air,1/airSpeed):f.up;
  /* q-bar bucket: forecast q-bar from its smoothed rate and throttle back in proportion to the overshoot. */
  const dt=g.lastT===null?0:s.t-g.lastT,q=s.qbar??0;
  if(dt>0){const rate=(q-g.lastQ)/dt,k=Math.min(1,dt/1.5);g.qRate+=(rate-g.qRate)*k;}
  g.lastQ=q;
  const predicted=q+Math.max(0,g.qRate)*o.qbarHorizon;
  let throttle=o.throttleMax;
  if(predicted>o.qbarLimit)throttle=o.throttleMax-o.qbarGain*(predicted-o.qbarLimit)/o.qbarLimit;
  if(q>o.qbarLimit)throttle=Math.min(throttle,o.throttleMin);
  if(Number.isFinite(o.accelerationLimit)&&s.thrust>0)throttle=Math.min(throttle,o.accelerationLimit*s.mass/s.thrust);
  throttle=Math.max(o.throttleMin,Math.min(o.throttleMax,throttle));
  return {direction,throttle,cutoff:false,phase:g.phase,predictedQbar:predicted};
}
/* Simplified PEG: radial steering fr(t) = A + B t + C(t) and out-of-plane fn(t) = An + Bn t, with the
   time-to-go T predicted from the angular-momentum gain. Integrals of the thrust acceleration over
   T (b0, b1, c0, c1) are for a constant-thrust, constant-exhaust-velocity burn. */
function pegSolve(g,s,a0,ve){
  const rn=length(s.r),up=s.r.map(x=>x/rn),n=g.planeNormal,vr=dot(s.v,up),rN=dot(s.r,n),vN=dot(s.v,n);
  const theta=normalize(cross(n,up)),vt=dot(s.v,theta),rT=g.insertion.radius,vT=g.insertion.speed;
  const tau=ve/a0;
  /* first guess: rocket equation on the remaining horizontal and vertical speed */
  const guess=tau*(1-Math.exp(-Math.hypot(Math.max(vT-vt,0),vr,vN)/ve));
  const T0=g.peg&&g.peg.T-(s.t-g.peg.t)>1?g.peg.T-(s.t-g.peg.t):guess;
  let T=Math.max(1,Math.min(T0,.999*tau)),A=0,B=0,An=0,Bn=0;
  for(let i=0;i<8;i++){
    const L=-Math.log(1-T/tau),b0=ve*L,b1=b0*tau-ve*T,c0=b0*T-b1,c1=c0*tau-ve*T*T/2,det=b0*c1-b1*c0;
    if(!Number.isFinite(det)||Math.abs(det)<1e-12)break;
    const solve=(x,y)=>[(x*c1-b1*y)/det,(b0*y-c0*x)/det];
    [A,B]=solve(-vr,rT-rn-vr*T);[An,Bn]=solve(-vN,-rN-vN*T);
    const C=(MU/(rn*rn)-vt*vt/rn)/a0,aT=a0/(1-T/tau),CT=(MU/(rT*rT)-vT*vT/rT)/aT;
    const fr=A+C,frT=A+B*T+CT,frDot=(frT-fr)/T;
    const ft=Math.max(.3,1-fr*fr/2),ftDot=-fr*frDot,ftDdot=-frDot*frDot/2;
    const h=rn*vt,dh=rT*vT-h,rbar=(rn+rT)/2;
    let dv=dh/rbar+ve*T*(ftDot+ftDdot*tau)+ftDdot*ve*T*T/2;
    const den=ft+ftDot*tau+ftDdot*tau*tau;
    if(!(den>.1)||!(dv>0))break;
    const next=tau*(1-Math.exp(-dv/ve/den));
    if(!Number.isFinite(next))break;
    const done=Math.abs(next-T)<.01;T=Math.max(.5,Math.min(next,.999*tau));if(done)break;
  }
  return {t:s.t,T,A,B,An,Bn,a0,ve,rT,vT};
}
function stage2(g,s){
  const o=g.options;
  if(!g.planeNormal)g.planeNormal=planeAt(g,s.r);
  /* exhaust velocity from observed mass flow when available */
  if(g.lastMass!==null&&g.lastT!==null&&s.t>g.lastT&&s.thrust>0){const md=(g.lastMass-s.mass)/(s.t-g.lastT);if(md>1e-6){const ve=s.thrust/md;if(ve>1500&&ve<5000)g.ve+=(ve-g.ve)*.2;}}
  const ve=s.isp?s.isp*G0:g.ve,a0=Math.max(s.thrust,1)/s.mass;
  const el=orbitalElements(s.r,s.v);
  if(g.phase==='coast')return coast(g,s,el);
  if(g.phase==='transfer')return transferBurn(g,s,el);
  if(g.phase!=='peg'){g.phase='peg';g.peg=null;g.events.push({type:'peg-start',t:s.t});}
  if(el.specificEnergy>=g.insertion.energy&&el.perigeeRadius>g.insertion.radius-15e3)return seco(g,s,el);
  const tgo=g.peg?g.peg.T-(s.t-g.peg.t):Infinity;
  if(!g.peg||(s.t-g.peg.t>=o.solveInterval&&tgo>o.freezeTime))g.peg=pegSolve(g,s,a0,ve);
  const p=g.peg,dt=Math.min(s.t-p.t,p.T),rn=length(s.r),up=s.r.map(x=>x/rn),n=g.planeNormal,theta=normalize(cross(n,up)),vt=dot(s.v,theta);
  const C=(MU/(rn*rn)-vt*vt/rn)/a0;
  let fr=Math.max(-.9,Math.min(.9,p.A+p.B*dt+C)),fn=Math.max(-.5,Math.min(.5,p.An+p.Bn*dt));
  const ft=Math.sqrt(Math.max(0,1-fr*fr-fn*fn));
  return {direction:normalize(add(add(scale(up,fr),scale(n,fn)),scale(theta,ft))),throttle:o.throttleMax,cutoff:false,phase:'peg',tgo:Math.max(0,p.T-dt)};
}
function seco(g,s,el){
  g.cutoffTime=s.t;g.events.push({type:`seco-${g.burn}`,t:s.t,perigeeAltitude:el.perigeeAltitude,apogeeAltitude:el.apogeeAltitude});
  const tr=g.target.transfer&&g.burn===1;g.phase=tr?'coast':'orbit';
  return {direction:normalize(s.v),throttle:0,cutoff:true,phase:g.phase,tgo:0};
}
/* Coast in the parking orbit; SES-2 is requested at the first equator crossing after a minimum coast
   (where an apogee raise also suits a later plane change). */
function coast(g,s){
  const o=g.options,cross0=g.lastZ!==undefined&&Math.sign(s.r[2])!==Math.sign(g.lastZ)&&s.r[2]!==0;g.lastZ=s.r[2];
  if(s.t-g.cutoffTime>=o.coastMinimum&&cross0){g.phase='transfer';g.burn=2;g.events.push({type:'ses-2',t:s.t});return {direction:normalize(s.v),throttle:o.throttleMax,cutoff:false,ignite:true,phase:'transfer'};}
  return {direction:normalize(s.v),throttle:0,cutoff:true,phase:'coast'};
}
function transferBurn(g,s,el){
  const goal=R_EQ+g.target.transfer.apogeeAltitude;
  if(el.apogeeRadius>=goal)return seco(g,s,el);
  /* prograde, held in the orbit plane */
  const n=g.planeNormal,dir=normalize(sub(s.v,scale(n,dot(s.v,n))));
  return {direction:dir,throttle:g.options.throttleMax,cutoff:false,phase:'transfer'};
}
/* One guidance step. input: {t, r, v (ECI), mass, thrust (available at full throttle, N), stage (1|2),
   qbar (Pa), airVelocity? (ECI, defaults to the Earth-fixed atmosphere), isp? (s)}. */
export function ascentStep(g,input){
  let out;
  if(input.stage>=2){if(g.stage<2){g.stage=2;g.lastMass=null;}out=g.phase==='orbit'?{direction:normalize(input.v),throttle:0,cutoff:true,phase:'orbit'}:stage2(g,input);}
  else{if(!g.planeNormal)g.planeNormal=planeAt(g,input.r);out=stage1(g,input);}
  g.lastT=input.t;g.lastMass=input.mass;
  return out;
}
export {orbitalElements};
