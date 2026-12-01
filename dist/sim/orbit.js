/* Two-body orbital elements from an ECI state, and seeded mission targets.
   Elements use the point-mass MU only (J2 is a perturbation on top of these osculating elements).
   Mission target numbers are illustrative, not a flight manifest. */
import {MU,R_EQ} from './gravity.js';
import {cross,dot,length,scale,sub} from './vec.js';
const TWO_PI=2*Math.PI,DEG=Math.PI/180;
const wrap=a=>{const x=a%TWO_PI;return x<0?x+TWO_PI:x;};
const angle=(a,b)=>{const la=length(a),lb=length(b);if(la===0||lb===0)return 0;return Math.acos(Math.max(-1,Math.min(1,dot(a,b)/(la*lb))));};
const EPS=1e-9;
/* Osculating Keplerian elements. Angles are radians in [0, 2pi) (inclination in [0, pi]).
   Circular orbits: argumentOfPerigee = 0 and trueAnomaly is the argument of latitude.
   Equatorial orbits: raan = 0 and angles are measured from the ECI +x axis. */
export function orbitalElements(r,v,mu=MU){
  const rn=length(r),vn=length(v),h=cross(r,v),hn=length(h),rv=dot(r,v);
  const energy=vn*vn/2-mu/rn;
  const eVec=scale(sub(scale(r,vn*vn-mu/rn),scale(v,rv)),1/mu),e=length(eVec);
  const p=hn*hn/mu;
  const a=Math.abs(energy)>1e-12?-mu/(2*energy):Infinity;
  const inclination=hn>0?Math.acos(Math.max(-1,Math.min(1,h[2]/hn))):0;
  const node=[-h[1],h[0],0],nn=length(node);
  const equatorial=nn<EPS*Math.max(1,hn),circular=e<1e-8;
  const raan=equatorial?0:wrap(Math.atan2(node[1],node[0]));
  let argumentOfPerigee=0,trueAnomaly;
  if(!circular){
    if(equatorial){argumentOfPerigee=wrap(Math.atan2(eVec[1],eVec[0]));if(h[2]<0)argumentOfPerigee=wrap(-argumentOfPerigee);}
    else{argumentOfPerigee=angle(node,eVec);if(eVec[2]<0)argumentOfPerigee=TWO_PI-argumentOfPerigee;}
    trueAnomaly=angle(eVec,r);if(rv<0)trueAnomaly=TWO_PI-trueAnomaly;
  }else if(equatorial){trueAnomaly=wrap(Math.atan2(r[1],r[0]));if(h[2]<0)trueAnomaly=wrap(-trueAnomaly);}
  else{trueAnomaly=angle(node,r);if(r[2]<0)trueAnomaly=TWO_PI-trueAnomaly;}
  const periapsis=p/(1+e),apoapsis=e<1?p/(1-e):Infinity;
  return {semiMajorAxis:a,eccentricity:e,inclination,raan,argumentOfPerigee,trueAnomaly,
    argumentOfLatitude:wrap(argumentOfPerigee+trueAnomaly),semiLatusRectum:p,angularMomentum:hn,
    perigeeRadius:periapsis,apogeeRadius:apoapsis,perigeeAltitude:periapsis-R_EQ,apogeeAltitude:apoapsis-R_EQ,
    period:a>0&&e<1?TWO_PI*Math.sqrt(a*a*a/mu):Infinity,specificEnergy:energy,
    flightPathAngle:Math.asin(Math.max(-1,Math.min(1,rv/(rn*vn||1)))),radius:rn,speed:vn,bound:energy<0};
}
/* Speed on an orbit with the given perigee/apogee radii at radius r (vis-viva). */
export const visViva=(r,perigeeRadius,apogeeRadius,mu=MU)=>Math.sqrt(mu*(2/r-2/(perigeeRadius+apogeeRadius)));
export const orbitEnergy=(perigeeRadius,apogeeRadius,mu=MU)=>-mu/(perigeeRadius+apogeeRadius);
/* Seeded mission target (illustrative). LEO: about 200 x 300 km at 51.6 or 28.5 deg.
   GTO-like: SECO-1 into a low parking orbit, coast, then SES-2 raises apogee to about GEO altitude.
   Insertion is at perigee; inclination below the pad latitude is unreachable directly and the guidance
   clamps it to the pad latitude (due-east launch). */
export function missionTargets(rng){
  const pick=rng();
  if(pick<.7){
    const inclination=(rng()<.5?51.6:28.5)*DEG;
    return {kind:'leo',name:inclination>40*DEG?'LEO 51.6':'LEO 28.5',perigeeAltitude:(195+10*rng())*1e3,apogeeAltitude:(290+20*rng())*1e3,inclination,coast:false};
  }
  return {kind:'gto',name:'GTO',perigeeAltitude:200e3,apogeeAltitude:225e3,inclination:28.5*DEG,coast:true,
    transfer:{apogeeAltitude:(35786+600*(rng()-.5))*1e3}};
}
