/* WGS84 geodesy and Earth rotation. All values are JS doubles in metres, radians and seconds.
   Frames: ECEF (Earth-fixed), ECI (inertial, z = Earth axis, aligned with ECEF at t=0 plus theta0),
   ENU (east, north, up at a reference point), and the legacy pad-local render frame (+x east, +y up, +z south). */
import {add,sub,scale,dot,cross} from './vec.js';
export const WGS84=Object.freeze({a:6378137,f:1/298.257223563,get b(){return this.a*(1-this.f);},get e2(){return this.f*(2-this.f);}});
export const OMEGA_EARTH=7.2921159e-5;
const DEG=Math.PI/180;
/* LC-39A, matching createEarth's default site in earth.js. */
export const PAD=Object.freeze({latitude:28.6083*DEG,longitude:-80.6041*DEG,height:0});
export function geodeticToEcef(latitude,longitude,height=0){const e2=WGS84.e2,s=Math.sin(latitude),c=Math.cos(latitude),n=WGS84.a/Math.sqrt(1-e2*s*s);return [(n+height)*c*Math.cos(longitude),(n+height)*c*Math.sin(longitude),(n*(1-e2)+height)*s];}
/* Iterative inverse; converges to sub-millimetre in a few passes from the surface to beyond GEO. */
export function ecefToGeodetic(p){const e2=WGS84.e2,a=WGS84.a,x=p[0],y=p[1],z=p[2],r=Math.hypot(x,y),longitude=Math.atan2(y,x);if(r<1e-9){const latitude=z>=0?Math.PI/2:-Math.PI/2;return {latitude,longitude,height:Math.abs(z)-WGS84.b};}let latitude=Math.atan2(z,r*(1-e2)),height=0;for(let i=0;i<8;i++){const s=Math.sin(latitude),n=a/Math.sqrt(1-e2*s*s);height=r/Math.cos(latitude)-n;latitude=Math.atan2(z,r*(1-e2*n/(n+height)));}return {latitude,longitude,height};}
export function enuBasis(latitude,longitude){const sl=Math.sin(latitude),cl=Math.cos(latitude),so=Math.sin(longitude),co=Math.cos(longitude);return {east:[-so,co,0],north:[-sl*co,-sl*so,cl],up:[cl*co,cl*so,sl]};}
export function createFrame(latitude,longitude,height=0){return {origin:geodeticToEcef(latitude,longitude,height),...enuBasis(latitude,longitude),latitude,longitude,height};}
export const PAD_FRAME=Object.freeze(createFrame(PAD.latitude,PAD.longitude,PAD.height));
export function ecefToEnu(frame,p){const d=sub(p,frame.origin);return [dot(d,frame.east),dot(d,frame.north),dot(d,frame.up)];}
export function enuToEcef(frame,e){return add(frame.origin,add(add(scale(frame.east,e[0]),scale(frame.north,e[1])),scale(frame.up,e[2])));}
export function enuDirection(frame,e){return add(add(scale(frame.east,e[0]),scale(frame.north,e[1])),scale(frame.up,e[2]));}
/* Legacy pad-local render coordinates: +x east, +y up, +z south. */
export const padLocalToEnu=p=>[p[0],-p[2],p[1]];
export const enuToPadLocal=e=>[e[0],e[2],-e[1]];
export const padLocalToEcef=(p,frame=PAD_FRAME)=>enuToEcef(frame,padLocalToEnu(p));
export const ecefToPadLocal=(p,frame=PAD_FRAME)=>enuToPadLocal(ecefToEnu(frame,p));
/* Earth rotation angle at sim time t (s). theta0 is the angle at t=0 (sidereal phase; arbitrary for a sim). */
export const earthAngle=(t,theta0=0)=>theta0+OMEGA_EARTH*t;
const rotZ=(v,a)=>{const c=Math.cos(a),s=Math.sin(a);return [c*v[0]-s*v[1],s*v[0]+c*v[1],v[2]];};
export const ecefToEci=(p,t,theta0=0)=>rotZ(p,earthAngle(t,theta0));
export const eciToEcef=(p,t,theta0=0)=>rotZ(p,-earthAngle(t,theta0));
/* Velocity transforms include the Earth-rotation term v_eci = R v_ecef + w x r_eci. */
export function ecefToEciVelocity(r,v,t,theta0=0){const re=ecefToEci(r,t,theta0);return add(ecefToEci(v,t,theta0),cross([0,0,OMEGA_EARTH],re));}
export function eciToEcefVelocity(r,v,t,theta0=0){return eciToEcef(sub(v,cross([0,0,OMEGA_EARTH],r)),t,theta0);}
