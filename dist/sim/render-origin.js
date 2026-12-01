/* Floating rendering origin.
   Renderers work in float32 metres around a local origin. Near the pad the origin IS the pad frame in the
   legacy pad-local render axes (+x east, +y up, +z south), so the static world (terrain, pad, gantry) and the
   pre-rendered plates keep their current coordinates. Once the focus body is more than PAD_RADIUS from the
   pad, the origin sits on the focus body with axes from the local ENU frame there (+x east, +y up, +z south).
   Between PAD_RADIUS and PAD_RADIUS+HANDOVER the origin position and axes blend smoothly, so the handover never
   pops. All math is in doubles; values are cast to float32 only at the end (toLocal and friends).
   The origin state is mutated in place by updateOrigin and holds no references into the World. */
import {PAD_FRAME,ecefToGeodetic,enuBasis,earthAngle} from './geo.js';

export const PAD_RADIUS=5000;
export const HANDOVER=5000;

/* Rotation matrix rows X=east, Y=up, Z=south (= -north) for an ENU-style frame, written into m (9). */
function basisRows(m,east,north,up){m[0]=east[0];m[1]=east[1];m[2]=east[2];m[3]=up[0];m[4]=up[1];m[5]=up[2];m[6]=-north[0];m[7]=-north[1];m[8]=-north[2];return m;}
/* Quaternion [x,y,z,w] for the rotation whose matrix (ECEF -> local) is m, written into q. */
function matToQuat(m,q){const t=m[0]+m[4]+m[8];let x,y,z,w;if(t>0){const s=Math.sqrt(t+1)*2;w=.25*s;x=(m[7]-m[5])/s;y=(m[2]-m[6])/s;z=(m[3]-m[1])/s;}else if(m[0]>m[4]&&m[0]>m[8]){const s=Math.sqrt(1+m[0]-m[4]-m[8])*2;w=(m[7]-m[5])/s;x=.25*s;y=(m[1]+m[3])/s;z=(m[2]+m[6])/s;}else if(m[4]>m[8]){const s=Math.sqrt(1+m[4]-m[0]-m[8])*2;w=(m[2]-m[6])/s;x=(m[1]+m[3])/s;y=.25*s;z=(m[5]+m[7])/s;}else{const s=Math.sqrt(1+m[8]-m[0]-m[4])*2;w=(m[3]-m[1])/s;x=(m[2]+m[6])/s;y=(m[5]+m[7])/s;z=.25*s;}const l=Math.hypot(x,y,z,w);q[0]=x/l;q[1]=y/l;q[2]=z/l;q[3]=w/l;return q;}
function quatToMat(q,m){const [x,y,z,w]=q;m[0]=1-2*(y*y+z*z);m[1]=2*(x*y-z*w);m[2]=2*(x*z+y*w);m[3]=2*(x*y+z*w);m[4]=1-2*(x*x+z*z);m[5]=2*(y*z-x*w);m[6]=2*(x*z-y*w);m[7]=2*(y*z+x*w);m[8]=1-2*(x*x+y*y);return m;}
function slerp(a,b,t,out){let bx=b[0],by=b[1],bz=b[2],bw=b[3],d=a[0]*bx+a[1]*by+a[2]*bz+a[3]*bw;if(d<0){d=-d;bx=-bx;by=-by;bz=-bz;bw=-bw;}let ka,kb;if(d>.9999995){ka=1-t;kb=t;}else{const th=Math.acos(Math.min(1,d)),s=Math.sin(th);ka=Math.sin((1-t)*th)/s;kb=Math.sin(t*th)/s;}const x=ka*a[0]+kb*bx,y=ka*a[1]+kb*by,z=ka*a[2]+kb*bz,w=ka*a[3]+kb*bw,l=Math.hypot(x,y,z,w);out[0]=x/l;out[1]=y/l;out[2]=z/l;out[3]=w/l;return out;}
const smoothstep=x=>{const t=Math.min(1,Math.max(0,x));return t*t*(3-2*t);};

/* Fresh origin, initially the pad frame. */
export function createRenderOrigin(padFrame=PAD_FRAME){const o={mode:'pad',blend:0,distance:0,ecef:[0,0,0],matrix:new Array(9).fill(0),quaternion:[0,0,0,1],padFrame:null,padMatrix:new Array(9).fill(0),padQuaternion:[0,0,0,1],focusMatrix:new Array(9).fill(0),focusQuaternion:[0,0,0,1],revision:0};setPadFrame(o,padFrame);updateOrigin(o,{focusEcef:null,padFrame});o.revision=0;return o;}
function setPadFrame(o,frame){if(o.padFrame===frame)return;o.padFrame=frame;basisRows(o.padMatrix,frame.east,frame.north,frame.up);matToQuat(o.padMatrix,o.padQuaternion);}

/* Re-centre the origin for this frame. focusEcef is the focus body's ECEF position (doubles) or null for the pad.
   Returns o (mutated in place). */
export function updateOrigin(o,{focusEcef=null,padFrame=PAD_FRAME}={}){
  setPadFrame(o,padFrame);const p=padFrame.origin;
  const d=focusEcef?Math.hypot(focusEcef[0]-p[0],focusEcef[1]-p[1],focusEcef[2]-p[2]):0;
  const w=focusEcef?smoothstep((d-PAD_RADIUS)/HANDOVER):0;
  o.distance=d;o.blend=w;o.revision++;
  if(w<=0){o.mode='pad';o.ecef[0]=p[0];o.ecef[1]=p[1];o.ecef[2]=p[2];for(let i=0;i<9;i++)o.matrix[i]=o.padMatrix[i];o.quaternion[0]=o.padQuaternion[0];o.quaternion[1]=o.padQuaternion[1];o.quaternion[2]=o.padQuaternion[2];o.quaternion[3]=o.padQuaternion[3];return o;}
  const g=ecefToGeodetic(focusEcef),b=enuBasis(g.latitude,g.longitude);basisRows(o.focusMatrix,b.east,b.north,b.up);matToQuat(o.focusMatrix,o.focusQuaternion);
  if(w>=1){o.mode='focus';o.ecef[0]=focusEcef[0];o.ecef[1]=focusEcef[1];o.ecef[2]=focusEcef[2];for(let i=0;i<9;i++)o.matrix[i]=o.focusMatrix[i];for(let i=0;i<4;i++)o.quaternion[i]=o.focusQuaternion[i];return o;}
  o.mode='handover';for(let i=0;i<3;i++)o.ecef[i]=p[i]+(focusEcef[i]-p[i])*w;slerp(o.padQuaternion,o.focusQuaternion,w,o.quaternion);quatToMat(o.quaternion,o.matrix);return o;
}

/* Double-precision local coordinates of an ECEF point (no cast). */
export function toLocalDouble(o,ecef,out=[0,0,0]){const m=o.matrix,dx=ecef[0]-o.ecef[0],dy=ecef[1]-o.ecef[1],dz=ecef[2]-o.ecef[2];out[0]=m[0]*dx+m[1]*dy+m[2]*dz;out[1]=m[3]*dx+m[4]*dy+m[5]*dz;out[2]=m[6]*dx+m[7]*dy+m[8]*dz;return out;}
/* Render-local float32 position of an ECEF point: subtract in double, rotate, then cast. */
export function toLocal(o,ecef,out=new Float32Array(3)){const m=o.matrix,dx=ecef[0]-o.ecef[0],dy=ecef[1]-o.ecef[1],dz=ecef[2]-o.ecef[2];out[0]=m[0]*dx+m[1]*dy+m[2]*dz;out[1]=m[3]*dx+m[4]*dy+m[5]*dz;out[2]=m[6]*dx+m[7]*dy+m[8]*dz;return out;}
/* Rotate an ECEF direction (velocity, axis) into local axes, no translation. */
export function directionToLocal(o,v,out=new Float32Array(3)){const m=o.matrix;const x=v[0],y=v[1],z=v[2];out[0]=m[0]*x+m[1]*y+m[2]*z;out[1]=m[3]*x+m[4]*y+m[5]*z;out[2]=m[6]*x+m[7]*y+m[8]*z;return out;}
/* Attitude in local axes. q is body->ECEF, or body->ECI when `time` is a number (then the Earth rotation
   angle earthAngle(time, theta0) is removed first). Returns body->local [x,y,z,w]. */
export function quatToLocal(o,q,time=null,theta0=0,out=new Float32Array(4)){let x=q[0],y=q[1],z=q[2],w=q[3];if(typeof time==='number'){const h=-earthAngle(time,theta0)/2,s=Math.sin(h),c=Math.cos(h);const nx=c*x-s*y,ny=c*y+s*x,nz=c*z+s*w,nw=c*w-s*z;x=nx;y=ny;z=nz;w=nw;}const a=o.quaternion,ax=a[0],ay=a[1],az=a[2],aw=a[3];const rx=aw*x+ax*w+ay*z-az*y,ry=aw*y-ax*z+ay*w+az*x,rz=aw*z+ax*y-ay*x+az*w,rw=aw*w-ax*x-ay*y-az*z;let l=Math.hypot(rx,ry,rz,rw);if(rw<0)l=-l;out[0]=rx/l;out[1]=ry/l;out[2]=rz/l;out[3]=rw/l;return out;}
/* Offset of the static world root (the pad frame) from the origin, in local axes: (pad - origin) computed in
   double, then cast. Zero while the origin is the pad frame. */
export function staticWorldOffset(o,out=new Float32Array(3)){return toLocal(o,o.padFrame.origin,out);}
/* Rotation of the static world root (pad-local axes) into local axes. Identity while the origin is the pad frame. */
export function staticWorldQuaternion(o,out=new Float32Array(4)){const a=o.quaternion,b=o.padQuaternion;/* q_local<-pad = q_local<-ecef * conj(q_pad<-ecef) */const bx=-b[0],by=-b[1],bz=-b[2],bw=b[3];const rx=a[3]*bx+a[0]*bw+a[1]*bz-a[2]*by,ry=a[3]*by-a[0]*bz+a[1]*bw+a[2]*bx,rz=a[3]*bz+a[0]*by-a[1]*bx+a[2]*bw,rw=a[3]*bw-a[0]*bx-a[1]*by-a[2]*bz;let l=Math.hypot(rx,ry,rz,rw);if(rw<0)l=-l;out[0]=rx/l;out[1]=ry/l;out[2]=rz/l;out[3]=rw/l;return out;}
/* Distance from the origin to the pad (m), for culling the static world when far. */
export const staticWorldDistance=o=>{const p=o.padFrame.origin;return Math.hypot(p[0]-o.ecef[0],p[1]-o.ecef[1],p[2]-o.ecef[2]);};
/* Geodetic vertical (ellipsoid normal) at the origin, in local axes. [0,1,0] in pad and focus modes. */
export function originUp(o,out=new Float32Array(3)){const g=ecefToGeodetic(o.ecef),cl=Math.cos(g.latitude);return directionToLocal(o,[cl*Math.cos(g.longitude),cl*Math.sin(g.longitude),Math.sin(g.latitude)],out);}
