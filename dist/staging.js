// Stage poses use world-space metres and seconds. Detached bodies integrate about their centre of mass.
const add=(a,b)=>a.map((v,i)=>v+b[i]),scale=(a,n)=>a.map(v=>v*n),dot=(a,b)=>a.reduce((n,v,i)=>n+v*b[i],0);
export const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export function attitude(angle,heading){const h=Math.sin(angle/2);return [Math.sin(heading)*h,0,-Math.cos(heading)*h,Math.cos(angle/2)];}
export function rotate(q,v){const t=scale(cross(q.slice(0,3),v),2);return add(v,add(scale(t,q[3]),cross(q.slice(0,3),t)));}
function multiply(a,b){return [a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]];}
export function activePosition(s){return [s.downrange*Math.cos(s.heading)-(s.crossrange??0)*Math.sin(s.heading),s.height,s.downrange*Math.sin(s.heading)+(s.crossrange??0)*Math.cos(s.heading)];}
export function activeVelocity(s){return [s.vx*Math.cos(s.heading)-(s.vCross??0)*Math.sin(s.heading),s.vy,s.vx*Math.sin(s.heading)+(s.vCross??0)*Math.cos(s.heading)];}
export function applyVelocity(s,dv){s.vx+=dv[0]*Math.cos(s.heading)+dv[2]*Math.sin(s.heading);s.vy+=dv[1];s.vCross=(s.vCross??0)-dv[0]*Math.sin(s.heading)+dv[2]*Math.cos(s.heading);}
export function shiftOrigin(s,local){const r=rotate(attitude(s.thrustAngle,s.heading),local);s.downrange+=r[0]*Math.cos(s.heading)+r[2]*Math.sin(s.heading);s.height+=r[1];s.crossrange=(s.crossrange??0)-r[0]*Math.sin(s.heading)+r[2]*Math.cos(s.heading);}
export function detach(s,{id,mass,retainedMass,anchor=[0,0,0],center=[0,24,0],normal=[0,1,0],speed=2.2,spin=[.006,.003,-.004]}){const q=attitude(s.thrustAngle,s.heading),offset=rotate(q,anchor),com=rotate(q,center),n=rotate(q,normal);const b={id,mass,position:add(activePosition(s),add(offset,com)),velocity:activeVelocity(s),rotation:q,center,angularVelocity:spin,created:s.time,angle:s.thrustAngle,heading:s.heading};b.velocity=add(b.velocity,scale(n,-speed*retainedMass/mass));applyVelocity(s,scale(n,speed));b.height=b.position[1];b.downrange=dot(b.position,[Math.cos(s.heading),0,Math.sin(s.heading)]);b.vx=dot(b.velocity,[Math.cos(s.heading),0,Math.sin(s.heading)]);b.vy=b.velocity[1];return b;}
export function bodyRotation(b,time){const speed=Math.hypot(...b.angularVelocity),angle=speed*Math.max(0,time-b.created);if(speed<1e-8)return b.rotation;return multiply([...scale(b.angularVelocity,Math.sin(angle/2)/speed),Math.cos(angle/2)],b.rotation);}
export function bodyOrigin(b,time){return add(b.position,scale(rotate(bodyRotation(b,time),b.center),-1));}
export function clearance(s,b,normal,initialGap=0){return dot(add(activePosition(s),scale(bodyOrigin(b,s.time),-1)),normal)-initialGap;}
