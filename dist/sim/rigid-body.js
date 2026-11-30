/* 6-DOF rigid body in ECI. State: r, v (ECI, m, m/s), q (body->ECI, [x,y,z,w]), w (body rates, rad/s).
   Mass and inertia (body frame, about the centre of mass) are held constant across one step; callers
   update them between steps from the part list (quasi-static mass change). */
import {add,scale,cross,mat3,mat3inverse,qmul,qnormalize,diag} from './vec.js';
import {gravity} from './gravity.js';
export function createBody({id,r,v=[0,0,0],q=[0,0,0,1],w=[0,0,0],mass=1,inertia=diag(1,1,1),loads=null,gravity:useGravity=true,fixed=null}){return {id,r:[...r],v:[...v],q:[...q],w:[...w],mass,inertia:[...inertia],inverseInertia:mat3inverse(inertia),loads,useGravity,fixed,force:[0,0,0],moment:[0,0,0]};}
export function setMassProperties(body,mass,inertia){body.mass=mass;body.inertia=[...inertia];body.inverseInertia=mat3inverse(inertia);}
/* Angular momentum in ECI (for conservation checks). */
export function angularMomentum(body){const h=mat3(body.inertia,body.w),q=body.q,u=[q[0],q[1],q[2]],t=scale(cross(u,h),2);return add(h,add(scale(t,q[3]),cross(u,t)));}
function derivative(body,state,t){const loads=body.loads?body.loads(body,state,t):null,f=loads?.force??[0,0,0],m=loads?.moment??[0,0,0];const g=body.useGravity?gravity(state.r):[0,0,0];const a=add(g,scale(f,1/body.mass));const iw=mat3(body.inertia,state.w),wdot=mat3(body.inverseInertia,[m[0]-(state.w[1]*iw[2]-state.w[2]*iw[1]),m[1]-(state.w[2]*iw[0]-state.w[0]*iw[2]),m[2]-(state.w[0]*iw[1]-state.w[1]*iw[0])]);const qw=qmul(state.q,[state.w[0],state.w[1],state.w[2],0]),qdot=[qw[0]*.5,qw[1]*.5,qw[2]*.5,qw[3]*.5];return {dr:state.v,dv:a,dq:qdot,dw:wdot,force:f,moment:m};}
const advance=(s,d,h)=>({r:add(s.r,scale(d.dr,h)),v:add(s.v,scale(d.dv,h)),q:[s.q[0]+d.dq[0]*h,s.q[1]+d.dq[1]*h,s.q[2]+d.dq[2]*h,s.q[3]+d.dq[3]*h],w:add(s.w,scale(d.dw,h))});
/* Classic RK4. A `fixed` body (e.g. clamped to the pad) is moved by its callback instead of integrated. */
export function stepBody(body,t,dt){if(body.fixed){body.fixed(body,t+dt);return body;}const s0={r:body.r,v:body.v,q:body.q,w:body.w};const k1=derivative(body,s0,t),k2=derivative(body,advance(s0,k1,dt/2),t+dt/2),k3=derivative(body,advance(s0,k2,dt/2),t+dt/2),k4=derivative(body,advance(s0,k3,dt),t+dt);const mix=(key,n)=>Array.from({length:n},(_,i)=>s0[key][i]+dt/6*(k1['d'+key][i]+2*k2['d'+key][i]+2*k3['d'+key][i]+k4['d'+key][i]));body.r=mix('r',3);body.v=mix('v',3);body.q=qnormalize(mix('q',4));body.w=mix('w',3);body.force=k1.force;body.moment=k1.moment;return body;}
