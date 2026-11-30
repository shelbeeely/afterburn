/* Small double-precision vector and quaternion helpers. Quaternions are [x,y,z,w] (same as staging.js). */
export const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]];
export const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
export const scale=(a,k)=>[a[0]*k,a[1]*k,a[2]*k];
export const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
export const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export const length=a=>Math.hypot(a[0],a[1],a[2]);
export const normalize=a=>{const l=length(a);return l>0?scale(a,1/l):[0,0,0];};
export const axpy=(a,x,y)=>[a*x[0]+y[0],a*x[1]+y[1],a*x[2]+y[2]];
export function qmul(a,b){return [a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]];}
export const qconj=q=>[-q[0],-q[1],-q[2],q[3]];
export function qnormalize(q){const l=Math.hypot(q[0],q[1],q[2],q[3]);return [q[0]/l,q[1]/l,q[2]/l,q[3]/l];}
/* Rotate v by q (body -> parent when q is body->parent). */
export function qrotate(q,v){const u=[q[0],q[1],q[2]],t=scale(cross(u,v),2);return add(v,add(scale(t,q[3]),cross(u,t)));}
export function qfromAxisAngle(axis,angle){const n=normalize(axis),s=Math.sin(angle/2);return [n[0]*s,n[1]*s,n[2]*s,Math.cos(angle/2)];}
/* 3x3 matrices are row-major flat arrays of 9. */
export const mat3=(m,v)=>[m[0]*v[0]+m[1]*v[1]+m[2]*v[2],m[3]*v[0]+m[4]*v[1]+m[5]*v[2],m[6]*v[0]+m[7]*v[1]+m[8]*v[2]];
export function mat3inverse(m){const [a,b,c,d,e,f,g,h,i]=m,A=e*i-f*h,B=-(d*i-f*g),C=d*h-e*g,det=a*A+b*B+c*C;if(Math.abs(det)<1e-300)throw new Error('singular inertia');const k=1/det;return [A*k,-(b*i-c*h)*k,(b*f-c*e)*k,B*k,(a*i-c*g)*k,-(a*f-c*d)*k,C*k,-(a*h-b*g)*k,(a*e-b*d)*k];}
export const diag=(x,y,z)=>[x,0,0,0,y,0,0,0,z];
