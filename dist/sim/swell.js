/* Ocean swell and droneship deck motion (Phase 5). All values are illustrative, not a measured sea state.

   Local frame: x, y horizontal (metres), z up; t in seconds. The swell is a sum of a few Gerstner waves.
   The GPU ocean shader mirrors SWELL number for number, so the visible sea matches what the deck does:
     theta_i = k_i*(d_i . [x,y]) - omega_i*t + phase_i,   k_i = 2*pi/wavelength_i,   omega_i = k_i*speed_i
     height  = sum A_i*cos(theta_i)
     normal  = normalize([sum d_i.x*k_i*A_i*sin(theta_i), sum d_i.y*k_i*A_i*sin(theta_i), 1 - sum Q_i*k_i*A_i*cos(theta_i)])
   (Q_i = steepness; it only sharpens the shading normal, the height is evaluated at the undisplaced point.)
   speed is the deep-water phase speed sqrt(g*wavelength/(2*pi)), written out so a shader needs no maths to match.
   Direction vectors are unit length. */

export const SWELL=Object.freeze([
  Object.freeze({amplitude:0.80,wavelength:120,direction:Object.freeze([0.8,0.6]),speed:13.6855,phase:0.0,steepness:0.55}),
  Object.freeze({amplitude:0.45,wavelength:76,direction:Object.freeze([0.6,0.8]),speed:10.8912,phase:1.7,steepness:0.55}),
  Object.freeze({amplitude:0.25,wavelength:41,direction:Object.freeze([0.96,-0.28]),speed:7.9995,phase:4.1,steepness:0.5}),
  Object.freeze({amplitude:0.12,wavelength:19,direction:Object.freeze([0.28,0.96]),speed:5.4456,phase:2.6,steepness:0.45})
]);

const TAU=Math.PI*2;
const waveK=w=>TAU/w.wavelength;
const waveOmega=w=>waveK(w)*w.speed;
const theta=(w,t,x,y)=>waveK(w)*(w.direction[0]*x+w.direction[1]*y)-waveOmega(w)*t+w.phase;

/* Sea-surface height above mean sea level at (x, y). */
export function swellHeight(t,x,y,waves=SWELL){let h=0;for(const w of waves)h+=w.amplitude*Math.cos(theta(w,t,x,y));return h;}

/* Unit Gerstner shading normal at (x, y). */
export function swellNormal(t,x,y,waves=SWELL){let nx=0,ny=0,nz=1;for(const w of waves){const k=waveK(w),a=theta(w,t,x,y),ka=k*w.amplitude,s=Math.sin(a),c=Math.cos(a);nx+=w.direction[0]*ka*s;ny+=w.direction[1]*ka*s;nz-=w.steepness*ka*c;}const l=Math.hypot(nx,ny,nz);return [nx/l,ny/l,nz/l];}

/* Vertical surface velocity d(height)/dt at (x, y). */
export function swellVelocity(t,x,y,waves=SWELL){let v=0;for(const w of waves)v+=w.amplitude*waveOmega(w)*Math.sin(theta(w,t,x,y));return v;}

/* Droneship hull defaults (illustrative: an ASDS-sized barge). ballast in [0,1]: more ballast lowers the
   natural frequencies (heavier, better stabilized) and raises damping, so the deck moves less. */
export const DECK_DEFAULTS=Object.freeze({length:91,beam:52,ballast:0.85,heading:0,x:0,y:0,freeboard:0});

const sinc=u=>Math.abs(u)<1e-6?1-u*u/6:Math.sin(u)/u;
/* Least-squares slope of cos(a*s + theta) over s in [-h, h] is -G(a,h)*sin(theta). */
function slopeGain(a,h){const u=a*h;if(Math.abs(u)<1e-3)return a*(1-u*u/10);return 3*(Math.sin(u)/(a*a)-h*Math.cos(u)/a)/(h*h*h);}
/* Second-order response H = wn^2/(wn^2 - w^2 + 2i*zeta*wn*w): gain and phase. */
function response(wn,zeta,w){const re=wn*wn-w*w,im=2*zeta*wn*w;return {gain:wn*wn/Math.hypot(re,im),lag:Math.atan2(im,re)};}

/* Modal parameters derived from ballast (illustrative). */
export function deckModes(ballast=DECK_DEFAULTS.ballast){const b=Math.min(1,Math.max(0,ballast)),soft=1-0.5*b,zeta=0.35+0.4*b;return {heave:{wn:0.55*soft,zeta},pitch:{wn:0.5*soft,zeta},roll:{wn:0.45*soft,zeta}};}

/* Steady-state deck motion at time t: a filtered response to the swell under the hull, not the raw wave.
   Each wave's forcing is averaged over the hull footprint (heave: mean height; pitch/roll: least-squares
   slope along the length/beam), then passed through a damped second-order mode. Pure function of t.
   Returns heave (m, up), pitch (rad, bow up), roll (rad, port/+y side up), their rates, the deck
   quaternion (deck->local, [x,y,z,w]) and the hull centre. Deck axes: +x bow, +y port, +z up, rotated
   about local z by `heading`. */
export function deckMotion(t,hull={},waves=SWELL){
  const o={...DECK_DEFAULTS,...hull},modes=deckModes(o.ballast),ch=Math.cos(o.heading),sh=Math.sin(o.heading);
  let heave=0,pitch=0,roll=0,heaveRate=0,pitchRate=0,rollRate=0;
  for(const w of waves){
    const k=waveK(w),om=waveOmega(w),dx=ch*w.direction[0]+sh*w.direction[1],dy=-sh*w.direction[0]+ch*w.direction[1];
    const a=k*dx,b=k*dy,alpha=k*(w.direction[0]*o.x+w.direction[1]*o.y)+w.phase;
    const hv=w.amplitude*sinc(a*o.length/2)*sinc(b*o.beam/2);
    const sx=w.amplitude*sinc(b*o.beam/2)*slopeGain(a,o.length/2),sy=w.amplitude*sinc(a*o.length/2)*slopeGain(b,o.beam/2);
    /* inputs: heave hv*cos(om*t - alpha); slopes s*sin(om*t - alpha) */
    const H=response(modes.heave.wn,modes.heave.zeta,om),P=response(modes.pitch.wn,modes.pitch.zeta,om),R=response(modes.roll.wn,modes.roll.zeta,om);
    const ph=om*t-alpha;
    heave+=hv*H.gain*Math.cos(ph-H.lag);heaveRate-=hv*H.gain*om*Math.sin(ph-H.lag);
    pitch+=sx*P.gain*Math.sin(ph-P.lag);pitchRate+=sx*P.gain*om*Math.cos(ph-P.lag);
    roll+=sy*R.gain*Math.sin(ph-R.lag);rollRate+=sy*R.gain*om*Math.cos(ph-R.lag);
  }
  const quaternion=deckQuaternion(o.heading,pitch,roll);
  return {t,heave,pitch,roll,heaveRate,pitchRate,rollRate,quaternion,center:[o.x,o.y,o.freeboard+heave],heading:o.heading,length:o.length,beam:o.beam};
}

const qmul=(a,b)=>[a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]];
const qaxis=(i,ang)=>{const q=[0,0,0,Math.cos(ang/2)];q[i]=Math.sin(ang/2);return q;};
/* heading about z, then bow-up pitch (rotation of -pitch about deck y), then roll about deck x. */
export function deckQuaternion(heading,pitch,roll){return qmul(qaxis(2,heading),qmul(qaxis(1,-pitch),qaxis(0,roll)));}
const rot=(q,v)=>{const u=[q[0],q[1],q[2]],c=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],t=c(u,v).map(x=>2*x),ut=c(u,t);return [v[0]+q[3]*t[0]+ut[0],v[1]+q[3]*t[1]+ut[1],v[2]+q[3]*t[2]+ut[2]];};

/* Contact surface for dist/sim/contact.js: the droneship deck plane at time t, in the local frame.
   height(x,y) is -Infinity off the deck (a body there falls off). velocity(x,y) is the deck material
   point's velocity (heave plus small-angle rotation rates). at(t2) gives the surface at another time. */
export function deckSurface(t,hull={},waves=SWELL){
  const m=deckMotion(t,hull,waves),q=m.quaternion,n=rot(q,[0,0,1]),c=m.center,ch=Math.cos(m.heading),sh=Math.sin(m.heading);
  /* deck-frame angular velocity [rollRate, -pitchRate, 0] rotated by heading (small-angle approximation) */
  const om=[ch*m.rollRate+sh*m.pitchRate,sh*m.rollRate-ch*m.pitchRate,0];
  const onDeck=(x,y)=>{const rx=x-c[0],ry=y-c[1],lx=ch*rx+sh*ry,ly=-sh*rx+ch*ry;return Math.abs(lx)<=m.length/2&&Math.abs(ly)<=m.beam/2;};
  const planeZ=(x,y)=>c[2]-(n[0]*(x-c[0])+n[1]*(y-c[1]))/n[2];
  return {t,motion:m,
    height:(x,y)=>onDeck(x,y)?planeZ(x,y):-Infinity,
    normal:()=>[...n],
    velocity:(x,y)=>{const r=[x-c[0],y-c[1],planeZ(x,y)-c[2]];return [om[1]*r[2]-om[2]*r[1],om[2]*r[0]-om[0]*r[2],m.heaveRate+om[0]*r[1]-om[1]*r[0]];},
    at:t2=>deckSurface(t2,hull,waves)};
}
