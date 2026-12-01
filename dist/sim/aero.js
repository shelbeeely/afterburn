/* Reduced-order aerodynamics for Falcon 9 bodies, in the vehicle body frame (+y toward the nose, origin on
   the axis at the booster gimbal plane). All coefficients and geometry are ILLUSTRATIVE engineering
   approximations (slender-body potential lift plus crossflow drag, Mach-shaped axial drag), not measured
   vehicle data, wind-tunnel results or validated CFD.

   airVelocityBody is the velocity of the vehicle relative to the air, expressed in the body frame
   (v_body_inertial - wind). The leading end (nose or tail) follows from the flow, so a booster falling
   engine-first is handled by the same geometry as one flying nose-first. */
import {airAt} from '../flight.js';
import {add,sub,scale,dot,cross,length,normalize} from './vec.js';

const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
const smooth=x=>{const t=clamp(x,0,1);return t*t*(3-2*t);};
const disk=d=>Math.PI*d*d/4;
/* Widest uniform segment inside [y0,y1] whose centroid is yc. */
const uniformAbout=(y0,y1,yc)=>{const half=Math.min(yc-y0,y1-yc);return {y0:yc-half,y1:yc+half};};

/* Per-end coefficients: ca0 subsonic axial, peak transonic multiplier, xPot = slender-body (potential) lift
   centre as a fraction of length from that leading end. cnAlpha per rad, cdc crossflow drag, xCf crossflow
   centroid fraction from the bottom (y0). Extents in stack body coordinates (m). */
export const AERO_CONFIGS=Object.freeze({
  stack:{y0:0,y1:70,diameter:3.66,cnAlpha:2,cdc:1.2,xCf:.5,nose:{ca0:.32,peak:1.75,xPot:.12},tail:{ca0:.9,peak:1.4,xPot:.1}},
  booster:{y0:0,y1:47.7,diameter:3.66,cnAlpha:2,cdc:1.2,xCf:.5,nose:{ca0:.75,peak:1.5,xPot:.08},tail:{ca0:1.05,peak:1.45,xPot:.06},
    legs:{y:5,area:12,cdc:1.2,caTail:.3,caNose:.15}},
  upper:{y0:40,y1:58,diameter:3.66,cnAlpha:2,cdc:1.2,xCf:.5,nose:{ca0:.8,peak:1.5,xPot:.1},tail:{ca0:1.1,peak:1.4,xPot:.1}},
  'fairing-half':{y0:57,y1:70,diameter:5.2,area:disk(5.2)/2,cnAlpha:2.5,cdc:1.4,xCf:.45,nose:{ca0:.6,peak:1.6,xPot:.15},tail:{ca0:1.3,peak:1.3,xPot:.15}},
  payload:{y0:58,y1:64,diameter:3.7,cnAlpha:1,cdc:1,xCf:.5,nose:{ca0:1,peak:1.4,xPot:.3},tail:{ca0:1,peak:1.4,xPot:.3}}
});
const CONFIG_ALIAS={'booster-nose':'booster','booster-tail':'booster'};
export function aeroGeometry(config,override=null){const key=CONFIG_ALIAS[config]??config,base=AERO_CONFIGS[key];if(!base)throw new Error('unknown aero config '+config);const g={...base,...(override??{})};g.length=g.y1-g.y0;g.area=g.area??disk(g.diameter);g.planform=g.planform??g.diameter*g.length;return g;}

/* Default grid-fin layout (illustrative): four lattice fins near the top of the booster interstage, hinge
   axes radial-outward. Positive deflection rotates the lattice about its hinge axis (right hand). */
export const GRID_FINS=Object.freeze([
  {id:'fin-px',position:[2.3,45.5,0],hingeAxis:[1,0,0],area:1.5,range:.35,rate:.8,lag:.06},
  {id:'fin-pz',position:[0,45.5,2.3],hingeAxis:[0,0,1],area:1.5,range:.35,rate:.8,lag:.06},
  {id:'fin-nx',position:[-2.3,45.5,0],hingeAxis:[-1,0,0],area:1.5,range:.35,rate:.8,lag:.06},
  {id:'fin-nz',position:[0,45.5,-2.3],hingeAxis:[0,0,-1],area:1.5,range:.35,rate:.8,lag:.06}
].map(Object.freeze));
const FIN_CN=3.2,FIN_CD=.4;

/* Axial-drag Mach shaping: flat subsonic, transonic rise to `peak` x ca0 at M 1.15, slow supersonic decay. */
export function axialMach(mach,ca0,peak){if(mach<.8)return ca0;if(mach<1.15)return ca0*(1+(peak-1)*smooth((mach-.8)/.35));return ca0*peak*Math.max(.45,Math.sqrt(1.15/mach));}
/* Crossflow drag coefficient vs crossflow Mach (subcritical -> supercritical rise). */
const crossflowMach=(mc,cdc)=>cdc*(1+.6*smooth((mc-.4)/.9));
/* Grid-fin effectiveness: lattice fins lose authority transonically (cell choking), recover supersonic. */
export const finEffectiveness=mach=>1-.55*Math.exp(-(((mach-1)/.22)**2));

function finInput(f,i){if(f==null)return {deflection:0,deploy:0};if(typeof f==='number')return {deflection:f,deploy:1};return {deflection:f.deflection??0,deploy:f.deploy??1};}

/* Aerodynamic loads in the body frame about the body origin. The caller shifts the moment to the centre of
   mass: M_cm = moment - cross(centerOfMass, force).
   temperatureK is the surface (weather) temperature passed to airAt(). fins: array of deflections (rad) or
   {deflection, deploy} matching finSpecs (default GRID_FINS); omitted/stowed fins contribute nothing. */
export function aeroLoads({config,airVelocityBody,altitude,temperatureK=288.15,fins=null,finSpecs=GRID_FINS,legsDeployed=false,geometry=null}){
  const g=aeroGeometry(config,geometry),air=airAt(altitude,temperatureK),v=airVelocityBody,speed=length(v);
  const qbar=.5*air.density*speed*speed,mach=speed/air.soundSpeed;
  const zero={force:[0,0,0],moment:[0,0,0],centerOfPressure:[0,(g.y0+g.y1)/2,0],qbar,mach,alpha:0,theta:0,leading:'nose',heating:qbar*speed,density:air.density,speed,components:{config:g,segments:[],points:[]}};
  if(speed<1e-6||qbar<=0)return zero;
  const vHat=scale(v,1/speed),cosTheta=clamp(vHat[1],-1,1),theta=Math.acos(cosTheta);
  const noseLeading=cosTheta>=0,end=noseLeading?g.nose:g.tail,alpha=noseLeading?theta:Math.PI-theta;
  const sa=Math.sin(alpha),ca=Math.cos(alpha);
  const legs=legsDeployed&&g.legs?g.legs:null;
  /* Axial: opposes the axial component of motion. */
  const caEff=axialMach(mach,end.ca0+(legs?(noseLeading?legs.caNose:legs.caTail):0),end.peak);
  const axial=-qbar*g.area*caEff*cosTheta;
  /* Normal: opposes the lateral component of motion. */
  const lateral=[v[0],0,v[2]],latLen=length(lateral),nDir=latLen>1e-9?scale(lateral,-1/latLen):[0,0,0];
  const machFactor=1+.15*smooth((mach-.8)/.35)*(mach<2.5?1:Math.max(0,1-(mach-2.5)/2));
  const cnPot=g.cnAlpha*machFactor*sa*ca,cnCf=crossflowMach(mach*sa,g.cdc)*(g.planform/g.area)*sa*sa;
  const L=g.length,yPot=noseLeading?g.y1-end.xPot*L:g.y0+end.xPot*L,yCf=g.y0+g.xCf*L;
  /* Potential lift spread uniformly over the leading 2*xPot of the body (centroid at yPot); crossflow over the whole body. */
  const potSpan=2*end.xPot*L,potA=noseLeading?g.y1-potSpan:g.y0,potB=noseLeading?g.y1:g.y0+potSpan;
  const segments=[
    {force:scale(nDir,qbar*g.area*cnPot),y0:potA,y1:potB,kind:'potential'},
    {force:scale(nDir,qbar*g.area*cnCf),...uniformAbout(g.y0,g.y1,yCf),kind:'crossflow'},
    {force:[0,axial*.2,0],y0:g.y0,y1:g.y1,kind:'friction'}
  ];
  const points=[{force:[0,axial*.8,0],position:[0,noseLeading?g.y1:g.y0,0],kind:'leading-face'}];
  if(legs)points.push({force:scale(nDir,qbar*legs.area*crossflowMach(mach*sa,legs.cdc)*sa*sa),position:[0,legs.y,0],kind:'legs'});
  /* Grid fins: normal force on each lattice from the flow component across its cells (includes the passive
     stabilising contribution at zero deflection), plus lattice drag. */
  if(fins&&finSpecs){const eff=finEffectiveness(mach);fins.forEach((f,i)=>{const spec=finSpecs[i];if(!spec)return;const {deflection,deploy}=finInput(f,i);if(deploy<=0)return;
    const h=normalize(spec.hingeAxis),n0=normalize(cross(h,[0,1,0])),s=Math.sin(deflection),c=Math.cos(deflection),nCell=sub(scale(n0,c),scale([0,1,0],s));
    const incidence=dot(vHat,nCell),k=qbar*spec.area*deploy*eff;
    const force=add(scale(nCell,-k*FIN_CN*incidence),scale(vHat,-k*FIN_CD*Math.abs(dot(vHat,[0,1,0]))));
    points.push({force,position:[...spec.position],kind:'fin',id:spec.id});});}
  let force=[0,0,0],moment=[0,0,0];
  for(const s of segments){const yc=(s.y0+s.y1)/2;force=add(force,s.force);moment=add(moment,cross([0,yc,0],s.force));}
  for(const p of points){force=add(force,p.force);moment=add(moment,cross(p.position,p.force));}
  /* Overall centre of pressure on the axis from the lateral force and moment. */
  const fl2=force[0]*force[0]+force[2]*force[2],yCp=fl2>1e-12?(moment[0]*force[2]-moment[2]*force[0])/fl2:(noseLeading?yPot:yCf);
  return {force,moment,centerOfPressure:[0,yCp,0],qbar,mach,alpha,theta,leading:noseLeading?'nose':'tail',heating:qbar*speed,density:air.density,speed,
    components:{config:g,segments,points}};
}

/* Moment about the centre of mass for loads returned above. */
export const momentAbout=(loads,centerOfMass)=>sub(loads.moment,cross(centerOfMass,loads.force));

/* Aero-only shear and bending at a body station y, carried by the section forward of the station (y > station).
   axial is the body-y aero force on that section (negative = pushes it aft, i.e. compression at the cut);
   shearVector is its lateral aero force; bendingVector the moment of the forward section's aero forces about
   the station. Inertial relief and thrust are the structural model's job. */
export function jointAeroLoad(loads,station){
  let shear=[0,0,0],bending=[0,0,0],axial=0;
  const addForce=(f,y)=>{axial+=f[1];shear=add(shear,[f[0],0,f[2]]);bending=add(bending,cross([0,y-station,0],f));};
  for(const s of loads.components.segments){const a=Math.max(s.y0,station),b=s.y1;if(b<=a||s.y1<=s.y0)continue;const frac=(b-a)/(s.y1-s.y0);addForce(scale(s.force,frac),(a+b)/2);}
  for(const p of loads.components.points)if(p.position[1]>station)addForce(p.force,p.position[1]);
  return {station,axial,shear:length(shear),bending:length(bending),shearVector:shear,bendingVector:bending};
}

/* Fin actuators. State {id, deflection, command, stuck}. Each step: clamp the command to +/-range, follow it
   with a first-order lag (spec.lag, s), limit the rate to spec.rate (rad/s); a stuck fin holds its angle. */
export const createFinStates=(specs=GRID_FINS)=>specs.map(s=>({id:s.id,deflection:0,command:0,stuck:false,deploy:1}));
export function stepFins(finStates,specs,commands,dt){
  return finStates.map((f,i)=>{const spec=specs[i],range=spec.range??.35,rate=spec.rate??1,lag=spec.lag??.05;
    const raw=Array.isArray(commands)?commands[i]:commands?.[f.id];
    const command=clamp(Number.isFinite(raw)?raw:f.command,-range,range);
    if(f.stuck)return {...f,command};
    const target=lag>0?f.deflection+(command-f.deflection)*(1-Math.exp(-dt/lag)):command;
    const step=clamp(target-f.deflection,-rate*dt,rate*dt);
    return {...f,command,deflection:clamp(f.deflection+step,-range,range)};});
}
