// Turns a failure's modeled state into sources for the live fluid solver (fluid-sim.js).
// Sources are placed from the failure geometry, propellant inventory and timing; the solver then
// produces the flow. Release rates are illustrative scalings, not measured spill or vent rates.
import {rupturePresentation} from './failure-presentation.js';
import {fireballSize} from './fireball.js';

const BURST=.35; // s over which a ruptured vessel's contents are released
const clamp=(v,a,b)=>Math.min(b,Math.max(a,v));

// Scale for clouds that are not propellant fireballs (inert cryogen, leaks before ignition).
// A cryogenic proof test is filled with an inert test medium (liquid nitrogen) rather than propellant;
// the illustrative fill is 30% of propellant capacity.
function cloudScale(f,flight){if(f.fireball?.diameter>0)return f.fireball.diameter;const capacity=(flight.stages??[]).reduce((n,p)=>n+p.propellant,0);return Math.max(60,fireballSize(f.combustive===false?capacity*.3:(f.inventory?.total??0)).diameter*.7);}

export function fluidPlan(flight){
 const f=flight.failure;if(!f)return null;
 const D=cloudScale(f,flight),origin=f.origin??[0,0,0],ground=(f.initialHeight??0)<150;
 const rupture=f.ruptureTime??f.delay??0,age=f.age??0,duration=Math.max(4,f.fireball?.duration||8);
 const presentation=rupturePresentation(flight),release=presentation?.releaseHeight??origin[1];
 const extent=clamp(Math.max(2.4*D,(ground?release:0)+1.6*D),120,800);
 const domain=ground?[origin[0]-extent/2,0,origin[2]-extent/2]:[origin[0]-extent/2,origin[1]-extent/2,origin[2]-extent/2];
 const look=f.inventory?.look??{soot:1,albedo:1,flame:1};
 const growth=duration/3,outward=clamp(.5*D/growth,8,60),core=Math.max(6,D*.12);
 const params={sootPerFuel:.9*look.soot,burnRate:clamp(6/duration,.4,3),buoyancy:9,cooling:clamp(4/duration,.25,1),flameGain:1};
 const wind=[(flight.wind??0)*Math.cos(flight.heading??0),0,(flight.wind??0)*Math.sin(flight.heading??0)];
 const at=(x,y,z)=>[x,y,z];
 // Hypergolic propellants ignite on contact, so their burst carries no separate ignition heat.
 const hypergolic=!!f.inventory?.byFuel?.hypergolic;
 const burst=(t,y,scale=1)=>t>=rupture&&t<rupture+BURST?[{position:at(origin[0],y,origin[2]),radius:core*scale,fuel:3/BURST,oxidizer:(hypergolic?5:3)/BURST,heat:(hypergolic?.2:4)/BURST,smoke:(hypergolic?1.6:.2)/BURST,outward}]:[]; /* hypergolic: excess NTO (O/F ~1.65) flashes to orange-brown NO2 */
 const groundFire=(t,start)=>t>=start&&t<start+duration?[{position:at(origin[0],6,origin[2]),radius:Math.max(8,D*(.1+.1*Math.min(1,(t-start)/2))),fuel:2.4,oxidizer:2,heat:1.8,smoke:.25,velocity:[0,4,0]}]:[];
 // Cold oxygen boil-off vents from the side of a loaded vehicle before the failure (as in the
 // reference footage); the dense vapour sinks and drifts downwind.
 const height=f.structure?.height??60,vehicleTop=Math.max(release,(f.structure?(f.originOffset??0)+12:60));
 const vent=t=>f.operation==='propellant-loading'&&t<rupture+.2?[{position:at(origin[0]-3,Math.max(8,vehicleTop*.42),origin[2]),radius:4,smoke:.9,heat:-.7,velocity:[-6,0,0]}]:[];
 if(f.inventory?.byFuel?.hypergolic)params.hypergolic=1;
 let sourcesAt;
 if(f.mode==='bulkhead-blowoff'){
  // Inert: the opened top vents a fast upward jet of flashing nitrogen, then a slumping cold cloud.
  sourcesAt=t=>t<rupture?[]:[...(t<rupture+BURST*2?[{position:at(origin[0],release,origin[2]),radius:Math.max(8,D*.12),smoke:3/BURST,heat:-1.4/BURST,velocity:[0,45,0],outward:12}]:[]),
   ...(t<rupture+8?[{position:at(origin[0],Math.max(6,release*.5),origin[2]),radius:Math.max(10,D*.14),smoke:1,heat:-.6,outward:5}]:[])];
  params.buoyancy=7;params.smokeLoss=.12;params.warming=.25;
 }else if(f.mode==='thrust-puck'){
  // Inert: the failed aft structure blasts vapour down and out along the ground.
  sourcesAt=t=>t<rupture?[]:[...(t<rupture+BURST*3?[{position:at(origin[0],3,origin[2]),radius:Math.max(12,D*.2),smoke:3.5/BURST,heat:-1.5/BURST,velocity:[0,-20,0],outward:Math.max(22,outward)}]:[]),
   ...(t<rupture+10?[{position:at(origin[0],4,origin[2]),radius:Math.max(10,D*.16),smoke:1.1,heat:-.6,outward:6}]:[])];
  params.buoyancy=7;params.smokeLoss=.12;params.warming=.25;
 }else if(f.mode==='base-vapor'){
  // Vapour pools unlit under the vehicle, then deflagrates; the tanks stay intact (no burst).
 // Leaked vapour has spread and mixed with air, carried as available oxidizer (premixed cloud).
  params.flameSpeed=45;
  sourcesAt=t=>[...(t<rupture?[{position:at(origin[0],3,origin[2]),radius:Math.max(12,D*.2),fuel:2,oxidizer:2,heat:-.15,outward:5}]:[]),
   ...(t>=rupture&&t<rupture+.25?[{position:at(origin[0],2,origin[2]),radius:Math.max(6,D*.06),heat:5}]:[])];
 }else if(f.combustive===false){
  // Inert proof-test failure: cold, dense vapour that slumps and spreads; it can never burn.
  // Released cryogen flashes to vapour: a large, fast-spreading cold cloud, then boil-off from the wreck.
  sourcesAt=t=>t<rupture?[]:[...(t<rupture+BURST*2?[{position:at(origin[0],Math.max(8,release*.6),origin[2]),radius:Math.max(10,D*.2),smoke:3/BURST,heat:-1.6/BURST,outward:Math.max(18,outward)}]:[]),
   ...(t<rupture+10?[{position:at(origin[0],4,origin[2]),radius:Math.max(10,D*.16),smoke:1.2,heat:-.6,outward:6}]:[])];
  params.buoyancy=7;params.smokeLoss=.12;params.warming=.25;
 }else if(f.mode==='pressurization'){
  sourcesAt=t=>{if(t<rupture)return vent(t);const p=rupturePresentation({failure:{...f,age:t,ruptureTime:rupture}});const out=[...burst(t,release)];
   if(t>=rupture&&!p.groundActive)out.push({position:at(origin[0],p.spillBottom,origin[2]),radius:Math.max(5,D*.07),fuel:2,oxidizer:1.5,heat:1,velocity:[0,-15,0]});
   return out.concat(groundFire(t,rupture+p.impactDelay));};
 }else if(f.mode==='propellant-leak'){
  params.flameSpeed=40; // turbulent deflagration through leaked vapour around pad structure (illustrative)
  // Leaked propellant accumulates unlit near the base, then an ignition kernel lights it.
  sourcesAt=t=>[...vent(t),...(t<rupture?[{position:at(origin[0],8,origin[2]),radius:Math.max(8,D*.14),fuel:1.2,oxidizer:1.2,outward:4}]:[]),
   ...(t>=rupture&&t<rupture+.3?[{position:at(origin[0],6,origin[2]),radius:core,heat:5}]:[]),
   // The leak fire then ruptures the weakened tanks, releasing the inventory as a fireball.
   ...burst(t-.25,Math.max(12,release*.4)),...groundFire(t,rupture)];
 }else if(f.kind==='pad'){
  sourcesAt=t=>[...(t<rupture?[{position:at(origin[0],5,origin[2]),radius:8,fuel:.8,heat:.8}]:[]),...burst(t,24),...groundFire(t,rupture+.6)];
 }else{
  sourcesAt=t=>burst(t,origin[1]);
 }
 return {key:[f.seed,f.mode,f.kind,Math.round(extent)].join(':'),origin:domain,extent,floor:ground,params,wind,time:age,sourcesAt,look,active:age<(f.endAge??18)};
}
