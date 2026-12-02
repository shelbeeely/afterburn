/* Falcon 9 part tree and component specs for the 6-DOF sim.

   ILLUSTRATIVE: masses, dimensions, pressures, strengths, thrusts and rates are rounded public
   approximations of a Block 5 vehicle chosen for plausible behaviour. They are not measured vehicle
   data, validated structural limits or a reconstruction.

   Body frame: +y along the axis toward the nose; origin on the axis at the booster engine gimbal
   plane; +x and +z lateral (right-handed). Height ~70 m, diameter 3.66 m, booster/upper split at
   y = 45.5 m (dist/assets/falcon9/model.json stageOffset).

   Shapes (see the shared contract):
   Part {id, group, dryMass, position, inertia}; TankSpec {id, group, propellant, capacity, density, radius,
   bottomY, topY, nominalPressure, ventPressure, burstPressure}; EngineSpec {id, group, kind, position (gimbal
   point), profile, gimbalRange, gimbalRate, gimbalLag, throttleMin, throttleMax, startTime, tanks, mixtureRatio,
   ring}; JointSpec {id, kind, a, b, position, axis, strength, pusher?}; ThrusterSpec {id, group, position,
   direction (unit force direction on the vehicle), thrust, isp}; FinSpec {id, position, hingeAxis, area, range,
   rate}; LegSpec {id, hinge, footStowed, footDeployed, deployTime, stroke, strength}. */
import {ENGINE,VACUUM_ENGINE} from '../engine.js';

/* One engine each. engineState() caches nozzle geometry per profile object, so these are shared. */
export const M1D_PROFILE=Object.freeze({...ENGINE,count:1,clusterRadius:0});
export const MVAC_PROFILE=Object.freeze({...VACUUM_ENGINE,count:1,clusterRadius:0});

/* Simulation-only engine performance (ILLUSTRATIVE rounded public approximations, not measured data): thrust and
   mass flow in the 6-DOF sim come from these (propulsion.js enginePerformance), while the nozzle model above still
   drives exhaust visuals. Thrust is linear in ambient pressure between sea level and vacuum at fixed mass flow, so
   one Isp fixes the other: M1D 845 kN SL / 932 kN vac, 311 s vac -> ~282 s SL. MVac 981 kN, 348 s vac (its sea-level
   figure is notional: the engine never runs there). */
export const M1D_PERFORMANCE=Object.freeze({seaLevelThrust:845e3,vacuumThrust:932e3,vacuumIsp:311,seaLevelIsp:282});
export const MVAC_PERFORMANCE=Object.freeze({seaLevelThrust:120e3,vacuumThrust:981e3,vacuumIsp:348});

export const F9_GEOMETRY=Object.freeze({height:70,diameter:3.66,radius:1.83,stageOffset:45.5,fairingDiameter:5.2,tankRadius:1.8});
const MIXTURE_RATIO=2.36;            /* LOX:RP-1 by mass */
const LOX_DENSITY=1200,RP1_DENSITY=830; /* densified propellants, kg/m^3 */
const DEG=Math.PI/180;

const round=v=>v.map(x=>Math.abs(x)<1e-12?0:x);
const ring=(r,angle,y)=>round([r*Math.cos(angle),y,r*Math.sin(angle)]);
const radial=angle=>round([Math.cos(angle),0,Math.sin(angle)]);
const tangent=angle=>round([-Math.sin(angle),0,Math.cos(angle)]);

function tank(id,group,propellant,capacity,bottomY,topY,pressures){
  const density=propellant==='LOX'?LOX_DENSITY:RP1_DENSITY,radius=F9_GEOMETRY.tankRadius,height=capacity/(density*Math.PI*radius*radius);
  if(height>topY-bottomY+1e-9)throw new Error(`tank ${id} cannot hold its capacity`);
  return {id,group,propellant,capacity,density,radius,bottomY,topY,...pressures};
}

export function createFalcon9(options={}){
  const payloadMass=options.payloadMass??10000;
  const R=F9_GEOMETRY.radius,S=F9_GEOMETRY.stageOffset,FR=F9_GEOMETRY.fairingDiameter/2;

  /* Tanks: booster RP-1 below LOX; upper RP-1 below LOX. Booster ~400 t and upper ~110 t of propellant. */
  const boosterProp=400000,upperProp=110000,lox=p=>p*MIXTURE_RATIO/(1+MIXTURE_RATIO),rp1=p=>p/(1+MIXTURE_RATIO);
  const boosterP={nominalPressure:3.5e5,ventPressure:4.2e5,burstPressure:6.0e5};
  const upperP={nominalPressure:3.3e5,ventPressure:4.0e5,burstPressure:5.6e5};
  const tanks=[
    tank('booster-rp1','booster','RP-1',rp1(boosterProp),2.6,17.2,boosterP),
    tank('booster-lox','booster','LOX',lox(boosterProp),17.6,41.0,boosterP),
    tank('upper-rp1','upper','RP-1',rp1(upperProp),46.6,50.6,upperP),
    tank('upper-lox','upper','LOX',lox(upperProp),50.8,57.3,upperP),
  ];

  /* Engines: 8 outer Merlins on a 1.2 m ring plus the centre one, gimbal points on the y = 0 plane. */
  const merlin=(id,angle,r,ringName)=>({id,group:'booster',kind:'M1D',position:r?ring(r,angle,0):[0,0,0],profile:M1D_PROFILE,performance:M1D_PERFORMANCE,
    gimbalRange:5*DEG,gimbalRate:20*DEG,gimbalLag:.05,throttleMin:.4,throttleMax:1,startTime:2.6,
    tanks:{fuel:'booster-rp1',oxidizer:'booster-lox'},mixtureRatio:MIXTURE_RATIO,ring:ringName});
  const engines=[merlin('m1d-center',0,0,'center')];
  for(let k=0;k<8;k++)engines.push(merlin(`m1d-${k+1}`,k*45*DEG,1.2,'outer'));
  engines.push({id:'mvac',group:'upper',kind:'MVac',position:[0,S+.5,0],profile:MVAC_PROFILE,performance:MVAC_PERFORMANCE,
    gimbalRange:5*DEG,gimbalRate:15*DEG,gimbalLag:.06,throttleMin:.39,throttleMax:1,startTime:2.6,
    tanks:{fuel:'upper-rp1',oxidizer:'upper-lox'},mixtureRatio:MIXTURE_RATIO,ring:'center'});

  /* Legs: hinge at the base, stowed along the body, deployed down and out (~19.5 m foot span). */
  const LEG_LENGTH=9,HINGE_R=1.85,HINGE_Y=1.0,FOOT_Y=-3.3;
  const deployedR=HINGE_R+Math.sqrt(LEG_LENGTH**2-(FOOT_Y-HINGE_Y)**2);
  const legAngles=[45,135,225,315].map(a=>a*DEG);
  const legs=legAngles.map((a,k)=>({id:`leg-${k+1}`,hinge:ring(HINGE_R,a,HINGE_Y),footStowed:ring(HINGE_R+.15,a,HINGE_Y+Math.sqrt(LEG_LENGTH**2-.15**2)),
    footDeployed:ring(deployedR,a,FOOT_Y),deployTime:6,stroke:.6,strength:{axial:1.2e6,shear:4e5,bending:3e5}}));

  /* Grid fins near the top of the booster on the +-x and +-z axes, hinged about their radial axis. */
  const finAngles=[0,90,180,270].map(a=>a*DEG),FIN_Y=40.2;
  const fins=finAngles.map((a,k)=>({id:`gridfin-${k+1}`,position:ring(R+.6,a,FIN_Y),hingeAxis:radial(a),area:1.6,range:20*DEG,rate:40*DEG}));

  const parts=[
    /* Booster (group 'booster'). */
    {id:'octaweb',group:'booster',dryMass:3000,position:[0,1.2,0],inertia:{kind:'cylinder',radius:R,length:2.4}},
    ...engines.filter(e=>e.kind==='M1D').map(e=>({id:`${e.id}-engine`,group:'booster',dryMass:470,position:[e.position[0],-1.0,e.position[2]],inertia:{kind:'cylinder',radius:.45,length:2.8}})),
    {id:'booster-rp1-tank',group:'booster',dryMass:3600,position:[0,(2.6+17.2)/2,0],inertia:{kind:'shell',radius:R,length:17.2-2.6}},
    {id:'booster-lox-tank',group:'booster',dryMass:6500,position:[0,(17.6+41.0)/2,0],inertia:{kind:'shell',radius:R,length:41.0-17.6}},
    {id:'booster-systems',group:'booster',dryMass:2300,position:[0,20,0],inertia:{kind:'shell',radius:R,length:38}},
    ...legs.map((l,k)=>({id:l.id,group:'booster',dryMass:550,position:ring(HINGE_R+.08,legAngles[k],HINGE_Y+LEG_LENGTH/2),inertia:{kind:'box',size:[.5,LEG_LENGTH,.5]}})),
    ...fins.map(f=>({id:f.id,group:'booster',dryMass:360,position:f.position,inertia:{kind:'box',size:[1.2,1.5,.3]}})),
    /* Interstage stays with the booster at separation; it shrouds the MVac nozzle. */
    {id:'interstage',group:'interstage',dryMass:2000,position:[0,(41.2+S)/2,0],inertia:{kind:'shell',radius:R,length:S-41.2}},
    /* Upper stage. */
    {id:'mvac-engine',group:'upper',dryMass:750,position:[0,S-1.5,0],inertia:{kind:'cylinder',radius:.9,length:4.5}},
    {id:'upper-rp1-tank',group:'upper',dryMass:900,position:[0,(46.6+50.6)/2,0],inertia:{kind:'shell',radius:R,length:50.6-46.6}},
    {id:'upper-lox-tank',group:'upper',dryMass:1400,position:[0,(50.8+57.3)/2,0],inertia:{kind:'shell',radius:R,length:57.3-50.8}},
    {id:'upper-systems',group:'upper',dryMass:900,position:[0,52,0],inertia:{kind:'shell',radius:R,length:11}},
    /* Payload stack and fairing (halves split by the x-y plane: a on +z, b on -z). */
    {id:'payload-adapter',group:'payload',dryMass:200,position:[0,57.7,0],inertia:{kind:'cylinder',radius:1.3,length:.8}},
    {id:'payload',group:'payload',dryMass:payloadMass,position:[0,61.0,0],inertia:{kind:'cylinder',radius:1.8,length:5.5}},
    {id:'fairing-a',group:'fairing-a',dryMass:950,position:[0,63.0,2*FR/Math.PI],inertia:{kind:'shell',radius:FR,length:12.7,half:'+z'}},
    {id:'fairing-b',group:'fairing-b',dryMass:950,position:[0,63.0,-2*FR/Math.PI],inertia:{kind:'shell',radius:FR,length:12.7,half:'-z'}},
  ];

  const UP=[0,1,0];
  const holdAngles=[45,135,225,315].map(a=>a*DEG);
  const joints=[
    ...holdAngles.map((a,k)=>({id:`holddown-${k+1}`,kind:'holddown',a:'booster',b:'pad',position:ring(R+.1,a,.3),axis:UP,strength:{axial:2.5e6,shear:1.0e6,bending:5e5}})),
    /* Pneumatic pusher: ~1 m/s separation for a ~24 t reduced mass. */
    {id:'interstage',kind:'interstage',a:'interstage',b:'upper',position:[0,S,0],axis:UP,strength:{axial:1.5e7,shear:2e6,bending:1.2e7},pusher:{impulse:2.4e4,axis:UP}},
    {id:'fairing-a',kind:'fairing',a:'fairing-a',b:'upper',position:[0,57.3,FR],axis:[0,0,1],strength:{axial:4e5,shear:2e5,bending:4e5},pusher:{impulse:1.4e3,axis:[0,0,1]}},
    {id:'fairing-b',kind:'fairing',a:'fairing-b',b:'upper',position:[0,57.3,-FR],axis:[0,0,-1],strength:{axial:4e5,shear:2e5,bending:4e5},pusher:{impulse:1.4e3,axis:[0,0,-1]}},
    {id:'payload-adapter',kind:'payload-adapter',a:'payload',b:'upper',position:[0,58.1,0],axis:UP,strength:{axial:1.0e6,shear:4e5,bending:6e5},pusher:{impulse:.4*payloadMass,axis:UP}},
    ...legs.map(l=>({id:`${l.id}-hinge`,kind:'leg',a:l.id,b:'booster',position:l.hinge,axis:tangent(Math.atan2(l.hinge[2],l.hinge[0])),strength:l.strength})),
    ...fins.map(f=>({id:`${f.id}-hinge`,kind:'gridfin',a:f.id,b:'booster',position:ring(R,Math.atan2(f.position[2],f.position[0]),FIN_Y),axis:f.hingeAxis,strength:{axial:2e5,shear:1.5e5,bending:1.2e5}})),
  ];

  /* Cold-gas nitrogen RCS. Booster: two pods near the top (+-z), each with +-x, radial-out and +y nozzles.
     Upper: four quads near the top of the stage, each with two tangential nozzles and one +y (settling). */
  const thrusters=[];
  for(const [name,a] of [['pz',90*DEG],['nz',270*DEG]]){
    const p=ring(R+.05,a,39.5);
    for(const [dn,dir] of [['px',[1,0,0]],['nx',[-1,0,0]],['out',radial(a)],['up',UP]])thrusters.push({id:`booster-rcs-${name}-${dn}`,group:'booster',position:p,direction:dir,thrust:450,isp:65});
  }
  for(let k=0;k<4;k++){
    const a=k*90*DEG,p=ring(R+.05,a,56.6),t=tangent(a);
    thrusters.push({id:`upper-rcs-${k+1}-cw`,group:'upper',position:p,direction:t,thrust:110,isp:68});
    thrusters.push({id:`upper-rcs-${k+1}-ccw`,group:'upper',position:p,direction:t.map(x=>x===0?0:-x),thrust:110,isp:68});
    thrusters.push({id:`upper-rcs-${k+1}-up`,group:'upper',position:p,direction:UP,thrust:110,isp:68});
  }

  return {id:'falcon9',illustrative:true,geometry:F9_GEOMETRY,parts,tanks,engines,joints,thrusters,fins,legs,gasBudget:{booster:300,upper:150}};
}
