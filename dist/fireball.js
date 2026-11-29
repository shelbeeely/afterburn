// Liquid-propellant fireball scaling and fuel-dependent appearance.
//
// Size and duration follow the empirical Project PYRO correlations for LO2/RP-1 and
// LO2/LH2 tank explosions (NASA/USAF, 1960s): maximum diameter D = 3.86 W^0.32 m and
// fireball duration t = 0.299 W^0.32 s, W the liquid propellant mass in kg (the published
// imperial forms are 9.82 W^0.32 ft and 0.232 W^0.32 s with W in lb). The ball grows to D
// in roughly the first third of its life, then lifts off buoyantly; its centre rises about
// 0.75 D, the usual fireball lift-off height used in hazard models. These are fits to test
// data applied to illustrative propellant loads, not a combustion simulation or a
// reconstruction of any specific accident.
//
// Solid propellant does not form a liquid-propellant fireball, so it is excluded from W, but
// its alumina smoke still tints the cloud.
export const PYRO={diameter:3.86,duration:.299,exponent:.32,growthFraction:1/3,liftDiameters:.75};

// Appearance per fuel: soot extinction weight, smoke albedo multiplier, flame radiance scale.
// Kerosene burns rich and sooty (orange flame inside black smoke); hydrogen gives a pale,
// short-lived flame and a mostly water-vapour cloud; solid boosters give white alumina smoke.
export const FUEL_LOOK={
 kerosene:{soot:1,albedo:1,flame:1},
 methane:{soot:.35,albedo:1.6,flame:1},
 hydrogen:{soot:.1,albedo:3.4,flame:.6},
 solid:{soot:.25,albedo:2.8,flame:.8},
 // NTO/MMH: little soot; unburned oxidizer leaves an orange-brown nitrogen dioxide cloud.
 hypergolic:{soot:.15,albedo:1.8,flame:.9,tint:[1,.55,.3]}
};

export function fireballSize(liquidMass){
 const w=Math.max(0,liquidMass),scale=w>0?Math.pow(w,PYRO.exponent):0;
 return {mass:w,diameter:PYRO.diameter*scale,duration:PYRO.duration*scale};
}

// Diameter and centre lift at a given age after ignition of the released propellant.
export function fireballState(size,age){
 if(!(size.diameter>0))return {diameter:0,lift:0,phase:0};
 const t=Math.max(0,age),grow=size.duration*PYRO.growthFraction;
 const diameter=size.diameter*Math.cbrt(Math.min(1,t/Math.max(.05,grow)));
 const u=Math.min(1,Math.max(0,(t-grow)/Math.max(.05,size.duration-grow))),smooth=u*u*(3-2*u);
 // After the flame has burned out the smoke cloud keeps drifting upward more slowly.
 const after=Math.max(0,t-size.duration)*size.diameter*.02;
 return {diameter,lift:PYRO.liftDiameters*size.diameter*smooth+after,phase:Math.min(1,t/Math.max(.05,size.duration))};
}

// Propellant on board at the failure, by fuel family, from the flight state.
// override: {fuel, mass} replaces the inventory with one system's propellant (e.g. a capsule's hypergolics).
export function propellantInventory(s,override=null){
 const fuel=e=>e?.fuel??'kerosene',byFuel={};
 const add=(f,m)=>{if(m>0)byFuel[f]=(byFuel[f]??0)+m;};
 if(override)add(override.fuel,override.mass);
 else if(s.phase==='loading'){const capacity=s.stages.reduce((n,p)=>n+p.propellant,0)||1;s.stages.forEach(p=>add(fuel(p.engine),(s.loaded??0)*p.propellant/capacity));}
 else{for(let i=s.stage;i<s.stages.length;i++)add(fuel(s.stages[i].engine),s.stagePropellant?.[i]??0);
  (s.sides??[]).forEach((p,i)=>{if(!s.dropped?.some(d=>d.id==='side'+i))add(fuel(p.engine),s.sidePropellant?.[i]??0);});}
 const liquid=Object.entries(byFuel).reduce((n,[f,m])=>n+(f==='solid'?0:m),0),total=Object.values(byFuel).reduce((n,m)=>n+m,0);
 const look={soot:0,albedo:0,flame:0},tint=[0,0,0];
 for(const [f,m] of Object.entries(byFuel)){const l=FUEL_LOOK[f]??FUEL_LOOK.kerosene,w=m/Math.max(1,total);for(const k in look)look[k]+=l[k]*w;(l.tint??[1,1,1]).forEach((v,i)=>tint[i]+=v*w);}
 if(!total){Object.assign(look,FUEL_LOOK.kerosene);tint.fill(1);}
 look.tint=tint;
 return {byFuel,liquid,total,look};
}
