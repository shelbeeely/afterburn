// Ground-test and pad failure scenarios modeled on publicly reported events, mapped onto the
// simulator's existing fleet. Each scenario chooses a failure mechanism, where it starts and what
// is released; the outcome then comes from the reduced-order structural model (pressure, load and
// temperature state) and the live fluid solver. These are illustrative simulations informed by
// public accounts. They are not engineering reconstructions, and the vehicles are not the ones
// involved: a Starship event may play out on a Falcon 9 or a Saturn V.
//
// when: 'fueled'      propellant loading with propellant aboard (> 5% of capacity)
//       'proof-test'  chilled tanks holding an inert test medium (liquid nitrogen), no propellant
export const SCENARIOS=[
 {id:'amos-6',when:'fueled',mode:'pressurization',region:'upper-tank',
  title:'COPV liner buckling ignites solid oxygen during propellant loading',after:'Falcon 9 / Amos-6, 1 Sep 2016'},
 {id:'dragon-helium-line',when:'fueled',requiresPayload:true,mode:'pressurization',region:'payload',fuel:'hypergolic',propellant:2600,
  title:'Liquid oxidizer leaks into a high-pressure helium line during a thruster test',after:'Crew Dragon Demo-1 capsule, 20 Apr 2019'},
 {id:'mk1-bulkhead',when:'proof-test',mode:'bulkhead-blowoff',region:'nose',
  title:'Top bulkhead ruptures and blows off during a cryogenic pressure test',after:'Starship Mk1, 20 Nov 2019'},
 {id:'sn1-thrust-puck',when:'proof-test',mode:'thrust-puck',region:'base',
  title:'Lower thrust structure fails under nitrogen pressure; the vehicle hops and collapses',after:'Starship SN1, 28 Feb 2020'},
 {id:'sn3-underpressure',when:'proof-test',mode:'cryo-collapse',region:'lower-tank',
  title:'Under-pressurized lower tank buckles under the weight of the filled upper tank',after:'Starship SN3, 3 Apr 2020'},
 {id:'sn4-umbilical-leak',when:'fueled',mode:'propellant-leak',region:'base',
  title:'Umbilical quick-disconnect leak ignites after an engine test',after:'Starship SN4, 29 May 2020'},
 {id:'booster7-base-vapor',when:'fueled',mode:'base-vapor',region:'base',
  title:'Propellant vapour accumulated under the vehicle ignites during an engine spin-start',after:'Super Heavy Booster 7, 11 Jul 2022'},
 {id:'ship36-nose-copv',when:'fueled',mode:'pressurization',region:'nose',
  title:'Nitrogen COPV in the nose fails during propellant loading',after:'Starship Ship 36, 18 Jun 2025'}
];
export const scenarioById=id=>SCENARIOS.find(s=>s.id===id)??null;

export function loadState(s){
 const capacity=s.stages.reduce((n,p)=>n+p.propellant,0)+s.sides.reduce((n,p)=>n+p.propellant,0);
 const wet=(s.loaded??0)/Math.max(1,capacity);
 return s.phase!=='loading'||s.tankTemperature>180?null:wet>.05?'fueled':'proof-test';
}
export function eligibleScenarios(s){
 const state=loadState(s);if(!state)return [];
 return SCENARIOS.filter(c=>c.when===state&&(!c.requiresPayload||s.payload>0));
}
// Random pick among eligible scenarios; an explicit id (e.g. ?scenario=) must be eligible.
export function chooseScenario(s,rng=Math.random,id=null){
 const list=eligibleScenarios(s);
 if(id)return list.find(c=>c.id===id)??null;
 return list.length?list[Math.min(list.length-1,Math.floor(rng()*list.length))]:null;
}
export const scenarioLabel=c=>c?`${c.title} (modeled on ${c.after})`:'';
