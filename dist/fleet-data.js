import {ENGINE,VACUUM_ENGINE} from './engine.js';
const engine=(count,radius,ratio,pressure=9e6,gas=355,temp=3400)=>Object.freeze({...ENGINE,fuel:gas>=550?'hydrogen':'kerosene',count,exitRadius:radius,areaRatio:ratio,chamberPressure:pressure,gasConstant:gas,chamberTemperature:temp,clusterRadius:count>1?radius*1.7:0});
const stage=(dryMass,propellant,engine,offset=52)=>({dryMass,propellant,engine,offset});
const solid=Object.freeze({...engine(1,1.8,9,7.5e6,320,3300),fuel:'solid'});
export const FLEET=[
{id:'falcon9',name:'Falcon 9',height:70,payload:10000,stages:[stage(26000,330000,ENGINE,45.5),stage(9000,105000,VACUUM_ENGINE)],sides:[]},
{id:'falcon-heavy',name:'Falcon Heavy',height:70,payload:20000,stages:[stage(26000,330000,ENGINE),stage(9000,105000,VACUUM_ENGINE)],sides:[{dryMass:22000,propellant:270000,engine:ENGINE,x:-4.4},{dryMass:22000,propellant:270000,engine:ENGINE,x:4.4}]},
{id:'saturn-v',name:'Saturn V',height:110.6,payload:45000,stages:[stage(130000,2100000,engine(5,1.8,16,7e6),43),stage(40000,450000,engine(5,1.1,40,9e6,550,3200),27),stage(10000,100000,engine(1,1.1,40,9e6,550,3200),0)],sides:[]},
{id:'sls',name:'SLS Block 1',height:98,payload:27000,stages:[stage(85000,980000,engine(4,1.2,69,20e6,650,3500),65),stage(5000,30000,engine(1,1.15,80,4e6,650,3500),0)],sides:[{dryMass:90000,propellant:500000,engine:solid,x:-6.7,centerOfMass:[0,25,0]},{dryMass:90000,propellant:500000,engine:solid,x:6.7,centerOfMass:[0,25,0]}]},
{id:'shuttle-discovery',name:'Space Shuttle Discovery',height:56,payload:15000,orbiter:'Discovery',stages:[{...stage(26000,720000,engine(3,1.2,69,20e6,650,3500),0),separation:'tank',centerOfMass:[0,28,-4.5]},stage(80000,6000,engine(2,.35,35,1e6),0)],sides:[{dryMass:85000,propellant:500000,engine:solid,x:-7.75,centerOfMass:[0,24,-1.9]},{dryMass:85000,propellant:500000,engine:solid,x:7.75,centerOfMass:[0,24,-1.9]}]},
{id:'shuttle-atlantis',name:'Space Shuttle Atlantis',height:56,payload:15000,orbiter:'Atlantis',stages:[{...stage(26000,720000,engine(3,1.2,69,20e6,650,3500),0),separation:'tank',centerOfMass:[0,28,-4.5]},stage(80000,6000,engine(2,.35,35,1e6),0)],sides:[{dryMass:85000,propellant:500000,engine:solid,x:-7.75,centerOfMass:[0,24,-1.9]},{dryMass:85000,propellant:500000,engine:solid,x:7.75,centerOfMass:[0,24,-1.9]}]}
];
/* Launches fly Falcon 9 only. The other definitions and assets stay for tests and a later upgrade to the full-mission model; they are not selectable. */
export const ACTIVE_VEHICLES=Object.freeze(['falcon9']);
export function activeVehicle(id){return FLEET.find(v=>v.id===id&&ACTIVE_VEHICLES.includes(v.id))??FLEET.find(v=>v.id===ACTIVE_VEHICLES[0]);}
/* random and lastId are kept for the caller's signature; with one active vehicle a repeat is intended. */
export function pickVehicle(random=Math.random,lastId=null){const choices=FLEET.filter(v=>ACTIVE_VEHICLES.includes(v.id));return choices[Math.floor(random()*choices.length)]??choices[0];}
