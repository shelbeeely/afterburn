// Explicit replay controls; absent query parameters retain random launches.
import {activeVehicle} from './fleet-data.js';
/* ?vehicle= other than an active vehicle falls back to Falcon 9; fault/mission/recovery/analysis feed the full-mission sim. */
const pick=(value,allowed)=>allowed.includes(value)?value:null;
export function seededRandom(seed){let state=seed>>>0;return ()=>{state=(Math.imul(state,1664525)+1013904223)>>>0;return state/4294967296;};}
export function replayOptions(search=''){const p=new URLSearchParams(search),seed=p.get('seed');return {diagnostics:p.get('diagnostics')==='1',seed:seed!==null&&/^\d{1,10}$/.test(seed)&&Number(seed)<=4294967295?Number(seed):null,vehicle:p.get('vehicle')===null?null:activeVehicle(p.get('vehicle')).id,weather:/^\d+$/.test(p.get('weather')??'')?Number(p.get('weather')):null,scenario:/^[a-z0-9-]{1,40}$/.test(p.get('scenario')??'')?p.get('scenario'):null,fault:/^[a-z0-9-]{1,40}$/.test(p.get('fault')??'')?p.get('fault'):null,mission:pick(p.get('mission'),['leo','gto']),recovery:pick(p.get('recovery'),['rtls','asds','expend']),analysis:p.get('analysis')==='1'};}
/* Named, independent RNG sub-streams from one seed, so adding a consumer never shifts the others. */
export function rngStreams(seed){const base=seed>>>0;const hash=name=>{let h=2166136261^base;for(const c of name){h=Math.imul(h^c.charCodeAt(0),16777619);}h^=h>>>15;h=Math.imul(h,2246822507);h^=h>>>13;return h>>>0;};const cache=new Map();return name=>{if(!cache.has(name))cache.set(name,seededRandom(hash(name)));return cache.get(name);};}
