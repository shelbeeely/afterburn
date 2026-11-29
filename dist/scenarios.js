// Explicit replay controls; absent query parameters retain random launches.
export function seededRandom(seed){let state=seed>>>0;return ()=>{state=(Math.imul(state,1664525)+1013904223)>>>0;return state/4294967296;};}
export function replayOptions(search=''){const p=new URLSearchParams(search),seed=p.get('seed');return {diagnostics:p.get('diagnostics')==='1',seed:seed!==null&&/^\d{1,10}$/.test(seed)&&Number(seed)<=4294967295?Number(seed):null,vehicle:p.get('vehicle')??null,weather:/^\d+$/.test(p.get('weather')??'')?Number(p.get('weather')):null};}
