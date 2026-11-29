import {fetchGzipAsset} from './gzip-asset.js';

// Offline fluid simulation, interpolated at runtime. One transfer shared across launches.
let pending;
export function validateSteam(meta,data){
 if(!meta||meta.layout?.join()!=='2,3,2'||meta.frames!==12||![meta.width,meta.height,meta.depth].every(n=>Number.isInteger(n)&&n>0)||!(meta.seconds>0)||data.byteLength!==meta.width*meta.height*meta.depth*meta.frames)throw new Error('Invalid steam density bank');
 return {meta,data};
}
export function loadSteamBank(){return pending??= (async()=>{
 const root=new URL('./assets/',import.meta.url),r=await fetch(new URL('steam-density.json',root));if(!r.ok)throw new Error('Steam metadata unavailable');const meta=await r.json();
 const data=await fetchGzipAsset(new URL('steam-density.bin.gz',root),'Steam density unavailable');
 return validateSteam(meta,data);
 })().catch(()=>null);}
