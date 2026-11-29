import test from 'node:test';import assert from 'node:assert/strict';
import {steamPlan,steamStrength,SteamHistory,STEAM_DOMAIN} from '../dist/launch-steam.js';
const burning=(h=0,throttle=1)=>({phase:'flight',stage:0,engine:{throttle,massFlow:2600},height:h,heading:0});
// The live steam grid must match the renderer's fixed steam domain (smokeUV: -200..200, 0..150 m).
test('steam solver domain matches the steam renderer and keeps cubic cells',()=>{
 assert.deepEqual(STEAM_DOMAIN.origin,[-200,0,-200]);assert.deepEqual(STEAM_DOMAIN.size,[400,150,400]);
 const cells=STEAM_DOMAIN.size.map((s,i)=>s/STEAM_DOMAIN.dims[i]);assert(cells.every(c=>Math.abs(c-cells[0])<1e-9));
});
test('steam follows engine mass flow and fades as the vehicle climbs; none during loading or failure',()=>{
 assert(steamStrength(burning(0))>steamStrength(burning(150))*5);assert.equal(steamStrength({...burning(),phase:'loading'}),0);
 assert.equal(steamStrength({...burning(),failure:{age:1}}),0);assert.equal(steamStrength({...burning(),stage:1}),0);
 assert(steamStrength({...burning(),engine:{throttle:1,massFlow:7800}})>steamStrength(burning())*2.5);
});
// A fresh solver replays the launch: sources must come from the recorded strength at each moment,
// not from the current (high-altitude, near-zero) state.
test('replayed steam uses the strength history, not the current state',()=>{
 const h=new SteamHistory();for(let t=0;t<=12;t+=1/30)h.record(t,steamStrength(burning(Math.max(0,(t-1)**2*6))));
 const plan=steamPlan(burning(800),{wind:5,temperature:288},1,12,h);
 assert(plan.sourcesAt(1).length===4&&plan.sourcesAt(1)[0].smoke>2,'ignition steam replayed');assert.equal(plan.sourcesAt(12).length,0);
 h.record(0,1);assert.equal(h.samples.length,1,'a new launch restarts the history');
});
test('failed launch steam stops being fed and fades',()=>{const f={...burning(),failure:{age:4.4}};const plan=steamPlan(f,{temperature:288},1,5,null);assert.equal(plan.sourcesAt(5).length,0);assert(plan.opacity<.2);});
