import test from 'node:test';import assert from 'node:assert/strict';import fs from 'node:fs';import {gunzipSync} from 'node:zlib';
import {decodeGantry,GANTRY_POSITION} from '../dist/pad-gantry.js';
const groups=decodeGantry(gunzipSync(fs.readFileSync(new URL('../dist/assets/pad-gantry.bin.gz',import.meta.url))));
const world=(p,i)=>[p[i]+GANTRY_POSITION[0],p[i+1]+GANTRY_POSITION[1],p[i+2]+GANTRY_POSITION[2]];
test('launch tower is real-scale NASA geometry with valid indexed triangles',()=>{
 assert.equal(groups.length,2);let top=0;
 for(const {position,index} of groups){assert(position.every(Number.isFinite));const n=position.length/3;assert(index.length%3===0&&index.every(i=>i<n));for(let i=1;i<position.length;i+=3)top=Math.max(top,position[i]);}
 assert(groups[0].index.length/3>50000,'detailed member geometry, not a primitive lattice');
 assert(top>95&&top<115,'tower and lightning mast about 107 m tall: '+top);
});
test('launch tower stands on the deck beside the flame channel and clear of the vehicle',()=>{
 for(const {position} of groups)for(let i=0;i<position.length;i+=3){const [x,y,z]=world(position,i);
  assert(y>=GANTRY_POSITION[1]-.01,'stands on the deck');
  /* The vehicle zone and the downstream flame trench stay open; only the parked rotating service
     structure reaches over the upstream end of the channel, well above the plume. */
  if(z<12)assert(x<-12.5,'tower geometry in the vehicle zone or exhaust path: '+[x,y,z]);else if(x>-12)assert(y>20,'low overhang upstream: '+[x,y,z]);}
});
