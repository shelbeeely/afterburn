import test from 'node:test';import assert from 'node:assert/strict';
import {CloudField} from '../dist/cloud-field.js';import {PadSmoke} from '../dist/pad-smoke.js';
const weather={temperature:288,base:800,cover:.65,wind:12};
test('cloud advection publishes one complete field, never partially updated slices',()=>{
 const v=new CloudField();v.reset(weather,15);const before=v.bytes.slice(),version=v.texture.version,initial=v.humidity;
 v.update(.5);assert(v.job);assert.equal(v.job.z,4);
 for(let i=0;i<10;i++)v.update(0);assert.deepEqual(v.bytes,before);assert.equal(v.texture.version,version);assert.equal(v.humidity,initial);
 v.update(0);assert.equal(v.job,null);assert.equal(v.elapsed,.5);assert.notDeepEqual(v.targetBytes,before);assert.notEqual(v.humidity,initial);
 // The complete solve becomes the blend target; nothing on screen jumps at publication.
 assert.deepEqual(v.bytes,before);assert.equal(v.texture.version,version);
 for(let i=0;i<8;i++)v.update(1/16);assert.deepEqual(v.bytes,v.targetBytes);assert(v.texture.version>version);
 v.update(.5);v.reset(weather,30);const fresh=v.bytes.slice();for(let i=0;i<12;i++)v.update(0);assert.deepEqual(v.bytes,fresh);
});
// The displayed cloud field once swapped to each new solve in one frame (and rebuilt its
// light cache), so clouds popped every 0.5-1 s. It must now ease continuously.
test('cloud field eases between complete solves without per-frame jumps',()=>{
 const v=new CloudField();v.reset(weather,15);const t0=v.bytes.slice();
 v.update(.5);while(v.job)v.update(0);const target=v.targetBytes.slice(),full=t0.reduce((m,x,i)=>Math.max(m,Math.abs(target[i]-x)),0);assert(full>0);
 let previous=v.bytes.slice(),largest=0,uploads=0,version=v.texture.version;
 for(let i=0;i<30;i++){v.update(1/30);if(v.texture.version!==version){uploads++;version=v.texture.version;}for(let k=0;k<previous.length;k++)largest=Math.max(largest,Math.abs(v.bytes[k]-previous[k]));previous=v.bytes.slice();if(v.job)break;}
 assert(uploads>=3,'blend uploads in several steps');assert(largest<=Math.ceil(full/3),`largest frame jump ${largest} of ${full}`);
 // A solve that completes mid-blend starts from what is on screen, not from the old target.
 const v2=new CloudField();v2.reset(weather,15);v2.update(.5);while(v2.job)v2.update(0);v2.update(.2);const shown=v2.bytes.slice();v2.update(.5);while(v2.job)v2.update(0);
 assert.deepEqual(v2.fromBytes,v2.bytes);assert.notDeepEqual(shown,v2.targetBytes);
});
test('pad smoke commits full advection steps and reset discards unfinished injection',()=>{
 const v=new PadSmoke(),burn={phase:'flight',stage:0,height:0,engine:{throttle:1}};
 const version=v.texture.version;v.update(1/6,burn,weather);assert.equal(v.job.z,8);assert(v.bytes.every(x=>x===0));
 for(let i=0;i<3;i++)v.update(0,burn,weather);assert(v.bytes.every(x=>x===0));
 v.update(0,burn,weather);assert.equal(v.job,null);assert(v.maximum>0);assert.equal(v.texture.version,version+1);
 v.update(1/6,burn,weather);v.reset();for(let i=0;i<5;i++)v.update(0,burn,weather);assert(v.bytes.every(x=>x===0));assert.equal(v.job,null);
});
