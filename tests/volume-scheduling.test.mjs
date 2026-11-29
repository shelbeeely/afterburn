import test from 'node:test';import assert from 'node:assert/strict';
import {CloudField} from '../dist/cloud-field.js';import {PadSmoke} from '../dist/pad-smoke.js';
const weather={temperature:288,base:800,cover:.65,wind:12};
test('cloud advection publishes one complete field, never partially updated slices',()=>{
 const v=new CloudField();v.reset(weather,15);const before=v.bytes.slice(),version=v.texture.version,initial=v.humidity;
 v.update(.5);assert(v.job);assert.equal(v.job.z,4);
 for(let i=0;i<10;i++)v.update(0);assert.deepEqual(v.bytes,before);assert.equal(v.texture.version,version);assert.equal(v.humidity,initial);
 v.update(0);assert.equal(v.job,null);assert.equal(v.elapsed,.5);assert.equal(v.texture.version,version+1);assert.notDeepEqual(v.bytes,before);assert.notEqual(v.humidity,initial);
 v.update(.5);v.reset(weather,30);const fresh=v.bytes.slice();for(let i=0;i<12;i++)v.update(0);assert.deepEqual(v.bytes,fresh);
});
test('pad smoke commits full advection steps and reset discards unfinished injection',()=>{
 const v=new PadSmoke(),burn={phase:'flight',stage:0,height:0,engine:{throttle:1}};
 const version=v.texture.version;v.update(1/6,burn,weather);assert.equal(v.job.z,8);assert(v.bytes.every(x=>x===0));
 for(let i=0;i<3;i++)v.update(0,burn,weather);assert(v.bytes.every(x=>x===0));
 v.update(0,burn,weather);assert.equal(v.job,null);assert(v.maximum>0);assert.equal(v.texture.version,version+1);
 v.update(1/6,burn,weather);v.reset();for(let i=0;i<5;i++)v.update(0,burn,weather);assert(v.bytes.every(x=>x===0));assert.equal(v.job,null);
});
