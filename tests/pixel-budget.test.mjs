import test from 'node:test';import assert from 'node:assert/strict';import {PixelBudget,FramePacer} from '../dist/pixel-budget.js';
test('30 fps profile starts with 1440p cap and half-resolution clouds',()=>{const p=new PixelBudget(),size=p.size(412,915,2.625);assert(Math.max(size.width,size.height)<=1440);assert.equal(p.fps,30);assert.equal(p.volumeScale,.5);});
test('sustained render cost reduces resolution and restores detail only with lasting headroom',()=>{
 const p=new PixelBudget();for(let i=0;i<900;i++)p.observe(42,i*1000/30);
 assert.equal(p.longEdge,1080);assert.equal(p.volumeScale,.32);assert.equal(p.steps,40);
 for(let i=0;i<30;i++)p.observe(10,30000+i*1000/30);assert.equal(p.level,0);
 for(let i=30;i<3600;i++)p.observe(10,30000+i*1000/30);
 assert.equal(p.longEdge,1440);assert.equal(p.volumeScale,.65);assert.equal(p.steps,72);
});
test('isolated stalls and samples near the budget do not oscillate quality',()=>{
 const p=new PixelBudget();for(let i=0;i<300;i++)p.observe(25,i*1000/30);p.observe(1000,10000);
 for(let i=1;i<300;i++)p.observe(25,10000+i*1000/30);assert.equal(p.level,5);
 assert(!p.observe(NaN,30000));assert(!p.observe(-1,30001));
});
for(const hz of [45,60,90,120,144])test('deadline pacing averages 30 fps on a '+hz+' Hz display',()=>{
 const p=new FramePacer();let times=[];for(let i=0;i<hz*10;i++){const t=i*1000/hz;if(p.due(t))times.push(t);}
 assert(Math.abs(times.length-300)<=1);for(let i=1;i<times.length;i++)assert(times[i]-times[i-1]>=1000/hz-.01);
 if(hz%30===0)for(let i=1;i<times.length;i++)assert(Math.abs(times[i]-times[i-1]-1000/30)<.01);
});
test('a stalled or resumed frame does not trigger catch-up rendering',()=>{const p=new FramePacer();assert(p.due(0));assert(p.due(1000));assert(!p.due(1000.1));p.reset();assert(p.due(5000));assert(!p.due(5001));});

// With the planar reflection removed, the first reduction trims volume detail, never geometry resolution.
test('first quality reduction lowers volume detail before drawing-buffer resolution',()=>{const p=new PixelBudget();assert.equal(p.level,5);assert.equal(p.volumeScale,.5);assert.equal(p.steps,56);for(let i=0;i<100;i++)p.observe(40,i*1000/30);assert.equal(p.level,4);assert.equal(p.longEdge,1440);assert(p.volumeScale<.5);assert.equal(p.reflectionEvery,undefined);});
