import test from 'node:test';import fs from 'node:fs';import {PixelBudget} from '../dist/pixel-budget.js';import assert from 'node:assert/strict';import {FrameDiagnostics,GPUProfiler} from '../dist/diagnostics.js';import {seededRandom,replayOptions} from '../dist/scenarios.js';
test('diagnostics keeps cadence, CPU, GPU and queue measurements separate and bounded',()=>{const d=new FrameDiagnostics({device:'test'},3);for(let i=0;i<5;i++){const id=d.begin(i*1000/30);d.recordCPU('update',2);d.recordQueue(id,40);d.recordGPU(id,'main/frame',20);}const s=d.snapshot();assert.equal(s.windowFrames,3);assert.equal(s.totalFrames,5);assert(Math.abs(s.presentation.fps-30)<.01);assert.equal(s.cpu.update.p95,2);assert.equal(s.queueLatency.p95,40);assert.equal(s.gpu['combined/frame'].p95,20);d.pause();d.begin(20000);assert.equal(d.current.interval,null);});
test('late GPU results cannot contaminate a new scenario and invalid timings are discarded',()=>{const d=new FrameDiagnostics();const old=d.begin(0);d.frames=[];d.pause();const id=d.begin(1000);d.recordGPU(old,'main/frame',99);d.recordGPU(id,'main/frame',NaN);d.recordQueue(id,-2);assert.equal(Object.keys(d.current.gpu).length,0);assert.equal(d.snapshot().queueLatency.samples,0);d.resource('target',100);d.resource('target',200);assert.equal(d.snapshot().trackedNativeBytes,200);d.resource('target',0);assert.equal(d.snapshot().trackedNativeBytes,0);});
test('timestamp support is optional and never silently replaced by CPU timings',()=>{const d=new FrameDiagnostics(),p=new GPUProfiler({features:new Set()},d);d.begin(0);p.begin();assert.equal(p.finish({}),null);assert.deepEqual(p.pass('cloud',{label:'x'}),{label:'x'});assert.equal(d.snapshot().gpu['combined/frame'].samples,0);assert.match(d.warnings[0],/not GPU timing/);});
test('fixed-seed replay repeats the same random sequence and rejects malformed controls',()=>{const a=seededRandom(42),b=seededRandom(42);assert.deepEqual(Array.from({length:100},a),Array.from({length:100},b));assert.deepEqual(replayOptions('?diagnostics=1&seed=42&vehicle=falcon9&weather=1'),{diagnostics:true,seed:42,vehicle:'falcon9',weather:1,scenario:null,fault:null,mission:null,recovery:null,analysis:false});for(const seed of ['-1','NaN','4294967296','1.4'])assert.equal(replayOptions('?seed='+seed).seed,null);assert.equal(replayOptions('?weather=-1').weather,null);});
// The report was cleared when a launch ended (only idle frames could be saved), held 60 s,
// had no p90 and no quality-change history.
test('a completed launch report survives reset and carries p90 and quality changes',()=>{
 const d=new FrameDiagnostics();assert(d.limit>=7200);
 const budget=new PixelBudget();d.budget=budget;d.reset(0);
 for(let i=0;i<120;i++){d.begin(i*1000/30);budget.observe(40,i*1000/30+3000);}
 const report=d.completeLaunch();assert(report.presentation.p90>0);assert(report.quality.changes.length>=1);assert.equal(report.quality.changes[0].reason,'slow');assert.equal(report.completedLaunch,undefined);
 d.reset(1e6);d.begin(1e6);const next=d.snapshot();assert.equal(next.windowFrames,1);assert.equal(next.quality.changes.length,0);assert.equal(next.completedLaunch.windowFrames,120);
});
test('a fixed seed pins the weather instead of bumping repeats',()=>{
 const src=fs.readFileSync(new URL('../dist/app.js',import.meta.url),'utf8');
 assert.match(src,/if\(index===lastWeather&&replay\.seed===null\)/);assert.match(src,/completeLaunch\(\);randomWeather\(\)/);
});
