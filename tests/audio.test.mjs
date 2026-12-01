import test from 'node:test';import assert from 'node:assert/strict';
import {createLaunchAudio,legacyGain,soundSpeed,AUDIO} from '../dist/audio.js';
import {createFlight,advanceFlight} from '../dist/flight.js';
import {engineState as nozzleState,ENGINE} from '../dist/engine.js';
import {seededRandom} from '../dist/scenarios.js';

/* Fake AudioContext: records every node created, every connection and every scheduled value. */
function fakeContext(){
  const ctx={currentTime:5,sampleRate:8000,destination:{kind:'destination',inputs:[]},nodes:[]};
  const param=value=>({value,calls:[],
    setValueAtTime(v,t){this.calls.push(['set',v,t]);this.value=v;},
    setTargetAtTime(v,t,c){this.calls.push(['target',v,t,c]);this.target=v;},
    linearRampToValueAtTime(v,t){this.calls.push(['linear',v,t]);},
    exponentialRampToValueAtTime(v,t){this.calls.push(['exp',v,t]);},
    cancelScheduledValues(t){this.calls.push(['cancel',t]);}});
  const node=(kind,extra={})=>{const n={kind,outputs:[],inputs:[],connect(to){this.outputs.push(to);to.inputs.push(this);return to;},start(){this.started=true;},stop(){},...extra};ctx.nodes.push(n);return n;};
  ctx.createBuffer=(channels,length)=>{const data=new Float32Array(length);return {getChannelData:()=>data};};
  ctx.createBufferSource=()=>node('source',{buffer:null,loop:false});
  ctx.createConstantSource=()=>node('constant',{offset:param(1)});
  ctx.createBiquadFilter=()=>node('filter',{type:'lowpass',frequency:param(350)});
  ctx.createGain=()=>node('gain',{gain:param(1)});
  ctx.createDelay=max=>node('delay',{maxDelayTime:max,delayTime:param(0)});
  ctx.suspend=()=>{ctx.state='suspended';};ctx.resume=()=>{ctx.state='running';};
  return ctx;
}
const last=p=>p.calls.length?p.calls[p.calls.length-1][1]:p.value;
function graph(ctx){
  const roarFilter=ctx.nodes.find(n=>n.kind==='filter'&&n.frequency.value===AUDIO.legacyFilter);
  const voices=roarFilter.outputs.filter(n=>n.kind==='gain').map(roar=>{const absorb=roar.outputs[0],level=absorb.outputs[0];const crackle=absorb.inputs.find(n=>n!==roar);return {roar,crackle,absorb,level};});
  const rumbleFilter=ctx.nodes.find(n=>n.kind==='filter'&&n.frequency.value===AUDIO.rumbleFilter);
  const boom=ctx.nodes.find(n=>n.kind==='constant').outputs[0];
  return {voices,rumble:rumbleFilter.outputs[0],boom};
}

test('nodes are built once; updates schedule values without creating nodes',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx);audio.start();audio.start();
  const count=ctx.nodes.length,flight=createFlight(seededRandom(3));
  for(let i=0;i<50;i++){advanceFlight(flight,1/30);audio.update(flight);}
  audio.update(view([body('stack',[0,100,0],9)]),{position:[0,0,500]});
  assert.equal(ctx.nodes.length,count);
  assert(ctx.nodes.filter(n=>n.kind==='source'||n.kind==='constant').every(n=>n.started));
});

test('legacy flight input reproduces the original app.js gain curve',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx),{voices}=graph(ctx),flight=createFlight(seededRandom(11));
  /* Original per-frame expression from app.js, verbatim. */
  const original=f=>{const h=f.height;const gain=f.phase==='loading'?.008:f.engine.throttle*Math.max(.025,.22-h*.000003);return f.ended?0:gain;};
  const phases=new Set();
  for(let i=0;i<30*200&&!flight.ended;i++){
    advanceFlight(flight,1/30);ctx.currentTime+=1/30;audio.update(flight);phases.add(flight.phase);
    const call=voices[0].roar.gain.calls.at(-1);
    assert.deepEqual(call,['target',original(flight),ctx.currentTime,.7]);
    assert.equal(legacyGain(flight),original(flight));
  }
  assert(phases.has('loading')&&phases.has('flight'),[...phases].join());
  /* The legacy path adds no delay, no absorption, no crackle and no rumble. */
  assert.equal(voices[0].roar.gain.calls.at(-1)[2],ctx.currentTime);assert.equal(voices[0].absorb.frequency.value,ctx.sampleRate/2);
  assert.equal(voices[0].crackle.gain.value,0);
  for(const v of voices.slice(1))assert.equal(last(v.roar.gain),0);
  /* Failure fades with the original .2 s time constant. */
  audio.fade(.2);assert.deepEqual(voices[0].roar.gain.calls.at(-1),['target',0,ctx.currentTime,.2]);
});

const engine=(i,mode='mainstage',ambient=101325)=>({id:'e'+i,kind:'M1D',throttle:1,gimbal:[0,0],position:[0,0,0],...nozzleState(ambient,10,Infinity,true,{...ENGINE,count:1}),mode});
function body(id,position,running=9,{role='stack',altitude=position[1],velocity=[0,50,0],mach=.2,total=9}={}){
  return {id,role,position,quaternion:[0,0,0,1],velocity,altitude,speed:Math.hypot(...velocity),qbar:0,mach,engines:Array.from({length:total},(_,i)=>engine(i,i<running?'mainstage':'failed')),legs:[],fins:[],frost:[],vents:[]};
}
const view=(bodies,time=10)=>({time,tMinus:-time,phase:'ascent',bodies,events:[],focus:bodies[0]?.id});

test('FlightView: losing one of nine engines lowers the emitted gain by 1/9',()=>{
  const run=n=>{const ctx=fakeContext(),audio=createLaunchAudio(ctx),{voices}=graph(ctx);audio.update(view([body('stack',[0,50,0],n)]),{position:[0,1.7,400]});return {roar:last(voices[0].roar.gain),crackle:last(voices[0].crackle.gain)};};
  const nine=run(9),eight=run(8);
  assert(nine.roar>0&&eight.roar<nine.roar);
  assert(Math.abs(eight.roar/nine.roar-8/9)<1e-9);
  assert(nine.crackle>0&&eight.crackle<nine.crackle,'crackle layer follows exhaust');
  assert.equal(run(0).roar,0);
});

test('FlightView: a listener 10 km away hears the vehicle after distance/c, attenuated and absorbed',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx),{voices}=graph(ctx);
  audio.update(view([body('stack',[0,10,0])]),{position:[10000,10,0],temperatureK:288});
  const v=voices[0],expected=10000/soundSpeed(288);
  /* The emitted-level envelope is scheduled distance/c in the future. */
  const onset=c=>c.calls.filter(x=>x[0]==='target').at(-1)[2]-5;
  assert(Math.abs(onset(v.roar.gain)-expected)<1e-6,`${onset(v.roar.gain)} vs ${expected}`);
  assert.equal(ctx.nodes.filter(n=>n.kind==='delay').length,0,'no DelayNode buffers');
  assert(Math.abs(expected-29.33)<.1);
  const near=fakeContext(),nearAudio=createLaunchAudio(near),nv=graph(near).voices[0];
  nearAudio.update(view([body('stack',[0,10,0])]),{position:[300,10,0],temperatureK:288});
  assert(last(v.level.gain)<last(nv.level.gain)/20,'inverse distance');
  assert(last(v.absorb.frequency)<last(nv.absorb.frequency)/5,'air absorption');
  /* Colder air: sound travels slower, so the delay grows. */
  const cold=fakeContext(),coldAudio=createLaunchAudio(cold);coldAudio.update(view([body('stack',[0,10,0])]),{position:[10000,10,0],temperatureK:250});
  assert(onset(graph(cold).voices[0].roar.gain)>expected);
});

test('vacuum mutes the external path; an onboard listener keeps a structure-borne rumble',()=>{
  const high=[body('upper',[0,200000,0],1,{total:1,altitude:200000})];
  /* External tracking camera next to the stage at 200 km: no air, no sound. */
  let ctx=fakeContext(),audio=createLaunchAudio(ctx),g=graph(ctx);
  audio.update(view(high),{position:[0,200000,50],altitude:200000});
  assert.equal(last(g.voices[0].level.gain),0);assert.equal(last(g.rumble.gain),0);
  /* Same stage at the pad: the external path is open. */
  ctx=fakeContext();audio=createLaunchAudio(ctx);g=graph(ctx);
  audio.update(view([body('upper',[0,0,0],1,{total:1,altitude:0})]),{position:[0,0,50],altitude:0});
  assert(last(g.voices[0].level.gain)>.5);
  /* Onboard at 200 km: airborne path silent, rumble present, cabin muffled. */
  ctx=fakeContext();audio=createLaunchAudio(ctx);g=graph(ctx);
  audio.update(view(high),{onboard:'upper'});
  assert.equal(last(g.voices[0].level.gain),0);
  assert(last(g.rumble.gain)>0,'rumble survives vacuum');
  const cabin=g.rumble.outputs[0];assert.equal(last(cabin.frequency),AUDIO.muffle);
  /* Onboard with engines off: no rumble. */
  ctx=fakeContext();audio=createLaunchAudio(ctx);g=graph(ctx);
  audio.update(view([body('upper',[0,200000,0],0,{total:1,altitude:200000})]),{onboard:true});
  assert.equal(last(g.rumble.gain),0);
});

/* A booster descending supersonically toward a listener near the landing zone. */
function descent(audio,listener,{mach=true}={}){
  const out=[];
  for(let i=0;i<=400;i++){
    const t=400+i*.1,y=Math.max(0,30000-i*.1*900),x=8000-i*.1*150;
    const m=mach?(y>6000?2.6:.7):.7;
    audio.update(view([body('booster',[x,y,0],0,{role:'booster',velocity:[-150,-900,0],mach:m,altitude:y})],t),listener);
    out.push(t);
    if(y<=0)break;
  }
  return out;
}

test('a returning booster schedules a sonic-boom triplet when its shock reaches the listener',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx),{boom}=graph(ctx);
  descent(audio,{position:[0,0,0],altitude:0,temperatureK:288});
  assert.equal(audio.events.length,1);
  const peaks=boom.gain.calls.filter(c=>c[0]==='linear'&&c[1]>0);
  assert.equal(peaks.length,3,'three N-wave impulses');
  const times=peaks.map(c=>c[2]);assert(times[0]<times[1]&&times[1]<times[2]);
  assert(boom.gain.calls.some(c=>c[0]==='linear'&&c[1]<0),'N-wave has a negative phase');
  /* The boom arrives after the booster has passed Mach 1 descending, delayed by travel time. */
  assert(audio.events[0].at>ctx.currentTime);
  /* Subsonic return: no boom. */
  const sub=fakeContext(),subAudio=createLaunchAudio(sub);descent(subAudio,{position:[0,0,0],altitude:0},{mach:false});
  assert.equal(subAudio.events.length,0);
  assert.equal(graph(sub).boom.gain.calls.length,0);
  /* Onboard the booster itself: no boom. */
  const own=fakeContext(),ownAudio=createLaunchAudio(own);descent(ownAudio,{onboard:'booster'});
  assert.equal(ownAudio.events.length,0);
  /* One supersonic sample receding from the listener, then subsonic: no boom. */
  const brief=fakeContext(),briefAudio=createLaunchAudio(brief);
  briefAudio.update(view([body('booster',[0,20000,0],0,{role:'booster',velocity:[300,-400,0],mach:1.5,altitude:20000})],1),{position:[0,0,0],altitude:0});
  briefAudio.update(view([body('booster',[30,19960,0],0,{role:'booster',velocity:[300,-400,0],mach:.8,altitude:19960})],1.1),{position:[0,0,0],altitude:0});
  assert.equal(briefAudio.events.length,0);
  /* Reset cancels pending booms. */
  audio.reset();assert.equal(audio.events.length,0);assert.equal(boom.gain.calls.at(-2)[0],'cancel');
});

test('a booster receding supersonically never booms, even across a subsonic gap',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx),L={position:[0,0,0],altitude:0};
  const at=(i,mach)=>audio.update(view([body('booster',[2000+i*40,40000-i*20,0],0,{role:'booster',velocity:[400,-200,0],mach,altitude:40000-i*20})],i*.1),L);
  for(let i=0;i<50;i++)at(i,1.6);
  at(50,.9);
  /* Back to supersonic further away: must not compare against the stale pre-gap sample. */
  for(let i=200;i<260;i++)at(i,1.6);
  at(260,.9);
  assert.equal(audio.events.length,0);
});

test('failure fade cancels emission already scheduled for the future',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx),{voices}=graph(ctx);
  audio.update(view([body('stack',[0,10,0])]),{position:[10000,10,0]});
  audio.fade(.2);
  const calls=voices[0].roar.gain.calls,cancel=calls.findLastIndex(c=>c[0]==='cancel');
  assert(cancel>0&&calls.slice(cancel+1).every(c=>c[1]===0&&c[2]<=ctx.currentTime));
});

test('reset suspends the graph between launches and start resumes it',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx);audio.start();
  audio.update(view([body('stack',[0,10,0])]),{position:[0,0,300]});
  audio.reset();assert.equal(ctx.state,'suspended');
  audio.start();assert.equal(ctx.state,'running');
  assert(ctx.nodes.filter(n=>n.kind==='source').every(n=>n.started));
});

test('voices of bodies that stopped emitting are released for later stages',()=>{
  const ctx=fakeContext(),audio=createLaunchAudio(ctx),{voices}=graph(ctx),L={position:[0,0,300]};
  const ids=['stack','booster','fairing-a','fairing-b'],at=(running,extra=[])=>audio.update(view([...ids.map((id,i)=>body(id,[i*5,10,0],running)),...extra]),L);
  at(9);
  /* All four voices taken; then they go quiet and an upper stage ignites immediately. */
  at(0,[body('upper',[0,20,0],1,{total:1})]);
  assert(voices.some(v=>last(v.roar.gain)>0),'upper stage takes over a quiet voice at once');
  /* Quiet voices are also freed on their own after the last sound has arrived. */
  const ctx2=fakeContext(),a2=createLaunchAudio(ctx2),v2=graph(ctx2).voices;
  a2.update(view([body('booster',[0,10,0],9)]),L);
  for(let i=0;i<120;i++){ctx2.currentTime+=1/30;a2.update(view([body('booster',[0,10,0],0)]),L);}
  a2.update(view([body('booster',[0,10,0],0),body('upper',[0,20,0],1,{total:1})]),L);
  assert(last(v2[0].roar.gain)>0,'released voice reused by the next stage');
});
