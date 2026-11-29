// A 33.33 ms presentation target with headroom for browser compositing.
const LEVELS=[
 {longEdge:1080,volumeScale:.32,steps:40,reflectionEvery:4,reflectionScale:.25},
 {longEdge:1200,volumeScale:.32,steps:40,reflectionEvery:4,reflectionScale:.25},
 {longEdge:1440,volumeScale:.32,steps:40,reflectionEvery:4,reflectionScale:.25},
 {longEdge:1440,volumeScale:.36,steps:48,reflectionEvery:4,reflectionScale:.25},
 {longEdge:1440,volumeScale:.42,steps:56,reflectionEvery:4,reflectionScale:.25},
 {longEdge:1440,volumeScale:.5,steps:56,reflectionEvery:4,reflectionScale:.25},
 {longEdge:1440,volumeScale:.5,steps:56,reflectionEvery:2,reflectionScale:.35},
 {longEdge:1440,volumeScale:.55,steps:64,reflectionEvery:2,reflectionScale:.35},
 {longEdge:1440,volumeScale:.6,steps:64,reflectionEvery:2,reflectionScale:.35},
 {longEdge:1440,volumeScale:.65,steps:72,reflectionEvery:2,reflectionScale:.35}
];
export class PixelBudget{
 constructor(){this.fps=30;this.level=6;Object.assign(this,LEVELS[this.level]);this.lastChange=0;this.slow=0;this.fast=0;this.averageMs=0;this.lastFrameMs=0;this.samples=[];this.p90Ms=0;this.p95Ms=0;this.history=[];}
 size(cssWidth,cssHeight,dpr=1){const ratio=Math.min(dpr,2,this.longEdge/Math.max(cssWidth,cssHeight));return {ratio,width:Math.max(1,Math.round(cssWidth*ratio)),height:Math.max(1,Math.round(cssHeight*ratio))};}
 // Measure CPU frame work through GPU queue completion, excluding the frame cap's idle time.
 // This is completion latency, not a hardware timestamp query or presentation measurement.
 observe(milliseconds,now){
  if(!Number.isFinite(milliseconds)||milliseconds<0)return false;
  this.lastFrameMs=milliseconds;
  this.averageMs=this.averageMs?this.averageMs*.85+Math.min(milliseconds,100)*.15:Math.min(milliseconds,100);
  this.samples.push(Math.min(milliseconds,100));if(this.samples.length>60)this.samples.shift();const sorted=[...this.samples].sort((a,b)=>a-b);this.p90Ms=sorted[Math.ceil(sorted.length*.9)-1];this.p95Ms=sorted[Math.ceil(sorted.length*.95)-1];
  if(Math.max(this.averageMs,this.samples.length===60?this.p95Ms:0)>28){this.slow++;this.fast=0;}
  else if(this.averageMs<22&&this.p90Ms<26){this.fast++;this.slow=0;}
  else{this.fast=0;this.slow=0;}
  let next=this.level;
  if(this.slow>=12&&now-this.lastChange>=2000)next=Math.max(0,this.level-1);
  // Restore detail slowly so occasional fast frames cannot cause quality oscillation.
  if(this.fast>=300&&now-this.lastChange>=10000)next=Math.min(LEVELS.length-1,this.level+1);
  if(next===this.level)return false;
  this.history.push({time:now,from:this.level,to:next,reason:next<this.level?'slow':'fast',averageMs:this.averageMs,p90Ms:this.p90Ms,p95Ms:this.p95Ms});if(this.history.length>256)this.history.shift();
  this.level=next;Object.assign(this,LEVELS[next]);this.lastChange=now;this.fast=0;this.slow=0;return true;
 }
}
// Keep the original deadline phase when a display refresh arrives slightly late.
// Never issue catch-up renders after a stall or a hidden-tab pause.
export class FramePacer{
 constructor(fps=30){this.interval=1000/fps;this.reset();}
 reset(){this.deadline=null;}
 due(now){if(this.deadline===null){this.deadline=now+this.interval;return true;}if(now+.25<this.deadline)return false;this.deadline+=Math.max(1,Math.floor((now-this.deadline+.25)/this.interval)+1)*this.interval;return true;}
}
