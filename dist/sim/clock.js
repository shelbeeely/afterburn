/* Fixed-step simulation clock, decoupled from render dt. Pause, time scale and single-step live here so
   physics never depends on frame rate. A per-frame step cap turns a slow frame into slower sim time
   instead of a catch-up spiral. */
export const SIM_STEP=1/120;
export class SimClock{
constructor({step=SIM_STEP,maxSteps=96}={}){this.step=step;this.maxSteps=maxSteps;this.paused=false;this.timeScale=1;this.accumulator=0;this.pendingSteps=0;this.steps=0;}
setTimeScale(k){this.timeScale=Math.min(8,Math.max(.25,Number(k)||1));}
pause(){this.paused=true;this.accumulator=0;}
resume(){this.paused=false;}
toggle(){this.paused?this.resume():this.pause();return this.paused;}
stepOnce(n=1){this.pendingSteps+=Math.max(0,n|0);}
reset(){this.accumulator=0;this.pendingSteps=0;this.steps=0;}
/* Calls advance(step) a whole number of times and returns that count. */
tick(realDt,advance){let n=0;if(this.paused){while(this.pendingSteps>0&&n<this.maxSteps){advance(this.step);this.pendingSteps--;n++;}}else{this.accumulator+=Math.max(0,realDt)*this.timeScale;while(this.accumulator>=this.step&&n<this.maxSteps){advance(this.step);this.accumulator-=this.step;n++;}if(n>=this.maxSteps)this.accumulator=Math.min(this.accumulator,this.step);}this.steps+=n;return n;}
}
