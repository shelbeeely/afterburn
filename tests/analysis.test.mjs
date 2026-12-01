import test from 'node:test';
import assert from 'node:assert/strict';
import {createAnalysis,PLOTS,SERIES_COLORS} from '../dist/analysis.js';
import {createFlight,advanceFlight} from '../dist/flight.js';
import {seededRandom} from '../dist/scenarios.js';
import {SimClock} from '../dist/sim/clock.js';

/* Minimal DOM: just what the panel uses (elements, attributes, events, canvas 2D calls). */
function fakeDom(){
  const strokes=[];
  class Ctx{constructor(canvas){this.canvas=canvas;this.path=0;this.dash=[];this.strokeStyle='';}
    setTransform(){} clearRect(){} beginPath(){this.path=0;} moveTo(){} lineTo(){this.path++;} setLineDash(d){this.dash=d;} fillText(){}
    stroke(){strokes.push({canvas:this.canvas,style:this.strokeStyle,segments:this.path,dash:this.dash});}}
  class El{constructor(tag){this.tagName=tag.toUpperCase();this.children=[];this.attributes={};this.listeners={};this.style={};this.hidden=false;this.parent=null;this.textContent='';this.clientWidth=0;this.clientHeight=0;}
    append(...c){for(const x of c){if(typeof x==='object'){x.parent=this;this.children.push(x);}}}
    remove(){if(this.parent){this.parent.children=this.parent.children.filter(c=>c!==this);this.parent=null;}}
    setAttribute(k,v){this.attributes[k]=String(v);} getAttribute(k){return this.attributes[k];}
    addEventListener(k,f){(this.listeners[k]??=[]).push(f);} removeEventListener(k,f){this.listeners[k]=(this.listeners[k]??[]).filter(g=>g!==f);}
    dispatch(k,e={}){for(const f of [...(this.listeners[k]??[])])f({target:this,preventDefault(){},...e});}
    getContext(){return this.tagName==='CANVAS'?(this.ctx??=new Ctx(this)):null;}
    walk(fn){fn(this);for(const c of this.children)c.walk(fn);}}
  const body=new El('body');
  const document={body,hidden:false,createElement:t=>new El(t),createTextNode:t=>Object.assign(new El('#text'),{textContent:t})};
  const win=new El('window');win.devicePixelRatio=1;
  const intervals=new Map(),timeouts=new Map();let nextId=1;
  const timers={setInterval(f){const id=nextId++;intervals.set(id,f);return id;},clearInterval(id){intervals.delete(id);},setTimeout(f){const id=nextId++;timeouts.set(id,f);return id;},clearTimeout(id){timeouts.delete(id);},
    tickIntervals(){for(const f of [...intervals.values()])f();},runTimeouts(){const fs=[...timeouts.values()];timeouts.clear();for(const f of fs)f();}};
  const find=pred=>{let out=null;body.walk(e=>{if(!out&&pred(e))out=e;});return out;};
  return {document,win,timers,strokes,find,intervals,body};
}

function recordedFlight(seconds=200){
  const s=createFlight(seededRandom(7));
  for(let i=0;i<Math.round(seconds*120)&&!s.ended;i++)advanceFlight(s,1/120);
  return s;
}

const flight=recordedFlight();

test('panel is hidden by default and plots draw every tracked body only while open',()=>{
  const dom=fakeDom(),clock=new SimClock(),rec=flight.telemetry;
  assert.deepEqual([...rec.tracks.keys()],['vehicle','stage0'],'flight should record the stack and the dropped booster');
  const a=createAnalysis({root:dom.body,clock,recorder:rec,resimulate(){},document:dom.document,window:dom.win,search:'',timers:dom.timers});
  const panel=a.element;
  assert.equal(panel.hidden,true);
  assert.equal(dom.intervals.size,0,'no redraw timer while closed');
  assert.equal(dom.strokes.length,0,'no drawing while closed');
  a.open();
  assert.equal(panel.hidden,false);
  assert.equal(dom.intervals.size,1,'one throttled redraw timer while open');
  const canvases=[];panel.walk(e=>{if(e.tagName==='CANVAS'&&e.attributes.role==='img')canvases.push(e);});
  assert.equal(canvases.length,PLOTS.length);
  for(const c of canvases){
    const series=dom.strokes.filter(s=>s.canvas===c&&SERIES_COLORS.includes(s.style));
    assert.equal(series.length,2,'one stroked series per body');
    assert.notEqual(series[0].style,series[1].style,'bodies get distinct colours');
    assert.notDeepEqual(series[0].dash,series[1].dash,'bodies get distinct dash patterns');
  }
  const altitude=canvases[PLOTS.findIndex(p=>p.channel==='altitude')];
  const alt=dom.strokes.filter(s=>s.canvas===altitude&&SERIES_COLORS.includes(s.style));
  assert(alt[0].segments>100&&alt[1].segments>50,'vehicle and stage0 altitude series both drawn');
  const legend=[];panel.walk(e=>{if(e.attributes?.['aria-label']==='Plot legend')e.walk(x=>{if(x.textContent&&x!==e)legend.push(x.textContent);});});
  assert(legend.includes('Vehicle / upper stage')&&legend.includes('Booster'));
  /* Canvases are reused across redraws. */
  const before=canvases[0].ctx;dom.timers.tickIntervals();
  assert.equal(canvases[0].ctx,before);
  a.close();
  assert.equal(dom.intervals.size,0,'closing stops redraws');
  const n=dom.strokes.length;dom.timers.tickIntervals();assert.equal(dom.strokes.length,n);
  a.dispose();
  assert.equal(dom.body.children.includes(panel),false);
});

test('?analysis=1 opens it; A toggles; long-press toggles; typing in inputs does not',()=>{
  const dom=fakeDom();
  const a=createAnalysis({clock:new SimClock(),recorder:flight.telemetry,document:dom.document,window:dom.win,search:'?seed=4&analysis=1',timers:dom.timers});
  assert.equal(a.isOpen(),true);
  dom.win.dispatch('keydown',{key:'a',target:dom.body});assert.equal(a.isOpen(),false);
  dom.win.dispatch('keydown',{key:'A',target:{tagName:'INPUT',type:'text'}});assert.equal(a.isOpen(),false,'typing an A in a text field is ignored');
  dom.win.dispatch('keydown',{key:'a',target:{tagName:'DIV',isContentEditable:true}});assert.equal(a.isOpen(),false);
  dom.win.dispatch('keydown',{key:'a',ctrlKey:true,target:dom.body});assert.equal(a.isOpen(),false,'modified keys are ignored');
  const hud=dom.document.createElement('div');a.attachLongPress(hud);
  hud.dispatch('pointerdown',{button:0,clientX:5,clientY:5});hud.dispatch('pointerup',{});dom.timers.runTimeouts();
  assert.equal(a.isOpen(),false,'a short tap does not open');
  hud.dispatch('pointerdown',{button:0,clientX:5,clientY:5});dom.timers.runTimeouts();
  assert.equal(a.isOpen(),true,'a long press opens');
  a.dispose();
  dom.win.dispatch('keydown',{key:'a',target:dom.body});assert.equal(a.isOpen(),false,'disposed panel ignores keys');
  hud.dispatch('pointerdown',{button:0});dom.timers.runTimeouts();assert.equal(a.isOpen(),false);
});

test('Space pauses the SimClock, "." single-steps exactly one tick, and the time-scale select drives it',()=>{
  const dom=fakeDom(),clock=new SimClock();
  const a=createAnalysis({clock,recorder:flight.telemetry,document:dom.document,window:dom.win,timers:dom.timers});
  dom.win.dispatch('keydown',{key:' ',target:dom.body});
  assert.equal(clock.paused,false,'shortcuts other than A are inactive while closed');
  a.open();
  dom.win.dispatch('keydown',{key:' ',target:dom.body});
  assert.equal(clock.paused,true);
  const play=dom.find(e=>e.attributes?.['aria-keyshortcuts']==='Space');
  assert.equal(play.textContent,'Play');assert.equal(play.attributes['aria-pressed'],'true');
  dom.win.dispatch('keydown',{key:'.',target:dom.body});
  assert.equal(clock.pendingSteps,1);
  let advanced=0;clock.tick(1,()=>advanced++);
  assert.equal(advanced,1,'a paused clock runs exactly the one requested step');
  dom.win.dispatch('keydown',{key:'.',target:{tagName:'TEXTAREA'}});assert.equal(clock.pendingSteps,0,'no step while typing');
  /* Pausing then single-stepping n times equals advancing n steps. */
  const ref=createFlight(seededRandom(3)),stepped=createFlight(seededRandom(3)),c2=new SimClock();
  for(let i=0;i<300;i++)advanceFlight(ref,c2.step);
  const b=createAnalysis({clock:c2,recorder:stepped.telemetry,document:dom.document,window:dom.win,timers:dom.timers});
  b.open();c2.pause();for(let i=0;i<300;i++){b.step(1);c2.tick(.5,dt=>advanceFlight(stepped,dt));}
  assert.equal(stepped.time,ref.time);assert.equal(stepped.height,ref.height);assert.equal(c2.steps,300);
  b.dispose();
  dom.win.dispatch('keydown',{key:' ',target:dom.body});assert.equal(clock.paused,false);
  const sel=dom.find(e=>e.tagName==='SELECT');
  assert.equal(sel.attributes['aria-label'],'Simulation time scale');
  sel.value='4';sel.dispatch('change');assert.equal(clock.timeScale,4);
  sel.value='0.25';sel.dispatch('change');assert.equal(clock.timeScale,.25);
  a.dispose();
});

test('seek clamps the time, calls resimulate, shows progress and is deterministic',async()=>{
  const dom=fakeDom(),calls=[];
  /* Coordinator stand-in: deterministic re-simulation from the seed to the requested time. */
  let current=flight;
  const resimulate=async(t,progress)=>{calls.push(t);const s=createFlight(seededRandom(7));const n=Math.round(t*120);for(let i=0;i<n;i++){advanceFlight(s,1/120);if(i%1200===0)progress(i/n);}current=s;};
  const a=createAnalysis({clock:new SimClock(),recorder:()=>current.telemetry,resimulate,meta:{seed:7,duration:600},document:dom.document,window:dom.win,timers:dom.timers});
  a.open();
  const status=dom.find(e=>e.attributes?.role==='status');
  const p=a.seek(-5);assert.match(status.textContent,/Re-simulating to T\+0\.0 s/);await p;
  await a.seek(9999);
  await a.seek(42.25);
  assert.deepEqual(calls,[0,600,42.25]);
  const first=current;await a.seek(42.25);
  assert.equal(current.time,first.time);assert.equal(current.height,first.height);assert.equal(current.downrange,first.downrange);
  assert.match(status.textContent,/At T\+42\.3 s|At T\+42\.2 s/);
  const range=dom.find(e=>e.tagName==='INPUT'&&e.type==='range');
  assert.equal(range.attributes['aria-label'],'Timeline: seek to mission time');
  range.value='12';range.dispatch('change');await new Promise(r=>setImmediate(r));
  assert.equal(calls.at(-1),12);
  /* A failed resimulation is reported rather than thrown. */
  const b=createAnalysis({clock:new SimClock(),recorder:flight.telemetry,resimulate:()=>{throw new Error('no snapshot');},document:dom.document,window:dom.win,timers:dom.timers});
  b.open();await b.seek(5);
  assert.match(b.element.children.find(e=>e.attributes?.role==='status').textContent,/Seek failed: no snapshot/);
  a.dispose();b.dispose();
});

test('export writes one CSV per body with the recorder header, plus JSON with meta',()=>{
  const dom=fakeDom(),files=[],rec=flight.telemetry;
  const a=createAnalysis({clock:new SimClock(),recorder:rec,meta:{seed:7,options:{vehicle:'falcon9'}},document:dom.document,window:dom.win,timers:dom.timers,download:(name,text,type)=>files.push({name,text,type})});
  a.open();
  dom.find(e=>e.textContent==='Export CSV').dispatch('click');
  assert.deepEqual(files.map(f=>f.name),['afterburn-7-vehicle.csv','afterburn-7-stage0.csv']);
  for(const f of files){assert.equal(f.type,'text/csv');assert.equal(f.text.split('\n')[0],rec.channels.join(','));assert(f.text.split('\n').length>100);}
  dom.find(e=>e.textContent==='Export JSON').dispatch('click');
  const json=JSON.parse(files.at(-1).text);
  assert.equal(files.at(-1).type,'application/json');
  assert.equal(json.meta.seed,7);assert.deepEqual(json.bodies,['vehicle','stage0']);assert.deepEqual(json.channels,[...rec.channels]);
  assert(json.events.length>0);
  a.dispose();
});
