import test from 'node:test';import assert from 'node:assert/strict';
import {createHud,PIPS,formatClock,telemetryBodies} from '../dist/hud.js';

/* Tiny fake DOM: counts element creation and text/class writes. */
function fakeDocument(){
  const doc={created:0,writes:0};
  class El{constructor(tag){this.tagName=tag;this.children=[];this.attributes={};this.dataset={};this.hidden=false;this._text='';this._class='';this.ownerDocument=doc;
    this.classList={add:c=>{const s=new Set(this._class.split(' ').filter(Boolean));s.add(c);this._class=[...s].join(' ');},remove:c=>{this._class=this._class.split(' ').filter(x=>x&&x!==c).join(' ');},contains:c=>this._class.split(' ').includes(c)};}
    get className(){return this._class;}set className(v){doc.writes++;this._class=v;}
    get textContent(){return this._text+this.children.map(c=>c.textContent).join('');}set textContent(v){doc.writes++;this._text=String(v);this.children=[];}
    get firstChild(){return this.children[0]??null;}
    appendChild(c){this.children.push(c);c.parentNode=this;return c;}removeChild(c){this.children.splice(this.children.indexOf(c),1);return c;}
    setAttribute(k,v){this.attributes[k]=String(v);}getAttribute(k){return this.attributes[k]??null;}
    all(){return [this,...this.children.flatMap(c=>c.all())];}
    find(cls){return this.all().filter(e=>e.classList.contains(cls));}}
  doc.createElement=tag=>{doc.created++;return new El(tag);};
  return doc;
}
const M1D=Array.from({length:9},(_,i)=>{const a=(i-1)/8*2*Math.PI,r=i?1.6:0;return {id:'m1d-'+i,kind:'M1D',mode:'mainstage',position:[r*Math.cos(a),0,r*Math.sin(a)]};});
const body=(role,speed,altitude,engines=[])=>({id:role,role,speed,altitude,engines});
const engines=(mode=()=>'mainstage')=>M1D.map((e,i)=>({...e,mode:mode(i)}));
const views={
  prelaunch:{time:0,tMinus:65,phase:'countdown',events:[],bodies:[body('stack',0,0,engines(()=>'off'))]},
  ascent:{time:72,tMinus:-60,phase:'max-q',events:[{type:'liftoff',time:12},{type:'max-q',time:70}],bodies:[body('stack',450,11800,engines())]},
  separated:{time:170,tMinus:-158,phase:'second-stage',events:[{type:'liftoff',time:12},{type:'max-q',time:70},{type:'meco',time:157},{type:'booster-cutoff',time:157},{type:'separation',time:160},{type:'upper-ignition',time:167}],
    bodies:[body('booster',1900,68400,engines(()=>'off')),body('upper',2150,74200,[{id:'mvac',kind:'MVac',mode:'mainstage',position:[0,15,0]}])]},
  engineOut:{time:90,tMinus:-78,phase:'ascent',events:[{type:'liftoff',time:12}],bodies:[body('stack',800,20000,engines(i=>i===3?'failed':i===5?'off':'mainstage'))]}
};
function setup(){const doc=fakeDocument(),root=doc.createElement('div');doc.created=0;let t=0;const hud=createHud(root,{now:()=>t});return {doc,root,hud,at:v=>{t=v;}};}
const text=(root,cls)=>root.find(cls).map(e=>e.textContent);

test('pre-launch: T- clock, countdown phase, both blocks read the stack, engines off',()=>{
  const {root,hud}=setup();assert.equal(hud.update(views.prelaunch),true);
  assert.equal(text(root,'tlm-clock')[0],'T−00:01:05');assert.equal(text(root,'tlm-phase')[0],'COUNTDOWN');
  assert.deepEqual(text(root,'tlm-value'),['0','0.0','0','0.0']);
  assert(root.find('tlm-booster')[0].classList.contains('stacked'));
  assert.equal(root.find('tlm-eng').filter(e=>e.classList.contains('off')).length,9);
  assert.equal(root.find('tlm-pip').length,PIPS.length);assert.equal(root.find('done').length,0);
  assert(root.find('tlm-pip')[0].classList.contains('next'),'first pip is next');
});

test('ascent: T+ from tMinus, km/h and km from the stack, max-q pip done, nine engines running',()=>{
  const {root,hud}=setup();hud.update(views.ascent);
  assert.equal(text(root,'tlm-clock')[0],'T+00:01:00');assert.equal(text(root,'tlm-phase')[0],'MAX-Q');
  assert.deepEqual(text(root,'tlm-value'),['1 620','11.8','1 620','11.8']);
  const pips=root.find('tlm-pip');assert(pips[0].classList.contains('done'));assert(pips[1].classList.contains('next'));
  assert.equal(root.find('running').length,9);
});

test('post-separation: booster and upper blocks diverge, staging pips done, booster map from M1D only',()=>{
  const {root,hud}=setup();hud.update(views.separated);
  assert.deepEqual(text(root,'tlm-value'),['6 840','68.4','7 740','74.2']);
  assert(!root.find('tlm-booster')[0].classList.contains('stacked'));
  const done=root.find('tlm-pip').filter(p=>p.classList.contains('done')).map(p=>p.dataset.event);
  assert.deepEqual(done,['max-q','meco','separation','ses-1']);
  assert.equal(root.find('running').length,0,'MVac is not on the booster map');assert.equal(root.find('tlm-eng').filter(e=>e.classList.contains('off')).length,9);
  assert.equal(telemetryBodies(views.separated).upper.role,'upper');
});

test('engine-out: failed and off engines are marked; centre engine is slot 0',()=>{
  const {root,hud}=setup();hud.update(views.engineOut);
  const dots=root.find('tlm-eng');assert.equal(dots.filter(d=>d.classList.contains('failed')).length,1);
  assert.equal(dots.filter(d=>d.classList.contains('off')).length,1);assert.equal(dots.filter(d=>d.classList.contains('running')).length,7);
  assert(dots[0].classList.contains('running'),'centre engine (id m1d-0) in slot 0');
  assert.match(root.find('tlm-engines')[0].getAttribute('aria-label'),/7 running, 1 failed, 1 off/);
  /* T+ falls back to time since liftoff when tMinus is absent */
  hud.update({...views.engineOut,tMinus:null},{force:true});assert.equal(text(root,'tlm-clock')[0],'T+00:01:18');
});

test('10 Hz throttle, no element creation after the first update, unchanged values not rewritten',()=>{
  const {doc,root,hud,at}=setup();const built=doc.created;assert(built>30,'DOM built once in createHud');
  at(0);assert.equal(hud.update(views.prelaunch),true);
  at(50);assert.equal(hud.update(views.ascent),false,'within 100 ms: skipped');assert.equal(text(root,'tlm-phase')[0],'COUNTDOWN');
  at(100);assert.equal(hud.update(views.ascent),true);assert.equal(text(root,'tlm-phase')[0],'MAX-Q');
  /* events seen during a throttled call still confirm their pips */
  at(150);hud.update(views.separated);at(200);hud.update({...views.ascent,events:views.ascent.events});
  assert(root.find('tlm-pip').find(p=>p.dataset.event==='separation').classList.contains('done'),'pip stays done');
  const w=doc.writes;at(300);hud.update({...views.ascent,events:views.ascent.events});assert.equal(doc.writes,w,'identical view writes nothing');
  for(let i=0;i<50;i++){at(400+i*100);hud.update(i%2?views.engineOut:views.separated);}
  assert.equal(doc.created,built,'no elements created by updates');
  hud.setVisible(false);assert.equal(root.hidden,true);at(10000);assert.equal(hud.update(views.ascent),false);
  hud.setVisible(true);assert.equal(hud.update(views.ascent),true);
  hud.reset();at(20000);hud.update(views.prelaunch);assert.equal(root.find('done').length,0,'reset clears pips');
  hud.dispose();assert.equal(root.children.length,0);assert.equal(hud.update(views.ascent),false);
});

test('clock formatting',()=>{assert.equal(formatClock(3725,false),'T+01:02:05');assert.equal(formatClock(0.4,true),'T−00:00:00');});
