import test from 'node:test';import assert from 'node:assert/strict';
import {BroadcastHUD,VIEW_PIPS,telemetryBodies,isFlightView} from '../dist/broadcast-hud.js';
import {FLEET} from '../dist/fleet-data.js';import {createFlight,advanceFlight} from '../dist/flight.js';

/* Tiny fake DOM: counts element creation and text/class writes. */
function fakeDocument(){
  const doc={created:0,writes:0,byId:{}};
  class El{constructor(tag){this.tagName=tag;this.children=[];this.attributes={};this.dataset={};this._text='';this._class='';this._id='';this.ownerDocument=doc;
    this.classList={contains:c=>this._class.split(' ').includes(c),toggle:(c,on)=>{const s=new Set(this._class.split(' ').filter(Boolean));on?s.add(c):s.delete(c);this._class=[...s].join(' ');}};}
    get id(){return this._id;}set id(v){this._id=v;doc.byId[v]=this;}
    get className(){return this._class;}set className(v){doc.writes++;this._class=v;}
    get textContent(){return this._text+this.children.map(c=>c.textContent).join('');}set textContent(v){doc.writes++;this._text=String(v);this.children=[];}
    get firstChild(){return this.children[0]??null;}
    appendChild(c){this.children.push(c);return c;}removeChild(c){this.children.splice(this.children.indexOf(c),1);return c;}
    setAttribute(k,v){doc.writes++;this.attributes[k]=String(v);if(k==='class')this._class=String(v);}getAttribute(k){return this.attributes[k]??null;}
    all(){return [this,...this.children.flatMap(c=>c.all())];}
    find(cls){return this.all().filter(e=>e.classList.contains(cls));}
    tags(t){return this.all().filter(e=>e.tagName===t);}}
  doc.createElement=tag=>{doc.created++;return new El(tag);};doc.createElementNS=(ns,tag)=>doc.createElement(tag);
  doc.getElementById=id=>doc.byId[id]??null;doc.head=new El('head');
  return doc;
}
const M1D=Array.from({length:9},(_,i)=>{const a=(i-1)/8*2*Math.PI,r=i?1.6:0;return {id:'m1d-'+i,kind:'M1D',mode:'mainstage',position:[r*Math.cos(a),0,r*Math.sin(a)]};});
const body=(role,speed,altitude,engines=[])=>({id:role,role,speed,altitude,engines});
const engines=(mode=()=>'mainstage')=>M1D.map((e,i)=>({...e,mode:mode(i)}));
const MVAC=[{id:'mvac',kind:'MVac',mode:'mainstage',position:[0,15,0]}];
const views={
  prelaunch:{time:0,tMinus:65,phase:'countdown',events:[],bodies:[body('stack',0,0,engines(()=>'off'))]},
  ascent:{time:72,tMinus:-60,phase:'max-q',events:[{type:'liftoff',time:12},{type:'max-q',time:70}],bodies:[body('stack',450,11800,engines())]},
  separated:{time:170,tMinus:-158,phase:'second-stage',events:[{type:'liftoff',time:12},{type:'max-q',time:70},{type:'meco',time:157},{type:'booster-cutoff',time:157},{type:'separation',time:160},{type:'upper-ignition',time:167}],
    bodies:[body('booster',1900,68400,engines(()=>'off')),body('upper',2150,74200,MVAC)]},
  engineOut:{time:90,phase:'ascent',events:[{type:'liftoff',time:12}],bodies:[body('stack',800,20000,engines(i=>i===3?'failed':i===5?'off':'mainstage'))]}
};
const def=FLEET.find(v=>v.id==='falcon9');
function setup(){const doc=fakeDocument(),root=doc.createElement('body');doc.created=0;const hud=new BroadcastHUD(root);let t=0;
  return {doc,hud,el:hud.el,at:v=>{t=v;},up:(v,d=def)=>hud.update(v,d,t)};}
const values=el=>el.tags('b').map(b=>b.textContent);
const circles=(el,side)=>el.find('panel').find(p=>p.classList.contains(side)).tags('circle');
const count=(list,c)=>list.filter(e=>e.classList.contains(c)).length;

test('FlightView pre-launch: T- clock, both blocks read the stack, 9 engines off, first pip next',()=>{
  const {el,up}=setup();assert.equal(up(views.prelaunch),true);
  assert.equal(el.find('clock')[0].textContent,'T− 00:01:05');
  assert.deepEqual(values(el),['0','0.0','0','0.0']);
  const pips=el.find('ms');assert.equal(pips.length,VIEW_PIPS.length);assert.equal(count(pips,'done'),0);assert(pips[0].classList.contains('next'));
  assert.equal(count(circles(el,'left'),'off'),9);
});

test('FlightView ascent and separation: blocks diverge, staging pips done, MVac only on the upper block',()=>{
  const {el,up,at}=setup();up(views.ascent);
  assert.equal(el.find('clock')[0].textContent,'T+ 00:01:00');assert.deepEqual(values(el),['1,620','11.8','1,620','11.8']);
  assert.equal(count(circles(el,'left'),'on'),9);
  at(200);up(views.separated);
  assert.deepEqual(values(el),['6,840','68.4','7,740','74.2']);
  assert.deepEqual(el.find('ms').filter(p=>p.classList.contains('done')).map(p=>p.dataset.event),['maxq','meco','sep','ign']);
  assert.equal(count(circles(el,'left'),'off'),9);assert.equal(circles(el,'right').length,1);assert.equal(count(circles(el,'right'),'on'),1);
  assert.equal(telemetryBodies(views.separated).upper.role,'upper');
});

test('FlightView engine-out: failed and off engines marked, centre engine in the centre slot, T+ from liftoff',()=>{
  const {el,up}=setup();up(views.engineOut);const c=circles(el,'left');
  assert.equal(count(c,'fail'),1);assert.equal(count(c,'off'),1);assert.equal(count(c,'on'),7);assert(c[0].classList.contains('on'));
  assert.equal(c[0].getAttribute('cx'),'15.0');assert.equal(el.find('clock')[0].textContent,'T+ 00:01:18');
});

test('10 Hz throttle, no element creation after the first update, unchanged values not rewritten',()=>{
  const {doc,el,up,at}=setup();at(0);up(views.prelaunch);const built=doc.created;
  at(50);assert.equal(up(views.ascent),false);assert.deepEqual(values(el),['0','0.0','0','0.0']);
  at(100);assert.equal(up(views.ascent),true);
  at(150);up(views.separated);/* throttled call still confirms events */at(200);up(views.ascent);
  assert(el.find('ms').find(p=>p.dataset.event==='sep').classList.contains('done'));
  const w=doc.writes;at(300);up(views.ascent);assert.equal(doc.writes,w,'identical view writes nothing');
  for(let i=0;i<50;i++){at(400+i*100);up(i%2?views.engineOut:views.separated);}
  assert.equal(doc.created,built,'no elements created by updates');
});

test('legacy flight input still drives the same overlay without creating elements per update',()=>{
  const {doc,el,up,at}=setup();const f=createFlight(()=>.5,{temperature:288,wind:5},def);assert(!isFlightView(f));
  let built=null,t=0;for(;t<200;t+=1/30){advanceFlight(f,1/30);at(t*1000);up(f);if(built==null)built=doc.created;}
  assert.equal(doc.created,built);assert.equal(el.find('ms').length,6);assert(count(el.find('ms'),'done')>=4);
  assert.match(el.find('clock')[0].textContent,/^T\+ 00:0[23]:/);
  assert.equal(values(el)[0],'—','booster blank once separated (legacy behaviour)');
});
