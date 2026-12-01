// Broadcast telemetry overlay: mission timer and name (bottom centre), first-stage/booster telemetry
// (bottom left), upper-stage telemetry (bottom right), a thin milestone timeline above them, and
// status captions. Everything is read from the simulation state; milestones confirm only when the
// event actually happens (an engine shutting down, a stage separating), so a failure never leaves
// the overlay announcing a successful flight. Layout follows common launch-broadcast practice; it is
// not a copy of any operator's graphics.

const D2R=Math.PI/180;
// Labels per vehicle family. The legacy flight confirms staging events only; a FlightView adds fairing,
// payload, entry and landing pips from mission/recovery events.
const NAMES={
 'falcon9':{stages:['STAGE 1','STAGE 2'],meco:'MECO',sep:'STAGE SEP',ign:'SES-1',seco:'SECO-1'},
 'falcon-heavy':{stages:['CENTER CORE','STAGE 2'],meco:'MECO',sep:'STAGE SEP',ign:'SES-1',seco:'SECO-1'},
 'saturn-v':{stages:['S-IC','S-II'],meco:'S-IC CUT',sep:'S-IC SEP',ign:'S-II IGN',seco:'S-II CUT'},
 'sls':{stages:['CORE STAGE','ICPS'],meco:'MECO',sep:'CORE SEP',ign:'ICPS IGN',seco:'ICPS CUT'},
 'shuttle-discovery':{stages:['ET / SSME','ORBITER'],meco:'MECO',sep:'ET SEP',ign:'OMS-1',seco:'OMS-1 CUT'},
 'shuttle-atlantis':{stages:['ET / SSME','ORBITER'],meco:'MECO',sep:'ET SEP',ign:'OMS-1',seco:'OMS-1 CUT'}
};
const FUEL={kerosene:'RP-1',hydrogen:'LH2',methane:'CH4',solid:'SOLID'};
export function namesFor(id){return NAMES[id]??NAMES.falcon9;}
export function fuelLabel(engine){return FUEL[engine?.fuel??'kerosene']??'FUEL';}

// Air density (kg/m^3), exponential atmosphere: enough to find the dynamic-pressure peak (Max-Q).
export const airDensity=h=>1.225*Math.exp(-Math.max(0,h)/8500);
export function dynamicPressure(f){const v=Math.hypot(f.vx??0,f.vy??0);return .5*airDensity(f.height??0)*v*v;}

// Milestones confirmed from state. `memory` persists between calls (Max-Q tracking, liftoff time).
export function milestones(f,memory={}){
 const n=namesFor(f.vehicleId),list=[{id:'liftoff',label:'LIFTOFF'},{id:'maxq',label:'MAX-Q'},{id:'meco',label:n.meco},{id:'sep',label:n.sep},{id:'ign',label:n.ign},{id:'seco',label:n.seco}];
 if(f.failure&&memory.failedAt==null)memory.failedAt=f.time;const failedAt=memory.failedAt??null; /* nothing confirms after an anomaly */
 if(memory.liftoff==null&&f.phase!=='loading'&&(f.height??0)>.5)memory.liftoff=f.time;
 const q=dynamicPressure(f);
 if(memory.liftoff!=null&&memory.maxq==null){if(q>(memory.qPeak??0)){memory.qPeak=q;memory.qPeakTime=f.time;}else if(memory.qPeak>5000&&q<memory.qPeak*.97)memory.maxq=memory.qPeakTime;}
 const at={liftoff:memory.liftoff,maxq:memory.maxq,meco:f.cutoffTime,sep:f.separationTime,ign:f.upperIgnitionTime,seco:f.upperCutoffTime};
 for(const m of list){const t=at[m.id];m.time=t??null;m.done=t!=null&&(failedAt==null||t<=failedAt);}
 return list;
}

// Telemetry for one panel. Stage 0 = first stage / booster, stage 1 = upper stage.
export function stageTelemetry(f,def,stageIndex){
 const st=(def?.stages??f.stages??[])[stageIndex],cap=st?.propellant??1,left=(f.stagePropellant??[])[stageIndex]??0,frac=Math.max(0,Math.min(1,left/Math.max(1,cap)));
 const active=stageIndex===0?!f.separated:f.separated;const firing=active&&!f.failure&&(f.engine?.throttle??0)>.02&&!(stageIndex===0&&f.cutoffTime!=null)&&!(stageIndex===1&&(f.upperIgnitionTime==null||f.upperCutoffTime!=null));
 const engine=st?.engine,count=engine?.count??1,sides=stageIndex===0?(def?.sides??f.sides??[]):[];
 return {label:namesFor(f.vehicleId).stages[stageIndex],active,firing,engines:count,sideEngines:sides.map(s=>s.engine?.count??1),sideFiring:sides.map((s,i)=>!f.failure&&!f.separated&&((f.sidePropellant??[])[i]??0)>0&&(f.engine?.throttle??0)>.02),
  lox:frac,fuel:frac,fuelName:fuelLabel(engine),speed:Math.hypot(f.vx??0,f.vy??0)*3.6,altitude:(f.height??0)/1000};
}

// Countdown before ignition: propellant loading runs 240x faster than real time in the simulation, so
// the remaining real seconds to ignition are extrapolated from loading progress.
export function missionClock(f){
 if(f.phase==='loading'){const cap=(f.stages??[]).reduce((a,b)=>a+b.propellant,0)+(f.sides??[]).reduce((a,b)=>a+b.propellant,0),frac=Math.min(1,(f.loaded??0)/Math.max(1,cap));
  const remaining=frac>.001&&Number.isFinite(f.loadTime)?f.loadTime*(1-frac)/frac:null;return {sign:'-',seconds:remaining};}
 return {sign:'+',seconds:f.time};
}
export function formatClock({sign,seconds}){if(seconds==null||!Number.isFinite(seconds))return 'T−  --:--:--';const s=Math.max(0,Math.floor(seconds)),h=Math.floor(s/3600),m=Math.floor(s/60)%60,x=s%60,p=v=>String(v).padStart(2,'0');return 'T'+(sign==='-'?'−':'+')+' '+p(h)+':'+p(m)+':'+p(x);}

const CSS=`#hud{position:fixed;left:0;right:0;bottom:0;pointer-events:none;font:600 11px/1.15 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;color:#e9eef5;letter-spacing:.06em;text-transform:uppercase;padding:0 max(10px,env(safe-area-inset-left)) max(10px,env(safe-area-inset-bottom));opacity:0;transition:opacity .8s}
#hud.on{opacity:1}#hud .row{display:grid;grid-template-columns:1fr auto 1fr;align-items:end;gap:8px}
#hud .timeline{position:relative;height:22px;margin:0 4px 6px;display:flex;justify-content:space-between;align-items:center}
#hud .timeline:before{content:'';position:absolute;left:0;right:0;top:50%;height:1px;background:#ffffff40}
#hud .ms{position:relative;display:flex;flex-direction:column;align-items:center;gap:3px;font-size:8.5px;color:#ffffffb0;text-shadow:0 1px 2px #000,0 0 4px #000a}
#hud .ms i{width:7px;height:7px;border-radius:50%;border:1px solid #ffffff90;background:#0b0f14}#hud .ms.done{color:#fff}#hud .ms.done i{background:#fff;box-shadow:0 0 6px #fff8}
#hud .ms span{position:absolute;bottom:11px;white-space:nowrap}
#hud .panel{background:linear-gradient(#0b1017cc,#0b1017ee);border:1px solid #ffffff22;border-radius:6px;padding:7px 9px;min-width:0;backdrop-filter:blur(8px)}#hud .panel.dim{opacity:.38}
#hud .panel h4{margin:0 0 5px;font-size:9.5px;color:#9fb3c8;letter-spacing:.12em}
#hud .kv{display:flex;gap:10px}#hud .kv div{display:flex;flex-direction:column}#hud .kv b{font:600 15px/1 ui-monospace,SFMono-Regular,Menlo,monospace;letter-spacing:0}#hud .kv small{font-size:8px;color:#9fb3c8;margin-top:2px}
#hud .eng{display:flex;align-items:center;gap:8px;margin-top:6px}#hud svg{flex:none}#hud .bars{display:flex;flex-direction:column;gap:3px;flex:1;min-width:40px}
#hud .bar{display:flex;align-items:center;gap:4px;font-size:8px;color:#9fb3c8}#hud .bar s{flex:1;height:4px;background:#ffffff22;border-radius:2px;overflow:hidden;text-decoration:none}#hud .bar s u{display:block;height:100%;background:#cfe3ff;text-decoration:none}
#hud .centre{text-align:center;padding:0 4px 2px}#hud .clock{font:600 22px/1 ui-monospace,SFMono-Regular,Menlo,monospace;letter-spacing:.02em;text-shadow:0 1px 4px #000}#hud .mission{font-size:9.5px;color:#cfd8e3;margin-top:4px;text-shadow:0 1px 3px #000}
#hud .caption{position:absolute;left:50%;bottom:calc(100% + 10px);transform:translateX(-50%);padding:6px 14px;border-radius:4px;background:#0b1017dd;border:1px solid #ffffff33;font-size:12px;letter-spacing:.16em;white-space:nowrap;opacity:0;transition:opacity .5s}#hud .caption.show{opacity:1}#hud .caption.alarm{border-color:#ff8a6a;color:#ffd2c4;background:#2a100bdd}
#hud .lost b{color:#ff9d84}
#hud circle{fill:none;stroke:#ffffff60;stroke-width:1}#hud circle.on{fill:#ffd59a;stroke:#ffe7c4}#hud circle.fail{fill:#ff7a6b;stroke:#ffb3a6}
#hud .ms.next{color:#ffd27a}#hud .ms.next i{border-color:#ffd27a}#hud .bars.none{display:none}
@media(prefers-reduced-motion:reduce){#hud,#hud .caption{transition:none}#hud .ms.done i{box-shadow:none}}
#hud .timeline{margin:0 26px 6px}
@media(max-width:620px){#hud .row{grid-template-columns:1fr 1fr;grid-template-areas:'c c' 'l r';row-gap:6px}#hud .centre{grid-area:c}#hud .panel.left{grid-area:l}#hud .panel.right{grid-area:r}#hud .kv b{font-size:13px}#hud .clock{font-size:19px}#hud .ms span{font-size:7.5px}#hud .panel{padding:6px 7px}#hud .caption{bottom:calc(100% + 4px)}}`;

// Engine layout as SVG dots: a ring plus centre for 9 (Falcon octaweb), cross for 5, square for 4,
// triangle for 3, single for 1; side boosters as extra clusters.
function engineDots(count,cx,cy,r){
 if(count===1)return [[cx,cy]];if(count===9)return [[cx,cy],...Array.from({length:8},(_,i)=>[cx+Math.cos(i/8*2*Math.PI)*r,cy+Math.sin(i/8*2*Math.PI)*r])];
 if(count===5)return [[cx,cy],[cx-r,cy-r],[cx+r,cy-r],[cx-r,cy+r],[cx+r,cy+r]];if(count===4)return [[cx-r*.7,cy-r*.7],[cx+r*.7,cy-r*.7],[cx-r*.7,cy+r*.7],[cx+r*.7,cy+r*.7]];
 if(count===3)return [[cx,cy-r*.8],[cx-r*.8,cy+r*.5],[cx+r*.8,cy+r*.5]];return Array.from({length:count},(_,i)=>[cx+Math.cos(i/count*2*Math.PI)*r,cy+Math.sin(i/count*2*Math.PI)*r]);
}

// ---- FlightView input (dist/sim/view.js snapshot) ----
// FlightView = {time, tMinus, phase, bodies:[{role, speed (m/s), altitude (m), engines:[{id, kind, mode, position}]}],
// events:[{type, time} | string]}. Booster and upper blocks read their own bodies; before separation both read
// the stack. Timeline pips are confirmed by mission/recovery event types (aliases listed per pip).
export const VIEW_PIPS=[
 {id:'maxq',label:'MAX-Q',events:['max-q','maxq']},
 {id:'meco',label:'MECO',events:['meco','booster-cutoff']},
 {id:'sep',label:'STAGE SEP',events:['separation','stage-separation']},
 {id:'ign',label:'SES-1',events:['ses-1','upper-ignition']},
 {id:'fairing',label:'FAIRING',events:['fairing-separation']},
 {id:'seco',label:'SECO-1',events:['seco-1','upper-cutoff']},
 {id:'payload',label:'PAYLOAD',events:['payload-separation']},
 {id:'entry',label:'ENTRY',events:['entry-burn','entry']},
 {id:'landing',label:'LANDING',events:['landed','landing','touchdown']}
];
const PIP_OF=new Map();for(const p of VIEW_PIPS)for(const e of p.events)PIP_OF.set(e,p.id);
const RUNNING=new Set(['ignition','spinup','mainstage']);
export const isFlightView=f=>Array.isArray(f?.bodies)&&typeof f.height!=='number';
export function engineStatus(mode){return mode==='failed'?'fail':RUNNING.has(mode)?'on':'off';}
export function telemetryBodies(view){let stack=null,booster=null,upper=null;
 for(const b of view?.bodies??[]){if(b.role==='stack')stack??=b;else if(b.role==='booster')booster??=b;else if(b.role==='upper')upper??=b;}
 return {booster:booster??stack,upper:upper??stack,stacked:!booster&&!upper&&!!stack};}
// Map order: centre engine (smallest radius) first, then the ring by angle, matching engineDots(9).
export function mapOrder(engines){const r=e=>Math.hypot(e.position?.[0]??0,e.position?.[2]??0),a=e=>Math.atan2(e.position?.[2]??0,e.position?.[0]??0);
 const sorted=[...engines].sort((x,y)=>r(x)-r(y)),centre=sorted.shift();sorted.sort((x,y)=>a(x)-a(y));return centre?[centre,...sorted]:[];}
const eventType=e=>typeof e==='string'?e:(e?.type??e?.id??e?.name??null);
// Accumulates confirmed pips and the liftoff time from a (possibly growing) event log.
function scanEvents(memory,events){if(!Array.isArray(events))return;memory.done??=new Set();
 let i=events===memory.seenList&&events.length>=memory.seenLen?memory.seenLen:0;
 for(;i<events.length;i++){const e=events[i],t=eventType(e);if(t==='liftoff'&&memory.liftoff==null)memory.liftoff=e?.time??null;const p=PIP_OF.get(t);if(p&&!memory.done.has(p)){memory.done.add(p);memory.doneAt??={};memory.doneAt[p]=e?.time??null;}}
 memory.seenList=events;memory.seenLen=events.length;}
export function viewMilestones(view,memory={}){scanEvents(memory,view.events);const n=namesFor(memory.vehicleId);
 const label={meco:n.meco,sep:n.sep,ign:n.ign,seco:n.seco};
 return VIEW_PIPS.map(p=>({id:p.id,label:label[p.id]??p.label,done:memory.done.has(p.id),time:memory.doneAt?.[p.id]??null}));}
export function viewClock(view,memory={}){const tm=view.tMinus;
 if(typeof tm==='number'&&Number.isFinite(tm))return tm>0?{sign:'-',seconds:tm}:{sign:'+',seconds:-tm};
 if(memory.liftoff!=null&&Number.isFinite(view.time))return {sign:'+',seconds:Math.max(0,view.time-memory.liftoff)};return {sign:'-',seconds:null};}
const viewFailed=v=>v.phase==='failed'||v.phase==='abort';
function bodyPanel(body,label,booster){
 let engines=(body?.engines??[]).filter(e=>booster?e.kind!=='MVac':true);if(booster)engines=mapOrder(engines).slice(0,9);
 return {label,speed:(body?.speed??NaN)*3.6,altitude:(body?.altitude??NaN)/1000,active:!!body,lost:!body,
  geometry:'view:'+engines.length,dots:engineDots(engines.length,15,15,engines.length>5?9:8).map(([x,y])=>[x,y,engines.length>5?2.4:3.2]),
  states:engines.map(e=>engineStatus(e.mode)),bars:null};}
export function viewTelemetry(view,def){const {booster,upper}=telemetryBodies(view),n=namesFor(def?.id);
 return [bodyPanel(booster,n.stages[0],true),bodyPanel(upper,n.stages[1],false)];}

// ---- Legacy flight input (dist/flight.js facade) ----
function legacyPanel(t,blank){
 const groups=[{n:t.engines,firing:t.firing,x:0}];t.sideEngines.forEach((n,i)=>groups.push({n,firing:t.sideFiring[i],x:i===0?-1:1}));
 const w=groups.length>1?74:30,dots=[],states=[];
 for(const g of groups){const cx=w/2+g.x*24,r=g.n>5?2.4:3.2;for(const [x,y] of engineDots(g.n,cx,15,g.n>5?9:8)){dots.push([x,y,r]);states.push(g.firing?'on':'off');}}
 return {label:t.label,speed:blank?NaN:t.speed,altitude:blank?NaN:t.altitude,active:t.active,lost:false,geometry:'legacy:'+groups.map(g=>g.n).join(','),width:w,dots,states,bars:{lox:t.lox,fuel:t.fuel,fuelName:t.fuelName}};}

const SVGNS='http://www.w3.org/2000/svg';
const fmtSpeed=v=>Number.isFinite(v)?Math.round(v).toLocaleString('en-US'):'—',fmtAlt=v=>Number.isFinite(v)?Math.max(0,v).toFixed(1):'—';

// One overlay for both inputs. The DOM is built once (pips and engine dots are rebuilt only when the
// vehicle layout changes); updates run at 10 Hz and write only text, classes and attributes that changed.
export class BroadcastHUD{
 constructor(root=document.body){
  const doc=this.doc=root.ownerDocument??document;
  if(!doc.getElementById?.('hud-style')){const st=doc.createElement('style');st.id='hud-style';st.textContent=CSS;(doc.head??root).appendChild(st);}
  const el=(tag,cls,parent,text)=>{const n=doc.createElement(tag);if(cls)n.className=cls;if(text!=null)n.textContent=text;parent.appendChild(n);return n;};
  this.el=doc.createElement('div');this.el.id='hud';this.el.setAttribute('aria-hidden','true');
  this.timeline=el('div','timeline',this.el);const row=el('div','row',this.el);
  const panel=cls=>{const p=el('div','panel '+cls,row),h=el('h4',null,p,''),kv=el('div','kv',p),cell=label=>{const d=el('div',null,kv),b=el('b',null,d,'—');el('small',null,d,label);return b;};
   const speed=cell('Speed km/h'),alt=cell('Altitude km'),eng=el('div','eng',p),svg=doc.createElementNS(SVGNS,'svg');svg.setAttribute('aria-hidden','true');eng.appendChild(svg);
   const bars=el('div','bars',eng),bar=()=>{const b=el('div','bar',bars),name=el('span',null,b,''),s=el('s',null,b),u=el('u',null,s);return {name,u};};
   return {root:p,title:h,kv,speed,alt,svg,bars,lox:bar(),fuel:bar(),geometry:'',circles:[]};};
  this.left=panel('left');const centre=el('div','centre',row);this.cap=el('div','caption',centre);this.clock=el('div','clock',centre,'');this.mission=el('div','mission',centre,'');this.right=panel('right');
  root.appendChild(this.el);this.written=new Map();this.memory={};this.lastDom=-Infinity;this.captionUntil=0;this.announced=new Set();this.frozen=null;this.pipKey='';this.pips=[];
  this.left.lox.name.textContent='LOX';this.right.lox.name.textContent='LOX';
 }
 text(n,v){if(this.written.get(n)!==v){n.textContent=v;this.written.set(n,v);}}
 cls(n,v){if(this.written.get(n)!==v){n.className=v;this.written.set(n,v);}}
 attr(n,k,v){const m=this.written.get(n)??{};if(typeof m!=='object'||m[k]!==v){n.setAttribute(k,v);this.written.set(n,{...(typeof m==='object'?m:{}),[k]:v});}}
 reset(mission){this.memory={};this.announced=new Set();this.frozen=null;this.text(this.mission,mission);this.cls(this.cap,'caption');this.show(false);}
 show(on){this.el.classList.toggle('on',on);}
 caption(text,alarm=false,seconds=4){this.text(this.cap,text);this.cls(this.cap,'caption show'+(alarm?' alarm':''));this.captionUntil=performance.now()+seconds*1000;}
 // f: a legacy flight state (with def) or a FlightView. Returns true when the DOM was refreshed.
 update(f,def,now=performance.now()){
  const view=isFlightView(f);if(view)this.memory.vehicleId=def?.id;
  const ms=view?viewMilestones(f,this.memory):milestones(f,this.memory),failure=view?viewFailed(f):!!f.failure;
  for(const m of ms)if(m.done&&!this.announced.has(m.id)){this.announced.add(m.id);this.caption(m.label);}
  if(failure&&!this.announced.has('anomaly')){this.announced.add('anomaly');this.caption('VEHICLE ANOMALY',true,8);}
  if(now-this.lastDom<100)return false;this.lastDom=now; /* 10 Hz DOM updates */
  if(now>this.captionUntil&&!failure)this.cls(this.cap,'caption');
  this.text(this.clock,formatClock(view?viewClock(f,this.memory):missionClock(f)));
  this.renderPips(ms);
  /* After an anomaly, telemetry holds its last values and is flagged lost, as broadcast data does. */
  const live=()=>view?viewTelemetry(f,def):[legacyPanel(stageTelemetry(f,def,0),!!f.separated),legacyPanel(stageTelemetry(f,def,1),false)];
  if(failure&&!this.frozen)this.frozen=live();
  const [a,b]=this.frozen??live();this.renderPanel(this.left,a);this.renderPanel(this.right,b);
  return true;
 }
 renderPips(ms){const key=ms.map(m=>m.id+'='+m.label).join('|');
  if(key!==this.pipKey){this.pipKey=key;while(this.timeline.firstChild)this.timeline.removeChild(this.timeline.firstChild);
   this.pips=ms.map(m=>{const d=this.doc.createElement('div');const s=this.doc.createElement('span');s.textContent=m.label;d.appendChild(s);d.appendChild(this.doc.createElement('i'));d.dataset.event=m.id;this.timeline.appendChild(d);this.written.delete(d);return d;});}
  let next=true;for(let i=0;i<ms.length;i++){const done=ms[i].done;this.cls(this.pips[i],'ms'+(done?' done':next?' next':''));if(!done)next=false;}}
 renderPanel(p,t){const frozen=!!this.frozen;
  this.text(p.title,t.label??'');this.text(p.speed,fmtSpeed(t.speed));this.text(p.alt,fmtAlt(t.altitude));
  this.cls(p.kv,'kv'+(frozen||t.lost?' lost':''));this.cls(p.root,'panel '+(p===this.left?'left':'right')+(!t.active&&!frozen?' dim':''));
  if(t.geometry!==p.geometry){p.geometry=t.geometry;while(p.svg.firstChild)p.svg.removeChild(p.svg.firstChild);const w=t.width??30;
   p.svg.setAttribute('width',String(w));p.svg.setAttribute('height','30');p.svg.setAttribute('viewBox',`0 0 ${w} 30`);
   p.pool??=[];p.circles=t.dots.map(([x,y,r],i)=>{const c=p.pool[i]??=this.doc.createElementNS(SVGNS,'circle');/* pooled: layout changes reuse dots */c.setAttribute('cx',x.toFixed(1));c.setAttribute('cy',y.toFixed(1));c.setAttribute('r',String(r));p.svg.appendChild(c);this.written.delete(c);return c;});}
  for(let i=0;i<p.circles.length;i++)this.attr(p.circles[i],'class',t.states[i]??'off');
  this.cls(p.bars,'bars'+(t.bars?'':' none'));
  if(t.bars){this.text(p.fuel.name,t.bars.fuelName);this.attr(p.lox.u,'style',`width:${(t.bars.lox*100).toFixed(1)}%`);this.attr(p.fuel.u,'style',`width:${(t.bars.fuel*100).toFixed(1)}%`);}}
}

// Fictional mission designation (vehicle + flight number from the launch seed): never a real mission name.
export function missionName(def,seed=0){return `${(def?.name??'Vehicle').toUpperCase()} · FLIGHT ${1+Math.abs(seed|0)%97}`;}
