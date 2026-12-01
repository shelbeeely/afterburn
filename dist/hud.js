/* Telemetry HUD: a minimal broadcast-style DOM overlay read from the FlightView snapshot.
   T-clock and mission phase, booster and upper-stage telemetry blocks (speed km/h, altitude km, each from its
   own body; before separation both read the stack), a timeline strip of event pips, and a 9-engine status map
   from the booster's EngineViews. Original generic design: no operator branding, logos or typefaces.
   The DOM is built once in createHud(); update() is throttled to 10 Hz and only writes textContent/classes that
   changed, so it never creates elements or forces layout per frame. It never feeds back into the simulation.

   FlightView = {time, tMinus, phase, bodies:[{id, role, altitude (m), speed (m/s), engines:[{id, kind, mode,
     position}]}], events:[{type, time} | string]}
   Clock: tMinus > 0 shows T-; otherwise T+ is -tMinus when tMinus is a number, else time since the 'liftoff'
   event, else blank. */

const INTERVAL_MS=100;
/* Timeline pips in flight order; aliases are mission/recovery event types that confirm the pip. */
export const PIPS=[
  {id:'max-q',label:'MAX-Q',events:['max-q','maxq']},
  {id:'meco',label:'MECO',events:['meco','booster-cutoff']},
  {id:'separation',label:'STAGE SEP',events:['separation','stage-separation']},
  {id:'ses-1',label:'SES-1',events:['ses-1','upper-ignition']},
  {id:'fairing',label:'FAIRING',events:['fairing-separation','fairing-sep']},
  {id:'seco',label:'SECO',events:['seco-1','upper-cutoff','seco']},
  {id:'payload',label:'PAYLOAD',events:['payload-separation','payload-sep']},
  {id:'entry',label:'ENTRY',events:['entry-burn','entry','entry-burn-start']},
  {id:'landing',label:'LANDING',events:['landed','landing','touchdown']}
];
const PIP_OF=new Map();for(const p of PIPS)for(const e of p.events)PIP_OF.set(e,p.id);
const PHASES={countdown:'COUNTDOWN',terminal:'TERMINAL COUNT',hold:'HOLD',abort:'ABORT',ascent:'ASCENT','max-q':'MAX-Q',
  meco:'MECO',separation:'STAGE SEPARATION','second-stage':'SECOND STAGE','parking-coast':'COAST','second-burn':'SECOND BURN',
  'final-coast':'COAST','payload-hold':'PAYLOAD HOLD','payload-separation':'PAYLOAD SEPARATION',complete:'MISSION COMPLETE',
  boostback:'BOOSTBACK','entry-burn':'ENTRY BURN','landing-burn':'LANDING BURN',landed:'LANDED',failed:'ANOMALY'};
const RUNNING=new Set(['ignition','spinup','mainstage']);

export function phaseLabel(phase){if(!phase)return '';return PHASES[phase]??String(phase).replace(/[-_]+/g,' ').toUpperCase();}
const pad2=n=>String(n).padStart(2,'0');
export function formatClock(seconds,minus){if(!Number.isFinite(seconds))return '';const s=Math.floor(Math.abs(seconds)),h=Math.floor(s/3600),m=Math.floor(s/60)%60;
  return (minus?'T−':'T+')+pad2(h)+':'+pad2(m)+':'+pad2(s%60);}
const group=n=>String(n).replace(/\B(?=(\d{3})+(?!\d))/g,' ');
export const formatSpeed=ms=>Number.isFinite(ms)?group(Math.round(Math.abs(ms)*3.6)):'—';
export const formatAltitude=m=>Number.isFinite(m)?(Math.max(0,m)/1000).toFixed(1):'—';
export function engineStatus(mode){return mode==='failed'?'failed':RUNNING.has(mode)?'running':'off';}
const eventType=e=>typeof e==='string'?e:(e?.type??e?.id??e?.name??null);

/* Booster/upper bodies: own roles after separation, the stack before it. */
export function telemetryBodies(view){let stack=null,booster=null,upper=null;
  for(const b of view?.bodies??[]){if(b.role==='stack')stack??=b;else if(b.role==='booster')booster??=b;else if(b.role==='upper')upper??=b;}
  return {booster:booster??stack,upper:upper??stack,stacked:!booster&&!upper&&!!stack};}

/* Booster engines in map order: centre first (smallest radius), then the ring by angle. */
function boosterEngines(body){const list=(body?.engines??[]).filter(e=>e.kind!=='MVac');return list.length>9?mapOrder(list).slice(0,9):list;}
function mapOrder(engines){const r=e=>Math.hypot(e.position?.[0]??0,e.position?.[2]??0),a=e=>Math.atan2(e.position?.[2]??0,e.position?.[0]??0);
  const sorted=[...engines].sort((x,y)=>r(x)-r(y));const centre=sorted.shift();sorted.sort((x,y)=>a(x)-a(y));return centre?[centre,...sorted]:[];}

export function createHud(root,{now=()=>globalThis.performance?.now?.()??Date.now()}={}){
  const doc=root.ownerDocument??globalThis.document;
  const el=(tag,cls,parent,text)=>{const n=doc.createElement(tag);if(cls)n.className=cls;if(text!=null)n.textContent=text;parent.appendChild(n);return n;};
  root.classList.add('tlm');root.setAttribute('aria-hidden','false');
  /* Clock and phase */
  const head=el('div','tlm-head',root),clock=el('div','tlm-clock',head,''),phase=el('div','tlm-phase',head,'');
  /* Timeline */
  const line=el('ol','tlm-line',root);line.setAttribute('aria-label','Mission events');
  const pips=PIPS.map(p=>{const li=el('li','tlm-pip',line);li.dataset.event=p.id;el('span','tlm-dot',li);el('span','tlm-pip-label',li,p.label);return li;});
  /* Telemetry blocks */
  const block=(cls,title)=>{const b=el('section','tlm-block '+cls,root);b.setAttribute('aria-label',title+' telemetry');el('h2','tlm-title',b,title);
    const row=(label,unit)=>{const r=el('div','tlm-row',b);el('span','tlm-label',r,label);const v=el('span','tlm-value',r,'—');el('span','tlm-unit',r,unit);return v;};
    return {root:b,speed:row('SPEED','km/h'),altitude:row('ALTITUDE','km')};};
  const booster=block('tlm-booster','BOOSTER'),upper=block('tlm-upper','UPPER STAGE');
  const map=el('div','tlm-engines',booster.root);map.setAttribute('role','img');map.setAttribute('aria-label','Booster engines');
  const dots=Array.from({length:9},(_,i)=>{const d=el('span','tlm-eng off',map);d.dataset.slot=String(i);return d;});

  /* Cached last-written values so unchanged nodes are never touched. */
  const written=new Map();
  const setText=(node,text)=>{if(written.get(node)!==text){node.textContent=text;written.set(node,text);}};
  const setClass=(node,cls)=>{if(written.get(node)!==cls){node.className=cls;written.set(node,cls);}};
  const setLabel=(node,text)=>{const k='aria:'+text;if(written.get(node)!==k){node.setAttribute('aria-label',text);written.set(node,k);}};

  let last=-Infinity,visible=true,disposed=false,seenList=null,seenLen=0,liftoff=null,engineSlots=null,engineKey='';
  const done=new Set();
  function scanEvents(events){if(!Array.isArray(events))return;
    let i=events===seenList&&events.length>=seenLen?seenLen:0;
    for(;i<events.length;i++){const e=events[i],t=eventType(e);if(t==='liftoff'&&liftoff==null)liftoff=e?.time??null;const p=PIP_OF.get(t);if(p)done.add(p);}
    seenList=events;seenLen=events.length;}

  function clockText(view){const tm=view.tMinus;
    if(typeof tm==='number'&&Number.isFinite(tm))return tm>0?formatClock(tm,true):formatClock(-tm,false);
    if(liftoff!=null&&Number.isFinite(view.time))return formatClock(Math.max(0,view.time-liftoff),false);return '';}

  function render(view){
    setText(clock,clockText(view));setText(phase,phaseLabel(view.phase));
    const failed=view.phase==='failed'||view.phase==='abort';
    let next=true;for(let i=0;i<PIPS.length;i++){const d=done.has(PIPS[i].id);
      setClass(pips[i],'tlm-pip'+(d?' done':next&&!failed?' next':''));if(!d)next=false;}
    const {booster:b,upper:u,stacked}=telemetryBodies(view);
    setText(booster.speed,formatSpeed(b?.speed));setText(booster.altitude,formatAltitude(b?.altitude));
    setText(upper.speed,formatSpeed(u?.speed));setText(upper.altitude,formatAltitude(u?.altitude));
    setClass(booster.root,'tlm-block tlm-booster'+(b?'':' lost')+(stacked?' stacked':''));
    setClass(upper.root,'tlm-block tlm-upper'+(u?'':' lost')+(stacked?' stacked':''));
    const engines=boosterEngines(b);const key=engines.map(e=>e.id).join('|');
    if(key!==engineKey){engineKey=key;engineSlots=mapOrder(engines).map(e=>e.id);}
    const byId=new Map(engines.map(e=>[e.id,e]));let run=0,fail=0;
    for(let i=0;i<9;i++){const e=engineSlots?.[i]!=null?byId.get(engineSlots[i]):null,s=e?engineStatus(e.mode):'none';
      if(s==='running')run++;else if(s==='failed')fail++;setClass(dots[i],'tlm-eng '+s);}
    setLabel(map,`Booster engines: ${run} running, ${fail} failed, ${engines.length-run-fail} off`);
  }

  return {
    root,
    /* Returns true when the DOM was refreshed (at most every 100 ms unless force). */
    update(view,{force=false}={}){if(disposed||!view)return false;scanEvents(view.events);
      const t=now();if(!force&&t-last<INTERVAL_MS)return false;last=t;if(!visible)return false;render(view);return true;},
    setVisible(on){visible=!!on;root.hidden=!visible;root.setAttribute('aria-hidden',visible?'false':'true');if(visible)last=-Infinity;},
    /* Clears event pips and the clock reference for a fresh flight. */
    reset(){done.clear();liftoff=null;seenList=null;seenLen=0;last=-Infinity;engineKey='';engineSlots=null;},
    dispose(){disposed=true;while(root.firstChild)root.removeChild(root.firstChild);root.classList.remove('tlm');written.clear();}
  };
}
