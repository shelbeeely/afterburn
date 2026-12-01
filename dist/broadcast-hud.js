// Broadcast telemetry overlay: mission timer and name (bottom centre), first-stage/booster telemetry
// (bottom left), upper-stage telemetry (bottom right), a thin milestone timeline above them, and
// status captions. Everything is read from the simulation state; milestones confirm only when the
// event actually happens (an engine shutting down, a stage separating), so a failure never leaves
// the overlay announcing a successful flight. Layout follows common launch-broadcast practice; it is
// not a copy of any operator's graphics.

const D2R=Math.PI/180;
// Labels per vehicle family. Only simulated events appear (no fairing or booster-return events).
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
  const remaining=frac>.001?f.loadTime*(1-frac)/frac:null;return {sign:'-',seconds:remaining};}
 return {sign:'+',seconds:f.time};
}
export function formatClock({sign,seconds}){if(seconds==null)return 'T−  --:--:--';const s=Math.max(0,Math.floor(seconds)),h=Math.floor(s/3600),m=Math.floor(s/60)%60,x=s%60,p=v=>String(v).padStart(2,'0');return 'T'+(sign==='-'?'−':'+')+' '+p(h)+':'+p(m)+':'+p(x);}

const CSS=`#hud{position:fixed;left:0;right:0;bottom:0;pointer-events:none;font:600 11px/1.15 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;color:#e9eef5;letter-spacing:.06em;text-transform:uppercase;padding:0 max(10px,env(safe-area-inset-left)) max(10px,env(safe-area-inset-bottom));opacity:0;transition:opacity .8s}
#hud.on{opacity:1}#hud .row{display:grid;grid-template-columns:1fr auto 1fr;align-items:end;gap:8px}
#hud .timeline{position:relative;height:22px;margin:0 4px 6px;display:flex;justify-content:space-between;align-items:center}
#hud .timeline:before{content:'';position:absolute;left:0;right:0;top:50%;height:1px;background:#ffffff40}
#hud .ms{position:relative;display:flex;flex-direction:column;align-items:center;gap:3px;font-size:8.5px;color:#ffffff70;text-shadow:0 1px 2px #000}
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
#hud .timeline{margin:0 26px 6px}
@media(max-width:620px){#hud .row{grid-template-columns:1fr 1fr;grid-template-areas:'c c' 'l r';row-gap:6px}#hud .centre{grid-area:c}#hud .panel.left{grid-area:l}#hud .panel.right{grid-area:r}#hud .kv b{font-size:13px}#hud .clock{font-size:19px}#hud .ms span{font-size:7.5px}#hud .panel{padding:6px 7px}#hud .caption{bottom:calc(100% + 4px)}}`;

// Engine layout as SVG dots: a ring plus centre for 9 (Falcon octaweb), cross for 5, square for 4,
// triangle for 3, single for 1; side boosters as extra clusters.
function engineDots(count,cx,cy,r){
 if(count===1)return [[cx,cy]];if(count===9)return [[cx,cy],...Array.from({length:8},(_,i)=>[cx+Math.cos(i/8*2*Math.PI)*r,cy+Math.sin(i/8*2*Math.PI)*r])];
 if(count===5)return [[cx,cy],[cx-r,cy-r],[cx+r,cy-r],[cx-r,cy+r],[cx+r,cy+r]];if(count===4)return [[cx-r*.7,cy-r*.7],[cx+r*.7,cy-r*.7],[cx-r*.7,cy+r*.7],[cx+r*.7,cy+r*.7]];
 if(count===3)return [[cx,cy-r*.8],[cx-r*.8,cy+r*.5],[cx+r*.8,cy+r*.5]];return Array.from({length:count},(_,i)=>[cx+Math.cos(i/count*2*Math.PI)*r,cy+Math.sin(i/count*2*Math.PI)*r]);
}
function engineSVG(t){
 const groups=[{n:t.engines,firing:t.firing,x:0}];t.sideEngines.forEach((n,i)=>groups.push({n,firing:t.sideFiring[i],x:i===0?-1:1}));
 const w=groups.length>1?74:30,h=30;let dots='';
 for(const g of groups){const cx=w/2+g.x*24,dot=g.n>5?2.4:3.2;for(const [x,y] of engineDots(g.n,cx,h/2,g.n>5?9:8))dots+=`<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="${dot}" fill="${g.firing?'#ffd59a':'none'}" stroke="${g.firing?'#ffe7c4':'#ffffff60'}" stroke-width="1"/>`;}
 return `<svg width="${w}" height="${h}" viewBox="0 0 ${w} ${h}" aria-hidden="true">${dots}</svg>`;
}
function panelHTML(t,lost){
 return `<h4>${t.label}</h4><div class="kv${lost?' lost':''}"><div><b>${Math.round(t.speed).toLocaleString('en-US')}</b><small>Speed km/h</small></div><div><b>${t.altitude.toFixed(1)}</b><small>Altitude km</small></div></div>
 <div class="eng">${engineSVG(t)}<div class="bars"><div class="bar">LOX<s><u style="width:${(t.lox*100).toFixed(1)}%"></u></s></div><div class="bar">${t.fuelName}<s><u style="width:${(t.fuel*100).toFixed(1)}%"></u></s></div></div></div>`;
}

export class BroadcastHUD{
 constructor(root=document.body){
  if(!document.getElementById('hud-style')){const st=document.createElement('style');st.id='hud-style';st.textContent=CSS;document.head.appendChild(st);}
  this.el=document.createElement('div');this.el.id='hud';this.el.setAttribute('aria-hidden','true');
  this.el.innerHTML='<div class="timeline"></div><div class="row"><div class="panel left"></div><div class="centre"><div class="caption"></div><div class="clock"></div><div class="mission"></div></div><div class="panel right"></div></div>';
  root.appendChild(this.el);this.q=k=>this.el.querySelector(k);this.memory={};this.lastDom=0;this.captionUntil=0;this.announced=new Set();this.frozen=null;
 }
 reset(mission){this.memory={};this.announced=new Set();this.frozen=null;this.q('.mission').textContent=mission;this.q('.caption').className='caption';this.show(false);}
 show(on){this.el.classList.toggle('on',on);}
 caption(text,alarm=false,seconds=4){const c=this.q('.caption');c.textContent=text;c.className='caption show'+(alarm?' alarm':'');this.captionUntil=performance.now()+seconds*1000;}
 update(f,def,now=performance.now()){
  const ms=milestones(f,this.memory);
  for(const m of ms)if(m.done&&!this.announced.has(m.id)){this.announced.add(m.id);this.caption(m.label==='LIFTOFF'?'LIFTOFF':m.label);}
  if(f.failure&&!this.announced.has('anomaly')){this.announced.add('anomaly');this.caption('VEHICLE ANOMALY',true,8);}
  if(now-this.lastDom<100)return;this.lastDom=now; /* 10 Hz DOM updates */
  if(now>this.captionUntil&&!f.failure)this.q('.caption').className='caption';
  this.q('.clock').textContent=formatClock(missionClock(f));
  this.q('.timeline').innerHTML=ms.map(m=>`<div class="ms${m.done?' done':''}"><span>${m.label}</span><i></i></div>`).join('');
  /* After an anomaly, telemetry holds its last values and is flagged lost, as broadcast data does. */
  if(f.failure&&!this.frozen)this.frozen={a:stageTelemetry(f,def,0),b:stageTelemetry(f,def,1)};
  const a=this.frozen?.a??stageTelemetry(f,def,0),b=this.frozen?.b??stageTelemetry(f,def,1);
  const left=this.q('.panel.left'),right=this.q('.panel.right');
  left.innerHTML=panelHTML(a,!!this.frozen);right.innerHTML=panelHTML(b,!!this.frozen);
  left.classList.toggle('dim',!a.active&&!this.frozen);right.classList.toggle('dim',!b.active&&!this.frozen);
  if(f.separated&&!this.frozen){/* the booster is no longer the vehicle being tracked */left.querySelector('.kv').innerHTML='<div><b>—</b><small>Speed km/h</small></div><div><b>—</b><small>Altitude km</small></div>';}
 }
}

// Fictional mission designation (vehicle + flight number from the launch seed): never a real mission name.
export function missionName(def,seed=0){return `${(def?.name??'Vehicle').toUpperCase()} · FLIGHT ${1+Math.abs(seed|0)%97}`;}
