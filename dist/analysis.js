/* Analysis panel (Phase 8): pause / single-step / time scale on the fixed-step SimClock, a timeline
   scrubber that asks the host to re-simulate deterministically, canvas-2D strip charts read from the
   telemetry Recorder, and CSV / JSON export. Hidden by default; opens with ?analysis=1, the A key or a
   long-press on an element the host attaches. Plots redraw only while open, at most ~5 Hz, into reused
   canvases and typed arrays. The panel never writes sim state other than through the SimClock API and
   the host's resimulate() callback. */

export const TIME_SCALES=Object.freeze([.25,.5,1,2,4,8]);
/* Okabe-Ito colour-blind-safe palette (ordered for contrast on the dark panel); every series after the
   first also gets its own dash pattern so bodies stay distinguishable without colour. */
export const SERIES_COLORS=Object.freeze(['#56B4E9','#E69F00','#009E73','#CC79A7','#F0E442','#D55E00']);
const DASHES=[[],[6,3],[2,3],[8,3,2,3],[1,2],[10,4]];
export const PLOTS=Object.freeze([
{channel:'altitude',label:'Altitude',unit:'km',scale:1e-3},
{channel:'speed',label:'Speed',unit:'m/s',scale:1},
{channel:'qbar',label:'Dynamic pressure',short:'q-bar',unit:'kPa',scale:1e-3},
{channel:'mach',label:'Mach',unit:'',scale:1},
{channel:'mass',label:'Mass',unit:'t',scale:1e-3},
{channel:'throttle',label:'Throttle',unit:'%',scale:100},
{channel:'pitch',label:'Pitch',unit:'deg',scale:1},
{channel:'attitudeError',label:'Attitude error',short:'Att. error',unit:'deg',scale:1},
{channel:'propellant',label:'Propellant',short:'Prop.',unit:'t',scale:1e-3}]);
const DEFAULT_LABELS={vehicle:'Vehicle / upper stage',stage0:'Booster',booster:'Booster',upper:'Upper stage'};
const REDRAW_MS=200;
const CSS=`.ab-an{position:fixed;z-index:60;right:0;top:0;bottom:0;width:min(440px,100vw);box-sizing:border-box;overflow:auto;padding:12px 16px 16px;background:#071019ee;color:#d9e7f3;font:13px/1.4 system-ui,sans-serif;border-left:1px solid #1d3346}
.ab-an[hidden]{display:none}
.ab-an h2{font-size:14px;margin:0;font-weight:600;letter-spacing:.02em}
.ab-an .ab-an-head{display:flex;align-items:center;justify-content:space-between;margin-bottom:8px}
.ab-an .ab-an-row{display:flex;flex-wrap:wrap;align-items:center;gap:6px;margin:6px 0}
.ab-an button,.ab-an select{font:inherit;color:inherit;background:#12273a;border:1px solid #2a4660;border-radius:8px;padding:6px 10px;min-height:32px}
.ab-an button:focus-visible,.ab-an select:focus-visible,.ab-an input:focus-visible{outline:2px solid #56B4E9;outline-offset:1px}
.ab-an button:disabled{opacity:.5}
.ab-an input[type=range]{accent-color:#56B4E9;flex:1;min-width:0;width:100%}
.ab-an .ab-an-time{font-variant-numeric:tabular-nums;min-width:7.5em;text-align:right}
.ab-an .ab-an-status{min-height:1.4em;color:#9fb6c9;font-size:12px}
.ab-an .ab-an-legend{display:flex;flex-wrap:wrap;gap:4px 14px;margin:6px 0;font-size:12px}
.ab-an .ab-an-legend span{display:inline-flex;align-items:center;gap:6px}
.ab-an .ab-an-legend canvas{width:26px;height:8px}
.ab-an .ab-an-plots{display:grid;grid-template-columns:1fr;gap:6px}
.ab-an .ab-an-plots canvas{display:block;width:100%;height:92px;background:#0a1824;border-radius:6px}
.ab-an .ab-an-note{color:#7f97ab;font-size:11px;margin-top:8px}
@media (max-width:600px){.ab-an{top:auto;left:0;width:100vw;max-height:72vh;border-left:0;border-top:1px solid #1d3346;border-radius:12px 12px 0 0;padding:10px 16px 16px}.ab-an .ab-an-plots{grid-template-columns:1fr 1fr}.ab-an .ab-an-plots canvas{height:84px}}`;

function isTyping(target){if(!target)return false;if(target.isContentEditable)return true;const tag=(target.tagName||'').toUpperCase();if(tag==='TEXTAREA'||tag==='SELECT')return true;if(tag==='INPUT'){const type=(target.type||'text').toLowerCase();return !['range','checkbox','radio','button','submit','reset'].includes(type);}return false;}
const fmtTime=t=>`T+${(Number.isFinite(t)?t:0).toFixed(1)} s`;
function fmtValue(v){if(!Number.isFinite(v))return '—';const a=Math.abs(v);return a>=1000?v.toFixed(0):a>=100?v.toFixed(1):a>=1?v.toFixed(2):v.toFixed(3);}

export function bodyLabel(id,labels){return labels?.[id]??DEFAULT_LABELS[id]??id;}

/* Default download: the same Blob + anchor approach as diagnostics.js. */
export function downloadText(doc,name,text,type){const a=doc.createElement('a'),url=URL.createObjectURL(new Blob([text],{type}));a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}

export function createAnalysis({root,clock,recorder,resimulate,meta={},labels=meta.bodyLabels,time=null,document:doc=globalThis.document,window:win=globalThis.window??globalThis,search=globalThis.location?.search??'',download=null,timers=globalThis}={}){
if(!doc?.createElement)throw new Error('createAnalysis needs a document');
root=root??doc.body;
const getClock=()=>typeof clock==='function'?clock():clock,getRecorder=()=>typeof recorder==='function'?recorder():recorder;
const el=(tag,props={},attrs={})=>{const e=doc.createElement(tag);Object.assign(e,props);for(const k in attrs)e.setAttribute(k,attrs[k]);return e;};
const style=el('style',{textContent:CSS});
const panel=el('section',{className:'ab-an',hidden:true},{role:'region','aria-label':'Flight analysis'});
const head=el('div',{className:'ab-an-head'}),title=el('h2',{textContent:'Analysis'}),closeBtn=el('button',{type:'button',textContent:'Close'},{'aria-label':'Close analysis panel'});head.append(title,closeBtn);
const playBtn=el('button',{type:'button'},{'aria-keyshortcuts':'Space'}),stepBtn=el('button',{type:'button',textContent:'Step'},{'aria-label':'Single step one physics tick','aria-keyshortcuts':'.'});
const scaleLabel=el('label',{textContent:'Speed '}),scaleSel=el('select',{},{'aria-label':'Simulation time scale'});
for(const k of TIME_SCALES){const o=el('option',{value:String(k),textContent:(k===.25?'¼':k===.5?'½':String(k))+'×'});scaleSel.append(o);}scaleLabel.append(scaleSel);
const controls=el('div',{className:'ab-an-row'});controls.append(playBtn,stepBtn,scaleLabel);
const timeline=el('input',{type:'range',min:'0',max:'1',step:'0.1',value:'0'},{'aria-label':'Timeline: seek to mission time'}),timeOut=el('output',{className:'ab-an-time',textContent:fmtTime(0)},{'aria-live':'off'});
const scrub=el('div',{className:'ab-an-row'});scrub.append(timeline,timeOut);
const status=el('div',{className:'ab-an-status'},{role:'status','aria-live':'polite'});
const legend=el('div',{className:'ab-an-legend'},{'aria-label':'Plot legend'});
const plotsBox=el('div',{className:'ab-an-plots'});
const csvBtn=el('button',{type:'button',textContent:'Export CSV'},{'aria-label':'Download telemetry as CSV, one file per body'}),jsonBtn=el('button',{type:'button',textContent:'Export JSON'},{'aria-label':'Download events, seed and options as JSON'});
const exportRow=el('div',{className:'ab-an-row'});exportRow.append(csvBtn,jsonBtn);
const note=el('div',{className:'ab-an-note',textContent:'Reduced-order model with illustrative constants; not measured vehicle data.'});
panel.append(head,controls,scrub,status,legend,plotsBox,exportRow,note);
root.append(style,panel);

/* One reused canvas per plot; per-body scratch buffers grow only when the recorder capacity grows. */
const plots=PLOTS.map(p=>{const c=el('canvas',{width:320,height:92},{role:'img','aria-label':`${p.label} versus time for every tracked body`});plotsBox.append(c);return {...p,canvas:c,ctx:c.getContext?.('2d')??null};});
const scratch=new Map(),counts=[];
function buffers(slot,n){let b=scratch.get(slot);if(!b||b.t.length<n){b={t:new Float64Array(Math.max(n,256)),v:new Float64Array(Math.max(n,256))};scratch.set(slot,b);}return b;}
/* Oldest-first read into reused arrays. Reads the ring buffer directly when the Recorder exposes its
   tracks (no allocation); otherwise falls back to the public series() API. */
function readInto(rec,id,channel,out){const tr=rec.tracks?.get?.(id),chans=rec.channels;if(tr&&tr.data&&Array.isArray(chans)){const c=chans.indexOf(channel);if(c<0)return 0;const n=chans.length,cap=rec.capacity,start=(tr.head-tr.count+cap)%cap,add=channel==='time'?(rec.epoch??0):0;for(let i=0;i<tr.count;i++)out[i]=tr.data[((start+i)%cap)*n+c]+add;return tr.count;}const s=rec.series(id,channel);out.set(s.subarray?s.subarray(0,Math.min(s.length,out.length)):s);return Math.min(s.length,out.length);}
function trackCount(rec,id){const tr=rec.tracks?.get?.(id);return tr?tr.count:rec.series(id,'time').length;}
function bodies(rec){return rec?.tracks?[...rec.tracks.keys()]:[];}

let open=false,timer=null,horizon=Number(meta.duration)||0,cursor=null,seeking=null,queued=null,legendKey='',disposed=false;
const listeners=[];
const on=(target,type,fn,opts)=>{target?.addEventListener?.(type,fn,opts);listeners.push([target,type,fn,opts]);};

function nowTime(rec){if(typeof time==='function'){const t=time();if(Number.isFinite(t))return t;}let latest=0;for(const id of bodies(rec)){const tr=rec.tracks.get(id);if(tr?.count&&Number.isFinite(tr.last))latest=Math.max(latest,tr.last);}return latest;}
function syncControls(){const c=getClock();const paused=!!c?.paused;playBtn.textContent=paused?'Play':'Pause';playBtn.setAttribute('aria-label',paused?'Resume simulation':'Pause simulation');playBtn.setAttribute('aria-pressed',paused?'true':'false');if(c&&String(c.timeScale)!==scaleSel.value)scaleSel.value=String(c.timeScale);}
function syncLegend(ids){const key=ids.join('|');if(key===legendKey)return;legendKey=key;legend.textContent='';ids.forEach((id,i)=>{const item=el('span'),sw=el('canvas',{width:26,height:8},{'aria-hidden':'true'}),ctx=sw.getContext?.('2d');if(ctx){ctx.strokeStyle=SERIES_COLORS[i%SERIES_COLORS.length];ctx.lineWidth=2;ctx.setLineDash?.(DASHES[i%DASHES.length]);ctx.beginPath();ctx.moveTo(0,4);ctx.lineTo(26,4);ctx.stroke();}item.append(sw,doc.createTextNode?doc.createTextNode(bodyLabel(id,labels)):bodyLabel(id,labels));legend.append(item);});}

function drawPlot(p,rec,ids,counts,t0,t1){const ctx=p.ctx;if(!ctx)return;const c=p.canvas,dpr=win.devicePixelRatio||1,cw=c.clientWidth|0,ch=c.clientHeight|0;if(cw>0&&ch>0){const w=Math.round(cw*dpr),h=Math.round(ch*dpr);if(c.width!==w)c.width=w;if(c.height!==h)c.height=h;}
const W=c.width,H=c.height,s=W/(cw>0?cw:W),padL=4*s,padR=4*s,padT=16*s,padB=4*s;
ctx.setTransform?.(1,0,0,1,0,0);ctx.clearRect(0,0,W,H);
/* Shared y range over every body, finite values only. */
let lo=Infinity,hi=-Infinity;
for(let b=0;b<ids.length;b++){const m=counts[b];if(!m)continue;const buf=scratch.get(b);readInto(rec,ids[b],p.channel,buf.v);for(let i=0;i<m;i++){const v=buf.v[i]*p.scale;if(Number.isFinite(v)){if(v<lo)lo=v;if(v>hi)hi=v;}}}
if(!(hi>=lo)){lo=0;hi=1;}if(hi-lo<1e-9){const d=Math.abs(hi)*.05||1;lo-=d;hi+=d;}const pad=(hi-lo)*.06;lo-=pad;hi+=pad;
const x=t=>padL+(t-t0)/(t1-t0||1)*(W-padL-padR),y=v=>padT+(1-(v-lo)/(hi-lo))*(H-padT-padB);
ctx.strokeStyle='#1d3346';ctx.lineWidth=1*s;ctx.setLineDash?.(DASHES[0]);ctx.beginPath();for(let k=0;k<=2;k++){const yy=padT+k*(H-padT-padB)/2;ctx.moveTo(padL,yy);ctx.lineTo(W-padR,yy);}ctx.stroke();
if(lo<0&&hi>0){ctx.strokeStyle='#2e4c66';ctx.beginPath();ctx.moveTo(padL,y(0));ctx.lineTo(W-padR,y(0));ctx.stroke();}
const maxPts=Math.max(2,Math.floor((W-padL-padR)*1.5));
for(let b=0;b<ids.length;b++){const buf=scratch.get(b),m=counts[b];if(!buf||!m)continue;ctx.strokeStyle=SERIES_COLORS[b%SERIES_COLORS.length];ctx.lineWidth=1.6*s;ctx.setLineDash?.(DASHES[b%DASHES.length].length?DASHES[b%DASHES.length].map(d=>d*s):DASHES[0]);ctx.beginPath();let pen=false;const stride=Math.max(1,Math.ceil(m/maxPts));for(let i=0;i<m;i+=stride){const v=buf.v[i]*p.scale,t=buf.t[i];if(!Number.isFinite(v)||!Number.isFinite(t)){pen=false;continue;}const px=x(t),py=y(v);if(pen)ctx.lineTo(px,py);else{ctx.moveTo(px,py);pen=true;}}if(stride>1&&m>0){const i=m-1,v=buf.v[i]*p.scale;if(pen&&Number.isFinite(v))ctx.lineTo(x(buf.t[i]),y(v));}ctx.stroke();}
ctx.setLineDash?.(DASHES[0]);
if(cursor!==null&&cursor>=t0&&cursor<=t1){ctx.strokeStyle='#d9e7f399';ctx.lineWidth=1*s;ctx.beginPath();ctx.moveTo(x(cursor),padT);ctx.lineTo(x(cursor),H-padB);ctx.stroke();}
ctx.font=`${Math.round(11*s)}px system-ui,sans-serif`;ctx.textBaseline='top';ctx.fillStyle='#d9e7f3';ctx.textAlign='left';
/* Fit title + range on one line: fall back to the short title, then drop the range text. */
const range=`${fmtValue(lo+pad)} – ${fmtValue(hi-pad)}`,room=W-padL-padR-12*s,mw=t=>ctx.measureText?.(t)?.width??0;let title=p.unit?`${p.label} (${p.unit})`:p.label;if(p.short&&mw(title)+mw(range)>room)title=p.unit?`${p.short} (${p.unit})`:p.short;ctx.fillText(title,padL+2*s,2*s);
if(mw(title)+mw(range)<=room){ctx.textAlign='right';ctx.fillStyle='#7f97ab';ctx.fillText(range,W-padR-2*s,2*s);}}

function redraw(){if(!open||disposed)return false;const rec=getRecorder();syncControls();if(!rec)return false;const ids=bodies(rec);syncLegend(ids);
let t0=Infinity,t1=-Infinity;counts.length=ids.length;for(let b=0;b<ids.length;b++){const buf=buffers(b,trackCount(rec,ids[b])),m=readInto(rec,ids[b],'time',buf.t);counts[b]=m;if(m){if(buf.t[0]<t0)t0=buf.t[0];if(buf.t[m-1]>t1)t1=buf.t[m-1];}}
if(!(t1>t0)){t0=0;t1=Math.max(1,t1>0?t1:1);}
const now=nowTime(rec);horizon=Math.max(horizon,t1,now);timeline.max=String(Math.max(.1,horizon));if(seeking===null&&!timeline.__dragging){timeline.value=String(now);timeOut.textContent=fmtTime(now);}
for(const p of plots)drawPlot(p,rec,ids,counts,t0,t1);return true;}

function startTimer(){if(timer===null&&timers.setInterval)timer=timers.setInterval(()=>{if(!doc.hidden)redraw();},REDRAW_MS);}
function stopTimer(){if(timer!==null){timers.clearInterval?.(timer);timer=null;}}
function setOpen(v){if(disposed)return open;v=!!v;if(v===open)return open;open=v;panel.hidden=!v;if(v){redraw();startTimer();}else stopTimer();return open;}

function togglePause(){const c=getClock();if(!c)return;c.toggle?c.toggle():(c.paused?c.resume():c.pause());syncControls();}
function step(n=1){const c=getClock();if(!c)return;if(!c.paused)c.pause();c.stepOnce(n);syncControls();}
function setTimeScale(k){const c=getClock();if(!c)return;c.setTimeScale(Number(k));syncControls();}

function clampTime(t){const max=Math.max(Number(meta.duration)||0,horizon);t=Number(t);if(!Number.isFinite(t))t=0;return Math.min(Math.max(0,t),max);}
async function runSeek(t){seeking=t;cursor=t;timeline.disabled=true;status.textContent=`Re-simulating to ${fmtTime(t)}…`;const progress=f=>{if(Number.isFinite(f))status.textContent=`Re-simulating to ${fmtTime(t)}… ${Math.round(Math.min(1,Math.max(0,f))*100)}%`;};
try{await resimulate?.(t,progress);status.textContent=`At ${fmtTime(t)}`;}catch(err){status.textContent=`Seek failed: ${err?.message??err}`;}
finally{seeking=null;timeline.disabled=false;timeline.value=String(t);timeOut.textContent=fmtTime(t);}
if(queued!==null){const next=queued;queued=null;return runSeek(next);}redraw();return t;}
function seek(t){const target=clampTime(t);if(seeking!==null){queued=target;return Promise.resolve(target);}return runSeek(target);}

function exportCSV(){const rec=getRecorder();if(!rec)return [];const stem=meta.filePrefix??`afterburn-${meta.seed??'flight'}`,files=[];for(const id of bodies(rec)){const name=`${stem}-${id}.csv`,text=rec.toCSV(id);files.push({name,text});(download??((n,x,ty)=>downloadText(doc,n,x,ty)))(name,text,'text/csv');}return files;}
function exportJSON(){const rec=getRecorder();if(!rec)return null;const stem=meta.filePrefix??`afterburn-${meta.seed??'flight'}`,name=`${stem}.json`,text=JSON.stringify(rec.toJSON(meta),null,2);(download??((n,x,ty)=>downloadText(doc,n,x,ty)))(name,text,'application/json');return {name,text};}

/* Long-press (default 600 ms, cancelled by >10 px movement or release) toggles the panel. */
function attachLongPress(element,ms=600){if(!element?.addEventListener)return ()=>{};let id=null,sx=0,sy=0;const cancel=()=>{if(id!==null){timers.clearTimeout?.(id);id=null;}};
const down=e=>{if(e.button>0)return;cancel();sx=e.clientX??0;sy=e.clientY??0;id=timers.setTimeout(()=>{id=null;setOpen(!open);},ms);},move=e=>{if(id!==null&&Math.hypot((e.clientX??0)-sx,(e.clientY??0)-sy)>10)cancel();};
const pairs=[['pointerdown',down],['pointermove',move],['pointerup',cancel],['pointercancel',cancel],['pointerleave',cancel]];for(const [k,f] of pairs)element.addEventListener(k,f);
const detach=()=>{cancel();for(const [k,f] of pairs)element.removeEventListener?.(k,f);};listeners.push([null,'detach',detach]);return detach;}

on(playBtn,'click',togglePause);on(stepBtn,'click',()=>step(1));on(scaleSel,'change',()=>setTimeScale(scaleSel.value));on(closeBtn,'click',()=>setOpen(false));
on(timeline,'input',()=>{timeline.__dragging=true;timeOut.textContent=fmtTime(Number(timeline.value));});on(timeline,'change',()=>{timeline.__dragging=false;seek(Number(timeline.value));});
on(csvBtn,'click',exportCSV);on(jsonBtn,'click',exportJSON);
on(win,'keydown',e=>{if(e.defaultPrevented||e.ctrlKey||e.metaKey||e.altKey||isTyping(e.target))return;const k=e.key;
if(k==='a'||k==='A'){setOpen(!open);e.preventDefault?.();return;}if(!open)return;
if(k===' '||k==='Spacebar'){if((e.target?.tagName||'').toUpperCase()==='BUTTON')return;togglePause();e.preventDefault?.();}
else if(k==='.'){step(1);e.preventDefault?.();}
else if(k==='Escape'){setOpen(false);}});
syncControls();
if(/(?:^|[?&])analysis=1(?:&|$)/.test(search))setOpen(true);

function dispose(){if(disposed)return;stopTimer();for(const [t,k,f,o] of listeners){if(t===null)f();else t?.removeEventListener?.(k,f,o);}listeners.length=0;panel.remove?.();style.remove?.();scratch.clear();disposed=true;open=false;}
return {open:()=>setOpen(true),close:()=>setOpen(false),toggle:()=>setOpen(!open),isOpen:()=>open,seek,dispose,attachLongPress,redraw,exportCSV,exportJSON,step,togglePause,setTimeScale,element:panel};}
