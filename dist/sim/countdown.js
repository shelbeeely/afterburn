/* Launch countdown: a T-clock state machine for ground operations, ignition and hold-down release.
   Pure module: all state lives in the object returned by createCountdown, all randomness comes from the
   rng passed in (use rngStreams(seed)('countdown')). Every constant here is illustrative, chosen to give a
   plausible sequence; none is a published or measured Falcon 9 launch-commit criterion.

   Sequence (each milestone fires at its T-time once its gate is met; an unmet gate holds the clock):
     power-up -> propellant load (RP-1 and booster LOX, gated on transfer-line chilldown temperature)
     -> second-stage LOX load -> engine chill (booster chilldown vents) -> strongback retract
     -> terminal count (T-60 s, gated on loaded tanks; tanks pressurize, fill stops)
     -> ignition command at T-3 s -> health check -> hold-down release at T-0.
   Before the terminal count, and during any hold, ground time runs compressed by `timeCompression`
   (as flight.js `virtualLoadSeconds` does); the terminal count runs in real time.

   Commands use the shared mission command shape:
     {type:'engines', start:[ids]} | {type:'engines', shutdown:[ids]} | {type:'engines', chill:[ids]}
     {type:'release', joint:'holddown-N'}
     {type:'deploy', target:'strongback', state:'retract'}
     {type:'vent', target:'booster-chilldown'|'safing', on:boolean, tanks?:[ids]}
     {type:'load', fill:{[tankId]:kg/s}, pressurize:boolean}   (every step until ignition; fill rates are per
       ground-time second, so step the tanks with the returned dtSim)
*/
import {ENGINE} from '../engine.js';

export const COUNTDOWN=Object.freeze({
  powerUp:45*60,            /* T-clock at vehicle power-up, s */
  propellantLoad:35*60,     /* RP-1 and booster LOX load start */
  upperLoxLoad:16*60,       /* second-stage LOX load start */
  engineChill:7*60,         /* booster engine chill, chilldown vents open */
  strongbackRetract:4*60,
  terminal:60,              /* terminal count: real time from here */
  ignition:3,
  recycleTo:10*60,          /* recycle point for holds inside the last ten minutes */
  timeCompression:240,      /* ground-time seconds per real second outside the terminal count */
  lineChillTau:150,         /* transfer-line chilldown time constant, ground s */
  lineWarmTau:20000,        /* line heat-leak time constant, ground s */
  loxLineReady:95,          /* K: LOX transfer line must be colder than this to load */
  rp1LineReady:280,         /* K: RP-1 line conditioned to this before loading */
  loxTemperature:90.2,
  rp1Temperature:266,
  readyFill:.97,            /* fill fraction every tank needs for the terminal count */
  topTarget:.995,
  loadSeconds:{boosterLOX:1500,boosterRP1:1200,upperLOX:540,upperRP1:900},
  windLimit:55,             /* m/s, upper-level wind limit (illustrative) */
  windClear:.95,            /* fraction of the limit at which a weather hold clears */
  windBand:[8000,16000,500],/* altitudes sampled for the upper-level wind, m */
  window:90*60,             /* ground seconds of hold allowed before a scrub */
  maxRecycles:2,
  technicalHoldChance:.2,
  technicalScrubChance:.15,
  technicalHoldRange:[20,30*60],      /* T-times where a technical hold can start */
  technicalHoldDuration:[120,1200],   /* ground s */
  startGrace:.5,            /* s after the ignition command an engine may still read 'off' */
  chamberPressure:[.85,1.1],/* healthy chamber pressure, fraction of nominal */
  safingTime:10             /* s of safing after an abort before the scrub is declared */
});

const MILESTONES=['power-up','propellant-load','upper-lox-load','engine-chill','strongback-retract','terminal-count','ignition'];
const DEFAULT_TANKS=Object.freeze([
  {id:'booster-lox',group:'booster',propellant:'LOX',capacity:287000},
  {id:'booster-rp1',group:'booster',propellant:'RP-1',capacity:123000},
  {id:'upper-lox',group:'upper',propellant:'LOX',capacity:75000},
  {id:'upper-rp1',group:'upper',propellant:'RP-1',capacity:32000}
]);

const toMap=x=>Array.isArray(x)?Object.fromEntries(x.map(s=>[s.id,s])):(x??{});
const uniform=(rng,[a,b])=>a+(b-a)*rng();

/* Strongest horizontal wind over the upper-level band of a windAt(altitude,t) -> ENU profile. */
export function upperWindMax(windAt,t=0,[lo,hi,step]=COUNTDOWN.windBand){let m=0;for(let h=lo;h<=hi+1e-9;h+=step){const w=windAt(h,t);m=Math.max(m,Math.hypot(w[0],w[1]));}return m;}

export function createCountdown(options={},rng){
  const o={...COUNTDOWN,...options,loadSeconds:{...COUNTDOWN.loadSeconds,...options.loadSeconds}};
  const random=typeof rng==='function'?rng:()=>.999999; /* no rng: deterministic, no technical holds */
  const tanks=(options.tanks??DEFAULT_TANKS).filter(t=>t.group==='booster'||t.group==='upper');
  const listed=options.engineIds??options.engines?.filter(e=>e.group==='booster').map(e=>e.id),engineIds=listed?.length?listed:null;
  const holddowns=options.holddowns??options.joints?.filter(j=>j.kind==='holddown').map(j=>j.id)??['holddown-1','holddown-2','holddown-3','holddown-4'];
  const nominalPc=options.nominalChamberPressure??options.engines?.find(e=>e.group==='booster')?.profile?.chamberPressure??ENGINE.chamberPressure;
  /* The technical-hold draw is made up front so the stream does not depend on how the count unfolds. */
  const hit=random()<o.technicalHoldChance,at=uniform(random,o.technicalHoldRange),duration=uniform(random,o.technicalHoldDuration),scrub=random()<o.technicalScrubChance;
  const ambientK=options.ambientK??295;
  return {
    options:o,tanks,engineIds,holddowns,nominalPc,
    tMinus:o.powerUp,simTime:0,realTime:0,phase:'pre-power',
    done:Object.fromEntries(MILESTONES.map(m=>[m,false])),
    loading:{},pressurized:false,
    lines:{LOX:ambientK,'RP-1':ambientK},chilling:false,
    holds:{},holdTime:0,recycleOnResume:false,recycles:0,
    technicalHold:hit?{at,duration,scrub,used:false}:null,
    ignitionAt:null,released:false,aborted:null,abortAt:null,scrubbed:false,
    log:[]
  };
}

function milestoneTime(o,name){return {'power-up':o.powerUp,'propellant-load':o.propellantLoad,'upper-lox-load':o.upperLoxLoad,'engine-chill':o.engineChill,'strongback-retract':o.strongbackRetract,'terminal-count':o.terminal,'ignition':o.ignition}[name];}

function emit(c,out,type,data={}){const e={type,tMinus:c.tMinus,simTime:c.simTime,realTime:c.realTime,...data};out.events.push(e);c.log.push(e);return e;}

function fillRate(c,spec,state){
  const o=c.options,key=spec.group+(spec.propellant==='LOX'?'LOX':'RP1'),rate=spec.capacity/(o.loadSeconds[key]??1200);
  const f=state?.fillFraction??0;if(f>=o.topTarget)return state?.ventMassFlow??0; /* topping replaces boil-off */
  return rate*Math.min(1,(o.topTarget-f)/.005)+(state?.ventMassFlow??0);
}

function gate(c,name,tanks,lines){
  const o=c.options;
  if(name==='propellant-load')return lines.LOX<=o.loxLineReady&&lines['RP-1']<=o.rp1LineReady;
  if(name==='upper-lox-load')return lines.LOX<=o.loxLineReady;
  if(name==='terminal-count')return c.tanks.every(t=>(tanks[t.id]?.fillFraction??0)>=o.readyFill);
  if(name==='ignition')return c.pressurized;
  return true;
}

function fire(c,name,out,tanks,engines){
  c.done[name]=true;
  switch(name){
    case 'power-up':c.chilling=true;emit(c,out,'power-up');break;
    case 'propellant-load':
      for(const t of c.tanks)if(t.propellant==='RP-1'||t.group==='booster')c.loading[t.id]=true;
      emit(c,out,'rp1-load',{lineTemperature:c.lines['RP-1']});emit(c,out,'lox-load',{lineTemperature:c.lines.LOX});break;
    case 'upper-lox-load':for(const t of c.tanks)if(t.group==='upper'&&t.propellant==='LOX')c.loading[t.id]=true;emit(c,out,'upper-lox-load',{lineTemperature:c.lines.LOX});break;
    case 'engine-chill':{const ids=boosterIds(c,engines);out.commands.push({type:'engines',chill:ids},{type:'vent',target:'booster-chilldown',on:true});emit(c,out,'engine-chill',{engines:ids});break;}
    case 'strongback-retract':out.commands.push({type:'deploy',target:'strongback',state:'retract'});emit(c,out,'strongback-retract');break;
    case 'terminal-count':c.pressurized=true;emit(c,out,'terminal-count');emit(c,out,'pressurize');break;
    case 'ignition':{const ids=boosterIds(c,engines);c.ignitionAt=c.realTime;out.commands.push({type:'engines',start:ids},{type:'vent',target:'booster-chilldown',on:false});emit(c,out,'ignition',{engines:ids});break;}
  }
}

/* Without configured ids, booster engines are taken from the input, skipping anything marked upper-stage or MVac. */
function boosterIds(c,engines){return c.engineIds??Object.values(engines).filter(e=>(e.group??'booster')==='booster'&&e.kind!=='MVac').map(e=>e.id);}

function hold(c,out,reason,data={}){if(c.holds[reason])return;c.holds[reason]={since:c.simTime,...data};if(c.tMinus<=c.options.recycleTo&&reason!=='gate')c.recycleOnResume=true;if(c.pressurized&&c.recycleOnResume){c.pressurized=false;}emit(c,out,'hold',{reason,...data});}

function release(c,out,reason){if(!c.holds[reason])return;delete c.holds[reason];if(!Object.keys(c.holds).length){if(c.recycleOnResume)recycle(c,out);emit(c,out,'resume',{reason});}}

function recycle(c,out){
  const o=c.options;c.recycleOnResume=false;c.recycles++;
  if(c.recycles>o.maxRecycles){scrub(c,out,'recycle-limit');return;}
  const from=c.tMinus;c.tMinus=Math.max(c.tMinus,o.recycleTo);c.pressurized=false;
  for(const m of MILESTONES)if(milestoneTime(o,m)<c.tMinus)c.done[m]=false;
  emit(c,out,'recycle',{from,to:c.tMinus});
}

function scrub(c,out,reason){
  if(c.scrubbed)return;c.scrubbed=true;c.phase='scrubbed';c.holds={};c.loading={};c.pressurized=false;
  out.commands.push({type:'load',fill:{},pressurize:false},{type:'vent',target:'booster-chilldown',on:false},{type:'vent',target:'safing',on:true,tanks:c.tanks.map(t=>t.id)});
  emit(c,out,'scrub',{reason});
}

function abort(c,out,reason,engines){
  const ids=[...new Set([...boosterIds(c,engines),...Object.keys(engines)])];
  c.aborted=reason;c.abortAt=c.realTime;c.phase='abort';c.loading={};c.pressurized=false;
  out.commands.push({type:'engines',shutdown:ids},{type:'load',fill:{},pressurize:false},{type:'vent',target:'safing',on:true,tanks:c.tanks.map(t=>t.id)});
  emit(c,out,'hold-hold-hold',{reason,engines:ids});
}

/* Engines that keep the vehicle from release at T-0; empty means healthy. */
export function unhealthyEngines(c,engines){
  const [lo,hi]=c.options.chamberPressure;
  const ids=boosterIds(c,engines);if(!ids.length)return ['no-engines'];
  return ids.filter(id=>{const e=engines[id];return !e||e.mode!=='mainstage'||!(e.chamberPressure>=lo*c.nominalPc&&e.chamberPressure<=hi*c.nominalPc);});
}

/* input: {dt (real s), tanks:TankState[]|map, engines:EngineState[]|map, upperWind? (m/s) | windAt?(alt,t), ambientK?, lineTemperature?:{LOX,'RP-1'}} */
export function countdownStep(c,input){
  const o=c.options,dt=Math.max(0,input.dt??0),out={commands:[],events:[]};
  const tanks=toMap(input.tanks),engines=toMap(input.engines);
  const result=dtSim=>({tMinus:c.tMinus,phase:c.phase,commands:out.commands,events:out.events,holding:Object.keys(c.holds).length>0||c.phase==='abort',scrubbed:c.scrubbed,released:c.released,timeCompression:kNow,dtSim,lines:{...c.lines}});
  const k=()=>(c.phase==='liftoff'||c.phase==='abort'||c.scrubbed||c.ignitionAt!=null)?1:(Object.keys(c.holds).length||c.tMinus>o.terminal)?o.timeCompression:1;
  const kNow=k();c.realTime+=dt;
  if(c.scrubbed)return result(0);
  if(c.released){c.tMinus-=dt;c.simTime+=dt;return result(dt);}
  if(c.phase==='abort'){
    c.simTime+=dt;
    const burning=Object.values(engines).some(e=>e.mode==='ignition'||e.mode==='spinup'||e.mode==='mainstage');
    if(burning)out.commands.push({type:'engines',shutdown:Object.keys(engines)});
    else if(c.realTime-c.abortAt>=o.safingTime)scrub(c,out,'abort:'+c.aborted);
    return result(dt);
  }
  let dtSim=dt*kNow;
  /* Clock advance stops exactly at the next milestone or technical-hold time so gates are checked there. */
  const counting=!Object.keys(c.holds).length;
  if(c.phase==='pre-power'){fire(c,'power-up',out,tanks,engines);c.phase='power-up';}
  if(counting){
    const marks=MILESTONES.filter(m=>!c.done[m]).map(m=>milestoneTime(o,m));marks.push(0);
    if(c.technicalHold&&!c.technicalHold.used)marks.push(c.technicalHold.at);
    const next=Math.max(...marks.filter(t=>t<c.tMinus+1e-9));
    const step=Math.min(dtSim,c.tMinus-next);c.tMinus-=step;
    dtSim=step; /* while counting, ground time is clock time */
  }
  c.simTime+=dtSim;
  /* Transfer lines chill toward propellant temperature once chilldown flow starts. */
  const amb=input.ambientK??295;
  for(const [p,tp] of [['LOX',o.loxTemperature],['RP-1',o.rp1Temperature]]){
    const T=c.lines[p];c.lines[p]=T+((amb-T)/o.lineWarmTau+(c.chilling?(tp-T)/o.lineChillTau:0))*dtSim;
  }
  const lines={...c.lines,...input.lineTemperature};

  /* Weather: holds until the countdown commits to ignition. */
  if(c.ignitionAt==null){
    const wind=input.upperWind??(input.windAt?upperWindMax(input.windAt,input.time??c.simTime,o.windBand):0);
    if(wind>o.windLimit)hold(c,out,'weather',{wind});
    else if(c.holds.weather&&wind<=o.windLimit*o.windClear)release(c,out,'weather');
  }
  /* Seeded technical hold. */
  const th=c.technicalHold;
  if(th&&!th.used&&c.tMinus<=th.at+1e-9&&c.ignitionAt==null){
    th.used=true;
    if(th.scrub){emit(c,out,'hold',{reason:'technical'});scrub(c,out,'technical');return result(dtSim);}
    hold(c,out,'technical',{until:c.simTime+th.duration});
  }
  if(c.holds.technical&&c.simTime>=c.holds.technical.until)release(c,out,'technical');

  /* Milestones whose time has come, in order; an unmet gate becomes a hold at that milestone. */
  if(!Object.keys(c.holds).length||(Object.keys(c.holds).length===1&&c.holds.gate)){
    for(const m of MILESTONES){
      if(c.done[m]||c.tMinus>milestoneTime(o,m)+1e-9)continue;
      if(!gate(c,m,tanks,lines)){hold(c,out,'gate',{milestone:m});break;}
      if(c.holds.gate)release(c,out,'gate');
      fire(c,m,out,tanks,engines);c.phase=m==='ignition'?'ignition':m;
    }
  }
  if(Object.keys(c.holds).length){c.holdTime+=dtSim;if(c.holdTime>o.window){scrub(c,out,'window');return result(dtSim);}c.phase='hold';}
  else if(c.phase==='hold')c.phase=MILESTONES.filter(m=>c.done[m]).pop()??'power-up';

  /* Continuous ground-system command until the ignition command. */
  if(c.ignitionAt==null){
    const fill={};if(!c.pressurized)for(const t of c.tanks)if(c.loading[t.id])fill[t.id]=fillRate(c,t,tanks[t.id]);
    out.commands.push({type:'load',fill,pressurize:c.pressurized});
    return result(dtSim);
  }

  /* After the ignition command: abort on any failed or dropped engine, then the T-0 health check. */
  const since=c.realTime-c.ignitionAt;
  const bad=boosterIds(c,engines).filter(id=>{const e=engines[id];return !e||e.mode==='failed'||e.mode==='shutdown'||(e.mode==='off'&&since>o.startGrace);});
  if(bad.length){abort(c,out,'engine:'+bad.join(','),engines);return result(dtSim);}
  if(c.tMinus<=1e-9){
    const unhealthy=unhealthyEngines(c,engines);
    emit(c,out,'health-check',{ok:!unhealthy.length,unhealthy});
    if(unhealthy.length){abort(c,out,'health-check:'+unhealthy.join(','),engines);return result(dtSim);}
    for(const j of c.holddowns)out.commands.push({type:'release',joint:j});
    c.released=true;c.phase='liftoff';c.tMinus=0;
    emit(c,out,'holddown-release',{joints:[...c.holddowns]});emit(c,out,'liftoff');
  }
  return result(dtSim);
}
