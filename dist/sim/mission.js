/* Mission sequencer: a condition-based state machine from liftoff to payload separation.
   It reads the flight state each step and emits commands in the shared shape; it never moves
   anything itself. Every transition waits on a physical condition (q-bar peak, propellant
   reserve, engine tail-off, body clearance, heating, guidance cutoff, attitude settled). The only
   time terms are dwell gates layered on top of a condition (ullage settle after the clearance
   gate, attitude-hold dwell), never a transition on its own. All thresholds are illustrative.

   MissionInput (one per step; missing fields read as "condition not met"):
   {
     time,                      s since liftoff reference (monotonic)
     liftedOff,                 true once hold-downs released and the stack left the pad
     altitude, mach,            m, -
     qbar,                      dynamic pressure, Pa
     heating,                   heating proxy q*v, W/m^2 (aero.js `heating`)
     propellant: {booster, upper, boosterReserve?}
                                usable kg remaining per group; boosterReserve overrides the
                                option (kg held back for recovery burns)
     engines: {[engineId]: mode}
                                EngineState.mode per engine ('off'|'chill'|'ignition'|'spinup'|
                                'mainstage'|'shutdown'|'failed')
     clearance: {[jointId]: m}  closest-approach distance between the two bodies split at that
                                joint once released ('interstage', 'payload-adapter', ...)
     guidance: {cutoff, ignite?, phase}
                                latest ascentStep output (ignite:true once at SES-2)
     orbit: {perigeeAltitude, apogeeAltitude, inclination, ...}
                                orbitalElements(r, v) of the upper stage, copied into events
     payload: {attitudeError, rates}
                                upper stage + payload attitude error to the separation attitude
                                (rad) and body rates (rad/s, magnitude or [x,y,z])
   }

   missionStep returns {phase, legacyPhase, commands, events}:
   - commands: {type:'engines', start|shutdown:[ids], throttle?}, {type:'release', joint},
     {type:'rcs', group, mode, ...}. Countdown and recovery use the same shapes.
   - events: {type, time, ...}. Legacy names ('booster-cutoff', 'separation', 'upper-ignition',
     'upper-cutoff', 'complete') keep flight.js consumers working; new names ('liftoff', 'max-q',
     'meco', 'ses-1', 'fairing-separation', 'seco-1', 'ses-2', 'seco-2', 'payload-separation')
     carry the full sequence.
   - legacyPhase maps onto the strings dist/flight.js, camera-rig.js and launch-steam.js use:
     'flight' (booster burning), 'coast' (MECO to release), 'separation' (release to SES-1),
     'upper-stage' (MVac burning), 'final-coast' (MVac off: parking coast, payload separation),
     'complete'. */

export const BOOSTER_ENGINES=Object.freeze(['m1d-center','m1d-1','m1d-2','m1d-3','m1d-4','m1d-5','m1d-6','m1d-7','m1d-8']);
export const UPPER_ENGINE='mvac';
export const FAIRING_JOINTS=Object.freeze(['fairing-a','fairing-b']);

/* Illustrative defaults, not measured Falcon 9 values. */
export const MISSION_DEFAULTS=Object.freeze({
  boosterEngines:BOOSTER_ENGINES,
  upperEngine:UPPER_ENGINE,
  interstageJoint:'interstage',
  fairingJoints:FAIRING_JOINTS,
  payloadJoint:'payload-adapter',
  recovery:true,                /* false: expendable booster, MECO on depletion */
  recoveryReserve:30000,        /* kg kept in the booster for boostback/entry/landing */
  depletionMargin:50,           /* kg treated as empty */
  secondBurn:false,             /* GTO-like: parking coast then SES-2/SECO-2 */
  maxQMinimum:5000,             /* Pa, ignore q-bar wiggles below this */
  maxQDrop:.03,                 /* declare max-Q once q-bar falls this fraction below its peak */
  separationClearance:4,        /* m between booster and upper stage before MVac start */
  ullageSettle:1.5,             /* s after release (and after clearance) for propellant to settle */
  fairingHeating:1135,          /* W/m^2 heating proxy below which the fairing may go */
  fairingDwell:.5,              /* s heating must stay below threshold */
  payloadAttitudeError:2*Math.PI/180,
  payloadRate:.3*Math.PI/180,   /* rad/s */
  payloadDwell:2,               /* s attitude must stay settled */
  payloadClearance:5,           /* m before the mission reports complete */
  throttle:1,
});

const LEGACY={
  pad:'flight',ascent:'flight','max-q':'flight',meco:'coast',separation:'separation',
  'second-stage':'upper-stage','parking-coast':'final-coast','second-burn':'upper-stage',
  'payload-hold':'final-coast','payload-separation':'final-coast',complete:'complete',
};

export function legacyPhaseFor(phase){return LEGACY[phase]||'flight';}

export function createMission(options={}){
  const o={...MISSION_DEFAULTS,...options};
  return {options:o,phase:'pad',burn:0,
    t:{liftoff:null,maxQ:null,meco:null,separation:null,cleared:null,ses1:null,fairing:null,
       seco1:null,ses2:null,seco2:null,heatingLow:null,settled:null,payload:null,complete:null},
    qPeak:0,qPeakTime:null,fairingDone:false,igniteSeen:false,log:[]};
}

const rateMag=r=>Array.isArray(r)?Math.hypot(r[0]||0,r[1]||0,r[2]||0):Math.abs(Number(r));
const num=(x,fallback=NaN)=>Number.isFinite(x)?x:fallback;
const isRunning=mode=>mode==='ignition'||mode==='spinup'||mode==='mainstage';

function boosterReserve(o,input){
  const p=input.propellant||{};
  return o.recovery?num(p.boosterReserve,o.recoveryReserve):o.depletionMargin;
}

/* All listed engines out of their burn ('off' or 'failed'). Missing engine data never counts as off. */
function enginesQuiet(ids,engines){
  if(!engines)return false;
  return ids.every(id=>engines[id]==='off'||engines[id]==='failed');
}

export function missionStep(m,input={}){
  const o=m.options,t=num(input.time,0),commands=[],events=[];
  const emit=(type,extra)=>{const e={type,time:t,...extra};events.push(e);m.log.push(e);};
  const orbit=()=>input.orbit?{orbit:{...input.orbit}}:{};

  /* Fairing separation runs alongside the upper-stage phases, gated only on heating. */
  const fairingCheck=()=>{
    if(m.fairingDone||m.t.ses1===null)return;
    const h=num(input.heating);
    if(!(h<o.fairingHeating)){m.t.heatingLow=null;return;}
    if(m.t.heatingLow===null)m.t.heatingLow=t;
    if(t-m.t.heatingLow>=o.fairingDwell){
      for(const joint of o.fairingJoints)commands.push({type:'release',joint});
      m.fairingDone=true;m.t.fairing=t;emit('fairing-separation',{heating:h,altitude:input.altitude});
    }
  };

  /* Max-Q is a q-bar peak, tracked from liftoff until it is declared. */
  if(m.t.liftoff!==null&&m.t.maxQ===null){
    const q=num(input.qbar,0);
    if(q>m.qPeak){m.qPeak=q;m.qPeakTime=t;}
    else if(m.qPeak>=o.maxQMinimum&&q<=m.qPeak*(1-o.maxQDrop)){
      m.t.maxQ=t;emit('max-q',{qbar:m.qPeak,peakTime:m.qPeakTime,mach:input.mach});
      if(m.phase==='ascent')m.phase='max-q';
    }
  }

  const prop=input.propellant||{};
  switch(m.phase){
    case 'pad':
      if(input.liftedOff){m.t.liftoff=t;m.phase='ascent';emit('liftoff');}
      break;
    case 'ascent':case 'max-q':{
      const b=num(prop.booster);
      if(b<=boosterReserve(o,input)){
        commands.push({type:'engines',shutdown:[...o.boosterEngines]});
        m.t.meco=t;m.phase='meco';
        const extra={propellant:b,reason:o.recovery?'recovery-reserve':'depletion',altitude:input.altitude,mach:input.mach};
        emit('meco',extra);emit('booster-cutoff',extra);
      }
      break;
    }
    case 'meco':
      /* Release only after the Merlins have tailed off, so the pushers do not fight thrust. */
      if(enginesQuiet(o.boosterEngines,input.engines)){
        commands.push({type:'release',joint:o.interstageJoint});
        m.t.separation=t;m.phase='separation';emit('separation',{joint:o.interstageJoint});
      }
      break;
    case 'separation':{
      const c=num((input.clearance||{})[o.interstageJoint]);
      if(c>=o.separationClearance){if(m.t.cleared===null)m.t.cleared=t;}
      else m.t.cleared=null;
      if(m.t.cleared!==null&&t-m.t.separation>=o.ullageSettle){
        commands.push({type:'engines',start:[o.upperEngine],throttle:o.throttle});
        m.t.ses1=t;m.burn=1;m.phase='second-stage';
        emit('ses-1',{clearance:c});emit('upper-ignition',{clearance:c});
      }
      break;
    }
    case 'second-stage':case 'second-burn':{
      fairingCheck();
      const g=input.guidance||{};
      const depleted=num(prop.upper,Infinity)<=o.depletionMargin;
      const running=input.engines?isRunning(input.engines[o.upperEngine]):true;
      /* Guidance cutoff only counts once the engine is actually burning (and, for burn 2, after
         guidance stopped asking for coast cutoff and reissued it). */
      const guided=g.cutoff===true&&running&&(m.phase==='second-stage'||m.igniteSeen);
      if(m.phase==='second-burn'&&g.cutoff===false)m.igniteSeen=true;
      if(guided||depleted){
        commands.push({type:'engines',shutdown:[o.upperEngine]});
        const reason=guided?'guidance':'depletion';
        if(m.phase==='second-stage'){
          m.t.seco1=t;emit('seco-1',{reason,...orbit()});
          if(o.secondBurn&&!depleted){m.phase='parking-coast';break;}
        }else{m.t.seco2=t;emit('seco-2',{reason,...orbit()});}
        emit('upper-cutoff',{reason,...orbit()});
        m.phase='payload-hold';
        commands.push({type:'rcs',group:'upper',mode:'attitude-hold'});
      }
      break;
    }
    case 'parking-coast':{
      fairingCheck();
      const g=input.guidance||{};
      if(g.ignite===true){
        commands.push({type:'engines',start:[o.upperEngine],throttle:o.throttle});
        m.t.ses2=t;m.burn=2;m.igniteSeen=g.cutoff===false;m.phase='second-burn';emit('ses-2',orbit());
      }
      break;
    }
    case 'payload-hold':{
      fairingCheck();
      const p=input.payload||{};
      const engineOff=input.engines?enginesQuiet([o.upperEngine],input.engines):false;
      const settled=engineOff&&m.fairingDone&&num(p.attitudeError)<=o.payloadAttitudeError&&rateMag(p.rates)<=o.payloadRate;
      if(!settled){m.t.settled=null;break;}
      if(m.t.settled===null)m.t.settled=t;
      if(t-m.t.settled>=o.payloadDwell){
        commands.push({type:'release',joint:o.payloadJoint});
        commands.push({type:'rcs',group:'upper',mode:'off'});
        m.t.payload=t;m.phase='payload-separation';
        emit('payload-separation',{attitudeError:p.attitudeError,rate:rateMag(p.rates),...orbit()});
      }
      break;
    }
    case 'payload-separation':
      if(num((input.clearance||{})[o.payloadJoint])>=o.payloadClearance){
        m.t.complete=t;m.phase='complete';emit('complete',orbit());
      }
      break;
  }
  return {phase:m.phase,legacyPhase:legacyPhaseFor(m.phase),commands,events};
}
