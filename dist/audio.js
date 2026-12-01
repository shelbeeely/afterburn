// Synthesized launch audio. No audio assets: every sound is generated noise or a scheduled
// gain envelope. The node graph is built once per AudioContext and reused across launches;
// update() only schedules parameter values, it never creates audio nodes.
//
// update(input, listener) accepts either
//   - the legacy flight state from dist/flight.js (behaviour identical to the old app.js
//     startAudio()/frame code: brown noise through a 280 Hz lowpass, gain = throttle *
//     max(.025, .22 - h*3e-6), .008 while loading, 0 once ended), or
//   - a FlightView snapshot ({time, bodies:[{id, role, position, velocity, altitude, mach,
//     engines:[EngineView]}], focus}) plus a listener {position, onboard?, altitude?,
//     temperatureK?}. Each body with running engines is a source whose level follows the sum
//     of its engines' thrust; sound reaches the listener after distance/c with inverse-distance
//     attenuation and distance-dependent air absorption. All constants are illustrative.
import {airAt} from './flight.js';

export const AUDIO=Object.freeze({
  legacyFilter:280,          /* Hz, roar lowpass (unchanged from the original app.js) */
  referenceThrust:7.6e6,     /* N, roughly nine sea-level engines; illustrative */
  referenceLevel:.22,        /* gain of the reference thrust heard at referenceDistance */
  referenceDistance:300,     /* m */
  maxLevel:.9,
  crackleFilter:1400,        /* Hz highpass on the crackle layer */
  crackleLevel:.08,
  rumbleFilter:70,           /* Hz, structure-borne rumble for onboard listeners */
  rumbleLevel:.3,
  muffle:380,                /* Hz, cabin lowpass for onboard cameras */
  voices:4,                  /* pooled per-body voices */
  maxDelay:120,              /* s, longest propagation delay scheduled (about 40 km) */
  releaseAfter:1.5,          /* s after a silent voice's last sound arrives before it is reused */
  vacuumPressure:.5,         /* Pa below which air carries nothing */
  boomOffsets:[0,.21,.47],   /* s, triplet spacing; illustrative */
  boomDuration:.16,          /* s, N-wave length */
  boomLevel:.85,
  boomReference:2000         /* m, overpressure falls as r^-3/4 beyond this */
});
const SEA_LEVEL=101325;

/* Speed of sound from temperature, the same approach as FailureEffects.sound(). */
export function soundSpeed(temperatureK=288){return 343*Math.sqrt(temperatureK/293);}

/* The original per-frame gain target from app.js, kept verbatim. */
export function legacyGain(flight){
  const h=flight.height;
  const gain=flight.phase==='loading'?.008:flight.engine.throttle*Math.max(.025,.22-h*.000003);
  return flight.ended?0:gain;
}

/* Fraction of sound that survives emission/propagation at ambient pressure p (Pa). */
export function airFactor(pressure){return Math.sqrt(Math.min(1,Math.max(0,(pressure-AUDIO.vacuumPressure)/SEA_LEVEL)));}

/* High-frequency air absorption as a distance-dependent lowpass cutoff (Hz). */
export function absorptionCutoff(distance,nyquist=22050){return Math.min(nyquist,Math.max(160,18000/(1+distance/350)));}

const RUNNING=new Set(['ignition','spinup','mainstage','shutdown']);
export function bodyThrust(body){
  let thrust=0;
  for(const e of body?.engines??[])if(RUNNING.has(e.mode)&&e.thrust>0)thrust+=e.thrust;
  return thrust;
}

/* Crackle: supersonic jet noise, driven by the convective Mach number of the exhaust. */
export function crackleAmount(body,ambientSpeed){
  let total=0,weighted=0;
  for(const e of body?.engines??[]){
    if(!RUNNING.has(e.mode)||!(e.thrust>0))continue;
    const velocity=e.exhaustVelocity??0,mc=.5*velocity/ambientSpeed,x=Math.min(1,Math.max(0,(mc-1)/2));
    total+=e.thrust;weighted+=e.thrust*x*x*(3-2*x);
  }
  return total>0?weighted/total:0;
}

function rng32(seed){let a=seed>>>0;return()=>{a=a+0x6D2B79F5>>>0;let t=a;t=Math.imul(t^t>>>15,t|1);t^=t+Math.imul(t^t>>>7,t|61);return((t^t>>>14)>>>0)/4294967296;};}
function noiseBuffer(context,seconds,fill){
  const buffer=context.createBuffer(1,Math.max(1,Math.floor(context.sampleRate*seconds)),context.sampleRate);
  fill(buffer.getChannelData(0));return buffer;
}
function looped(context,buffer){const s=context.createBufferSource();s.buffer=buffer;s.loop=true;return s;}
function lowpass(context,frequency,type='lowpass'){const f=context.createBiquadFilter();f.type=type;f.frequency.value=frequency;return f;}
function gainNode(context,value=0){const g=context.createGain();g.gain.value=value;return g;}
const dist3=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);

export function createLaunchAudio(context,{seed=0x5eed}={}){
  const random=rng32(seed),nyquist=(context.sampleRate||44100)/2;
  /* Brown noise roar, as the original startAudio(). */
  const roarBuffer=noiseBuffer(context,3,data=>{let brown=0;for(let i=0;i<data.length;i++){brown=(brown+(random()*2-1)*.018)/1.02;data[i]=brown*4;}});
  /* Crackle: sparse, skewed impulses (positive-going spikes with a slow recovery). */
  const crackleBuffer=noiseBuffer(context,2,data=>{let v=0;for(let i=0;i<data.length;i++){v*=.82;if(random()<.004)v+=.6+random()*.8;data[i]=v-.02;}});
  const roarSource=looped(context,roarBuffer),crackleSource=looped(context,crackleBuffer);
  const roarFilter=lowpass(context,AUDIO.legacyFilter),crackleFilter=lowpass(context,AUDIO.crackleFilter,'highpass'),rumbleFilter=lowpass(context,AUDIO.rumbleFilter);
  const cabin=lowpass(context,nyquist),master=gainNode(context,1),rumble=gainNode(context),boom=gainNode(context);
  roarSource.connect(roarFilter);crackleSource.connect(crackleFilter);roarSource.connect(rumbleFilter);
  rumbleFilter.connect(rumble);rumble.connect(cabin);cabin.connect(master);master.connect(context.destination);
  /* N-wave boom: a constant source shaped entirely by its gain envelope. */
  const boomSource=context.createConstantSource?context.createConstantSource():looped(context,roarBuffer);
  if(boomSource.offset)boomSource.offset.value=1;
  boomSource.connect(boom);boom.connect(cabin);
  /* Per-body voice: emitted level -> air absorption -> distance gain. The source is stationary
     noise, so propagation delay is applied by scheduling the emitted-level envelope distance/c
     in the future instead of buffering audio in DelayNodes (which would cost tens of MB). */
  const voices=Array.from({length:AUDIO.voices},()=>{
    const roar=gainNode(context),crackle=gainNode(context),absorb=lowpass(context,nyquist),level=gainNode(context,1);
    roarFilter.connect(roar);crackleFilter.connect(crackle);roar.connect(absorb);crackle.connect(absorb);absorb.connect(level);level.connect(cabin);
    return {roar,crackle,absorb,level,id:null,delay:0,delaySet:false,quietUntil:Infinity};
  });
  const tracks=new Map(),events=[];
  let started=false,mode=null;

  function set(param,value,timeConstant){
    const now=context.currentTime;
    if(timeConstant>0)param.setTargetAtTime(value,now,timeConstant);else param.setValueAtTime(value,now);
  }
  function silenceVoice(v,timeConstant=.2){const now=context.currentTime;for(const g of [v.roar.gain,v.crackle.gain]){g.cancelScheduledValues(now);g.setTargetAtTime(0,now,timeConstant);}}
  function claimVoice(v,id){v.id=id;v.delaySet=false;v.quietUntil=Infinity;return v;}
  function voiceFor(id,claim,quiet){
    for(const v of voices)if(v.id===id)return v;
    if(!claim)return null;
    for(const v of voices)if(v.id===null)return claimVoice(v,id);
    /* Pool full: take over a voice whose body has stopped emitting. */
    for(const v of voices)if(quiet(v.id)){silenceVoice(v,.05);return claimVoice(v,id);}
    return null;
  }

  function updateLegacy(flight){
    const v=voices[0];
    if(mode!=='legacy'){
      mode='legacy';
      for(const other of voices){if(other!==v){silenceVoice(other,.05);other.id=null;}}
      v.id='legacy';v.delay=0;set(v.absorb.frequency,nyquist,0);set(v.level.gain,1,0);set(v.crackle.gain,0,0);
      set(cabin.frequency,nyquist,0);set(rumble.gain,0,.05);
    }
    set(v.roar.gain,legacyGain(flight),.7);
  }

  function updateView(view,listener={}){
    if(mode!=='view'){mode='view';for(const v of voices){v.id=null;v.delaySet=false;silenceVoice(v,.05);set(v.level.gain,0,0);}}
    const surfaceK=listener.temperatureK??view.temperatureK??288.15,c=soundSpeed(surfaceK);
    const bodies=view.bodies??[];
    const onboardId=listener.onboard===true?view.focus:listener.onboard||null;
    const host=onboardId?bodies.find(b=>b.id===onboardId):null;
    const position=host?.position??listener.position??[0,0,0];
    const listenerAltitude=host?.altitude??listener.altitude??position[1]??0;
    const listenerAir=airAt(listenerAltitude,surfaceK);
    /* Release voices whose body has gone. */
    for(const v of voices)if(v.id!==null&&!bodies.some(b=>b.id===v.id)){silenceVoice(v);v.id=null;}
    for(const body of bodies){
      const thrust=bodyThrust(body),v=voiceFor(body.id,thrust>0,id=>{const b=bodies.find(x=>x.id===id);return !b||bodyThrust(b)<=0;});
      if(!v)continue;
      const d=body===host?0:dist3(body.position,position),delay=Math.min(AUDIO.maxDelay,d/c),now=context.currentTime;
      /* Release a voice once its body has stopped emitting and the last sound has arrived. */
      if(thrust<=0){if(v.quietUntil===Infinity)v.quietUntil=now+delay+AUDIO.releaseAfter;else if(now>=v.quietUntil){silenceVoice(v,.05);v.id=null;continue;}}
      else v.quietUntil=Infinity;
      if(v.delaySet&&Math.abs(v.delay-delay)>1){v.roar.gain.cancelScheduledValues(now);v.crackle.gain.cancelScheduledValues(now);}
      v.delay=delay;v.delaySet=true;
      const sourceAir=airAt(body.altitude??body.position?.[1]??0,surfaceK);
      const emitted=Math.min(AUDIO.maxLevel,AUDIO.referenceLevel*thrust/AUDIO.referenceThrust);
      v.roar.gain.setTargetAtTime(emitted,now+delay,.12);
      v.crackle.gain.setTargetAtTime(AUDIO.crackleLevel*thrust/AUDIO.referenceThrust*crackleAmount(body,sourceAir.soundSpeed),now+delay,.12);
      const air=airFactor(Math.min(sourceAir.pressure,listenerAir.pressure));
      set(v.level.gain,air*Math.min(1,AUDIO.referenceDistance/Math.max(AUDIO.referenceDistance,d)),.12);
      set(v.absorb.frequency,absorptionCutoff(d,nyquist),.12);
    }
    /* Onboard cameras: muffled airborne path plus structure-borne rumble that survives vacuum. */
    set(cabin.frequency,host?AUDIO.muffle:nyquist,.08);
    set(rumble.gain,host?Math.min(AUDIO.maxLevel,AUDIO.rumbleLevel*bodyThrust(host)/AUDIO.referenceThrust):0,.12);
    trackBooms(view,bodies,position,c,host,listenerAir.pressure);
  }

  /* A returning supersonic booster's shock reaches the listener at the minimum over emission
     times tau of tau + |L - P(tau)|/c (where the closing speed toward the listener equals c).
     Track that arrival time while the body is supersonic and descending; once it stops
     decreasing (or the body goes subsonic), schedule the triplet at the minimum. */
  function trackBooms(view,bodies,position,c,host,listenerPressure){
    const time=view.time??0;
    for(const body of bodies){
      if(body.role!=='booster'||body===host)continue;
      let track=tracks.get(body.id);
      if(!track){track={min:Infinity,closing:false,done:false,last:Infinity};tracks.set(body.id,track);}
      if(track.done)continue;
      const supersonic=(body.mach??0)>1&&(body.velocity?.[1]??0)<0;
      if(supersonic){
        const arrival=time+dist3(body.position,position)/c;
        if(Number.isFinite(track.last)&&arrival<track.last-1e-9)track.closing=true;
        if(track.closing&&arrival>track.min+1e-6){scheduleBoom(track,time,dist3(body.position,position),listenerPressure);continue;}
        track.min=Math.min(track.min,arrival);track.last=arrival;
      }else if(!track.closing)track.last=Infinity;
      else scheduleBoom(track,time,dist3(body.position,position),listenerPressure);
    }
  }
  function scheduleBoom(track,time,distance,listenerPressure){
    track.done=true;
    const air=airFactor(listenerPressure);
    if(air<=0)return;
    const peak=AUDIO.boomLevel*air*Math.min(1,Math.pow(AUDIO.boomReference/Math.max(distance,1),.75));
    const at=context.currentTime+Math.max(0,track.min-time);
    for(const offset of AUDIO.boomOffsets){
      const t=at+offset,T=AUDIO.boomDuration,g=boom.gain;
      g.setValueAtTime(0,t);g.linearRampToValueAtTime(peak,t+.002);g.linearRampToValueAtTime(-peak,t+.002+T);g.linearRampToValueAtTime(0,t+.004+T);
    }
    events.push({type:'sonic-boom',at,peak});
  }

  return {
    context,master,events,
    start(){context.resume?.();if(started)return;started=true;roarSource.start();crackleSource.start();boomSource.start();},
    update(input,listener){
      if(!input)return;
      if(Array.isArray(input.bodies))updateView(input,listener);else updateLegacy(input);
    },
    /* Failure or end: fade every path (the old app.js used a .2 s time constant). */
    fade(timeConstant=.2){for(const v of voices)silenceVoice(v,timeConstant);set(rumble.gain,0,timeConstant);},
    reset(){
      tracks.clear();events.length=0;
      const now=context.currentTime;boom.gain.cancelScheduledValues(now);boom.gain.setValueAtTime(0,now);
      for(const v of voices){v.id=null;v.delaySet=false;silenceVoice(v,.05);}set(rumble.gain,0,.05);mode=null;
      /* Between launches the graph does no work: suspend the context; start() resumes it. */
      context.suspend?.();
    }
  };
}
