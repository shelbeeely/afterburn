/* Per-engine propulsion: one EngineState per EngineSpec (9x M1D + 1x MVac on Falcon 9).
   Mode machine: off -> chill -> ignition (TEA-TEB) -> spinup -> mainstage -> shutdown, plus 'failed'
   (latched, never restarts). Chamber pressure follows a first-order lag toward the clamped throttle
   command; nozzle and thrust physics come from engineState() in ../engine.js evaluated per engine
   (profile with count 1) at the current chamber-pressure fraction. When a spec carries a `performance` table
   ({seaLevelThrust, vacuumThrust, vacuumIsp} in N, N, s), thrust and mass flow come from that table instead
   (enginePerformance below) while `nozzle` stays the engineState() result, so exhaust visuals are unchanged.
   All timing and threshold constants
   below are illustrative, not measured engine data.
   Sign convention: gimbal = [pitch, yaw]; pitch rotates the thrust axis about body +z, yaw about body +x.
   Thrust direction (body) = Rx(yaw) * Rz(pitch) * [0,1,0]. A positive pitch gimbal on an engine below
   the centre of mass therefore produces a negative pitch (z) moment. */
import {engineState} from '../engine.js';

export const PROPULSION_DEFAULTS=Object.freeze({
  chillTime:.5,          /* s in 'chill' before TEA-TEB (plus spec.startTime stagger) */
  ignitionTime:.35,      /* s of TEA-TEB igniter flow */
  ignitionFraction:.12,  /* chamber-pressure fraction held during TEA-TEB */
  startWindow:4,         /* s from ignition to mainstage before the start is aborted as failed */
  mainstageThreshold:.92,/* fraction of the commanded chamber pressure that counts as mainstage */
  chamberLag:.3,         /* s, first-order chamber-pressure time constant */
  minInletPressure:1.3e5,/* Pa, minimum ullage pressure that keeps the pumps fed */
  shutdownOff:.02        /* chamber-pressure fraction below which a shutdown engine reads 'off' */
});
const RUNNING=new Set(['ignition','spinup','mainstage']);
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
const param=(spec,key)=>spec[key]??PROPULSION_DEFAULTS[key];

export function createEngineStates(specs){
  return specs.map(s=>({id:s.id,mode:'off',throttle:0,throttleCommand:s.throttleMax??1,chamberPressure:0,
    gimbal:[0,0],gimbalCommand:[0,0],stuck:false,thrust:0,massFlow:0,nozzle:null,
    timer:0,igniteClock:0,reason:null,ignitionOk:true,pcLimit:1}));
}

/* cmd: {start?:ids, shutdown?:ids, throttle?: number | {[id]:number}, gimbal?:{[id]:[p,y]}} */
export function commandEngines(states,cmd={}){
  const byId=new Map(states.map(s=>[s.id,s]));
  /* A restart is accepted only once a shutdown has decayed to 'off'; 'failed' is latched. */
  for(const id of cmd.start??[]){const s=byId.get(id);if(s&&s.mode==='off'){s.mode='chill';s.timer=0;s.igniteClock=0;s.reason=null;}}
  for(const id of cmd.shutdown??[]){const s=byId.get(id);if(s&&s.mode!=='failed'&&s.mode!=='off'){s.mode='shutdown';s.timer=0;s.reason='commanded';}}
  if(typeof cmd.throttle==='number')for(const s of states)s.throttleCommand=cmd.throttle;
  else if(cmd.throttle)for(const [id,v] of Object.entries(cmd.throttle)){const s=byId.get(id);if(s)s.throttleCommand=v;}
  if(cmd.gimbal)for(const [id,g] of Object.entries(cmd.gimbal)){const s=byId.get(id);if(s)s.gimbalCommand=[g[0],g[1]];}
  return states;
}

/* Inverse of the smoothstep start ramp in engineState(): the time at which it reaches fraction f. */
function rampTime(f){return 2.6*(.5-Math.sin(Math.asin(1-2*clamp(f,0,1))/3));}
export function nozzleAt(profile,fraction,ambientPressure){
  if(!(fraction>1e-6))return engineState(ambientPressure,0,0,false,profile);
  if(fraction<=1)return engineState(ambientPressure,rampTime(fraction),Infinity,true,profile);
  /* Above 100% (throttleMax>1): chamber pressure, exit pressure and flow scale linearly at fixed geometry. */
  const n=engineState(ambientPressure,rampTime(1),Infinity,true,profile),k=fraction;
  const momentumThrust=n.momentumThrust*k,exitPressure=n.exitPressure*k,pressureThrust=(exitPressure-ambientPressure)*n.exitArea,thrust=Math.max(0,momentumThrust+pressureThrust),massFlow=n.massFlow*k;
  return {...n,throttle:k,chamberPressure:n.chamberPressure*k,exitPressure,massFlow,momentumThrust,pressureThrust,thrust,pressureRatio:exitPressure/Math.max(ambientPressure,1),specificImpulse:thrust/(massFlow*9.80665)};
}

/* Simulation thrust and mass flow at chamber-pressure fraction k and ambient pressure pa. With a performance
   table: thrust = k*Fvac - (Fvac - Fsl)*pa/p0 (linear in ambient pressure at fixed exit area), floored at 0;
   mass flow = k*Fvac/(Isp_vac*g0). Without one: the engineState() nozzle model. */
const P0=101325,G0=9.80665;
export function enginePerformance(spec,fraction,ambientPressure=0){
  const perf=spec.performance;
  if(!perf){const n=nozzleAt(spec.profile,fraction,ambientPressure);return {thrust:n.thrust,massFlow:n.massFlow,specificImpulse:n.massFlow>0?n.thrust/(n.massFlow*G0):0};}
  const k=fraction>1e-6?fraction:0,massFlow=k*perf.vacuumThrust/(perf.vacuumIsp*G0);
  const thrust=k>0?Math.max(0,k*perf.vacuumThrust-(perf.vacuumThrust-perf.seaLevelThrust)*Math.max(ambientPressure,0)/P0):0;
  return {thrust,massFlow,specificImpulse:massFlow>0?thrust/(massFlow*G0):0};
}

function tankLookup(tanks){
  if(!tanks)return ()=>null;
  if(Array.isArray(tanks)){const m=new Map(tanks.map(t=>[t.id,t]));return id=>m.get(id)??null;}
  return id=>tanks[id]??null;
}
/* remaining: per-tank mass still available this step after earlier engines' draw (shared tanks). */
function supplyOk(spec,tank,remaining,dt,need){
  if(!tank)return true; /* no tank state supplied: unlimited supply (bench test) */
  const left=remaining.get(tank.id)??tank.mass;
  if(!(left>0)||!(left>need*dt))return false;
  return !(tank.ullagePressure<param(spec,'minInletPressure'));
}
function stepGimbal(state,spec,dt){
  if(state.stuck)return;
  const range=spec.gimbalRange??0,rate=spec.gimbalRate??0,lag=Math.max(spec.gimbalLag??0,1e-6);
  for(let a=0;a<2;a++){
    const target=clamp(state.gimbalCommand[a]??0,-range,range),err=target-state.gimbal[a];
    const step=err*(1-Math.exp(-dt/lag)),max=rate*dt;
    state.gimbal[a]=clamp(state.gimbal[a]+clamp(step,-max,max),-range,range);
  }
}
export function thrustDirection(gimbal){
  const [p,y]=gimbal,cp=Math.cos(p);
  return [-Math.sin(p),cp*Math.cos(y),cp*Math.sin(y)];
}

/* Advance every engine by dt. tanks: TankState[] or {[id]:TankState} (mass, ullagePressure).
   Returns force (body, N), moment (body, about centerOfMass, N m) and per-tank draw (kg/s). */
export function stepEngines(states,specs,{dt,ambientPressure=0,tanks=null,centerOfMass=[0,0,0]}={}){
  if(!(Number.isFinite(dt)&&dt>0))throw new Error('stepEngines: dt must be a finite number > 0');
  const specById=new Map(specs.map(s=>[s.id,s])),tank=tankLookup(tanks),remaining=new Map();
  const force=[0,0,0],moment=[0,0,0],draw={};
  for(const st of states){
    const spec=specById.get(st.id);if(!spec)continue;
    st.timer+=dt;
    /* pcLimit is a fault-imposed chamber-pressure ceiling (degraded pump); it may sit below throttleMin. */
    const cmd=clamp(st.throttleCommand,spec.throttleMin??0,spec.throttleMax??1)*clamp(st.pcLimit??1,0,1);
    /* Supply check uses last step's flow, or the nominal TEA-TEB demand when the engine is just lighting. */
    const fuelTank=tank(spec.tanks?.fuel),oxTank=tank(spec.tanks?.oxidizer),mr=spec.mixtureRatio??2.3;
    const need=st.massFlow>0?st.massFlow:enginePerformance(spec,param(spec,'ignitionFraction'),ambientPressure).massFlow;
    if(RUNNING.has(st.mode)&&!(supplyOk(spec,fuelTank,remaining,dt,need/(1+mr))&&supplyOk(spec,oxTank,remaining,dt,need*mr/(1+mr)))){st.mode='shutdown';st.timer=0;st.reason='starvation';}
    let target=0;
    switch(st.mode){
      case 'chill':
        if(st.timer>=param(spec,'chillTime')+(spec.startTime??0)){st.mode='ignition';st.timer=0;st.igniteClock=0;}
        break;
      case 'ignition':
        target=st.ignitionOk?param(spec,'ignitionFraction'):0;
        if(st.timer>=param(spec,'ignitionTime')){st.mode='spinup';st.timer=0;}
        break;
      case 'spinup':
        if(!(cmd>0)){st.mode='shutdown';st.timer=0;st.reason='commanded';break;}
        target=st.ignitionOk?cmd:0;break;
      case 'mainstage':
        target=cmd;break;
      default:target=0;
    }
    const lag=Math.max(param(spec,'chamberLag'),1e-6);
    st.throttle+=(target-st.throttle)*(1-Math.exp(-dt/lag));
    if(st.mode==='ignition'||st.mode==='spinup'){
      st.igniteClock=(st.igniteClock??0)+dt;
      if(st.mode==='spinup'&&cmd>0&&st.throttle>=param(spec,'mainstageThreshold')*cmd){st.mode='mainstage';st.timer=0;}
      else if(st.igniteClock>param(spec,'startWindow')){st.mode='failed';st.timer=0;st.reason='ignition';}
    }
    if(st.mode==='failed')st.throttle=0; /* latched: no chamber pressure, never restarts */
    if(st.mode==='shutdown'&&st.throttle<param(spec,'shutdownOff')){st.throttle=0;st.mode='off';}
    stepGimbal(st,spec,dt);
    const nozzle=nozzleAt(spec.profile,st.throttle,ambientPressure);
    st.nozzle=nozzle;st.chamberPressure=nozzle.chamberPressure;
    if(spec.performance){const perf=enginePerformance(spec,st.throttle,ambientPressure);st.thrust=perf.thrust;st.massFlow=perf.massFlow;}
    else{st.thrust=nozzle.thrust;st.massFlow=nozzle.massFlow;}
    if(st.massFlow>0){
      /* Draw is capped at what the (shared) tank still holds; the shutdown tail after a tank runs dry
         burns feed-line residuals, which are not tracked (illustrative). */
      const take=(t,id,rate)=>{if(!id)return;const left=t?(remaining.get(t.id)??t.mass):Infinity,k=Math.max(0,Math.min(rate,left/dt));
        if(t)remaining.set(t.id,left-k*dt);if(k>0)draw[id]=(draw[id]??0)+k;};
      const f=st.massFlow/(1+mr);
      take(fuelTank,spec.tanks?.fuel,f);take(oxTank,spec.tanks?.oxidizer,st.massFlow-f);
    }
    if(st.thrust>0){
      const d=thrustDirection(st.gimbal),F=[d[0]*st.thrust,d[1]*st.thrust,d[2]*st.thrust];
      const r=[spec.position[0]-centerOfMass[0],spec.position[1]-centerOfMass[1],spec.position[2]-centerOfMass[2]];
      force[0]+=F[0];force[1]+=F[1];force[2]+=F[2];
      moment[0]+=r[1]*F[2]-r[2]*F[1];moment[1]+=r[2]*F[0]-r[0]*F[2];moment[2]+=r[0]*F[1]-r[1]*F[0];
    }
  }
  return {force,moment,draw};
}
