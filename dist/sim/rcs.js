/* Cold-gas reaction control system (illustrative, reduced-order).
   Each ThrusterSpec {id, group, position, direction, thrust, isp} is a fixed on/off valve; `direction` is the
   direction of the force on the vehicle (body frame). Thrusters draw from a per-group gas budget (kg) and stop
   when their group's gas is gone. A commanded duty cycle (0..1) is turned into on/off pulses by pulse-width
   modulation with a minimum impulse bit: a valve never opens for less than `minOnTime`, and the delivered on-time
   tracks the commanded duty over time. Constants are illustrative, not measured Falcon 9 data. */
import {add,sub,scale,cross,normalize} from './vec.js';

export const G0=9.80665;
export const RCS_DEFAULTS={minOnTime:0.04};

export function createRcsState(thrusters,gasBudget={},options={}){
  const minOnTime=options.minOnTime??RCS_DEFAULTS.minOnTime;
  const gas={};
  for(const t of thrusters)if(!(t.group in gas))gas[t.group]=Math.max(0,gasBudget[t.group]??0);
  return {
    minOnTime,
    gas,
    gasUsed:Object.fromEntries(Object.keys(gas).map(g=>[g,0])),
    thrusters:thrusters.map(t=>({id:t.id,group:t.group,duty:0,credit:0,pulse:-1,onTime:0,firing:false,impulse:0})),
    firing:Object.fromEntries(thrusters.map(t=>[t.id,false])),
  };
}

/* Set duty cycles for the given thruster ids (others keep their command). Unknown ids are ignored. */
export function commandRcs(state,duties={}){
  for(const t of state.thrusters)if(t.id in duties){const d=+duties[t.id];t.duty=Number.isFinite(d)?Math.min(1,Math.max(0,d)):0;}
  return state;
}

/* Advance one step. specs is the ThrusterSpec array (same order or ids as the state). Returns step-averaged body
   force and moment about the centre of mass, gas used per group this step, and per-thruster firing flags. */
export function stepRcs(state,specs,{dt,centerOfMass=[0,0,0]}){
  const byId=new Map(specs.map(s=>[s.id,s]));
  let force=[0,0,0],moment=[0,0,0];
  const gasUsed={};
  const minOn=state.minOnTime;
  for(const t of state.thrusters){
    const s=byId.get(t.id);
    t.onTime=0;t.firing=false;
    if(!s||!(dt>0)){state.firing[t.id]=false;continue;}
    /* Demanded on-time accumulates; a zero command drops any residual so a stale credit never fires a pulse. */
    if(t.duty<=0&&t.pulse<0)t.credit=0;
    else t.credit=Math.min(t.credit+t.duty*dt,minOn+dt);
    /* Open once enough on-time is owed; high duty opens at once and pays the minimum bit back from later credit. */
    if(t.pulse<0&&t.duty>0&&t.credit>=minOn*(1-t.duty)-1e-12)t.pulse=0;
    let on=0;
    if(t.pulse>=0){
      on=Math.min(dt,Math.max(t.credit,minOn-t.pulse,0));
      const mdot=s.thrust/(s.isp*G0);
      const avail=state.gas[t.group]??0;
      if(mdot*on>avail)on=avail/mdot;
      if(on>0){
        const used=mdot*on;
        state.gas[t.group]=Math.max(0,avail-used);
        state.gasUsed[t.group]=(state.gasUsed[t.group]??0)+used;
        gasUsed[t.group]=(gasUsed[t.group]??0)+used;
      }
      t.credit=Math.max(t.credit-on,-minOn);
      t.pulse+=on;
      /* The pulse ends when it finished inside this step or the group ran dry. */
      if(on<dt-1e-12||on<=0)t.pulse=-1;
    }
    if(on>0){
      const f=scale(normalize(s.direction),s.thrust*on/dt);
      force=add(force,f);
      moment=add(moment,cross(sub(s.position,centerOfMass),f));
      t.onTime=on;t.firing=true;t.impulse+=s.thrust*on;
    }
    state.firing[t.id]=t.firing;
  }
  return {force,moment,gasUsed,firing:{...state.firing}};
}

/* Allocate a body-frame torque (about centerOfMass) and optional force to duty cycles in [0,1] by bounded least
   squares (projected Gauss-Seidel). When `force` is null the net force is only softly discouraged, so torque
   comes first. options.gas ({group:kg}) excludes thrusters whose group is empty. Returns
   {duty:{[id]:0..1}, saturated, achieved:{moment, force}}. */
export function rcsAllocate(torque,force,specs,centerOfMass=[0,0,0],options={}){
  const n=specs.length;
  const arms=specs.map(s=>sub(s.position,centerOfMass));
  const L=Math.max(1,...arms.map(a=>Math.hypot(...a)));
  const forceWeight=force?1:(options.freeForceWeight??0.05);
  const target=[...scale(torque,1/L),...scale(force??[0,0,0],forceWeight)];
  const cols=specs.map((s,i)=>{const d=normalize(s.direction),f=scale(d,s.thrust),m=cross(arms[i],f);return [...scale(m,1/L),...scale(f,forceWeight)];});
  const enabled=specs.map(s=>!options.gas||(options.gas[s.group]??0)>0);
  const H=cols.map(a=>cols.map(b=>a.reduce((acc,v,k)=>acc+v*b[k],0)));
  const g=cols.map(a=>a.reduce((acc,v,k)=>acc+v*target[k],0));
  const scaleH=Math.max(1e-30,...H.map((r,i)=>r[i]));
  const reg=1e-6*scaleH;
  const x=new Array(n).fill(0);
  for(let sweep=0;sweep<(options.iterations??300);sweep++){
    let delta=0;
    for(let i=0;i<n;i++){
      if(!enabled[i]){x[i]=0;continue;}
      let r=-g[i];
      for(let j=0;j<n;j++)r+=H[i][j]*x[j];
      r+=reg*x[i];
      const xi=Math.min(1,Math.max(0,x[i]-r/(H[i][i]+reg)));
      delta=Math.max(delta,Math.abs(xi-x[i]));x[i]=xi;
    }
    if(delta<1e-9)break;
  }
  let am=[0,0,0],af=[0,0,0];
  specs.forEach((s,i)=>{if(x[i]<=0)return;const f=scale(normalize(s.direction),s.thrust*x[i]);af=add(af,f);am=add(am,cross(arms[i],f));});
  const err=Math.hypot(...sub(am,torque));
  const ferr=force?Math.hypot(...sub(af,force)):0;
  const tol=options.tolerance??0.02;
  /* Torque tolerance also scales with any requested force times the reference arm, so a pure-force request is judged fairly. */
  const saturated=err>tol*(Math.hypot(...torque)+(force?L*Math.hypot(...force):0))+1e-6||(force?ferr>tol*Math.hypot(...force)+1e-6:false);
  return {duty:Object.fromEntries(specs.map((s,i)=>[s.id,x[i]])),saturated,achieved:{moment:am,force:af}};
}
