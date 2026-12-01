/* Hull status map: one compact RGBA8 texture per stage, driven only by sim state.
 *
 * Channels: R frost, G soot/scorch, B leak streak/wetness, A heat tint (0 = none, 255 = full).
 * Layout: columns = circumference (u = angle/2pi, angle = atan2(-z, x) in the stage's body frame,
 * so u increases from +x towards -z; the seam at u = 0/1 wraps), rows = height (v = (y - bottom)/(top - bottom),
 * row 0 at the bottom). The map is sampled in object space (height and angle), never through the asset's
 * authored UVs: the Falcon asset has mirrored UV islands (opposite UV winding on part of the shell), so a map
 * on those UVs would flip across the mirror line. Markings, decals and serials keep their unique albedo UVs
 * and are only tinted by this map, never moved or mirrored by it.
 *
 * Heights are in the vehicle body frame (+y to the nose, origin on the axis at the booster gimbal plane).
 * All rates and thresholds below are illustrative presentation constants, not measured vehicle data.
 *
 * The CPU state is a float field per channel; only rows whose quantized bytes change are rewritten and marked
 * dirty, and the texture is flagged for upload only when at least one row changed. The texture keeps mipmaps. */
import * as THREE from './vendor/three.webgpu.js';

export const HULL_WIDTH=64,HULL_HEIGHT=256;
/* Illustrative stage extents in the body frame (dist/sim/vehicle-f9.js: asset height = body y, split at 45.5) and the groups each map covers. */
export const HULL_STAGES={
 booster:{id:'booster',groups:['booster','interstage'],engineKinds:['M1D'],bottom:0,top:45.5,radius:1.83},
 upper:{id:'upper',groups:['upper'],engineKinds:['MVac'],bottom:42.7,top:70,radius:1.83}
};
export const HULL_TUNING={
 frostOnsetK:273,      /* wall below this collects frost when the air is humid */
 frostFullK:213,       /* fully frosted wall temperature */
 frostGrowTau:45,      /* s, frost build-up */
 frostMeltTau:25,      /* s, frost loss on a warm or dry wall at rest */
 frostShedTau:4,       /* s, frost shed by airflow once moving */
 frostShedSpeed:40,    /* m/s */
 sootRate:.05,         /* per second at full throttle at the base */
 sootScaleSea:1.5,     /* m, soot falloff above the base at sea level */
 sootScaleVacuum:12,   /* m, plume recirculation reaches higher once expanded */
 sootScaleRetro:30,    /* m, retro-propulsion wraps the plume around the barrel */
 heatThreshold:2.5e7,  /* qbar*speed proxy below which no tint accumulates */
 heatRate:2.5e-9,      /* tint per (proxy*s) above threshold */
 retroHeatRate:.04,    /* tint per second near the base during a retro burn */
 leakRate:.6,          /* wetness per (kg/s * s) at the streak core */
 leakRunPerKg:6,       /* m of streak per kg/s */
 leakDryTau:{LOX:20,'RP-1':400},
 uploadInterval:.1     /* s, minimum time between uploads */
};
const RUNNING=new Set(['ignition','spinup','mainstage']);

function hash(i,j,k=0){let h=(i*374761393+j*668265263+k*2246822519)>>>0;h=Math.imul(h^(h>>>13),1274126177)>>>0;return ((h^(h>>>16))>>>0)/4294967296;}
function smooth(e0,e1,x){const t=Math.min(1,Math.max(0,(x-e0)/(e1-e0)));return t*t*(3-2*t);}
function idAngle(id){let h=0;for(const c of String(id))h=Math.imul(h^c.charCodeAt(0),16777619)>>>0;return (h/4294967296)*Math.PI*2;}

/* stage: 'booster' | 'upper' | {id, groups, engineKinds, bottom, top, radius}. */
export function createHullState(stage='booster',{width=HULL_WIDTH,height=HULL_HEIGHT,tuning}={}){
 const base=typeof stage==='string'?HULL_STAGES[stage]:{...(HULL_STAGES[stage?.id]??{}),...stage};
 if(!base||!(base.top>base.bottom))throw new Error('Unknown hull stage');
 const n=width*height,data=new Uint8Array(n*4);
 const texture=new THREE.DataTexture(data,width,height,THREE.RGBAFormat);
 texture.name='hull-state-'+base.id;texture.colorSpace=THREE.NoColorSpace;texture.wrapS=THREE.RepeatWrapping;texture.wrapT=THREE.ClampToEdgeWrapping;
 texture.magFilter=THREE.LinearFilter;texture.minFilter=THREE.LinearMipmapLinearFilter;texture.generateMipmaps=true;texture.needsUpdate=true;
 /* Per-texel jitter makes the frost line and soot edge irregular without any runtime randomness. */
 const grain=new Float32Array(n);for(let r=0;r<height;r++)for(let c=0;c<width;c++)grain[r*width+c]=hash(c,r)*.6+hash(c>>2,r>>3,1)*.4;
 return {stage:base,width,height,tuning:{...HULL_TUNING,...tuning},texture,data,
  frost:new Float32Array(n),soot:new Float32Array(n),leak:new Float32Array(n),heat:new Float32Array(n),grain,
  rowDirty:new Uint8Array(height),dirtyRows:0,uploads:0,sinceUpload:Infinity,pending:false,time:0,engineTime:0,detached:false};
}

/* A part that breaks or separates away keeps a copy of the map it had at that moment. */
export function forkHullState(h,overrides={}){
 const f=createHullState({...h.stage,...overrides},{width:h.width,height:h.height,tuning:h.tuning});
 for(const k of ['frost','soot','leak','heat'])f[k].set(h[k]);f.data.set(h.data);f.time=h.time;f.engineTime=h.engineTime;f.detached=true;f.texture.needsUpdate=true;return f;
}

export const rowHeight=(h,row)=>h.stage.bottom+(row+.5)/h.height*(h.stage.top-h.stage.bottom);
export const hullRow=(h,y)=>Math.floor((y-h.stage.bottom)/(h.stage.top-h.stage.bottom)*h.height);
/* Column centre angle, matching the shader's atan2(-z, x). */
export const columnAngle=(h,col)=>(col+.5)/h.width*Math.PI*2;

function axisY(q){const [x,y,z,w]=q;return [2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)];}

/* Collect tank inputs for this stage. Accepts FlightView frost entries and/or TankState + TankSpec arrays. */
function tanksFor(h,input){
 const out=[],groups=h.stage.groups,specs=input.tankSpecs??[],byId=new Map(specs.map(s=>[s.id,s]));
 const states=input.tanks??[],seen=new Set();
 for(const s of states){const spec=byId.get(s.id);if(spec?.group&&!groups.includes(spec.group))continue;if(!spec&&groups.length&&s.group&&!groups.includes(s.group))continue;seen.add(s.id);
  out.push({id:s.id,propellant:spec?.propellant,bottomY:spec?.bottomY??s.bottomY,topY:spec?.topY??s.topY,fillHeight:s.fillHeight??0,wallTemperature:s.wallTemperature??288,leakMassFlow:s.leakMassFlow??0,leakY:s.leakY??spec?.leakY,leakAngle:s.leakAngle??spec?.leakAngle});}
 for(const f of input.body?.frost??[]){if(seen.has(f.tankId))continue;const spec=byId.get(f.tankId);if(spec?.group&&!groups.includes(spec.group))continue;
  /* Without a spec, keep only frost entries that overlap this stage's extent. */
  if(!spec&&(f.bottomY>h.stage.top||f.bottomY+f.fillHeight<h.stage.bottom))continue;
  out.push({id:f.tankId,propellant:spec?.propellant,bottomY:f.bottomY,topY:spec?.topY,fillHeight:f.fillHeight??0,wallTemperature:f.wallTemperature??288,leakMassFlow:f.leakMassFlow??0});}
 return out;
}
function enginesFor(h,input){
 const kinds=h.stage.engineKinds,groups=h.stage.groups,specs=new Map((input.engineSpecs??[]).map(s=>[s.id,s]));
 const list=input.engines??input.body?.engines??[];
 return list.filter(e=>{const spec=specs.get(e.id);if(spec?.group)return groups.includes(spec.group);return !e.kind||kinds.includes(e.kind);});
}

/* input: {body (FlightView body), tanks?:[TankState], tankSpecs?, engines?:[EngineState|EngineView], engineSpecs?,
 *         humidity? 0..1, scorch?:[{y, angle?, width?, rate}] (fire exposure from failure sources)}.
 * Engines are assigned to this stage by engineSpecs[].group, else by EngineView.kind (M1D booster, MVac upper);
 * pass engineSpecs with raw EngineStates (they carry no kind), or every engine counts for every stage. */
export function updateHullState(h,input={},dt=0){
 h.rowDirty.fill(0);h.dirtyRows=0;
 if(!(dt>0))return h;
 const T=h.tuning,W=h.width,H=h.height,{bottom,top}=h.stage,span=top-bottom,body=input.body??{};h.time+=dt;
 const speed=body.speed??(body.velocity?Math.hypot(...body.velocity):0),altitude=body.altitude??0,qbar=body.qbar??0;
 const humidity=input.humidity??.7,moving=smooth(T.frostShedSpeed*.25,T.frostShedSpeed,speed);
 const frost=h.frost,soot=h.soot,leak=h.leak,heat=h.heat,grain=h.grain;
 /* Frost: target coverage inside each tank's wetted band from its wall temperature; otherwise melt/shed. */
 const target=new Float32Array(H);
 for(const t of tanksFor(h,input)){
  const cold=smooth(T.frostOnsetK,T.frostFullK,t.wallTemperature)*smooth(.25,.6,humidity);if(!(cold>0)||!(t.fillHeight>0))continue;
  const r0=Math.max(0,hullRow(h,t.bottomY)),r1=Math.min(H-1,hullRow(h,t.bottomY+t.fillHeight));
  for(let r=r0;r<=r1;r++)target[r]=Math.max(target[r],cold);
 }
 const grow=1-Math.exp(-dt/T.frostGrowTau),loss=1-Math.exp(-dt/(moving>0?T.frostShedTau/Math.max(.05,moving):T.frostMeltTau));
 for(let r=0;r<H;r++){const tr=target[r]*(1-moving);for(let c=0;c<W;c++){const i=r*W+c,goal=tr>0?Math.min(1,tr*(.75+.5*grain[i])):0,v=frost[i];frost[i]=goal>v?v+(goal-v)*grow:v+(goal-v)*loss;}}
 /* Soot: grows only while this stage's engines run, from the base upward; retro burns wrap it higher. */
 const engines=enginesFor(h,input);let thrust=0;for(const e of engines)if(RUNNING.has(e.mode)&&!e.failed)thrust+=Math.max(0,Math.min(1,e.throttle??1));
 thrust/=Math.max(1,engines.length);
 let retro=0;if(body.quaternion&&body.velocity&&speed>1){const a=axisY(body.quaternion);retro=Math.max(0,-(a[0]*body.velocity[0]+a[1]*body.velocity[1]+a[2]*body.velocity[2])/speed);}
 if(thrust>0){
  h.engineTime+=dt;const expand=smooth(0,40000,altitude),scale=T.sootScaleSea+(T.sootScaleVacuum-T.sootScaleSea)*expand+T.sootScaleRetro*retro*smooth(50,400,speed);
  const rate=T.sootRate*thrust*dt;
  for(let r=0;r<H;r++){const y=rowHeight(h,r)-bottom,k=rate*Math.exp(-y/scale);if(k<1e-6)break;for(let c=0;c<W;c++){const i=r*W+c;soot[i]+=(1-soot[i])*k*(.6+.8*grain[i]);}}
 }
 /* Heat tint: entry heating proxy (qbar*speed) on a tail-first body, plus base heating during retro burns. */
 const proxy=qbar*speed*retro,heatDose=(Math.max(0,proxy-T.heatThreshold)*T.heatRate+T.retroHeatRate*retro*thrust)*dt;
 if(heatDose>0)for(let r=0;r<H;r++){const y=rowHeight(h,r)-bottom,k=heatDose*Math.exp(-y/(span*.25));if(k<1e-6)break;for(let c=0;c<W;c++){const i=r*W+c;heat[i]+=(1-heat[i])*k*(.7+.6*grain[i]);}}
 /* Fire exposure from failure sources scorches locally (soot plus heat). */
 for(const s of input.scorch??[]){const r0=hullRow(h,s.y),rad=Math.max(1,Math.round((s.width??2)/span*H)),a=s.angle,k=(s.rate??.2)*dt;
  for(let r=Math.max(0,r0-rad);r<=Math.min(H-1,r0+rad*2);r++)for(let c=0;c<W;c++){let d=0;if(a!==undefined){d=Math.abs(columnAngle(h,c)-((a%(Math.PI*2))+Math.PI*2)%(Math.PI*2));d=Math.min(d,Math.PI*2-d);}const w=k*Math.exp(-(((r-r0)/rad)**2)*.5)*(a===undefined?1:Math.exp(-((d*h.stage.radius/(s.width??2))**2)));const i=r*W+c;soot[i]+=(1-soot[i])*w;heat[i]+=(1-heat[i])*w*.5;}}
 /* Leak streaks: wetness runs aft (down the body) from the leak point while leakMassFlow > 0; dries afterwards. */
 let dryRate=1/60;
 for(const t of tanksFor(h,input)){
  const tau=T.leakDryTau[t.propellant]??60;
  const y0=t.leakY??t.bottomY,rLeak=hullRow(h,y0); /* same default as dist/sim/tanks.js: leak at the tank bottom */
  if(t.leakMassFlow>0){const ang=t.leakAngle??idAngle(t.id),run=Math.min(span,1+T.leakRunPerKg*t.leakMassFlow),rEnd=hullRow(h,y0-run),halfW=Math.max(.6,Math.min(W/8,1+Math.sqrt(t.leakMassFlow)*2));
   const cc=ang/(Math.PI*2)*W-.5;
   for(let r=Math.max(0,rEnd);r<=Math.min(H-1,rLeak);r++){const along=(rLeak-r)/Math.max(1,rLeak-rEnd),wob=Math.sin(r*.37+cc)*.6;
    for(let dc=-Math.ceil(halfW*2);dc<=Math.ceil(halfW*2);dc++){const c=((Math.round(cc+wob)+dc)%W+W)%W,i=r*W+c,w=Math.exp(-((dc/halfW)**2))*(1-.6*along);leak[i]+=(1-leak[i])*Math.min(1,T.leakRate*t.leakMassFlow*dt*w);}}}
  dryRate=Math.max(dryRate,1/tau);
 }
 /* Wetness dries at the fastest-drying propellant rate on this stage (default 60 s without tank input). */
 const dryK=1-Math.exp(-dt*dryRate);for(let i=0;i<leak.length;i++)if(leak[i]>0)leak[i]-=leak[i]*dryK;
 /* Quantize into the texture; mark only rows whose bytes changed. */
 const d=h.data;for(let r=0;r<H;r++){let changed=false;for(let c=0;c<W;c++){const i=r*W+c,o=i*4,R=Math.round(frost[i]*255),G=Math.round(soot[i]*255),B=Math.round(leak[i]*255),A=Math.round(heat[i]*255);
  if(d[o]!==R||d[o+1]!==G||d[o+2]!==B||d[o+3]!==A){d[o]=R;d[o+1]=G;d[o+2]=B;d[o+3]=A;changed=true;}}if(changed){h.rowDirty[r]=1;h.dirtyRows++;h.pending=true;}}
 h.sinceUpload+=dt;if(h.pending&&h.sinceUpload>=T.uploadInterval){h.texture.needsUpdate=true;h.uploads++;h.sinceUpload=0;h.pending=false;}
 return h;
}

/* Mean channel coverage over a height band (for tests and diagnostics). */
export function hullCoverage(h,channel,y0=h.stage.bottom,y1=h.stage.top){const k={frost:0,soot:1,leak:2,heat:3}[channel];let s=0,n=0;
 for(let r=Math.max(0,hullRow(h,y0));r<=Math.min(h.height-1,hullRow(h,y1)-1);r++)for(let c=0;c<h.width;c++){s+=h.data[(r*h.width+c)*4+k];n++;}return n?s/n/255:0;}
export function disposeHullState(h){h.texture.dispose();}
