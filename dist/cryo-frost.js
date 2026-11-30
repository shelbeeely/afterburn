// Cryogenic frost, vent condensate and shed ice: three separate effects driven by propellant loading.
//  1. Attached frost: water vapour in the air condenses and freezes on tank walls chilled by propellant.
//     Liquid oxygen (~90 K) frosts heavily; chilled RP-1 (~266 K) only lightly. Frost forms where the
//     liquid wets the wall, so the frost line climbs with the fill level, and grows faster in humid air.
//  2. Vent clouds (in app.js emit): condensed water droplets and ice crystals made when cold vented
//     oxygen chills humid air. The oxygen itself is invisible.
//  3. Falling ice: at ignition and liftoff, vibration, acceleration and flexing tank walls shake frost
//     loose in patches; the shader removes those patches and IceShed drops the fragments.
// Rates and thicknesses are illustrative approximations, not measured frost-growth data.
import * as THREE from './vendor/three.webgpu.js';

// Tank sections by vehicle (metres above the vehicle base, vehicle-global like the Falcon 9 UVs).
// Positions are approximate layouts for the fleet models, not engineering drawings.
const SECTIONS={
 falcon9:[{stage:0,kind:'rp1',y0:3,y1:14},{stage:0,kind:'lox',y0:14.5,y1:41},{stage:1,kind:'lox',y0:46,y1:51.5},{stage:1,kind:'rp1',y0:51.5,y1:55}],
 'falcon-heavy':[{stage:0,kind:'rp1',y0:3,y1:14},{stage:0,kind:'lox',y0:14.5,y1:41},{stage:1,kind:'lox',y0:46,y1:51.5},{stage:1,kind:'rp1',y0:51.5,y1:55}],
 'saturn-v':[{stage:0,kind:'rp1',y0:6,y1:19},{stage:0,kind:'lox',y0:22,y1:40},{stage:1,kind:'lh2',y0:46,y1:60},{stage:1,kind:'lox',y0:42,y1:46}]
};
export function tankSections(id){return SECTIONS[id]??[{stage:0,kind:'lox',y0:.25,y1:.6,relative:true}];}
// How cold the wall gets, as a fraction of LOX's frosting power.
const COLD={lox:1,lh2:1,rp1:.28};

// Water vapour available to freeze out: relative humidity times saturation vapour density (Tetens),
// normalised to 1 at 100% RH and 25 C.
export function vapourFactor(humidity,airK){const c=airK-273.15,es=6.112*Math.exp(17.67*c/(c+243.5));return Math.max(0,humidity)*es/31.7;}

export class CryoFrost{
 constructor(){this.reset('falcon9',{humidity:.7,temperature:290});}
 reset(vehicleId,weather){this.id=vehicleId;this.weather=weather;this.sections=tankSections(vehicleId).map(s=>({...s,thickness:0,line:s.y0}));this.shed=0;this.lastShed=0;this.released=0;}
 // Advance with the flight state. Returns the frost fraction released this step (for falling ice).
 update(flight,dt,vehicleHeight=70){
  const loading=flight.phase==='loading',vapour=vapourFactor(this.weather.humidity??.7,this.weather.temperature??290);
  const virtual=loading?dt*240:dt; /* loading is simulated 240x faster than real time */
  for(const s of this.sections){
   const y0=s.relative?s.y0*vehicleHeight:s.y0,y1=s.relative?s.y1*vehicleHeight:s.y1,st=(flight.stages??[])[s.stage];
   const fill=Math.max(0,Math.min(1,((flight.stagePropellant??[])[s.stage]??0)/Math.max(1,st?.propellant??1)));
   const chilled=Math.max(0,Math.min(1,(230-flight.tankTemperature)/120)); /* wall chill-down before the liquid arrives */
   s.line=y0+fill*(y1-y0);s.y0w=y0;s.y1w=y1;
   if(loading||flight.time<2){ /* frost keeps forming until the vehicle moves off */
    const rate=COLD[s.kind]*vapour*chilled*(fill>.02?1:.15)/1500; /* ~25 virtual minutes to approach full build-up */
    s.thickness+=(1-s.thickness)*(1-Math.exp(-rate*virtual));
   }
  }
  // Shedding: vibration and acceleration from ignition shake frost loose over the first seconds of flight.
  let released=0;
  if(!loading&&flight.time>0&&!flight.failure){
   const throttle=flight.engine?.throttle??0,target=Math.min(.75,.75*(1-Math.exp(-flight.time*throttle/2.2)));
   if(target>this.shed){released=target-this.shed;this.shed=target;}
  }
  this.released=released;return released;
 }
 // Per-stage shader data: up to two sections per stage as vec4(y0, y1, frost line, cold * thickness).
 stageUniforms(stage){const out=[];for(const s of this.sections.filter(s=>s.stage===stage).slice(0,2))out.push(new THREE.Vector4(s.y0w??s.y0,s.y1w??s.y1,s.line,COLD[s.kind]*s.thickness));while(out.length<2)out.push(new THREE.Vector4(0,0,0,0));return out;}
 // Thickest frost on a stage (for vehicles drawn with a simple frost sleeve).
 maxThickness(stage=0){return Math.max(0,...this.sections.filter(s=>s.stage===stage).map(s=>COLD[s.kind]*s.thickness));}
}

// Falling ice: small tumbling flakes released from frosted bands at liftoff, drawn as one instanced mesh.
export class IceShed{
 constructor(scene,count=400){
  const g=new THREE.TetrahedronGeometry(1,0);g.scale(1,.18,.7); /* flat, irregular flakes */
  /* ice scatters light through itself: a weak white emission keeps small flakes reading white even when backlit */
  const iceMat=new THREE.MeshStandardNodeMaterial({color:0xf4f8fa,roughness:.3,metalness:0,emissive:0xdde8ef,emissiveIntensity:.35,side:THREE.DoubleSide});
  this.mesh=new THREE.InstancedMesh(g,iceMat,count);this.mesh.name='ice-shed';
  this.mesh.count=0;this.mesh.frustumCulled=false;this.mesh.castShadow=false;scene.add(this.mesh);
  this.n=count;this.alive=0;this.p=new Float32Array(count*3);this.v=new Float32Array(count*3);this.r=new Float32Array(count*3);this.w=new Float32Array(count*3);this.size=new Float32Array(count);this.age=new Float32Array(count);
  this.m=new THREE.Matrix4();this.q=new THREE.Quaternion();this.e=new THREE.Euler();this.pos=new THREE.Vector3();this.scl=new THREE.Vector3();
 }
 clear(){this.alive=0;this.mesh.count=0;}
 // Release `amount` (fraction of the frost band) of flakes from a band [y0,y1] on a body of radius r.
 spawn(amount,origin,axis,radius,bands,velocity,rng=Math.random){
  const want=Math.min(this.n-this.alive,Math.round(amount*900));
  for(let k=0;k<want;k++){
   const b=bands[Math.floor(rng()*bands.length)];if(!b||b.thickness<=.02)continue;
   const h=b.y0+rng()*(b.line-b.y0),a=rng()*Math.PI*2,i=this.alive++,o=i*3;
   const side=new THREE.Vector3(Math.cos(a),0,Math.sin(a));
   const p=origin.clone().addScaledVector(axis,h).addScaledVector(side,radius*1.02);
   this.p.set([p.x,p.y,p.z],o);
   const push=.6+rng()*1.6;this.v.set([velocity.x*.92+side.x*push,velocity.y*.92-rng()*.5,velocity.z*.92+side.z*push],o); /* sheds with the vehicle's velocity, then falls behind */
   this.r.set([rng()*6.3,rng()*6.3,rng()*6.3],o);this.w.set([(rng()-.5)*9,(rng()-.5)*9,(rng()-.5)*9],o);
   this.size[i]=(.05+rng()*.22)*(.5+b.thickness);this.age[i]=0;
  }
 }
 update(dt){
  let n=0;
  for(let i=0;i<this.alive;i++){
   const o=i*3;this.age[i]+=dt;
   /* gravity with flutter drag: flakes reach a slow terminal speed and drift */
   this.v[o+1]-=9.81*dt;for(let k=0;k<3;k++)this.v[o+k]*=Math.exp(-dt*(k===1?.9:.6));
   for(let k=0;k<3;k++){this.p[o+k]+=this.v[o+k]*dt;this.r[o+k]+=this.w[o+k]*dt;}
   if(this.p[o+1]<0||this.age[i]>9)continue; /* reached the ground or melted: drop it */
   if(n!==i){for(const arr of [this.p,this.v,this.r,this.w])arr.copyWithin(n*3,o,o+3);this.size[n]=this.size[i];this.age[n]=this.age[i];}
   n++;
  }
  this.alive=n;
  for(let i=0;i<n;i++){const o=i*3;this.e.set(this.r[o],this.r[o+1],this.r[o+2]);this.q.setFromEuler(this.e);this.pos.set(this.p[o],this.p[o+1],this.p[o+2]);this.scl.setScalar(this.size[i]);this.m.compose(this.pos,this.q,this.scl);this.mesh.setMatrixAt(i,this.m);}
  this.mesh.count=n;this.mesh.instanceMatrix.needsUpdate=true;
 }
}
