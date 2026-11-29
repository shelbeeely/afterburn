// Reduced-order fault mechanics. Material/ramp parameters are illustrative,
// not measured vehicle limits or a finite-element/combustion solver.
import {activePosition,activeVelocity,attitude,rotate,bodyOrigin,bodyRotation,cross} from './staging.js';
const G=9.80665,add=(a,b)=>a.map((v,i)=>v+b[i]),scale=(v,k)=>v.map(x=>x*k);
export function failureRegion(s,index){const radius=s.vehicleId==='saturn-v'?(index<2?5.05:3.3):s.vehicleId==='sls'||s.vehicleId?.startsWith('shuttle')?4.2:1.85;const prior=s.stages.slice(0,index).reduce((n,p)=>n+(p.offset??0),0),height=index===s.stages.length-1&&s.vehicleHeight?Math.max(12,s.vehicleHeight-prior):s.stages[index]?.offset>0?s.stages[index].offset:s.vehicleHeight??52;return {index,radius,height,low:index===0?8:3,high:index===0?24:10,panels:12};}
// Scenario regions: 'nose'/'payload' sit at the top of the uppermost stage, 'base' at the aft end.
function scenarioRegion(region,where){if(where==='nose')return {...region,low:Math.max(3,region.height-14),high:Math.max(6,region.height-4)};if(where==='payload')return {...region,low:Math.max(3,region.height-8),high:Math.max(5,region.height-2)};if(where==='base')return {...region,low:1,high:8};return region;}
export function createStructuralFailure(s,f){const top=f.region==='nose'||f.region==='payload',index=top?s.stages.length-1:f.region==='base'?s.stage:(f.mode==='pressurization'||f.jointCollapse)?Math.min(s.stage+1,s.stages.length-1):s.stage,region=scenarioRegion(failureRegion(s,index),f.region),component=f.pieces.find(p=>p.index===index),carried=f.pieces.filter(p=>p.index>=index||p.fragment).reduce((n,p)=>n+p.mass,0);for(const p of f.pieces)p.fuelMass=p.index!==undefined?s.stagePropellant[p.index]:p.side!==undefined?s.sidePropellant[p.side]:0;return {...region,pressureRate:2e6,heatingRate:230,mode:f.mode,pressure:250000,wallTemperature:Math.max(240,s.temperature??288),thickness:.006,yieldStrength:225e6,nominalPressure:250000,axialStress:carried*G/(2*Math.PI*region.radius*.006),damage:0,utilization:0,firstOpening:null,released:new Set(),shellMass:Math.min(component.mass*.12,s.stages[index].dryMass*.18),front:((f.seed|0)%12+12)%12,ventedMass:0,temperatureDamage:0};}
function integrate(b,dt){if(b.supported)return;const drag=Math.exp(-dt*.025);for(let i=0;i<3;i++){const a=i===1?-G:0;b.position[i]+=b.velocity[i]*dt+.5*a*dt*dt;b.velocity[i]=(b.velocity[i]+a*dt)*drag;}if(b.position[1]<(b.groundRadius??.25)){b.position[1]=b.groundRadius??.25;b.velocity[1]=Math.abs(b.velocity[1])*.05;b.velocity[0]*=Math.exp(-dt*5);b.velocity[2]*=Math.exp(-dt*5);}}
function panelThreshold(m,i){const distance=Math.min((i-m.front+12)%12,(m.front-i+12)%12);return .38+distance*.075+(i%3)*.018;}
function componentFor(s){return s.failure.pieces.find(p=>p.index===s.failure.structure.index);}
function releasePanel(s,i){const f=s.failure,m=f.structure,parent=componentFor(s),angle=(i+.5)*Math.PI*2/m.panels,center=[Math.cos(angle)*m.radius,(m.low+m.high)/2,Math.sin(angle)*m.radius],anchor=parent.anchor,q=f.lowerAssembly?bodyRotation(f.lowerAssembly,s.time):attitude(s.thrustAngle,s.heading),root=f.lowerAssembly?bodyOrigin(f.lowerAssembly,s.time):activePosition(s),mass=m.shellMass/m.panels;
 const local=add(anchor,center),origin=add(root,rotate(q,local));
 const speed=Math.min(30,Math.sqrt(Math.max(0,m.pressure)*Math.PI*m.radius*m.radius*(m.high-m.low)*.015/Math.max(1,m.shellMass)));
 const dv=rotate(q,[Math.cos(angle)*speed,0,Math.sin(angle)*speed]),lever=[0,(i%3-1)*(m.high-m.low)*.12,0],inertia=((m.high-m.low)**2+(m.radius*Math.PI/6)**2)/12,omega=rotate(q,scale(cross(lever,[Math.cos(angle)*speed,0,Math.sin(angle)*speed]),1/Math.max(1,inertia)));
 const velocity=f.lowerAssembly?f.lowerAssembly.velocity:activeVelocity(s);
 const body={id:'shell-'+i,panel:i,stageIndex:m.index,mass,center,anchor:[...anchor],position:origin,velocity:add(velocity,dv),rotation:[...q],angularVelocity:omega,created:s.time,groundRadius:.25};
 parent.mass-=mass;f.fragments.push(body);m.released.add(i);
 if(f.lowerAssembly&&!f.lowerAssembly.supported){f.lowerAssembly.velocity=f.lowerAssembly.velocity.map((v,k)=>v-dv[k]*mass/Math.max(1,f.lowerAssembly.mass-mass));}
 if(m.firstOpening===null){m.firstOpening=f.age;f.ruptureTime=f.age;f.origin=[...origin];f.venting=true;s.events.push({type:'shell-rupture',time:s.time,stage:m.index,panel:i});}
}
function assembly(s,members,name,supported){const mass=members.reduce((n,p)=>n+p.mass,0),center=[0,0,0];for(const p of members)for(let i=0;i<3;i++)center[i]+=(p.anchor[i]+p.center[i])*p.mass/Math.max(1,mass);const q=attitude(s.thrustAngle,s.heading);return {id:name,mass,center,position:add(activePosition(s),rotate(q,center)),rotation:q,velocity:supported?[0,0,0]:activeVelocity(s),angularVelocity:[0,0,0],created:s.time,supported,members,groundRadius:center[1]};}
function breakLoadPath(s){const f=s.failure,m=f.structure,parent=componentFor(s),payload=s.payload&&m.index===s.stages.length-1&&!f.hasPayload?s.payload:0,headMass=payload+(parent.mass-payload)*.34;
 parent.mass-=headMass;const head={id:'head-'+m.index,fragment:'head',stageIndex:m.index,mass:headMass,fuelMass:parent.fuelMass*.34,center:[0,m.high+(m.height-m.high)*.45,0],anchor:[...parent.anchor]};parent.fuelMass-=head.fuelMass;parent.center=[0,m.low*.5,0];parent.ruptured=true;parent.destroyed=false;f.pieces.push(head);
 const top=f.pieces.filter(p=>p===head||p.fragment==='payload'||p.index>m.index),lower=f.pieces.filter(p=>!top.includes(p));f.lowerAssembly=assembly(s,lower,'lower-structure',f.padSupported);f.upperAssembly=assembly(s,top,'upper-structure',false);f.upperAssembly.groundRadius=Math.max(.25,f.upperAssembly.center[1]-parent.anchor[1]-m.high);
 // A small vent reaction follows the first failed panel; no staging spring impulse.
 const angle=(m.front+.5)*Math.PI/6,dv=rotate(f.upperAssembly.rotation,[Math.cos(angle)*1.2,0,Math.sin(angle)*1.2]);f.upperAssembly.velocity=add(f.upperAssembly.velocity,dv);f.upperAssembly.angularVelocity=rotate(f.upperAssembly.rotation,[Math.sin(angle)*.035,0,-Math.cos(angle)*.035]);
 if(!f.lowerAssembly.supported){const impulse=[0,0,0];for(const p of f.fragments)for(let i=0;i<3;i++)impulse[i]+=(p.velocity[i]-activeVelocity(s)[i])*p.mass;for(let i=0;i<3;i++)f.lowerAssembly.velocity[i]-=(impulse[i]+dv[i]*f.upperAssembly.mass)/Math.max(1,f.lowerAssembly.mass);}
 for(const p of lower){p.supported=f.padSupported;p.supportParent=f.padSupported?'pad':null;p.attachedTo='lower-structure';}
 for(const p of top){p.supported=false;p.supportParent=null;p.attachedTo='upper-structure';}
 f.broken=true;f.ruptureTime??=f.age;f.venting=true;f.sequence='tank-rupture';f.velocity=activeVelocity(s);f.mountState=f.padSupported?'intact':'released';
 if(m.weakJoint)s.events.push({type:'failure-joint-rupture',time:s.time});s.events.push({type:'failure-supports-lost',time:s.time,cause:'ruptured-shell-load-path',stage:m.index});
}
function syncComponents(s,b){b.mass=b.members.reduce((n,p)=>n+p.mass,0);const origin=bodyOrigin(b,s.time),q=bodyRotation(b,s.time);for(const p of b.members){const offset=rotate(q,add(p.anchor,p.center));p.position=add(origin,offset);p.velocity=add(b.velocity,cross(b.angularVelocity,rotate(q,add(add(p.anchor,p.center),scale(b.center,-1)))));p.rotation=b.rotation;p.angularVelocity=b.angularVelocity;p.created=b.created;}}
function ventFuel(s,dt){const f=s.failure,m=f.structure;const leak=f.mode==='propellant-leak'||f.venting;if(!leak||!f.combustive)return;const available=s.stagePropellant[m.index],area=f.venting?.06+.018*m.released.size:.0015,flow=.62*area*Math.sqrt(2*1000*Math.max(10000,m.pressure)),dm=Math.min(available,flow*dt);if(dm<=0)return;const parts=f.pieces.filter(p=>p.index===m.index||p.stageIndex===m.index),fuel=parts.reduce((n,p)=>n+(p.fuelMass??0),0);for(const p of parts){const share=fuel>0?(p.fuelMass??0)/fuel:0;p.mass-=dm*share;p.fuelMass=Math.max(0,(p.fuelMass??0)-dm*share);}s.stagePropellant[m.index]-=dm;s.mass-=dm;m.ventedMass+=dm;}
// Pressure-release collapse: the shell crumples onto its mounts (or the ground) in place.
function crumple(s,type){const f=s.failure,m=f.structure;f.broken=true;f.venting=true;f.ruptureTime??=f.age;f.sequence='pressure-release';const height=s.height??0;for(const p of f.pieces){if(p.index===0)p.center[1]*=.8;else if(p.index!==undefined)p.anchor[1]-=8;p.position=add(activePosition(s),rotate(attitude(s.thrustAngle,s.heading),add(p.anchor,p.center)));p.velocity=[0,0,0];p.rotation=attitude(s.thrustAngle,s.heading);p.angularVelocity=[0,0,0];p.created=s.time;p.supported=f.padSupported||height<=0;}s.events.push({type,time:s.time,stage:m.index});}
export function advanceStructuralFailure(s,dt){const f=s.failure,m=f.structure,fire=f.combustive&&f.mode!=='pressurization',open=m.released.size/m.panels;
 if(f.mode==='cryo-collapse')m.pressure=Math.max(0,m.pressure-180000*dt);
 else m.pressure=Math.max(10000,m.pressure+(((f.mode==='pressurization'||f.mode==='bulkhead-blowoff'||f.mode==='thrust-puck')&&!f.broken&&!f.hopped?m.pressureRate:fire&&!f.broken?20000:0)-m.pressure*open*(f.broken?8:.5))*dt);
 if(fire)m.wallTemperature+=m.heatingRate*dt;
 const thermal=Math.max(.08,1-Math.max(0,m.wallTemperature-400)/500),allowable=m.yieldStrength*thermal,hoop=m.pressure*m.radius/m.thickness,axialCapacity=m.axialStress*1.8*thermal*(m.weakJoint?.3:1)*(.1+.9*Math.min(1,m.pressure/m.nominalPressure));
 m.utilization=f.mode==='cryo-collapse'?m.axialStress/Math.max(1,axialCapacity):Math.max(hoop/(allowable*(m.weakJoint?.35:1)),m.axialStress/Math.max(1,axialCapacity));
 if(f.collisionContact)m.utilization=Math.max(m.utilization,8);
 m.damage=Math.min(1,m.damage+Math.max(0,m.utilization-1)*4*dt);f.damage=m.damage;
 if(f.mode==='cryo-collapse'){
  if(m.damage>=1&&!f.broken)crumple(s,'shell-buckling');
 }else if(f.mode==='base-vapor'){
  // Ignited vapour under the vehicle damages the aft skirt locally; the stack stays on its mounts.
  if(f.age>=f.delay&&m.released.size<2){m.pressure=150000;releasePanel(s,m.front);releasePanel(s,(m.front+1)%m.panels);m.damage=f.damage=.5;}
 }else if(f.mode==='thrust-puck'){
  for(let i=0;i<m.panels;i++)if(!m.released.has(i)&&m.damage>=panelThreshold(m,i))releasePanel(s,i);
  // The failed aft structure vents the pressurized tank downward and lifts the stack off its
  // mounts (illustrative ~3 m hop); it crumples when it lands.
  if(!f.hopped&&m.damage>=1){f.hopped=true;f.hopTime=f.age;f.padSupported=false;f.mountState='released';s.vy=Math.sqrt(2*G*3);s.events.push({type:'thrust-structure-failure',time:s.time});}
  if(f.hopped&&!f.broken&&f.age>f.hopTime+.3&&s.height<=0)crumple(s,'landing-collapse');
 }else{
  for(let i=0;i<m.panels;i++)if(!m.released.has(i)&&m.damage>=panelThreshold(m,i))releasePanel(s,i);
  const fraction=1-m.released.size/m.panels,remainingCapacity=axialCapacity*fraction*fraction;
  if(!f.broken&&(m.damage>=1||m.released.size>=4&&m.axialStress>remainingCapacity)){breakLoadPath(s);
   // Bulkhead blow-off: the escaping test medium drives the separated head upward (illustrative ~60 ms blowdown).
   if(f.mode==='bulkhead-blowoff'&&f.upperAssembly){const dv=Math.min(45,m.pressure*Math.PI*m.radius*m.radius*.06/Math.max(1,f.upperAssembly.mass));f.upperAssembly.velocity=add(f.upperAssembly.velocity,rotate(f.upperAssembly.rotation,[0,dv,0]));f.blowoffSpeed=dv;s.events.push({type:'bulkhead-blowoff',time:s.time,speed:dv});}};
 }
 ventFuel(s,dt);
 if(f.lowerAssembly){integrate(f.lowerAssembly,dt);integrate(f.upperAssembly,dt);syncComponents(s,f.lowerAssembly);syncComponents(s,f.upperAssembly);}
 for(const p of f.fragments)integrate(p,dt);
}
