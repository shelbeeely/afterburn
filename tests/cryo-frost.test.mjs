import test from 'node:test';import assert from 'node:assert/strict';import * as T from '../dist/vendor/three.webgpu.js';
import {CryoFrost,IceShed,vapourFactor} from '../dist/cryo-frost.js';import {FLEET} from '../dist/fleet-data.js';import {createFlight,advanceFlight} from '../dist/flight.js';
const def=FLEET.find(v=>v.id==='falcon9');
function load(humidity,until=f=>f.phase!=='loading',dt=1/30){const w={temperature:295,wind:5,humidity};const f=createFlight(()=>.5,w,def),c=new CryoFrost();c.reset('falcon9',w);const history=[];
 for(let i=0;i<20000&&!until(f);i++){advanceFlight(f,dt);c.update(f,dt,70);history.push({fill:(f.stagePropellant[0])/f.stages[0].propellant,lox:c.sections[1].thickness,line:c.sections[1].line});}return {f,c,history};}
test('frost grows progressively over the cold tank sections during loading, LOX far more than RP-1',()=>{
 const {c,history}=load(.8);const mid=history[Math.floor(history.length/2)],end=history.at(-1);
 assert(mid.lox>0&&end.lox>mid.lox,'grows over the load: '+[mid.lox,end.lox]);
 const rp1=c.sections.find(s=>s.kind==='rp1'&&s.stage===0),lox=c.sections.find(s=>s.kind==='lox'&&s.stage===0);
 assert(lox.thickness>.05&&rp1.thickness>0,'both sections frost; RP-1 lightly');
 const u=c.stageUniforms(0),loxU=u.find(v=>v.x===14.5),rpU=u.find(v=>v.x===3);assert(loxU.w>rpU.w*2,'LOX frosts much more than chilled RP-1');
});
test('humid air builds more frost than dry air at the same tank temperature',()=>{
 const humid=load(.92).c.sections[1].thickness,dry=load(.4).c.sections[1].thickness;assert(humid>dry*1.4,[humid,dry]);
 assert(vapourFactor(.9,300)>vapourFactor(.9,280),'warm humid air carries more water');
});
test('the frost line climbs with the propellant fill level',()=>{
 const {history}=load(.8);const early=history.find(h=>h.fill>.2&&h.fill<.3),late=history.at(-1);
 assert(early&&late.line>early.line,'line rises: '+[early?.line,late.line]);assert(Math.abs(late.line-(14.5+late.fill*(41-14.5)))<1e-6);
});
test('frost sheds only once the engines run, never during loading; flakes fall and land',()=>{
 const {f,c}=load(.85);assert.equal(c.shed,0,'no shedding while loading');
 let released=0;for(let i=0;i<150;i++){advanceFlight(f,1/30);released+=c.update(f,1/30,70);}
 assert(c.shed>.2&&released>.2,'vibration and acceleration shed frost after ignition');
 const scene=new T.Scene(),ice=new IceShed(scene,200);ice.spawn(.1,new T.Vector3(0,5,0),new T.Vector3(0,1,0),1.87,c.sections.map(s=>({y0:s.y0w,line:s.line,thickness:s.thickness})),new T.Vector3(0,2,0),()=>.37);
 assert(ice.alive>10,'flakes released');const before=ice.alive;for(let i=0;i<60;i++)ice.update(1/30);
 assert(ice.alive>0&&ice.p[1]<40,'falling');for(let i=0;i<600;i++)ice.update(1/30);assert(ice.alive<before&&ice.alive===0,'landed or melted');
});
