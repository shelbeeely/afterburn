import test from 'node:test';
import assert from 'node:assert/strict';
import {airAt,createFlight,advanceFlight} from '../dist/flight.js';
import {CloudField} from '../dist/cloud-field.js';
function run(temp,dt=1/120){const s=createFlight(()=>.5,{temperature:temp,wind:10});let loading=0;for(let i=0;i<Math.ceil(700/dt)&&!s.ended;i++){advanceFlight(s,dt);if(s.phase==='loading')loading+=dt;assert(Number.isFinite(s.height)&&Number.isFinite(s.mass));assert(s.propellant>=0);assert(s.mass>=19000);}assert(s.ended);return {...s,loading};}
test('ISA reference density and pressure at sea level and 11 km',()=>{assert(Math.abs(airAt(0).density-1.225)<.00001);assert(Math.abs(airAt(11000).pressure-22632.06)<.01);assert(airAt(32000).density<airAt(11000).density);assert(airAt(0,310).density<airAt(0,270).density);});
test('hot conditions increase loading heat loss and time',()=>{const cold=run(270),hot=run(310);assert(hot.boiloff>cold.boiloff);assert(hot.loading>cold.loading);assert(hot.height>cold.height);});
test('trajectory converges when timestep is halved',()=>{const a=run(288.15,1/60),b=run(288.15,1/120);assert(Math.abs(a.height-b.height)/b.height<.003);assert(Math.abs(a.downrange-b.downrange)/b.downrange<.003);});
test('cloud initialization is repeatable and advected fields remain finite',()=>{const w={temperature:288,base:800,cover:.65,wind:12},a=new CloudField(),b=new CloudField();a.reset(w,15);b.reset(w,15);assert.deepEqual(a.bytes,b.bytes);const before=a.bytes.slice();for(let i=0;i<20;i++)a.update(.5);assert.notDeepEqual(a.bytes,before);assert(a.temperature.every(Number.isFinite));assert(a.humidity.every(v=>v>=0&&Number.isFinite(v)));assert(a.liquid.every(v=>v>=0&&Number.isFinite(v)));});
