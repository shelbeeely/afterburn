import test from 'node:test';import assert from 'node:assert/strict';
import {plateUV,plateDirection,plateBasis,decodePlateDepth,encodePlateDepth} from '../dist/plates.js';
const manifest={origin:[180,20,330],forward:[-.479,-.878],lon:[-30,30],lat:[-25,22],near:.5,far:200000};
test('plate projection round-trips direction <-> uv and matches the bake basis (R = F x up)',()=>{
 const {F,R}=plateBasis(manifest);const cross=[F[1]*0-F[2]*1,F[2]*0-F[0]*0,F[0]*1-F[1]*0];
 for(let i=0;i<3;i++)assert(Math.abs(R[i]-cross[i])<1e-9);
 for(const [u,v] of [[.5,.5],[0,0],[1,1],[.13,.87],[.9,.2]]){const [uu,vv]=plateUV(plateDirection(u,v,manifest),manifest);assert(Math.abs(uu-u)<1e-9&&Math.abs(vv-v)<1e-9,[u,v,uu,vv]);}
 const centre=plateDirection(.5,(0-manifest.lat[0])/(manifest.lat[1]-manifest.lat[0]),manifest);assert(Math.abs(centre[0]-F[0])<1e-9&&Math.abs(centre[2]-F[2])<1e-9&&Math.abs(centre[1])<1e-9,'zero lon/lat is the horizontal forward');
 const right=plateUV([R[0],0,R[2]],manifest);assert(right[0]>1,'longitude increases to the right');
});
test('plate depth survives the 16-bit log encoding within 0.02% from 1 m to 20 km',()=>{
 for(const d of [1,12.5,48,384,1600,20000]){const [r,g]=encodePlateDepth(d,manifest);const back=decodePlateDepth(r,g,manifest);assert(Math.abs(back-d)/d<2e-4,[d,back]);}
});
test('every plate shot sits exactly at its broadcast rig camera for each baked offset',async()=>{
 const fs=await import('node:fs'),{CAMERAS}=await import('../dist/camera-rig.js');
 const shots=JSON.parse(fs.readFileSync(new URL('../scripts/plates/shots.json',import.meta.url),'utf8')),rig={liftoff:'padOverview',engineCloseup:'engineCloseup',liftoffTracker:'liftoffTracker'};
 for(const [name,s] of Object.entries(shots)){if(name.startsWith('_'))continue;assert(rig[name],'plate shot '+name+' maps to a rig camera');
  for(const o of [-90,0,90]){const baked=s.camera.split(',').map(e=>Function('o','return '+e)(o));assert.deepEqual(baked,CAMERAS[rig[name]].position(o),name+' offset '+o);}}
});
