import test from 'node:test';import assert from 'node:assert/strict';import * as T from '../dist/vendor/three.webgpu.js';
import {horizontalFov,focalForFraming,TrackingMount,CAMERAS,shotFor,BroadcastDirector,directionFromAngles,FILM_GAUGE} from '../dist/camera-rig.js';
test('lens model: a 600 mm lens on the 36 mm virtual sensor is about 3.4 degrees wide; Three.js agrees',()=>{
 assert(Math.abs(horizontalFov(600)-3.44)<.02);const c=new T.PerspectiveCamera(40,16/9,1,1e5);c.filmGauge=FILM_GAUGE;c.setFocalLength(600);
 const h=2*Math.atan(Math.tan(c.fov*Math.PI/360)*c.aspect)*180/Math.PI;assert(Math.abs(h-horizontalFov(600))<.01,h);
 const f=focalForFraming(70,5000,9/16);c.aspect=9/16;c.setFocalLength(f);const frameHeight=2*5000*Math.tan(c.fov*Math.PI/360);assert(Math.abs(frameHeight-70)<.1,'framing fills the frame height');
});
test('ground cameras stay at believable ground sites and never approach the vehicle',()=>{
 for(const [name,spec] of Object.entries(CAMERAS)){if(spec.kind==='onboard')continue;for(const o of [-90,0,90]){const [x,y,z]=spec.position(o);assert(y<30,name+' is a ground camera');assert(Math.hypot(x,z)>140,name+' stays clear of the pad');}}
 const camera=new T.PerspectiveCamera(30,9/16,1,2e5),d=new BroadcastDirector(camera),flight={time:40,phase:'flight',separationTime:null,cutoffTime:null};
 const seen=new Set();for(const h of [2000,8000,20000]){d.update(1/30,{flight,vehicle:{position:new T.Vector3(h*.3,h,0),direction:new T.Vector3(0,1,0),height:70},aspect:9/16});seen.add(camera.position.toArray().join());}
 assert.equal(seen.size,1,'the ascent tracker zooms; it does not move toward the rocket');
});
test('tracking mount lags, respects rate and acceleration limits, and settles with small angular error',()=>{
 const m=new TrackingMount({maxRate:10,maxAccel:20,drift:0,jitter:0}),from=new T.Vector3(0,0,0);m.reset(from,new T.Vector3(0,0,-1000));
 let prevVy=0,maxRate=0,maxAccel=0;const dt=1/60;
 for(let i=0;i<600;i++){const a=m.update(dt,from,new T.Vector3(Math.sin(.5)*1000,0,-Math.cos(.5)*1000));maxRate=Math.max(maxRate,Math.abs(m.vy));maxAccel=Math.max(maxAccel,Math.abs(m.vy-prevVy)/dt);prevVy=m.vy;}
 assert(maxRate<=10*Math.PI/180+1e-9,'angular speed limited');assert(maxAccel<=20*Math.PI/180+1e-6,'angular acceleration limited');assert(Math.abs(m.yaw-.5)<1e-3,'settles on target');
 const n=new TrackingMount({drift:0,jitter:0});n.reset(from,new T.Vector3(0,0,-1000));n.update(1/60,from,new T.Vector3(1000,0,-1000));assert(Math.abs(n.yaw)<.01,'responds with delay, not instantly');
});
test('mount aiming error is angular and small: steady at long focal lengths',()=>{
 const m=new TrackingMount({seed:7}),from=new T.Vector3(),target=new T.Vector3(0,0,-5000);m.reset(from,target);let worst=0;
 for(let i=0;i<1800;i++){const a=m.update(1/60,from,target);worst=Math.max(worst,Math.abs(a.yaw),Math.abs(a.pitch));}
 assert(worst<.002&&worst>.00002,'drifts and corrects within ~0.1 degree: '+worst);
});
test('broadcast cuts follow flight events: pad, engine close-up, trackers, separation, onboard',()=>{
 const f=(time,extra={})=>shotFor({time,phase:'flight',separationTime:null,cutoffTime:null,...extra});
 assert.equal(shotFor({time:0,phase:'loading'}),'padOverview');assert.equal(f(1),'padOverview');assert.equal(f(4),'engineCloseup');assert.equal(f(15),'liftoffTracker');assert.equal(f(60),'ascentTracker');
 assert.equal(f(150,{cutoffTime:149}),'stageTracker');assert.equal(f(155,{cutoffTime:149,separationTime:152}),'stageTracker');assert.equal(f(165,{cutoffTime:149,separationTime:152}),'onboard');assert.equal(f(200,{cutoffTime:149,separationTime:152}),'ascentTracker');
});
test('the pad overview stays at the baked plate positions',()=>{for(const o of [-90,0,90])assert.deepEqual(CAMERAS.padOverview.position(o),[180+o*.25,20,330]);});
