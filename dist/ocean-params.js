// Analytic sea parameters shared by the renderer (gpu/final.wgsl ocean()) and the droneship pose.
// The swell is a sum of a few deep-water Gerstner waves. The same table drives the visible sea surface and
// the deck motion, so what the camera sees matches what the deck does.
//
// Dedupe note: the sim side (dist/sim/swell.js, unit 13) owns the contract `SWELL` /
// `swellHeight(t, x, y)` / `deckMotion(t)`. This file carries an identical numeric table on the render side
// so renderers never import dist/sim. When both land, the coordinator keeps one table (re-export it here)
// and the test in tests/ocean.test.mjs keeps the shader packing tied to it.
//
// All values are illustrative (a moderate Atlantic swell off the Cape), not measured sea-state data.

export const GRAVITY=9.80665;

// Mirrors SWELL in dist/sim/swell.js (unit 13) number for number. Each wave: amplitude (m), wavelength (m),
// direction (unit [x, y] in the horizontal plane; here x = east, y = north), speed (deep-water phase speed,
// m/s), phase (rad), steepness Q (shading only). theta = k*(d.[x,y]) - k*speed*t + phase, height = A*cos(theta).
export const SWELL=Object.freeze([
 Object.freeze({amplitude:0.80,wavelength:120,direction:Object.freeze([0.8,0.6]),speed:13.6855,phase:0.0,steepness:0.55}),
 Object.freeze({amplitude:0.45,wavelength:76,direction:Object.freeze([0.6,0.8]),speed:10.8912,phase:1.7,steepness:0.55}),
 Object.freeze({amplitude:0.25,wavelength:41,direction:Object.freeze([0.96,-0.28]),speed:7.9995,phase:4.1,steepness:0.5}),
 Object.freeze({amplitude:0.12,wavelength:19,direction:Object.freeze([0.28,0.96]),speed:5.4456,phase:2.6,steepness:0.45})
]);

// Ocean shading defaults (render frame: +x east, +y up, +z south; pad at the origin).
// coastX: the satellite water mask is CPU-side and only covers the terrain tiles, which the analytic sea never
// sees (it is shaded only where depth is far, i.e. beyond the 160 km far ground). Beyond that the coastline is
// approximated as a north-south line this many metres east of the pad (Atlantic beach east of LC-39A); west of
// it is Florida, which keeps the old sky fallback. Illustrative.
export const OCEAN_DEFAULTS=Object.freeze({enabled:true,steepness:1,coastX:2500,seaLevel:0});

export function waveNumber(w){return 2*Math.PI/w.wavelength;}
export function angularFrequency(w){return waveNumber(w)*w.speed;}
const theta=(w,t,x,y)=>waveNumber(w)*(w.direction[0]*x+w.direction[1]*y)-angularFrequency(w)*t+w.phase;

// Sea-surface height (m) at (x east, y north) and time t, sampled at the undisplaced point (same as swell.js).
export function swellHeight(t,x,y,table=SWELL){let h=0;for(const w of table)h+=w.amplitude*Math.cos(theta(w,t,x,y));return h;}
// Surface slope (dh/dx, dh/dy).
export function swellSlope(t,x,y,table=SWELL){
 let sx=0,sy=0;for(const w of table){const s=-w.amplitude*waveNumber(w)*Math.sin(theta(w,t,x,y));sx+=w.direction[0]*s;sy+=w.direction[1]*s;}return [sx,sy];
}

// Packs the Frame uniforms: `swell:array<vec4f,4>` per wave (kEast, kNorth, amplitude, phase), and
// `swellOmega:vec4f` (angular frequency per wave) and `swellQ:vec4f` (steepness per wave).
export function swellUniform(table=SWELL){
 const a=new Float32Array(24);table.slice(0,4).forEach((w,i)=>{const k=waveNumber(w);a.set([k*w.direction[0],k*w.direction[1],w.amplitude,w.phase],i*4);a[16+i]=angularFrequency(w);a[20+i]=w.steepness;});return a;
}
// Packs the Frame uniform `ocean:vec4f`: x enable (0/1), y steepness scale (times each wave's Q), z coastline x (m), w sea level y (m).
export function oceanUniform(o={}){
 const v={...OCEAN_DEFAULTS,...o};return [v.enabled?1:0,v.steepness,v.coastX,v.seaLevel];
}
