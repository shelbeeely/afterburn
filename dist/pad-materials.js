// Physically based materials for pad structures, with procedural detail at the scale the camera sees.
// World-space noise (no UVs needed), so the same material reads correctly on beams, slabs and tanks.
// Painted metal, bare metal, rubber and concrete respond differently to light mainly through
// roughness and metalness variation; colours are authored approximations, not measured paint data.
import {positionPad} from './world-frame.js';
import * as THREE from './vendor/three.webgpu.js';
import {positionWorld,mix,color,float,vec3,mx_fractal_noise_float,mx_noise_float,smoothstep,fract,max,abs,bumpMap,clamp,length} from './vendor/three.tsl.js';

const P=positionPad;
const n3=(scale,octaves=3)=>mx_fractal_noise_float(P.mul(scale),octaves);

// Poured concrete: 6 m slab joints on horizontal faces, weathering stains, exhaust soot that
// concentrates around the flame trench, worn (smoother) traffic areas.
export function concreteMaterial({soot=true}={}){
 const m=new THREE.MeshStandardNodeMaterial({metalness:0,roughness:.9});m.name='concrete';
 const tone=n3(.045,3),stain=n3(.32,3),fine=mx_noise_float(P.mul(3.1),.06,1);
 const jx=fract(P.x.div(6)),jz=fract(P.z.div(6));
 const joint=max(smoothstep(.985,.997,jx),smoothstep(.985,.997,jz));
 let albedo=mix(color(0x77746c),color(0x9b978d),tone.mul(.5).add(.5));
 albedo=mix(albedo,color(0x55524b),smoothstep(.15,.55,stain).mul(.45));
 if(soot){const d=length(vec3(P.x,float(0),P.z.add(40)));albedo=mix(albedo,color(0x24221f),smoothstep(70,10,d).mul(smoothstep(-.3,.4,stain.add(.2))).mul(.85));}
 m.colorNode=albedo.mul(fine).mul(float(1).sub(joint.mul(.45)));
 m.roughnessNode=clamp(float(.86).add(tone.mul(.08)).sub(smoothstep(.3,.7,stain).mul(.1)).add(joint.mul(.1)),.6,1);
 m.normalNode=bumpMap(mx_noise_float(P.mul(4.2),1,0).mul(.6).add(joint.mul(-1.5)),.05);
 return m;
}

// Painted structural steel: paint colour, roughness variation, rust streaks running downward and
// light wear. Slightly metallic only where paint is worn through.
export function paintedSteelMaterial(paint=0x5d6266,{rust=.5,gloss=.55}={}){
 const m=new THREE.MeshStandardNodeMaterial({metalness:.05,roughness:gloss});m.name='painted-steel';
 const streak=mx_noise_float(vec3(P.x.mul(.9),P.y.mul(.07),P.z.mul(.9)),1,0),blot=n3(.35,3),macro=n3(.03,2),fine=mx_noise_float(P.mul(4.5),.06,1);
 const rusty=smoothstep(.2,.8,streak.add(blot.mul(.5))).mul(rust);
 /* Paint fades and chalks unevenly over large areas; exhaust soot and splash grime collect low down. */
 const low=smoothstep(30,4,P.y).mul(smoothstep(-.3,.5,blot.add(.2)));
 let albedo=color(paint).mul(macro.mul(.35).add(1));
 albedo=mix(albedo,color(0x6a3c1f),rusty.mul(.8));
 albedo=mix(albedo,color(0x2a2724),low.mul(.55));
 m.colorNode=albedo.mul(fine);
 m.roughnessNode=clamp(float(gloss).add(blot.mul(.15)).add(rusty.mul(.3)).add(low.mul(.2)),.25,.95);
 m.metalnessNode=rusty.mul(.15);
 return m;
}

// Bare/galvanized steel: fully metallic, brushed-direction roughness streaks; relies on the sky
// environment map for reflections.
export function bareSteelMaterial(tint=0xa4a7aa){
 const m=new THREE.MeshStandardNodeMaterial({metalness:1,roughness:.38});m.name='bare-steel';
 const brushed=mx_noise_float(vec3(P.x.mul(.6),P.y.mul(14),P.z.mul(.6)),1,0),spot=n3(.9,2);
 m.colorNode=color(tint).mul(mx_noise_float(P.mul(2.5),.05,1));
 m.roughnessNode=clamp(float(.34).add(brushed.mul(.08)).add(smoothstep(.3,.8,spot).mul(.18)),.18,.7);
 return m;
}

// Gloss white tank/vehicle paint with grime that collects toward the base.
export function whitePaintMaterial(base=0xe6e5de){
 const m=new THREE.MeshStandardNodeMaterial({metalness:0,roughness:.32});m.name='white-paint';
 const grime=n3(.25,3),streak=mx_noise_float(vec3(P.x.mul(1.4),P.y.mul(.12),P.z.mul(1.4)),1,0);
 const low=smoothstep(8,1.5,P.y);
 m.colorNode=mix(color(base),color(0x8f8a7c),clamp(low.mul(.55).add(smoothstep(.45,.9,streak).mul(.25)).mul(smoothstep(-.4,.4,grime).add(.3)),0,.7));
 m.roughnessNode=clamp(float(.3).add(grime.mul(.06)).add(low.mul(.25)),.15,.8);
 return m;
}

// Rubber, hoses, cable jackets and sealants: dark and very rough.
export function rubberMaterial(){
 const m=new THREE.MeshStandardNodeMaterial({color:0x17181a,metalness:0,roughness:.93});m.name='rubber';
 m.roughnessNode=float(.9).add(mx_noise_float(P.mul(8),.06,0));
 return m;
}

// Steel grating (platform floors): darker, rough galvanized metal.
export function gratingMaterial(){
 const m=new THREE.MeshStandardNodeMaterial({metalness:.85,roughness:.62});m.name='grating';
 m.colorNode=color(0x6f7275).mul(mx_noise_float(P.mul(1.8),.12,1));
 return m;
}

// Asphalt service roads: dark binder with lighter aggregate speckle, oil staining and tyre polish.
export function asphaltMaterial(){
 const m=new THREE.MeshStandardNodeMaterial({metalness:0,roughness:.88});m.name='asphalt';
 const agg=mx_noise_float(P.mul(9),1,0),stain=n3(.12,3);
 m.colorNode=mix(color(0x2f2f2e),color(0x4a4945),smoothstep(.25,.75,agg).mul(.6)).mul(float(1).sub(smoothstep(.2,.7,stain).mul(.3)));
 m.roughnessNode=clamp(float(.9).sub(smoothstep(.2,.7,stain).mul(.18)),.55,1);
 m.normalNode=bumpMap(agg.mul(.5),.03);
 return m;
}

// Ribbed metal wall cladding (industrial buildings): vertical ribs every 0.3 m catch grazing light.
export function claddingMaterial(base=0xc9c8c0){
 const m=new THREE.MeshStandardNodeMaterial({metalness:.2,roughness:.45});m.name='cladding';
 const rib=fract(P.x.add(P.z).div(.3)),dirt=n3(.2,3),low=smoothstep(4,0,P.y);
 m.colorNode=mix(color(base),color(0x7b7568),clamp(low.mul(.5).add(smoothstep(.3,.9,dirt).mul(.2)),0,.6));
 m.roughnessNode=clamp(float(.42).add(dirt.mul(.08)).add(low.mul(.2)),.25,.85);
 m.normalNode=bumpMap(smoothstep(.0,.15,rib).mul(smoothstep(.65,.5,rib)).mul(.6),.04);
 return m;
}

// Refractory lining of the flame trench: darker, heat-stained concrete.
export function refractoryMaterial(){
 const m=new THREE.MeshStandardNodeMaterial({metalness:0,roughness:.95});m.name='refractory';
 const tone=n3(.2,3),burn=n3(.08,2);
 m.colorNode=mix(color(0x4b4842),color(0x1e1c1a),smoothstep(-.2,.5,burn).mul(.7)).mul(tone.mul(.15).add(1)).mul(mx_noise_float(P.mul(3.1),.08,1));
 m.normalNode=bumpMap(mx_noise_float(P.mul(5),1,0).mul(.5),.05);
 return m;
}
