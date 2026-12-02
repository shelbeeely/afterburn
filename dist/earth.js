// Planet-scale Earth for high-altitude views (onboard and long-range ascent): a 6371 km sphere under
// the launch site, oriented so the pad sits at its real latitude/longitude with world +x = east and
// +z = south. Surface colour is NASA Blue Marble (via the three.js example textures), with the
// site's Sentinel-2 tiles draped near the pad, a cloud layer and glossy ocean from the combined
// bump/roughness/cloud map, and a thin additive atmosphere at the limb. Below ~12 km the flat local
// terrain is used instead (scene-world.js switches between them by camera altitude).
import * as THREE from './vendor/three.webgpu.js';
import {texture,positionWorld,normalize,vec2,vec3,float,asin,atan,clamp,mix,smoothstep,dot,pow,cameraPosition,max,uniform,positionLocal,modelWorldMatrix,vec4} from './vendor/three.tsl.js';
export const EARTH_RADIUS=6371000;
const D2R=Math.PI/180;

// Unit direction from the globe centre (world frame: x east, y up at the pad, z south) -> [lon, lat] degrees.
export function directionToLonLat([x,y,z],[lon0,lat0]){
 const e=x,n=-z,u=y,sl=Math.sin(lon0*D2R),cl=Math.cos(lon0*D2R),sp=Math.sin(lat0*D2R),cp=Math.cos(lat0*D2R);
 const X=-sl*e-sp*cl*n+cp*cl*u,Y=cl*e-sp*sl*n+cp*sl*u,Z=cp*n+sp*u;return [Math.atan2(Y,X)/D2R,Math.asin(Math.max(-1,Math.min(1,Z)))/D2R];
}
export function horizonDistance(altitude){return Math.sqrt(Math.max(0,2*EARTH_RADIUS*altitude+altitude*altitude));}

export function createEarth(scene,{site=[-80.6041,28.6083],satellite=null,base=new URL('./assets/earth/',import.meta.url),decode=null}={}){
 const centre=new THREE.Vector3(0,-EARTH_RADIUS-30,0); /* 30 m below the local ground plane: no fighting at the seam */
 const blank=v=>{const t=new THREE.DataTexture(new Uint8Array(v),1,1);t.needsUpdate=true;return t;};
 const [lon0,lat0]=site,sl=Math.sin(lon0*D2R),cl=Math.cos(lon0*D2R),sp=Math.sin(lat0*D2R),cp=Math.cos(lat0*D2R);
 /* Directions from the globe centre in the mesh frame (pad axes), so the mapping holds when the static world root is moved by the floating origin. */const d=normalize(positionLocal),centreWorld=modelWorldMatrix.mul(vec4(0,0,0,1)).xyz;
 const e=d.x,n=d.z.negate(),u=d.y;
 const X=e.mul(-sl).sub(n.mul(sp*cl)).add(u.mul(cp*cl)),Y=e.mul(cl).sub(n.mul(sp*sl)).add(u.mul(cp*sl)),Z=n.mul(cp).add(u.mul(sp));
 const uv=vec2(atan(Y,X).div(2*Math.PI).add(.5),asin(clamp(Z,-1,1)).div(Math.PI).add(.5));
 const day=texture(blank([20,40,80,255]),uv),brc=texture(blank([0,0,0,255]),uv); /* r bump, g roughness (ocean dark), b clouds */
 const clouds=smoothstep(.15,.9,brc.b);
 let surface=day.rgb;
 if(satellite)surface=mix(surface,satellite.colour,satellite.coverage); /* Sentinel-2 near the pad, same world mapping */
 const material=new THREE.MeshStandardNodeMaterial({metalness:0});material.name='earth';
 material.colorNode=mix(surface,vec3(.82,.83,.85),clouds.mul(.85));
 material.roughnessNode=mix(clamp(brc.g.mul(1.6),.18,1),float(.95),clouds);
 const globe=new THREE.Mesh(new THREE.SphereGeometry(EARTH_RADIUS,256,128),material);globe.position.copy(centre);globe.frustumCulled=false;globe.visible=false;globe.name='earth';scene.add(globe);
 // Atmosphere: additive rim on a slightly larger shell, bright toward the sun side of the limb.
 const sunDir=uniform(new THREE.Vector3(0,1,0));
 const shell=new THREE.MeshBasicNodeMaterial({transparent:true,depthWrite:false,blending:THREE.AdditiveBlending,side:THREE.FrontSide});
 const view=normalize(positionWorld.sub(cameraPosition)),normal=normalize(positionWorld.sub(centreWorld));
 const rim=pow(float(1).sub(clamp(dot(view.negate(),normal),0,1)),float(4)),lit=clamp(dot(normal,sunDir).mul(.8).add(.35),0,1);
 shell.colorNode=vec3(.32,.55,1).mul(rim).mul(lit).mul(1.6);shell.fog=false;
 const atmosphere=new THREE.Mesh(new THREE.SphereGeometry(EARTH_RADIUS+60000,192,96),shell);atmosphere.position.copy(centre);atmosphere.frustumCulled=false;atmosphere.visible=false;atmosphere.name='earth-atmosphere';atmosphere.renderOrder=2;scene.add(atmosphere);
 const loader=new THREE.TextureLoader();
 const load=async(name,node,srgb)=>{const href=new URL(name,base).href,t=decode?await decode(href):await loader.loadAsync(href);t.colorSpace=srgb?THREE.SRGBColorSpace:THREE.NoColorSpace;t.wrapS=THREE.RepeatWrapping;t.wrapT=THREE.ClampToEdgeWrapping;t.minFilter=THREE.LinearMipmapLinearFilter;t.magFilter=THREE.LinearFilter;t.generateMipmaps=true;t.anisotropy=8;t.needsUpdate=true;node.value=t;};
 const ready=Promise.all([load('earth-day.jpg',day,true),load('earth-bump-roughness-clouds.jpg',brc,false)]).then(()=>true).catch(error=>{console.warn('Earth textures unavailable:',error?.message??error);return false;});
 return {globe,atmosphere,ready,sunDirection:sunDir,
  // Show the globe above `altitude` metres; returns whether it is shown.
  update(cameraY,sunDirection){const on=cameraY>12000;globe.visible=atmosphere.visible=on;if(sunDirection)sunDir.value.copy(sunDirection).normalize();return on;}};
}
