// Satellite ground colour for the launch site: Copernicus Sentinel-2 imagery (scripts/terrain/
// fetch-satellite.py), a near tile (10 km at 10 m) and a far tile (41 km at 40 m) centred on the pad,
// north up (world +x = east, +z = south). Alpha marks water (NDWI). The terrain material blends these
// over its procedural colour; small CPU-side water masks keep shrubs out of lagoons and the ocean.
import {positionPad} from './world-frame.js';
import * as THREE from './vendor/three.webgpu.js';
import {texture,positionWorld,vec2,float,clamp,smoothstep,max,abs,uniform,mix} from './vendor/three.tsl.js';
import {fetchGzipAsset} from './gzip-asset.js';

export const SATELLITE_TILES={near:10240,far:40960,regional:163840}; // metres per tile side (regional: mosaic, 160 m)
// World (x,z) -> tile uv; GPU textures have v=0 at the bottom row, which is the south edge.
export function satelliteUV(x,z,extent){return [x/extent+.5,.5-z/extent];}
export function decodeWaterMask(bytes){
 if(String.fromCharCode(...bytes.subarray(0,4))!=='WTR1')throw new Error('Unknown water mask');
 const v=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength),w=v.getUint32(4,true),h=v.getUint32(8,true);return {w,h,data:bytes.subarray(12,12+w*h)};
}
// Water fraction (0..1) at a world point from a decoded mask (rows run north -> south).
export function waterAt(mask,extent,x,z){
 if(!mask)return 0;const u=x/extent+.5,v=z/extent+.5;if(u<0||u>=1||v<0||v>=1)return 0;
 return mask.data[Math.floor(v*mask.h)*mask.w+Math.floor(u*mask.w)]/255;
}

// decode(url) -> Texture lets environments without image decoding (Node raster tests) supply pixels.
export function satelliteTerrain({decode=null,base=new URL('./assets/satellite/',import.meta.url)}={}){
 const blank=()=>{const t=new THREE.DataTexture(new Uint8Array([0,0,0,0]),1,1);t.needsUpdate=true;return t;};
 const nodes={},sample={},weight={};
 for(const [name,extent] of Object.entries(SATELLITE_TILES)){
  const uv=vec2(positionPad.x.div(extent).add(.5),float(.5).sub(positionPad.z.div(extent)));
  nodes[name]=texture(blank(),uv);sample[name]=nodes[name];
  /* fade over the outer fifth of the tile so the change in resolution to the next layer is gradual */
  const edge=max(abs(uv.x.sub(.5)),abs(uv.y.sub(.5)));weight[name]=float(1).sub(smoothstep(.38,.5,edge));
 }
 const state={loaded:false,water:{}},loadedU=uniform(0); /* 0 until the tiles arrive: procedural ground meanwhile */
 const loader=new THREE.TextureLoader();
 const load=async name=>{const href=new URL(name+'.webp',base).href,t=decode?await decode(href):await loader.loadAsync(href);
  t.colorSpace=THREE.SRGBColorSpace;t.minFilter=THREE.LinearMipmapLinearFilter;t.magFilter=THREE.LinearFilter;t.generateMipmaps=true;t.anisotropy=8;t.wrapS=t.wrapT=THREE.ClampToEdgeWrapping;t.needsUpdate=true;nodes[name].value=t;};
 const masks=Promise.all(['near','far'].map(async name=>{state.water[name]=decodeWaterMask(await fetchGzipAsset(new URL('water-'+name+'.bin.gz',base),'Water mask unavailable'));}));
 const ready=Promise.all([...Object.keys(SATELLITE_TILES).map(load),masks]).then(()=>{state.loaded=true;loadedU.value=1;return true;}).catch(error=>{console.warn('Satellite terrain unavailable:',error?.message??error);return false;});
 // Colour, coverage (0..1) and water (0..1) for the terrain material: near tile over far tile.
 /* layered: near over far over regional, each fading out toward its own edge */
 let colour=sample.regional.rgb.mul(weight.regional),water=sample.regional.a.mul(weight.regional),coverage=weight.regional;
 for(const name of ['far','near']){const w=weight[name];colour=mix(colour,sample[name].rgb,w);water=mix(water,sample[name].a,w);coverage=mix(coverage,float(1),w);}
 colour=colour.div(max(coverage,1e-4));water=water.div(max(coverage,1e-4));
 return {colour,coverage:coverage.mul(loadedU),water,ready,state,
  waterAt:(x,z)=>Math.max(waterAt(state.water.near,SATELLITE_TILES.near,x,z),Math.abs(x)>SATELLITE_TILES.near/2||Math.abs(z)>SATELLITE_TILES.near/2?waterAt(state.water.far,SATELLITE_TILES.far,x,z):0)};
}
