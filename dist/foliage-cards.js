// Shrub cards: three crossed alpha-tested quads per plant, textured from an atlas of real 3D
// saw-palmetto shrubs baked in Blender (scripts/plates/bake-foliage-cards.py: albedo, coverage and
// tangent-space normals, four variants). Replaces the former jittered-dome shrubs near the pad.
import * as THREE from './vendor/three.webgpu.js';
import {texture,uv,vec2,attribute,instanceColor,float,normalMap,clamp} from './vendor/three.tsl.js';
import {fetchGzipAsset} from './gzip-asset.js';
export const CARD_VARIANTS=4,CARD_GROUND_V=.18;

export function decodeCardAtlas(bytes){
 if(String.fromCharCode(bytes[0],bytes[1],bytes[2],bytes[3])!=='FCA1')throw new Error('Unknown foliage atlas');
 const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength),w=view.getUint32(4,true),h=view.getUint32(8,true);
 return {width:w,height:h,data:new Uint8Array(bytes.buffer,bytes.byteOffset+12,w*h*4)};
}
function atlasTexture({width,height,data},srgb){
 const t=new THREE.DataTexture(data,width,height,THREE.RGBAFormat);t.colorSpace=srgb?THREE.SRGBColorSpace:THREE.NoColorSpace;
 t.minFilter=THREE.LinearMipmapLinearFilter;t.magFilter=THREE.LinearFilter;t.generateMipmaps=true;t.anisotropy=4;t.needsUpdate=true;return t;
}
// Three vertical quads at 0/60/120 degrees, 1 m wide and tall, ground at CARD_GROUND_V of the height.
export function cardGeometry(){
 const quads=[0,Math.PI/3,2*Math.PI/3],pos=[],nor=[],uvs=[],idx=[];
 quads.forEach((a,i)=>{const cx=Math.cos(a)*.5,cz=Math.sin(a)*.5,nx=-Math.sin(a),nz=Math.cos(a),b=i*4;
  for(const [u,v] of [[0,0],[1,0],[1,1],[0,1]]){pos.push(-cx+2*cx*u,v,-cz+2*cz*u);nor.push(nx,0,nz);uvs.push(u,v);}
  idx.push(b,b+1,b+2,b,b+2,b+3);});
 const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(pos,3));g.setAttribute('normal',new THREE.Float32BufferAttribute(nor,3));
 g.setAttribute('uv',new THREE.Float32BufferAttribute(uvs,2));g.setIndex(idx);g.computeBoundingSphere();return g;
}
export function foliageCards(){
 const blank=new THREE.DataTexture(new Uint8Array([40,60,25,255]),1,1);blank.needsUpdate=true;const flat=new THREE.DataTexture(new Uint8Array([128,128,255,255]),1,1);flat.needsUpdate=true;
 const variant=attribute('cardVariant','float'),cuv=vec2(uv().x.add(variant).div(CARD_VARIANTS),uv().y);
 const albedo=texture(blank,cuv),normal=texture(flat,cuv);
 const material=new THREE.MeshStandardNodeMaterial({side:THREE.DoubleSide,roughness:.75,metalness:0,alphaTest:.5});material.name='foliage-card';
 material.colorNode=albedo.rgb.mul(instanceColor);material.opacityNode=albedo.a;
 material.normalNode=normalMap(normal.rgb);
 /* Leaves transmit some light: lift shadowed sides slightly rather than rendering them black. */
 material.emissiveNode=albedo.rgb.mul(instanceColor).mul(.06);
 const ready=Promise.all(['foliage-cards','foliage-cards-normal'].map(n=>fetchGzipAsset(new URL('./assets/'+n+'.bin.gz',import.meta.url),'Foliage atlas unavailable').then(decodeCardAtlas)))
  .then(([a,n])=>{albedo.value=atlasTexture(a,true);normal.value=atlasTexture(n,false);return true;}).catch(()=>false);
 return {geometry:cardGeometry(),material,variants:CARD_VARIANTS,groundV:CARD_GROUND_V,ready};
}
