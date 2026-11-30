// Launch tower from NASA's public LC-39 Gantry model (Fixed + Rotating Service Structures), converted
// by scripts/prepare-pad-gantry.py. Real CAD-derived members, platforms, stairs and the lightning
// mast replace the former procedural box lattice. Placed on the deck beside the flame channel.
import * as THREE from './vendor/three.webgpu.js';
import {fetchGzipAsset} from './gzip-asset.js';
import {paintedSteelMaterial,whitePaintMaterial} from './pad-materials.js';
export const GANTRY_POSITION=[-22.6,3,0];

export function decodeGantry(bytes){
 const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength);
 if(String.fromCharCode(bytes[0],bytes[1],bytes[2],bytes[3])!=='GNT1')throw new Error('Unknown gantry asset');
 const groups=[];let o=8;const count=view.getUint32(4,true);
 for(let k=0;k<count;k++){
  const nv=view.getUint32(o,true),ni=view.getUint32(o+4,true);o+=8;
  const lo=[0,1,2].map(i=>view.getFloat32(o+i*4,true)),hi=[0,1,2].map(i=>view.getFloat32(o+12+i*4,true));o+=24;
  const position=new Float32Array(nv*3);for(let i=0;i<nv*3;i++){const a=i%3;position[i]=lo[a]+view.getUint16(o+i*2,true)/65535*(hi[a]-lo[a]);}o+=nv*6;
  const index=new Uint32Array(ni);for(let i=0;i<ni;i++)index[i]=view.getUint32(o+i*4,true);o+=ni*4;
  groups.push({position,index});
 }
 return groups;
}
// Flat shading: CAD members are planar faces with hard edges, so share no normals across faces.
function geometryOf({position,index}){const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.BufferAttribute(position,3));g.setIndex(new THREE.BufferAttribute(index,1));const flat=g.toNonIndexed();flat.computeVertexNormals();flat.computeBoundingSphere();g.dispose();return flat;}

export async function loadGantry(scene,{steel=paintedSteelMaterial(0x6c6e6b,{rust:.75,gloss:.5}),panel=whitePaintMaterial(0xd9d8d0)}={}){
 const bytes=await fetchGzipAsset(new URL('./assets/pad-gantry.bin.gz',import.meta.url),'Launch tower mesh unavailable');
 const [steelGroup,panelGroup]=decodeGantry(bytes),group=new THREE.Group();group.name='launch-tower';group.position.set(...GANTRY_POSITION);
 for(const [data,material] of [[steelGroup,steel],[panelGroup,panel]]){const m=new THREE.Mesh(geometryOf(data),material);m.castShadow=m.receiveShadow=true;group.add(m);}
 scene.add(group);return group;
}
