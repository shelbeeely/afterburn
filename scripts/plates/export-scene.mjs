// Exports the static launch-site world exactly as the runtime builds it (dist/scene-world.js) so the
// offline Blender bake (scripts/plates/bake-plates.py) renders plates that line up with the live
// depth buffer. Output (in the given directory):
//   world.glb       one merged mesh per material tag (concrete, painted-steel, terrain, ...), world space
//   instances.json  vegetation instance transforms + tint, so the bake can scatter real plant assets
// Usage: node scripts/plates/export-scene.mjs <outdir>
import fs from 'node:fs';import path from 'node:path';
globalThis.fetch=async input=>new Response(fs.readFileSync(new URL(String(input))));
const T=await import('../../dist/vendor/three.webgpu.js');const {buildWorld}=await import('../../dist/scene-world.js');
const out=process.argv[2];if(!out)throw new Error('usage: export-scene.mjs <outdir>');fs.mkdirSync(out,{recursive:true});
/* Node cannot decode the satellite WebP tiles; a stub lets the world finish loading so the water masks
   still remove plants from lagoons, exactly as in the live scene. */
const stub=async()=>{const t=new T.DataTexture(new Uint8Array(4),1,1);t.needsUpdate=true;return t;};
const scene=new T.Scene(),world=buildWorld(scene,{decodeImage:stub});if(!await world.ready)throw new Error('launch tower asset failed to load');scene.updateMatrixWorld(true);

const groups=new Map(),instances=[],normalMatrix=new T.Matrix3(),v=new T.Vector3(),m=new T.Matrix4(),c=new T.Color();
scene.traverse(o=>{
 if(!o.isMesh||o.material?.name==='')return;
 const tag=o.material.name;
 if(o.isInstancedMesh){for(let i=0;i<o.count;i++){o.getMatrixAt(i,m);m.premultiply(o.matrixWorld);if(o.instanceColor)o.getColorAt(i,c);const variant=o.geometry.attributes.cardVariant?.getX(i);instances.push({tag,matrix:m.toArray(),color:o.instanceColor?[c.r,c.g,c.b]:[1,1,1],...(variant!==undefined?{variant}:{})});}return;}
 const g=o.geometry.index?o.geometry.toNonIndexed():o.geometry.clone();if(!g.attributes.normal)g.computeVertexNormals();
 const p=g.attributes.position,n=g.attributes.normal;normalMatrix.getNormalMatrix(o.matrixWorld);
 if(Math.max(...(g.boundingBox??(g.computeBoundingBox(),g.boundingBox)).max.toArray().map(Math.abs))>50000)return; /* skip the 160 km horizon plane; the bake supplies its own */
 const list=groups.get(tag)??[];groups.set(tag,list);const pos=new Float32Array(p.count*3),nor=new Float32Array(p.count*3);
 for(let i=0;i<p.count;i++){v.fromBufferAttribute(p,i).applyMatrix4(o.matrixWorld);pos.set([v.x,v.y,v.z],i*3);v.fromBufferAttribute(n,i).applyMatrix3(normalMatrix).normalize();nor.set([v.x,v.y,v.z],i*3);}
 list.push([pos,nor]);
});

// Minimal glTF 2.0 binary writer: positions + normals, non-indexed triangles, one material per tag.
const json={asset:{version:'2.0',generator:'afterburn export-scene'},scene:0,scenes:[{nodes:[]}],nodes:[],meshes:[],materials:[],accessors:[],bufferViews:[],buffers:[{byteLength:0}]};
const chunks=[];let offset=0;
function view(data){const b=Buffer.from(data.buffer,data.byteOffset,data.byteLength);chunks.push(b);const pad=(4-b.length%4)%4;if(pad)chunks.push(Buffer.alloc(pad));json.bufferViews.push({buffer:0,byteOffset:offset,byteLength:b.length});offset+=b.length+pad;return json.bufferViews.length-1;}
for(const [tag,list] of groups){
 const count=list.reduce((s,[p])=>s+p.length/3,0),pos=new Float32Array(count*3),nor=new Float32Array(count*3);let o=0;
 for(const [p,n] of list){pos.set(p,o*3);nor.set(n,o*3);o+=p.length/3;}
 const min=[Infinity,Infinity,Infinity],max=[-Infinity,-Infinity,-Infinity];for(let i=0;i<pos.length;i++){min[i%3]=Math.min(min[i%3],pos[i]);max[i%3]=Math.max(max[i%3],pos[i]);}
 json.accessors.push({bufferView:view(pos),componentType:5126,count,type:'VEC3',min,max});const pa=json.accessors.length-1;
 json.accessors.push({bufferView:view(nor),componentType:5126,count,type:'VEC3'});const na=json.accessors.length-1;
 json.materials.push({name:tag});json.meshes.push({name:tag,primitives:[{attributes:{POSITION:pa,NORMAL:na},material:json.materials.length-1}]});
 json.nodes.push({name:tag,mesh:json.meshes.length-1});json.scenes[0].nodes.push(json.nodes.length-1);
 console.log(tag,count/3,'triangles');
}
json.buffers[0].byteLength=offset;
const bin=Buffer.concat(chunks),jsonBuf=Buffer.from(JSON.stringify(json));const jsonPad=Buffer.alloc((4-jsonBuf.length%4)%4,0x20);
const header=Buffer.alloc(12);header.write('glTF',0);header.writeUInt32LE(2,4);header.writeUInt32LE(12+8+jsonBuf.length+jsonPad.length+8+bin.length,8);
const jh=Buffer.alloc(8);jh.writeUInt32LE(jsonBuf.length+jsonPad.length,0);jh.write('JSON',4);const bh=Buffer.alloc(8);bh.writeUInt32LE(bin.length,0);bh.write('BIN\0',4);
fs.writeFileSync(path.join(out,'world.glb'),Buffer.concat([header,jh,jsonBuf,jsonPad,bh,bin]));
fs.writeFileSync(path.join(out,'instances.json'),JSON.stringify(instances));
console.log('instances',instances.length,'->',out);
