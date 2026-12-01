// Shim for the takram builds' `three/tsl` import. They were built against Three.js r184, where struct()
// exposed its StructTypeNode as `.layout`; r187 returns a proxy constructor without that field. Wrap it:
// `layout` answers a StructTypeNode with the same members and name; calls and every other property go
// to the r187 struct.
import {struct as tslStruct} from '../three.tsl.js';
import {StructTypeNode} from '../three.webgpu.js';
export * from '../three.tsl.js';
export const struct=(membersLayout,name=null)=>{const s=tslStruct(membersLayout,name),layout=new StructTypeNode(membersLayout,name);
 return new Proxy(function(){},{apply:(_,self,args)=>s(...args),has:(_,key)=>key==='layout'||Reflect.has(s,key),get:(_,key)=>key==='layout'?layout:Reflect.get(s,key)});};
