import test from 'node:test';import assert from 'node:assert/strict';
import * as T from '../dist/vendor/three.webgpu.js';
import {createFalcon9Parts,partGeometries,PART_BUDGETS,PARTS_GEOMETRY,LEG_DEPLOYED_ANGLE,ENGINE_IDS,LEG_DECAL,LEG_DECAL_CELLS,INTERSTAGE_DECAL,FAIRING_DECAL} from '../dist/falcon9-parts.js';

const geos=partGeometries();
const vec=(a,i)=>new T.Vector3().fromBufferAttribute(a,i);
/* vertex indices grouped by (rounded) position */
function byPosition(g,filter=()=>true){const p=g.attributes.position,m=new Map();for(let i=0;i<p.count;i++){const v=vec(p,i);if(!filter(v))continue;const k=[v.x,v.y,v.z].map(x=>x.toFixed(4)).join();(m.get(k)??m.set(k,[]).get(k)).push(i);}return m;}
function distinctNormals(g,ids){const n=g.attributes.normal,out=[];for(const i of ids){const v=vec(n,i);if(!out.some(o=>o.dot(v)>.999))out.push(v);}return out;}
function triangles(g,fn){const ix=g.index;for(let t=0;t<ix.count;t+=3)fn(ix.getX(t),ix.getX(t+1),ix.getX(t+2));}

test('every part has three LODs within its triangle budget, lighter at each level',()=>{
  for(const [part,[heroMin,lod2Max]] of Object.entries(PART_BUDGETS)){const t=geos[part].map(g=>g.index.count/3);
    assert(t[0]>=heroMin,`${part} LOD0 ${t[0]} < ${heroMin}`);assert(t[2]<=lod2Max,`${part} LOD2 ${t[2]} > ${lod2Max}`);assert(t[0]>t[1]&&t[1]>t[2],`${part} LODs not decreasing ${t}`);
    for(const g of geos[part]){assert.equal(g.attributes.normal.count,g.attributes.position.count);assert(g.attributes.uv1,'decal UV set present');
      for(const x of g.attributes.position.array)assert(Number.isFinite(x));}}
  /* hero budget is spent on the bells, fins, legs, interstage and fairing rather than on the payload stand-in */
  assert(geos.payload[0].index.count<geos['fairing-a'][0].index.count/10);
});

test('front faces agree with the averaged vertex normals on every part',()=>{
  for(const [part,levels] of Object.entries(geos))for(const g of levels){const p=g.attributes.position,n=g.attributes.normal;let bad=0,total=0;
    triangles(g,(a,b,c)=>{const A=vec(p,a),f=vec(p,b).sub(A).cross(vec(p,c).sub(A));if(f.lengthSq()<1e-14)return;total++;const avg=vec(n,a).add(vec(n,b)).add(vec(n,c));if(f.dot(avg)<=0)bad++;});
    assert(bad<=total*.01,`${part}: ${bad}/${total} triangles face against their normals`);}
});

test('Merlin bell has smooth averaged normals; grid-fin frame and fairing seam keep split normals',()=>{
  const G=PARTS_GEOMETRY.merlin,bell=geos['merlin-bell'][0],ymid=(G.throatY+G.exitY)/2;
  /* outer wall around mid-bell: one normal per position (including the lathe wrap seam), radially smooth */
  const p=bell.attributes.position,rows=[...new Set(Array.from({length:p.count},(_,i)=>+p.getY(i).toFixed(4)))].filter(y=>Math.abs(y-ymid)<.3);
  assert(rows.length>=3,'dense bell profile');let checked=0;
  for(const [key,ids] of byPosition(bell,v=>Math.abs(v.y-ymid)<.3)){const v=vec(p,ids[0]),r=Math.hypot(v.x,v.z);const outer=G.throatRadius+(G.exitRadius-G.throatRadius)*.5;if(r<outer-.02)continue;
    const ns=distinctNormals(bell,ids);assert.equal(ns.length,1,'bell wall normal is split at '+key);const nh=new T.Vector2(ns[0].x,ns[0].z).normalize(),ph=new T.Vector2(v.x,v.z).normalize();assert(Math.abs(nh.dot(ph))>.999,'normal follows the surface of revolution');checked++;}
  assert(checked>=64*3);
  /* fin frame corner: three hard faces meet, three distinct normals at one position */
  const F=PARTS_GEOMETRY.fin,fin=geos.gridfin[0],corner=byPosition(fin,v=>Math.abs(v.x-(.15+F.span))<1e-4&&Math.abs(v.y-F.depth/2)<1e-4&&Math.abs(v.z-F.width/2)<1e-4);
  assert.equal(corner.size,1);const cn=distinctNormals(fin,[...corner.values()][0]);assert.equal(cn.length,3);for(let i=0;i<3;i++)for(let j=i+1;j<3;j++)assert(Math.abs(cn[i].dot(cn[j]))<1e-3);
  /* fairing seam: shell edge vertices coincide with the seam face vertices but keep separate normals */
  const fa=geos['fairing-a'][0],fp=fa.attributes.position;let seamSplits=0;
  for(const [,ids] of byPosition(fa,v=>v.y>58&&v.y<62.5&&Math.abs(v.z)<.02&&v.x>0)){const ns=distinctNormals(fa,ids);if(ns.length>=2&&ns.some(a=>ns.some(b=>a.dot(b)<.2)))seamSplits++;}
  assert(seamSplits>=2,'fairing seam is a hard edge: '+seamSplits);
  /* halves stay apart: a visible gap at the seam plane */
  let minZa=Infinity;for(let i=0;i<fp.count;i++)if(fp.getY(i)<62)minZa=Math.min(minZa,fp.getZ(i));assert(minZa>0&&minZa<.02);
});

test('decal UV islands keep positive winding (never mirrored) on fairing halves, interstage and legs',()=>{
  for(const part of ['fairing-a','fairing-b','interstage','leg']){const g=geos[part][0],u=g.attributes.uv1;let pos=0,neg=0;
    triangles(g,(a,b,c)=>{const ax=u.getX(a),ay=u.getY(a),area=(u.getX(b)-ax)*(u.getY(c)-ay)-(u.getY(b)-ay)*(u.getX(c)-ax);if(area>1e-12)pos++;else if(area<-1e-12)neg++;});
    assert(pos>100,`${part} has a decal island`);assert.equal(neg,0,`${part} decal triangles mirrored`);}
  /* the two fairing halves own separate decal cells, so markings stay unique */
  const range=g=>{const u=g.attributes.uv1;let lo=1,hi=0;for(let i=0;i<u.count;i++){const x=u.getX(i);if(x>0){lo=Math.min(lo,x);hi=Math.max(hi,x);}}return [lo,hi];};
  const [a0,a1]=range(geos['fairing-a'][0]),[b0]=range(geos['fairing-b'][0]);assert(a1<=b0+1e-9&&a0<a1);
  /* every decal cell (four legs, interstage, two fairing halves) owns a disjoint atlas rect */
  const rects=[...LEG_DECAL_CELLS.map(([u,v])=>({...LEG_DECAL,u:LEG_DECAL.u+u,v:LEG_DECAL.v+v})),INTERSTAGE_DECAL,FAIRING_DECAL.a,FAIRING_DECAL.b];
  for(let i=0;i<rects.length;i++)for(let j=i+1;j<rects.length;j++){const r=rects[i],s=rects[j];assert(r.u+r.w<=s.u+1e-9||s.u+s.w<=r.u+1e-9||r.v+r.h<=s.v+1e-9||s.v+s.h<=r.v+1e-9,`decal cells ${i} and ${j} overlap`);}
  for(const r of rects)assert(r.u>=0&&r.v>=0&&r.u+r.w<=1+1e-9&&r.v+r.h<=1+1e-9);
});

test('symmetric parts are instanced with rotation-only transforms and shared geometry',()=>{
  const parts=createFalcon9Parts(),again=createFalcon9Parts();
  for(const [part,n] of [['merlin-bell',9],['merlin-powerhead',9],['leg',4],['leg-strut',4],['gridfin',4]])for(let q=0;q<3;q++){const m=parts.lods[q][part].mesh;
    assert(m.isInstancedMesh,part);assert.equal(m.count,n);assert.equal(m.geometry,again.lods[q][part].mesh.geometry,'geometry built once and shared');
    assert.equal(m.instanceMatrix,parts.lods[0][part].mesh.instanceMatrix,'LODs share one instance buffer');
    if(part!=='leg-strut')for(let i=0;i<n;i++){const M=new T.Matrix4();m.getMatrixAt(i,M);assert(Math.abs(M.determinant()-1)<1e-6,'no mirroring');}}
  /* each leg reads its own decal cell */
  const cells=parts.lods[0].leg.mesh.geometry.attributes.decalCell;assert(cells?.isInstancedBufferAttribute);assert.equal(new Set(Array.from({length:4},(_,i)=>cells.getX(i)+','+cells.getY(i))).size,4);
  assert.equal(parts.setDetail(1),1);assert(parts.lods[1].leg.mesh.visible&&!parts.lods[0].leg.mesh.visible&&!parts.lods[2]['fairing-a'].mesh.visible);
  for(const k of ['booster','interstage','upper','payload','fairing-a','fairing-b'])assert(parts.groups[k].isGroup);
});

test('closed loop: a FlightView stand-in deploys legs and fins and gimbals engines through pose()',()=>{
  const parts=createFalcon9Parts(),L=PARTS_GEOMETRY.leg,F=PARTS_GEOMETRY.fin;
  const at=(mesh,i,local)=>{const M=new T.Matrix4();mesh.getMatrixAt(i,M);return new T.Vector3(...local).applyMatrix4(M);};
  const legMesh=parts.lods[0].leg.mesh,finMesh=parts.lods[0].gridfin.mesh,eng=parts.lods[0]['merlin-bell'].mesh,foot=[.12,L.length,0],tip=[.15+F.span,0,0];
  const stowed=at(legMesh,0,foot);assert(stowed.y>L.hingeY+8.5&&Math.hypot(stowed.x,stowed.z)<2.2,'legs start stowed');
  const finStowed=at(finMesh,1,tip);assert(finStowed.y>F.y+1.2,'fins start folded');
  /* stand-in for the mission/recovery loop: legs deploy over 6 s, fins over 2 s, then fins steer */
  const view={id:'booster',role:'booster',legs:[0,0,0,0],fins:[0,1,2,3].map(()=>({deploy:0,deflection:0})),engines:ENGINE_IDS.map(id=>({id,kind:'M1D',gimbal:[0,0]}))};
  const footY=[];for(let t=0;t<=8;t+=.5){const d=Math.min(1,t/6);view.legs.fill(d*LEG_DEPLOYED_ANGLE);for(const f of view.fins)f.deploy=Math.min(1,t/2);parts.pose(view);footY.push(at(legMesh,0,foot).y);}
  for(let i=1;i<footY.length;i++)assert(footY[i]<=footY[i-1]+1e-9,'foot moves down monotonically while deploying');
  const deployed=at(legMesh,0,foot),a=45*Math.PI/180,R=L.hingeRadius+Math.sqrt(9**2-4.3**2);
  assert(deployed.distanceTo(new T.Vector3(R*Math.cos(a),-3.3,R*Math.sin(a)))<.35,'deployed foot matches the vehicle spec: '+deployed.toArray());
  const finOut=at(finMesh,1,tip);assert(Math.abs(finOut.y-F.y)<1e-6&&Math.abs(Math.hypot(finOut.x,finOut.z)-(PARTS_GEOMETRY.radius+.15+F.span))<1e-6,'fins deployed horizontally');
  const edge=[.75,0,F.width/2],before=at(finMesh,2,edge);view.fins[2].deflection=.3;parts.pose(view);const after=at(finMesh,2,edge);
  assert(Math.abs(Math.abs(after.y-before.y)-F.width/2*Math.sin(.3))<1e-6,'fin deflection rotates the panel about its radial hinge');assert.deepEqual(at(finMesh,1,edge).toArray(),at(finMesh,1,edge).toArray());
  const exit=[0,PARTS_GEOMETRY.merlin.exitY,0],e0=at(eng,3,exit);view.engines[3].gimbal=[.05,0];parts.pose(view);const e1=at(eng,3,exit);
  assert(Math.abs(e1.x-e0.x-Math.sin(.05)*-PARTS_GEOMETRY.merlin.exitY)<1e-6,'pitch gimbal swings the bell exit');assert.equal(at(eng,4,exit).distanceTo(at(eng,4,exit)),0);
  view.engines.push({id:'mvac',kind:'MVac',gimbal:[0,.04]});parts.pose(view);assert(Math.abs(parts.mvacGimbal.rotation.x-.04)<1e-9);
  /* missing fields keep the last pose; invalid numbers are ignored */
  parts.pose({legs:[NaN]});assert(at(legMesh,0,foot).distanceTo(deployed)<1e-9);
  /* causal: without pose() the instances stay stowed */
  const idle=createFalcon9Parts();assert(at(idle.lods[0].leg.mesh,0,foot).distanceTo(stowed)<1e-9);
});
