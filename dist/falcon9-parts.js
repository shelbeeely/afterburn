/* Procedural Falcon 9 hero parts: Merlin bells, MVac extension, grid fins, landing legs, interstage
   with separation pushers, fairing halves with a visible seam and a payload stand-in.

   Everything is built once, in the vehicle body frame (+y toward the nose, origin on the axis at the
   booster engine gimbal plane; positions follow dist/sim/vehicle-f9.js), with three LODs per part.
   Symmetric parts (9 Merlins, 4 legs + struts, 4 grid fins) are THREE.InstancedMesh objects that share
   one geometry and one instance-matrix buffer across LODs. Instance transforms are rotations only
   (determinant +1), never mirrors.

   UV sets: `uv` is the shared material tiling (identical for every instance, may repeat or mirror);
   `uv1` is the decal/marking/damage island. It is laid out so that its winding matches the 3D front-face
   winding (positive signed area), i.e. text placed there never reads mirrored. Legs carry a per-instance
   `decalCell` attribute (atlas offset) so each leg's markings stay unique while the geometry is shared.
   No textures are created here.

   Dimensions are illustrative, chosen to match the existing asset scale (height 70, stage offset 45.5). */
import * as THREE from './vendor/three.webgpu.js';

const TAU=Math.PI*2,DEG=Math.PI/180;
export const PARTS_GEOMETRY=Object.freeze({
  radius:1.83,stageOffset:45.5,
  merlin:{ring:1.2,exitRadius:.62,throatRadius:.139,exitY:-2.0,throatY:-.72,chamberTop:-.12},
  mvac:{gimbalY:46,exitRadius:1.45,exitY:42.7,regenExitY:44.9,regenExitRadius:.5},
  leg:{hingeRadius:1.85,hingeY:1.0,length:9,strutBodyY:7.2,strutLegY:3.2},
  fin:{y:40.2,span:1.2,width:1.5,depth:.3},
  interstage:{bottom:41.2,top:45.5},
  fairing:{base:57.3,radius:2.6,ogiveStart:62.8,length:7.0},
});
/* Leg deploy angle from stowed (along +y) to the deployed foot of vehicle-f9.js ([~9.76, -3.3]). */
export const LEG_DEPLOYED_ANGLE=Math.atan2(Math.sqrt(9**2-4.3**2),-4.3);
/* Per-part triangle budgets: [hero LOD0 minimum, LOD2 maximum] for one geometry (one instance). */
export const PART_BUDGETS=Object.freeze({
  'merlin-bell':[6000,500],'merlin-powerhead':[250,120],'mvac-bell':[5000,500],'mvac-extension':[10000,600],
  gridfin:[900,300],leg:[1500,150],'leg-strut':[100,40],interstage:[4000,800],
  'fairing-a':[10000,800],'fairing-b':[10000,800],payload:[400,150],
});
export const ENGINE_IDS=['m1d-center',...Array.from({length:8},(_,k)=>`m1d-${k+1}`)];

/* ---------- geometry builder: every sheet is smooth inside, hard (split) at its border ---------- */
class Builder{
  constructor(){this.p=[];this.n=[];this.uv=[];this.uv1=[];this.idx=[];this.m=null;}
  /* pos(i,j) for i in 0..nu, j in 0..nv. Front face = d/di x d/dj. Normals are area-weighted
     averages of this sheet's faces only; wrapJ welds column 0 and nv into one smooth seam. */
  sheet(nu,nv,pos,{uv=null,uv1=null,wrapJ=false}={}){
    const base=this.p.length/3,v=new THREE.Vector3();
    for(let i=0;i<=nu;i++)for(let j=0;j<=nv;j++){
      const q=pos(i,j);v.set(q[0],q[1],q[2]);if(this.m)v.applyMatrix4(this.m);this.p.push(v.x,v.y,v.z);this.n.push(0,0,0);
      const a=uv?uv(i,j):[j/nv,i/nu];this.uv.push(a[0],a[1]);const b=uv1?uv1(i,j):[0,0];this.uv1.push(b[0],b[1]);
    }
    const P=this.p,N=this.n,at=(i,j)=>base+i*(nv+1)+j;
    const face=(a,b,c)=>{const ax=P[3*a],ay=P[3*a+1],az=P[3*a+2],ux=P[3*b]-ax,uy=P[3*b+1]-ay,uz=P[3*b+2]-az,wx=P[3*c]-ax,wy=P[3*c+1]-ay,wz=P[3*c+2]-az;
      const nx=uy*wz-uz*wy,ny=uz*wx-ux*wz,nz=ux*wy-uy*wx;if(nx*nx+ny*ny+nz*nz<1e-16)return;this.idx.push(a,b,c);for(const k of [a,b,c]){N[3*k]+=nx;N[3*k+1]+=ny;N[3*k+2]+=nz;}};
    for(let i=0;i<nu;i++)for(let j=0;j<nv;j++){const a=at(i,j),b=at(i+1,j),c=at(i,j+1),d=at(i+1,j+1);face(a,b,c);face(b,d,c);}
    if(wrapJ)for(let i=0;i<=nu;i++){const a=at(i,0),b=at(i,nv);for(let k=0;k<3;k++){const s=N[3*a+k]+N[3*b+k];N[3*a+k]=N[3*b+k]=s;}}
    /* Weld coincident vertices inside the sheet (e.g. a lathe row on the axis) so poles stay smooth. */
    const end=P.length/3,keyOf=k=>`${P[3*k].toFixed(5)},${P[3*k+1].toFixed(5)},${P[3*k+2].toFixed(5)}`,sum=new Map();
    for(let k=base;k<end;k++){const key=keyOf(k),s=sum.get(key);if(s){s[0]+=N[3*k];s[1]+=N[3*k+1];s[2]+=N[3*k+2];}else sum.set(key,[N[3*k],N[3*k+1],N[3*k+2]]);}
    for(let k=base;k<end;k++){const s=sum.get(keyOf(k)),l=Math.hypot(s[0],s[1],s[2])||1;N[3*k]=s[0]/l;N[3*k+1]=s[1]/l;N[3*k+2]=s[2]/l;}
    return this;
  }
  quad(o,e1,e2){return this.sheet(1,1,(i,j)=>[o[0]+e1[0]*i+e2[0]*j,o[1]+e1[1]*i+e2[1]*j,o[2]+e1[2]*i+e2[2]*j]);}
  /* Axis-aligned box in the current transform; six flat sheets (hard edges everywhere). */
  box(c,s){const [hx,hy,hz]=s.map(x=>x/2),[cx,cy,cz]=c;
    this.quad([cx+hx,cy-hy,cz-hz],[0,2*hy,0],[0,0,2*hz]);this.quad([cx-hx,cy-hy,cz-hz],[0,0,2*hz],[0,2*hy,0]);
    this.quad([cx-hx,cy+hy,cz-hz],[0,0,2*hz],[2*hx,0,0]);this.quad([cx-hx,cy-hy,cz-hz],[2*hx,0,0],[0,0,2*hz]);
    this.quad([cx-hx,cy-hy,cz+hz],[2*hx,0,0],[0,2*hy,0]);this.quad([cx-hx,cy-hy,cz-hz],[0,2*hy,0],[2*hx,0,0]);return this;}
  /* Surface of revolution about +y of profile [[r,y],...]. Traverse the profile upward for an
     outward-facing wall, downward for an inward-facing one. decal: uv1 rect {u,v,w,h}. */
  lathe(prof,segs,{t0=0,t1=TAU,decal=null}={}){const nu=prof.length-1,full=Math.abs(t1-t0-TAU)<1e-9;
    let len=[0];for(let i=1;i<=nu;i++)len.push(len[i-1]+Math.hypot(prof[i][0]-prof[i-1][0],prof[i][1]-prof[i-1][1]));const L=len[nu]||1;
    return this.sheet(nu,segs,(i,j)=>{const t=t0+(t1-t0)*j/segs,[r,y]=prof[i];return [r*Math.cos(t),y,r*Math.sin(t)];},{wrapJ:full,
      uv:(i,j)=>[j/segs,len[i]/L],uv1:decal?(i,j)=>[decal.u+(1-j/segs)*decal.w,decal.v+len[i]/L*decal.h]:null});}
  /* Closed cylinder about +y (caps are separate flat sheets). */
  cylinder(r,y0,y1,segs){this.lathe([[r,y0],[r,y1]],segs);this.lathe([[r,y1],[0,y1]],segs);this.lathe([[0,y0],[r,y0]],segs);return this;}
  with(m,fn){const prev=this.m;this.m=prev?prev.clone().multiply(m):m;fn(this);this.m=prev;return this;}
  geometry(name){const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(this.p,3));g.setAttribute('normal',new THREE.Float32BufferAttribute(this.n,3));
    g.setAttribute('uv',new THREE.Float32BufferAttribute(this.uv,2));g.setAttribute('uv1',new THREE.Float32BufferAttribute(this.uv1,2));g.setIndex(this.p.length/3>65535?new THREE.Uint32BufferAttribute(this.idx,1):new THREE.Uint16BufferAttribute(this.idx,1));
    g.computeBoundingSphere();g.name=name;g.userData.triangles=this.idx.length/3;return g;}
}
const M=()=>new THREE.Matrix4();
const at=(x,y,z)=>M().makeTranslation(x,y,z);

/* ---------- parts (one function per part, `q` = LOD level 0..2) ---------- */
const LOD=(q,a)=>a[q];

function bellProfile(rt,re,yt,ye,n,k=1.7){const out=[];for(let i=0;i<=n;i++){const t=1-i/n;out.push([rt+(re-rt)*(1-(1-t)**k),yt+(ye-yt)*t]);}return out;}/* exit -> throat, upward */
function merlinBell(q){const G=PARTS_GEOMETRY.merlin,segs=LOD(q,[64,32,14]),n=LOD(q,[26,12,5]),b=new Builder(),wall=.012;
  const bell=bellProfile(G.throatRadius,G.exitRadius,G.throatY,G.exitY,n);
  const chamber=[[.17,-.6],[.215,-.48],[.225,-.36],[.225,G.chamberTop]].slice(0,LOD(q,[4,3,2]));if(q===2)chamber[1]=[.225,G.chamberTop];
  b.lathe([...bell,...chamber],segs);
  b.lathe(bell.slice().reverse().map(([r,y])=>[r-wall,y]),segs);/* inner wall, inward-facing */
  b.lathe([[G.exitRadius-wall,G.exitY],[G.exitRadius,G.exitY]],segs);/* exit lip */
  b.lathe([[.225,G.chamberTop],[0,G.chamberTop]],segs);
  if(q<2){/* hat-band stiffener ring near the exit */
    b.lathe([[G.exitRadius+.001,G.exitY+.18],[G.exitRadius+.018,G.exitY+.2],[G.exitRadius+.018,G.exitY+.26],[G.exitRadius-.004,G.exitY+.28]].map(([r,y])=>[r-.01,y]),segs);}
  return b.geometry('merlin-bell');}
function merlinPowerhead(q){const b=new Builder(),s=LOD(q,[24,12,8]);
  b.box([0,.12,0],[.34,.22,.34]);/* gimbal block */
  b.cylinder(.16,-.12,.05,s);/* injector / dome */
  b.with(at(.27,.05,0),x=>x.cylinder(.13,-.25,.32,s));/* turbopump */
  b.with(at(.3,-.5,-.12),x=>x.cylinder(.05,-.9,.3,LOD(q,[12,8,6])));/* turbine exhaust duct */
  if(q===0){b.box([-.2,.0,.12],[.08,.3,.08]);b.box([-.18,.02,-.16],[.1,.24,.1]);b.with(at(-.05,-.05,.25),x=>x.cylinder(.04,-.25,.15,10));}
  return b.geometry('merlin-powerhead');}
function mvacBell(q){const G=PARTS_GEOMETRY.mvac,b=new Builder(),segs=LOD(q,[96,40,16]),n=LOD(q,[16,8,3]),gy=G.gimbalY,wall=.015;
  /* regeneratively cooled section (local frame: origin at the MVac gimbal) */
  const bell=bellProfile(.153,G.regenExitRadius,-.85,G.regenExitY-gy,n,1.5);
  b.lathe([...bell,[.19,-.7],[.24,-.55],[.25,-.2]],segs);b.lathe(bell.slice().reverse().map(([r,y])=>[r-wall,y]),segs);
  b.lathe([[G.regenExitRadius-wall,G.regenExitY-gy],[G.regenExitRadius+.04,G.regenExitY-gy]],segs);/* extension flange */
  b.lathe([[.25,-.2],[0,-.2]],segs);b.box([0,.12,0],[.4,.28,.4]);b.with(at(.33,0,0),x=>x.cylinder(.14,-.3,.35,LOD(q,[24,12,8])));
  return b.geometry('mvac-bell');}
function mvacExtension(q){const G=PARTS_GEOMETRY.mvac,b=new Builder(),segs=LOD(q,[128,56,24]),n=LOD(q,[24,12,4]),gy=G.gimbalY,wall=.008;
  const ext=bellProfile(G.regenExitRadius,G.exitRadius,G.regenExitY-gy,G.exitY-gy,n,1.35);/* exit -> regen joint, upward */
  b.lathe(ext,segs);b.lathe(ext.slice().reverse().map(([r,y])=>[r-wall,y]),segs);b.lathe([[G.exitRadius-wall,G.exitY-gy],[G.exitRadius,G.exitY-gy]],segs);
  return b.geometry('mvac-extension');}

function gridFin(q){const F=PARTS_GEOMETRY.fin,b=new Builder(),x0=.15,x1=x0+F.span,z0=-F.width/2,z1=F.width/2,d=F.depth,t=LOD(q,[.05,.05,.06]);
  /* local frame: x radial out, z tangential, y up (lattice cells open along y when deployed) */
  b.box([(x0+x1)/2,0,z0+t/2],[F.span,d,t]);b.box([(x0+x1)/2,0,z1-t/2],[F.span,d,t]);
  b.box([x0+t/2,0,0],[t,d,F.width-2*t]);b.box([x1-t/2,0,0],[t,d,F.width-2*t]);
  const pitch=LOD(q,[.07,.15,.42]),pt=.012,ix0=x0+t,ix1=x1-t,iz0=z0+t,iz1=z1-t;
  for(const sgn of [1,-1]){/* diagonal lattice x - sgn*z = c, clipped to the inner frame */
    const cs=[sgn>0?ix0-iz1:ix0+iz0,sgn>0?ix1-iz0:ix1+iz1];
    for(let c=Math.min(...cs)+pitch/2;c<Math.max(...cs);c+=pitch){
      const pts=[];/* intersections of x = c + sgn*z with the rectangle */
      for(const z of [iz0,iz1]){const x=c+sgn*z;if(x>=ix0-1e-9&&x<=ix1+1e-9)pts.push([x,z]);}
      for(const x of [ix0,ix1]){const z=(x-c)*sgn;if(z>=iz0-1e-9&&z<=iz1+1e-9)pts.push([x,z]);}
      if(pts.length<2)continue;const [p,r]=[pts[0],pts[pts.length-1]],len=Math.hypot(r[0]-p[0],r[1]-p[1]);if(len<.03)continue;
      const m=at((p[0]+r[0])/2,0,(p[1]+r[1])/2).multiply(M().makeRotationY(sgn*Math.PI/4));
      b.with(m,x=>x.box([0,0,0],[pt,d*.94,len]));}
  }
  b.box([.06,0,0],[.2,.22,.5]);/* root fitting / actuator housing */
  b.with(M().makeRotationZ(-Math.PI/2),x=>x.cylinder(.055,-.05,x0+.05,LOD(q,[16,10,6])));/* hinge shaft along +x */
  return b.geometry('gridfin');}

export const LEG_DECAL={u:0,v:0,w:.25,h:.125};/* atlas cell for leg markings; `decalCell` offsets it per leg */
export const LEG_DECAL_CELLS=Object.freeze([[0,0],[0,.125],[0,.25],[0,.375]]);/* four legs stacked in u 0-.25, v 0-.5 */
function leg(q){const G=PARTS_GEOMETRY.leg,b=new Builder(),L=G.length,y0=.25,y1=L-.35,nu=LOD(q,[32,8,2]),nv=LOD(q,[10,4,1]);
  /* local frame: hinge on the origin, y along the leg (stowed = up), x radial out, z tangential */
  const w=y=>.45-.18*(y/L),th=y=>.34-.14*(y/L),bul=q<2?.05:0,Y=i=>y0+(y1-y0)*i/nu;
  const out=(y,s)=>th(y)+bul*(1-s*s);
  b.sheet(nu,nv,(i,j)=>{const y=Y(i),s=-1+2*j/nv;return [out(y,s),y,s*w(y)];},{uv1:(i,j)=>[LEG_DECAL.u+(1-j/nv)*LEG_DECAL.w,LEG_DECAL.v+i/nu*LEG_DECAL.h]});
  b.sheet(nv,nu,(i,j)=>{const y=Y(j),s=-1+2*i/nv;return [0,y,s*w(y)];});/* inner face (-x) */
  b.sheet(1,nu,(i,j)=>{const y=Y(j);return [i?out(y,1):0,y,w(y)];});/* +z side */
  b.sheet(nu,1,(i,j)=>{const y=Y(i);return [j?out(y,-1):0,y,-w(y)];});/* -z side */
  b.sheet(1,nv,(i,j)=>{const s=-1+2*j/nv;return [i?out(y0,s):0,y0,s*w(y0)];});/* bottom cap */
  b.sheet(nv,1,(i,j)=>{const s=-1+2*i/nv;return [j?out(y1,s):0,y1,s*w(y1)];});/* top cap */
  const cs=LOD(q,[20,10,6]);/* hinge pin along z, clevis plates, foot */
  b.with(at(.17,0,0).multiply(M().makeRotationX(Math.PI/2)),x=>x.cylinder(.11,-.62,.62,cs));
  for(const z of [-.52,.52])b.box([.17,.12,z],[.32,.5,.07]);
  if(q<2){b.with(at(.12,G.strutLegY,0),x=>x.box([0,0,0],[.3,.4,.36]));}
  const A=LEG_DEPLOYED_ANGLE;/* foot pad flat on the ground in the deployed pose */
  b.with(at(.12,L-.15,0).multiply(M().makeRotationZ(A)),x=>{x.cylinder(.48,-.08,.04,LOD(q,[28,14,8]));x.box([0,.12,0],[.22,.24,.22]);});
  return b.geometry('leg');}
function legStrut(q){const b=new Builder(),s=LOD(q,[14,8,6]);b.cylinder(.075,0,1,s);if(q<2)b.cylinder(.1,0,.35,s);return b.geometry('leg-strut');}/* unit length along +y */

export const INTERSTAGE_DECAL={u:.25,v:0,w:.25,h:.5};
function interstage(q){const I=PARTS_GEOMETRY.interstage,R=PARTS_GEOMETRY.radius,b=new Builder(),s=LOD(q,[128,56,24]),rows=LOD(q,[6,2,1]),ri=1.79,fl=1.86,yf=I.top-.2;
  b.lathe(Array.from({length:rows+1},(_,i)=>[R,I.bottom+(yf-I.bottom)*i/rows]),s,{decal:INTERSTAGE_DECAL});
  b.lathe([[R,yf],[fl,yf]],s);b.lathe([[fl,yf],[fl,I.top]],s);b.lathe([[fl,I.top],[ri,I.top]],s);/* separation ring flange */
  b.lathe([[ri,I.top],[ri,I.bottom]],s);b.lathe([[ri,I.bottom],[R,I.bottom]],s);
  if(q<2){b.lathe([[ri-.001,I.bottom+1.4],[ri-.06,I.bottom+1.4],[ri-.06,I.bottom+1.52],[ri-.001,I.bottom+1.52]],s);}/* inner stiffener ring */
  const cs=LOD(q,[18,10,6]);for(let k=0;k<4;k++){const a=(22.5+90*k)*DEG;/* pneumatic pushers (centre pusher omitted) */
    b.with(M().makeRotationY(-a),x=>{x.box([1.62,I.top-.42,0],[.34,.14,.3]);x.with(at(1.56,0,0),y=>{y.cylinder(.09,I.top-.36,I.top-.08,cs);y.cylinder(.06,I.top-.08,I.top+.06,cs);y.cylinder(.1,I.top+.06,I.top+.1,cs);});});}
  const nc=LOD(q,[12,12,0]);for(let k=0;k<nc;k++){const a=(k*30+7.5)*DEG;b.with(M().makeRotationY(-a),x=>x.box([1.74,I.top-.08,0],[.1,.14,.18]));}/* collets */
  return b.geometry('interstage');}

export const FAIRING_DECAL={a:{u:.5,v:0,w:.25,h:.5},b:{u:.75,v:0,w:.25,h:.5}};
export function fairingProfile(n){const F=PARTS_GEOMETRY.fairing,Rb=F.radius,L=F.length,Ro=(Rb*Rb+L*L)/(2*Rb),out=[[Rb,F.base]];
  const cyl=Math.max(1,Math.round(n/5));for(let i=1;i<=cyl;i++)out.push([Rb,F.base+(F.ogiveStart-F.base)*i/cyl]);
  for(let i=1;i<=n;i++){const x=L*(1-(1-i/n)**1.35)*.985,r=Math.sqrt(Ro*Ro-x*x)+Rb-Ro;/* tangent ogive, x from its base */out.push([r,F.ogiveStart+x]);}
  const [rt,yt]=out[out.length-1];out.push([rt*.55,yt+rt*.3],[0,yt+rt*.42]);return out;}
function fairing(half,q){const segs=LOD(q,[80,36,16]),n=LOD(q,[28,12,6]),th=.035,gap=.0035,b=new Builder();
  const t0=(half==='a'?0:Math.PI)+gap,t1=t0+Math.PI-2*gap,prof=fairingProfile(n);
  b.lathe(prof,segs,{t0,t1,decal:FAIRING_DECAL[half]});
  const inner=prof.filter(([r])=>r>th+.05),innerProf=inner.map(([r,y])=>[r-th,y]).reverse();
  b.lathe(innerProf,segs,{t0,t1});b.lathe([[inner[0][0]-th,inner[0][1]],[inner[0][0],inner[0][1]]],segs,{t0,t1});/* base lip */
  /* seam faces at both edges: flat, hard-edged against the shell (split normals) */
  const ni=inner.length-1,rail=q<2?.014:0,rw=.03;
  const seam=(t,flip)=>{const c=Math.cos(t),s=Math.sin(t);b.sheet(ni,1,(i,j)=>{const [r,y]=inner[i],rr=(flip?1-j:j)?r+(r>.6?rail:0):r-th;return [rr*c,y,rr*s];});};
  seam(t0,false);seam(t1,true);
  if(rail){const rp=inner.filter(([r])=>r>.6),nr=rp.length-1;/* raised seam rails make the split read at close range */
    for(const [ta,tb] of [[t0,t0+rw/2.6],[t1-rw/2.6,t1]]){b.sheet(nr,2,(i,j)=>{const [r,y]=rp[i],t=ta+(tb-ta)*j/2;return [(r+rail)*Math.cos(t),y,(r+rail)*Math.sin(t)];});}
    for(const [t,flip] of [[t0+rw/2.6,true],[t1-rw/2.6,false]]){const c=Math.cos(t),s=Math.sin(t);b.sheet(nr,1,(i,j)=>{const [r,y]=rp[i],rr=(flip?j:1-j)?r+rail:r;return [rr*c,y,rr*s];});}}
  return b.geometry('fairing-'+half);}
function payload(q){const b=new Builder(),s=LOD(q,[48,24,12]),y=PARTS_GEOMETRY.fairing.base;
  b.lathe([[1.32,y],[1.32,y+.12],[.95,y+.75],[.95,y+.85]],s);b.lathe([[.95,y+.85],[0,y+.85]],s);b.lathe([[0,y],[1.32,y]],s);
  b.box([0,y+3.3,0],[2.3,4.9,2.3]);if(q<2){for(const x of [-1.24,1.24])b.box([x,y+3.3,0],[.12,4.4,1.9]);b.with(at(0,y+5.9,0),z=>z.cylinder(.55,-.15,.1,s/2|0));}
  return b.geometry('payload');}

/* ---------- materials ---------- */
function resolveMaterials(m){if(Array.isArray(m))m={carbon:m[1],titanium:m[2],bell:m[3],extension:m[4],gold:m[5]};m=m||{};
  const d=(key,color,roughness,metalness)=>m[key]??new THREE.MeshStandardMaterial({color,roughness,metalness});
  return {paint:d('paint',0xe9edef,.48,.05),carbon:d('carbon',0x171b20,.62,.1),titanium:d('titanium',0x838c90,.4,.85),
    bell:d('bell',0x685345,.44,.8),extension:d('extension',0x30383d,.67,.65),gold:d('gold',0xc1a569,.5,.55)};}

const BUILDERS={'merlin-bell':merlinBell,'merlin-powerhead':merlinPowerhead,'mvac-bell':mvacBell,'mvac-extension':mvacExtension,gridfin:gridFin,leg,'leg-strut':legStrut,
  interstage,'fairing-a':q=>fairing('a',q),'fairing-b':q=>fairing('b',q),payload};
/* part -> [group, material key, instance set] */
const LAYOUT={'merlin-bell':['booster','bell','engines'],'merlin-powerhead':['booster','titanium','engines'],'mvac-bell':['upper','bell',null],'mvac-extension':['upper','extension',null],
  gridfin:['interstage','titanium','fins'],leg:['booster','carbon','legs'],'leg-strut':['booster','titanium','struts'],interstage:['interstage','carbon',null],
  'fairing-a':['fairing-a','paint',null],'fairing-b':['fairing-b','paint',null],payload:['payload','gold',null]};

let shared=null;/* geometries are built once per module and shared by every createFalcon9Parts() */
export function partGeometries(){return shared??=Object.fromEntries(Object.entries(BUILDERS).map(([k,f])=>[k,[0,1,2].map(f)]));}

export function createFalcon9Parts(materials,{detail=0}={}){
  const mats=resolveMaterials(materials),geos=partGeometries(),G=PARTS_GEOMETRY;
  const groups=Object.fromEntries(['booster','interstage','upper','payload','fairing-a','fairing-b'].map(n=>{const g=new THREE.Group();g.name='falcon9-parts-'+n;return [n,g];}));
  const mvacGimbal=new THREE.Group();mvacGimbal.name='mvac-gimbal';mvacGimbal.position.set(0,G.mvac.gimbalY,0);groups.upper.add(mvacGimbal);
  const counts={engines:9,legs:4,struts:4,fins:4};
  const matrices=Object.fromEntries(Object.entries(counts).map(([k,n])=>[k,new THREE.InstancedBufferAttribute(new Float32Array(n*16),16).setUsage(THREE.DynamicDrawUsage)]));
  const legCells=new THREE.InstancedBufferAttribute(new Float32Array(LEG_DECAL_CELLS.flat()),2);/* unique marking cell per leg */
  const lods=[{},{},{}];
  for(const [part,[group,mat,set]] of Object.entries(LAYOUT))for(let q=0;q<3;q++){const geometry=geos[part][q];let mesh;
    if(set){mesh=new THREE.InstancedMesh(geometry,mats[mat],counts[set]);mesh.instanceMatrix=matrices[set];mesh.frustumCulled=false;if(set==='legs'&&!geometry.attributes.decalCell)geometry.setAttribute('decalCell',legCells);}
    else mesh=new THREE.Mesh(geometry,mats[mat]);
    mesh.name=`${part}-lod${q}`;mesh.castShadow=mesh.receiveShadow=true;mesh.userData.part=part;
    (part.startsWith('mvac')?mvacGimbal:groups[group]).add(mesh);
    lods[q][part]={mesh,geometry,triangles:geometry.userData.triangles*(set?counts[set]:1),instances:set?counts[set]:1};}

  /* pose state + scratch (no per-call allocation) */
  const m4=new THREE.Matrix4(),qa=new THREE.Quaternion(),qb=new THREE.Quaternion(),e=new THREE.Euler(),v=new THREE.Vector3(),w=new THREE.Vector3(),one=new THREE.Vector3(1,1,1),sc=new THREE.Vector3(),Y=new THREE.Vector3(0,1,0),X=new THREE.Vector3(1,0,0),Z=new THREE.Vector3(0,0,1);
  const legAngles=[45,135,225,315].map(a=>a*DEG),finAngles=[0,90,180,270].map(a=>a*DEG),engineIndex=new Map(ENGINE_IDS.map((id,i)=>[id,i]));
  const state={legs:[0,0,0,0],fins:finAngles.map(()=>({deploy:0,deflection:0})),gimbals:ENGINE_IDS.map(()=>[0,0]),mvac:[0,0]};
  const write=(attr,i)=>{m4.toArray(attr.array,i*16);};
  function engineMatrix(i){const g=state.gimbals[i],a=i?(i-1)*45*DEG:0,r=i?G.merlin.ring:0;
    e.set(g[1],0,g[0],'ZXY');qa.setFromEuler(e);v.set(r*Math.cos(a),0,r*Math.sin(a));m4.compose(v,qa,one);write(matrices.engines,i);}
  function legMatrix(k){const a=legAngles[k],L=G.leg,ang=state.legs[k];
    qa.setFromAxisAngle(Y,-a);e.set(0,0,-ang);qb.setFromEuler(e);qa.multiply(qb);v.set(L.hingeRadius*Math.cos(a),L.hingeY,L.hingeRadius*Math.sin(a));m4.compose(v,qa,one);write(matrices.legs,k);
    /* strut: body attachment -> leg attachment, scaled along +y */
    w.set(.2,L.strutLegY,0).applyQuaternion(qa).add(v);v.set((G.radius+.03)*Math.cos(a),L.strutBodyY,(G.radius+.03)*Math.sin(a));w.sub(v);const len=Math.max(.05,w.length());
    qb.setFromUnitVectors(Y,w.multiplyScalar(1/len));sc.set(1,len,1);m4.compose(v,qb,sc);write(matrices.struts,k);}
  function finMatrix(k){const a=finAngles[k],f=state.fins[k];
    /* azimuth, then fold about the tangential z (stowed = folded up), then deflect about radial x */
    qa.setFromAxisAngle(Y,-a);qa.multiply(qb.setFromAxisAngle(Z,(1-f.deploy)*Math.PI/2));qa.multiply(qb.setFromAxisAngle(X,f.deflection));
    v.set(G.radius*Math.cos(a),G.fin.y,G.radius*Math.sin(a));m4.compose(v,qa,one);write(matrices.fins,k);}
  function refresh(){for(let i=0;i<9;i++)engineMatrix(i);for(let k=0;k<4;k++){legMatrix(k);finMatrix(k);}
    e.set(state.mvac[1],0,state.mvac[0],'ZXY');mvacGimbal.quaternion.setFromEuler(e);for(const a of Object.values(matrices))a.needsUpdate=true;}
  /* Reads legs ([angle] rad from stowed), fins ([{deploy 0..1, deflection rad}]) and engine gimbals
     ([pitch, yaw] rad by engine id) from a FlightView body. Missing fields keep their last pose. */
  function pose(body){if(!body)return;
    if(body.legs)for(let k=0;k<4&&k<body.legs.length;k++){const a=+body.legs[k];if(Number.isFinite(a))state.legs[k]=a;}
    if(body.fins)for(let k=0;k<4&&k<body.fins.length;k++){const f=body.fins[k];if(!f)continue;if(Number.isFinite(f.deploy))state.fins[k].deploy=Math.min(1,Math.max(0,f.deploy));if(Number.isFinite(f.deflection))state.fins[k].deflection=f.deflection;}
    if(body.engines)for(const en of body.engines){const g=en?.gimbal;if(!g)continue;const i=engineIndex.get(en.id);const dst=i!==undefined?state.gimbals[i]:en.id==='mvac'||en.kind==='MVac'?state.mvac:null;if(dst&&Number.isFinite(g[0])&&Number.isFinite(g[1])){dst[0]=g[0];dst[1]=g[1];}}
    refresh();}
  function setDetail(level){level=Math.max(0,Math.min(2,level|0));lods.forEach((parts,q)=>{for(const p of Object.values(parts))p.mesh.visible=q===level;});return level;}
  refresh();setDetail(detail);
  return {groups,lods,pose,setDetail,state,matrices,mvacGimbal,materials:mats,
    dispose(){for(const parts of lods)for(const p of Object.values(parts))p.mesh.dispose?.();}};
}
