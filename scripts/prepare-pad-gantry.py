# Converts NASA's "Gantry" model (Shuttle-era LC-39 Fixed and Rotating Service Structures) into a
# compact runtime mesh: Draco decoded, node transforms applied, the Mobile Launcher Platform deck and
# free-standing masts removed (the simulator has its own pad and flame channel), rotated so the
# tower stands beside the flame channel, scaled to real size, and split into structural steel and
# clad panels. Output: dist/assets/pad-gantry.bin.gz
#   header: 'GNT1', group count; per group: vertex count, index count, then positions as uint16
#   quantized to the stored bounds (float32 min/max) and uint32 triangle indices.
# Source: https://github.com/nasa/NASA-3D-Resources/tree/master/3D%20Models/Gantry
import gzip,json,struct,DracoPy,numpy as np
SRC='sources/nasa-gantry.glb'
SCALE=5.9          # m per model unit: FSS 12.5 units -> ~74 m (real FSS ~75 m), MLP deck 8.3 units -> ~49 m
FSS_CENTER=(0.75,5.1)  # model x,z of the fixed tower's centre
GROUND=-1.39       # model y of the structure foot

b=open(SRC,'rb').read();n=struct.unpack_from('<I',b,12)[0];g=json.loads(b[20:20+n]);off=20+n+8
def local(nd):
 if 'matrix' in nd:return np.array(nd['matrix']).reshape(4,4).T
 M=np.eye(4);t=nd.get('translation',[0,0,0]);x,y,z,w=nd.get('rotation',[0,0,0,1]);s=nd.get('scale',[1,1,1])
 R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
 M[:3,:3]=R*np.array(s);M[:3,3]=t;return M
parts=[]
def walk(i,P):
 nd=g['nodes'][i];M=P@local(nd)
 if 'mesh' in nd:
  for p in g['meshes'][nd['mesh']]['primitives']:
   v=g['bufferViews'][p['extensions']['KHR_draco_mesh_compression']['bufferView']];o=off+v.get('byteOffset',0);m=DracoPy.decode(b[o:o+v['byteLength']])
   pts=(np.c_[m.points,np.ones(len(m.points))]@M.T)[:,:3];parts.append((pts,np.array(m.faces).reshape(-1,3)))
 for c in nd.get('children',[]):walk(c,M)
for r in g['scenes'][g.get('scene',0)]['nodes']:walk(r,np.eye(4))

groups={'steel':[[],[],0],'panel':[[],[],0]}
for pts,faces in parts:
 mn,mx=pts.min(0),pts.max(0);c=(mn+mx)/2;e=np.sort(mx-mn)
 keep=c[2]>3.2 or (c[0]>2.2 and mn[2]>-1.5 and c[1]>1.6)
 if mx[0]-mn[0]<1.2 and mx[2]-mn[2]<1.2 and (c[0]<-3 or c[2]<3.8):keep=False  # free-standing masts
 if not keep:continue
 # Rotate -90 deg about y (model +z -> world -x, model +x -> world +z), centre the tower, scale.
 x=-(pts[:,2]-FSS_CENTER[1]);z=pts[:,0]-FSS_CENTER[0];q=np.column_stack((x,pts[:,1]-GROUND,z))*SCALE
 kind='panel' if e[0]<.08 and e[1]>.6 else 'steel'
 G=groups[kind];G[0].append(q);G[1].append(faces+G[2]);G[2]+=len(q)
out=[b'GNT1',struct.pack('<I',len(groups))]
for kind,(pp,ff,_) in groups.items():
 q=np.concatenate(pp);f=np.concatenate(ff).astype('<u4');lo=q.min(0);hi=q.max(0)
 u=np.round((q-lo)/(hi-lo)*65535).astype('<u2')
 out+= [struct.pack('<II',len(q),len(f)*3),lo.astype('<f4').tobytes(),hi.astype('<f4').tobytes(),u.tobytes(),f.tobytes()]
 print(kind,len(q),len(f),lo.round(1),hi.round(1))
open('dist/assets/pad-gantry.bin.gz','wb').write(gzip.compress(b''.join(out),9,mtime=0))
