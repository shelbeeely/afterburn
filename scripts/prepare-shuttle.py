import gzip,json,struct,DracoPy,numpy as np
b=open('sources/shuttle-nasa.glb','rb').read();n=struct.unpack_from('<I',b,12)[0];g=json.loads(b[20:20+n]);offset=20+n+8;parts={k:[[],[],0] for k in ['orbiter','tank','left','right']};scale=56/(28.82065+13.079368)
for mi,mesh in enumerate(g['meshes']):
 for p in mesh['primitives']:
  v=g['bufferViews'][p['extensions']['KHR_draco_mesh_compression']['bufferView']];m=DracoPy.decode(b[offset+v.get('byteOffset',0):offset+v.get('byteOffset',0)+v['byteLength']]);points=m.points
  if mi==74:
   for key,sign in [('left',-1),('right',1)]:
    faces=m.faces[np.sign(points[m.faces].mean(1)[:,0])==sign];used,idx=np.unique(faces,return_inverse=True);pp=points[used];q=np.column_stack((pp[:,0],28.82065-pp[:,2],pp[:,1]))*scale;q[:,0]-=sign*7.75;part=parts[key];part[0].append(q);part[1].append(idx.reshape(-1,3)+part[2]);part[2]+=len(q)
  else:
   key='tank' if mi==16 else 'orbiter';q=np.column_stack((points[:,0],28.82065-points[:,2],points[:,1]))*scale;part=parts[key];part[0].append(q);part[1].append(m.faces+part[2]);part[2]+=len(q)
for key,(pp,ff,_) in parts.items():
 q=np.concatenate(pp).astype('<f4');f=np.concatenate(ff).astype('<u4');payload=struct.pack('<II',len(q),len(f))+q.tobytes()+f.tobytes();open('dist/assets/shuttle-'+key+'.bin.gz','wb').write(gzip.compress(payload,9,mtime=0));print(key,len(q),len(f),q.min(0).round(1),q.max(0).round(1))
