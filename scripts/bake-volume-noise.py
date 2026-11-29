import numpy as np
from scipy.ndimage import map_coordinates
N=64;rng=np.random.default_rng(93);coords=np.indices((N,N,N),dtype=np.float32);fbm=np.zeros((N,N,N),np.float32)
for resolution,weight in [(4,.52),(8,.27),(16,.14),(32,.07)]:
 grid=rng.random((resolution,resolution,resolution),dtype=np.float32);fbm+=weight*map_coordinates(grid,coords*(resolution/N),order=3,mode='grid-wrap')
def worley(cells):
 pos=coords.transpose(1,2,3,0)*(cells/N);cell=np.floor(pos).astype(int);f=pos-cell;feature=rng.random((cells,cells,cells,3),dtype=np.float32);distance=np.ones((N,N,N),np.float32)*10
 for x in [-1,0,1]:
  for y in [-1,0,1]:
   for z in [-1,0,1]:
    offset=np.array([x,y,z]);index=(cell+offset)%cells;point=feature[index[...,0],index[...,1],index[...,2]]+offset;distance=np.minimum(distance,((point-f)**2).sum(-1))
 return 1-np.clip(np.sqrt(distance),0,1)
w1=worley(8);w2=worley(16);packed=np.stack((fbm,w1,w2,(fbm*.5+w1*.3+w2*.2)),axis=-1);packed=np.clip(packed*255,0,255).astype('uint8');open('dist/assets/volume-noise.bin','wb').write(packed.tobytes());print('Baked',packed.nbytes,'bytes of tileable 3D volume noise')
