"""Export a completed Mantaflow combustion cache. No procedural fire fields.
python scripts/bake-failure.py /absolute/cache
Blender X/Y/Z maps to Three.js X/Z/Y. See bake-failure-fluid.py.
"""
from pathlib import Path
import sys,gzip,struct,json,hashlib
import numpy as np
root=Path(__file__).resolve().parents[1];cache=Path(sys.argv[1]);N=80
indices=np.array([3,6,10,14,19,25,32,40,52,66,81,96]);atlas=np.zeros((N*2,N*3,N*2,4),np.uint8)
def read(path):
 raw=gzip.decompress(path.read_bytes());nx,ny,nz,_,_,stride=struct.unpack('<6i',raw[4:28]);assert stride==4
 field=np.frombuffer(raw[-nx*ny*nz*4:],dtype='<f4').reshape(nz,ny,nx)
 for axis in [0,1,2]:
  coord=np.linspace(0,field.shape[axis]-1,N);lo=np.floor(coord).astype(int);hi=np.minimum(lo+1,field.shape[axis]-1);shape=[1,1,1];shape[axis]=N;w=(coord-lo).astype('float32').reshape(shape)
  field=np.take(field,lo,axis=axis)*(1-w)+np.take(field,hi,axis=axis)*w
 assert np.isfinite(field).all()
 return field.transpose(1,0,2)
stats=[]
for i,f in enumerate(indices):
 density=read(cache/'noise'/f'density_noise_{f:04d}.uni')
 flame=read(cache/'noise'/f'flame_noise_{f:04d}.uni')
 heat=read(cache/'data'/f'heat_{f:04d}.uni')
 fuel=read(cache/'data'/f'fuel_{f:04d}.uni')
 # Preserve simulated flame separately from smoke. Absorption includes hot gas.
 tile=np.stack([np.maximum(density,flame*.35),flame,np.maximum(heat,0)/3,fuel/1.8],axis=-1)
 tile=np.clip(tile*255,0,255).astype('uint8');x=i%2;y=i//2%3;z=i//6
 atlas[z*N:(z+1)*N,y*N:(y+1)*N,x*N:(x+1)*N]=tile
 stats.append({'frame':int(f),'density':float(density.sum()),'flame':float(flame.sum()),'heatMax':float(heat.max())})
 assert density.max()>0
out=root/'dist/assets/failure-volume.bin';payload=atlas.tobytes();out.with_suffix('.bin.gz').write_bytes(gzip.compress(payload,9,mtime=0))
meta={'size':N,'frames':12,'layout':[2,3,2],'channels':['smoke-and-flame-extinction','flame','positive-heat-divided-by-3','fuel-divided-by-1.8'],'seconds':9,'source':'Blender 4.3.2 Mantaflow gas combustion + wavelet turbulence','solverResolution':80,'noiseResolution':160,'sourceFrames':indices.tolist(),'solverFPS':24,'simulationSeconds':4,'domainSize':[16,16,16],'buoyancy':{'density':.025,'heat':.025},'vorticity':.2,'flameVorticity':.6,'burningRate':1.1,'heatUnits':'Mantaflow nondimensional; not calibrated kelvin','sha256':hashlib.sha256(payload).hexdigest(),'statistics':stats}
out.with_suffix('.json').write_text(json.dumps(meta,indent=2)+'\n');print(json.dumps({'raw':len(payload),'gzip':out.with_suffix('.bin.gz').stat().st_size,'statistics':stats}))
