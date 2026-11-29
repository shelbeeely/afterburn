"""Recover completed Mantaflow UNI noise caches into Afterburn's portable atlas.
Usage: python scripts/recover-steam.py /absolute/path/to/steam-cache
Blender X/Y/Z maps to Three.js X/Z/Y. No rebake is necessary.
"""
from pathlib import Path
import sys, gzip, struct, json
import numpy as np
root=Path(__file__).resolve().parents[1]
cache=Path(sys.argv[1])
indices=np.linspace(1,64,12).round().astype(int)
frames=[]
for frame in indices:
    raw=gzip.decompress((cache/'noise'/f'density_noise_{frame:04d}.uni').read_bytes())
    nx,ny,nz,_,_,stride=struct.unpack('<6i',raw[4:28])
    assert stride==4
    field=np.frombuffer(raw[-nx*ny*nz*4:],dtype='<f4').reshape(nz,ny,nx)
    for axis,size in [(2,160),(1,160),(0,60)]:
        coord=np.linspace(0,field.shape[axis]-1,size)
        lo=np.floor(coord).astype(int)
        hi=np.minimum(lo+1,field.shape[axis]-1)
        weights=[1,1,1];weights[axis]=size
        weight=(coord-lo).astype('float32').reshape(weights)
        field=np.take(field,lo,axis=axis)*(1-weight)+np.take(field,hi,axis=axis)*weight
    assert np.isfinite(field).all() and field.max()>0
    frames.append(np.clip(field.transpose(1,0,2)*255,0,255).astype('uint8'))
packed=np.zeros((320,180,320),dtype='uint8')
for i,field in enumerate(frames):
    x=i%2;y=i//2%3;z=i//6
    packed[z*160:(z+1)*160,y*60:(y+1)*60,x*160:(x+1)*160]=field
output=root/'dist/assets/steam-density.bin'
payload=packed.tobytes()
output.with_suffix('.bin.gz').write_bytes(gzip.compress(payload,compresslevel=9,mtime=0))
meta={'width':160,'height':60,'depth':160,'frames':12,'layout':[2,3,2],
      'seconds':18,'source':'Blender 4.3.2 Mantaflow gas simulation',
      'sourceFrames':indices.tolist(),'worldExtent':[400,150,400],'bytes':len(payload)}
output.with_suffix('.json').write_text(json.dumps(meta))
assert gzip.decompress(output.with_suffix('.bin.gz').read_bytes())==payload
print(json.dumps({'frames':len(frames),'raw_bytes':len(payload),'gzip_bytes':output.with_suffix('.bin.gz').stat().st_size}))
