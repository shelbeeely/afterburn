"""Deterministic PBR texture authoring: paint wear, seams, fasteners and markings.
RGBA rows are in increasing glTF V; PNG previews are vertically flipped for viewing.
"""
from pathlib import Path
import numpy as np
from scipy.ndimage import gaussian_filter
from PIL import Image, ImageDraw, ImageFont
import gzip,json
OUT=Path(__file__).resolve().parents[1]/'dist/assets/falcon9';OUT.mkdir(parents=True,exist_ok=True)
W,H=512,2048;rng=np.random.default_rng(9021);y,x=np.mgrid[0:H,0:W];z=y/H*70;u=x/W
noise=gaussian_filter(rng.random((H,W)),2);grain=rng.normal(0,.7,(H,W));streak=gaussian_filter(rng.random((H,W)),(35,2));streak=(streak-streak.min())/(streak.max()-streak.min())
soot=np.exp(-np.maximum(0,z-4)/7)*(0.15+streak*.55);soot*=np.clip((z-2)/2,0,1)
base=np.stack([224+noise*9+grain-soot*115,224+noise*9+grain-soot*119,220+noise*9+grain-soot*122],axis=-1)
height=np.zeros((H,W));rough=.46+noise*.1+soot*.2
for seam in [5.5,7,15,22.6,30.5,41.4,46.3,48,53.3,56.4,58.3,64.3]:
 d=np.abs(z-seam);line=np.exp(-(d/.035)**2);base-=line[...,None]*20;height-=line*.03;rough+=line*.05
# Longitudinal panel seams; fine access panels and rivets in the texture.
for col in [0,128,256,384]:
 line=np.exp(-((x-col)/.65)**2);base-=line[...,None]*8;height-=line*.014
albedo=Image.fromarray(np.clip(base,0,255).astype('uint8'),'RGB');draw=ImageDraw.Draw(albedo)
for zz in [9,18,34,49,54]:
 yy=int(zz/70*H)
 for xx in [62,318]:
  draw.rounded_rectangle((xx-10,yy-13,xx+10,yy+13),radius=2,outline=(155,158,157),width=1)
  for dx in [-8,8]:
   for dy in [-11,11]:draw.point((xx+dx,yy+dy),fill=(106,110,111));height[yy+dy,xx+dx]=-.025
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed.ttf',21)
small=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',10)
# Independently typeset identifying text, not a copied logo texture.
for center in [96,352]:
 tile=Image.new('RGBA',(220,38),(0,0,0,0));d=ImageDraw.Draw(tile);d.text((3,0),'S P A C E X',font=font,fill=(29,40,50,255));tile=tile.rotate(90,expand=True);albedo.paste(tile,(center-19,int(27/70*H)-110),tile)
 draw=ImageDraw.Draw(albedo);draw.text((center-28,int(13.5/70*H)),'FALCON 9',font=small,fill=(53,60,64))
 for offset in range(7):
  xx=center-15;yy=int(36/70*H)+offset*2;draw.rectangle((xx,yy,xx+30,yy+1),fill=(160,53,48) if offset%2==0 else (230,232,230))
 draw.rectangle((center-15,int(36/70*H),center-2,int(36/70*H)+7),fill=(36,58,89))
# Smooth, low-amplitude normal detail for seams and painted metal.
height+=gaussian_filter(rng.normal(0,.001,(H,W)),.6);gy,gx=np.gradient(height);normal=np.stack([-gx*6,-gy*6,np.ones_like(gx)],-1);normal/=np.linalg.norm(normal,axis=-1)[...,None]
normal=np.clip((normal*.5+.5)*255,0,255).astype('uint8');orm=np.stack([np.ones_like(rough)*255,np.clip(rough,0,1)*255,np.ones_like(rough)*10],-1).astype('uint8')
for name,array in [('albedo',np.array(albedo)),('normal',normal),('orm',orm)]:
 rgba=np.concatenate([array,np.ones((H,W,1),dtype='uint8')*255],axis=-1);blob=rgba.tobytes();(OUT/(name+'.bin.gz')).write_bytes(gzip.compress(blob,9,mtime=0));Image.fromarray(rgba[::-1]).save(OUT/(name+'.png'),optimize=True)
(OUT/'textures.json').write_text(json.dumps({'width':W,'height':H,'channels':4,'source':'Deterministic authored PBR maps; not photographic scans','maps':['albedo','normal','orm']}))
print('Baked Falcon textures',W,H)
