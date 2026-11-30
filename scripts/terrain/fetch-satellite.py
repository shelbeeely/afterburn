# Fetches Sentinel-2 L2A imagery of Cape Canaveral around Launch Complex 39A and writes the terrain
# textures used by dist/scene-world.js:
#   dist/assets/satellite/near.webp  10.24 km square at 10 m/px (1024^2)
#   dist/assets/satellite/far.webp   40.96 km square at 40 m/px (1024^2)
#   dist/assets/satellite/regional.webp  163.84 km square at 160 m/px, mosaic of the surrounding tiles
#     (best low-cloud winter 2017-18 scene per MGRS tile; water from colour, for glint only)
#   alpha = water from NDWI (green vs near-infrared, 10 m bands), so water can be glossy and flat.
#   dist/assets/satellite/water-<tile>.bin.gz  256^2 water mask (gzip, 'WTR1' w h, rows north->south) for
#     CPU-side placement (no shrubs in lagoons); loads in browsers and Node alike.
#   dist/assets/satellite/satellite.json  extents, centre and source scene.
# Images are centred on the pad (world origin) with north up: world +x = east, world +z = south.
# Contains modified Copernicus Sentinel data (2018), processed by ESA; accessed via Earth Search (AWS).
# Usage: python3 scripts/terrain/fetch-satellite.py   (needs rasterio, pyproj, Pillow; network)
import gzip,json,os,struct,numpy as np,rasterio
from rasterio.enums import Resampling
from rasterio.windows import from_bounds
from pyproj import Transformer
from PIL import Image
SCENE='S2A_17RNM_20180104_0_L2A'  # 0.18 % cloud, full coverage of the area (adjacent-orbit pass)
BASE='https://sentinel-cogs.s3.us-west-2.amazonaws.com/sentinel-s2-l2a-cogs/17/R/NM/2018/1/'+SCENE+'/'
PAD=(-80.6041,28.6083)  # LC-39A, lon/lat
OUT='dist/assets/satellite';os.makedirs(OUT,exist_ok=True)
def srgb8(refl):
 c=np.clip(refl,0,1);return (np.where(c<=.0031308,c*12.92,1.055*np.power(c,1/2.4)-.055)*255+.5).astype(np.uint8)
def read(asset,half,size,resampling):
 with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR'):
  with rasterio.open(BASE+asset) as src:
   x,y=Transformer.from_crs('EPSG:4326',src.crs,always_xy=True).transform(*PAD)
   return src.read(window=from_bounds(x-half,y-half,x+half,y+half,src.transform),out_shape=(src.count,size,size),boundless=True,fill_value=0,resampling=resampling),(x,y,str(src.crs))
meta={'scene':SCENE,'source':'Copernicus Sentinel-2 L2A via Earth Search (AWS Open Data)','centre_lonlat':PAD,'tiles':{}}
for name,extent in [('near',10240),('far',40960)]:
 # Albedo from the calibrated surface-reflectance bands (B04/B03/B02 = reflectance x 10000), not the TCI
 # product (linear 0-0.2 reflectance stretched to 0-255 and clipped), stored sRGB-encoded so renderers
 # decoding sRGB get true albedo. Bright concrete and sand keep their real reflectance.
 bands=[read(b,extent/2,1024,Resampling.average) for b in ('B04.tif','B03.tif','B02.tif')];x,y,crs=bands[0][1]
 rgb=srgb8(np.stack([b[0][0] for b in bands])/10000.)
 g,_=read('B03.tif',extent/2,1024,Resampling.average);n,_=read('B08.tif',extent/2,1024,Resampling.average)
 g=g[0].astype(np.float32);n=n[0].astype(np.float32);ndwi=(g-n)/np.maximum(g+n,1)
 water=(np.clip((ndwi-.0)/.15,0,1)*255).astype(np.uint8)  # soft edge between NDWI 0 and 0.15
 img=np.dstack([np.moveaxis(rgb,0,-1),water])
 Image.fromarray(img,'RGBA').save(os.path.join(OUT,name+'.webp'),quality=90,method=6,exact=True)  # exact: keep RGB under alpha
 mask=np.array(Image.fromarray(water).resize((256,256),Image.BILINEAR))
 open(os.path.join(OUT,'water-'+name+'.bin.gz'),'wb').write(gzip.compress(b'WTR1'+struct.pack('<II',256,256)+mask.tobytes(),9,mtime=0))
 meta['tiles'][name]={'file':name+'.webp','water':'water-'+name+'.bin.gz','extent_m':extent,'metres_per_pixel':extent/1024,'water_fraction':float((water>0).mean())}
 meta['utm']={'crs':crs,'centre':[x,y]}
 print(name,img.shape,'water',round(float((water>0).mean()),3),os.path.getsize(os.path.join(OUT,name+'.webp')))
# Regional mosaic: every surrounding tile reprojected onto one pad-centred UTM grid; first scene wins.
from rasterio.warp import reproject
from rasterio.transform import from_origin
REGIONAL=['17/R/NM/2018/1/S2A_17RNM_20180104_0_L2A','17/R/MM/2018/2/S2B_17RMM_20180218_1_L2A','17/R/ML/2018/2/S2B_17RML_20180218_1_L2A',
 '17/R/MN/2018/1/S2A_17RMN_20180104_0_L2A','17/R/NL/2018/3/S2A_17RNL_20180322_0_L2A','17/R/NN/2018/3/S2A_17RNN_20180315_0_L2A',
 '17/R/PL/2018/2/S2B_17RPL_20180225_0_L2A','17/R/PM/2018/3/S2A_17RPM_20180302_0_L2A','17/R/PN/2018/3/S2A_17RPN_20180302_0_L2A','17/R/NM/2018/2/S2B_17RNM_20180218_1_L2A']
ext,size=163840,1024;cx,cy=meta['utm']['centre'];dst_t=from_origin(cx-ext/2,cy+ext/2,ext/size,ext/size);mosaic=np.zeros((3,size,size),np.uint8)
for key in REGIONAL:
 refl=np.zeros((3,size,size),np.float32)
 for k,band in enumerate(('B04.tif','B03.tif','B02.tif')):
  with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR'):
   with rasterio.open('https://sentinel-cogs.s3.us-west-2.amazonaws.com/sentinel-s2-l2a-cogs/'+key+'/'+band) as src:
    reproject(rasterio.band(src,1),refl[k],dst_transform=dst_t,dst_crs=meta['utm']['crs'],src_nodata=0,dst_nodata=0,resampling=Resampling.average)
 tmp=np.where(refl>0,srgb8(refl/10000.),0).astype(np.uint8)
 empty=mosaic.sum(0)==0;mosaic[:,empty]=tmp[:,empty];print('regional',key.split('/')[-1],'filled',round(float((mosaic.sum(0)>0).mean()),3))
rgb=np.moveaxis(mosaic,0,-1).astype(np.float32);r,g,b=rgb[...,0],rgb[...,1],rgb[...,2]
covered=mosaic.sum(0)>0;water=((b+g>1.6*r)&(r<60))|~covered
# Offshore, scenes differ in glint and turbidity and Sentinel-2 stops imaging: keep real coastal water
# within ~6 km of land, then blend to one deep-ocean colour sampled from the pad scene's offshore water.
from PIL import ImageFilter
land=Image.fromarray((~water).astype(np.uint8)*255);band=land
for _ in range(5):band=band.filter(ImageFilter.MaxFilter(9))
keep=np.asarray(band.filter(ImageFilter.GaussianBlur(8)),np.float32)/255*covered
offshore=water&covered&(np.asarray(band)==0);deep=np.median(rgb[offshore],axis=0) if offshore.any() else np.array([18,40,48],np.float32)
rgb=rgb*keep[...,None]+deep*(1-keep[...,None]);mosaic=np.moveaxis(np.clip(rgb,0,255).astype(np.uint8),-1,0)
print('regional deep ocean colour',deep)
water=water.astype(np.uint8)*255
Image.fromarray(np.dstack([mosaic.transpose(1,2,0),water]),'RGBA').save(os.path.join(OUT,'regional.webp'),quality=88,method=6,exact=True)
meta['tiles']['regional']={'file':'regional.webp','extent_m':ext,'metres_per_pixel':ext/size,'water_fraction':float((water>0).mean()),'scenes':[k.split('/')[-1] for k in REGIONAL]}
json.dump(meta,open(os.path.join(OUT,'satellite.json'),'w'),indent=1)
