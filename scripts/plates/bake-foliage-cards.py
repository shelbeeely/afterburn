# Bakes the foliage card atlas used by the live renderer for shrubs (dist/scene-world.js): real 3D
# saw-palmetto-like shrubs (fan fronds of narrow leaflets on petioles, some dead fronds) rendered from
# the side in Blender Cycles, four variants side by side.
# Output (gzip raw RGBA8, rows bottom-up like a GPU texture, header 'FCA1' w h):
#   dist/assets/foliage-cards.bin.gz         albedo (sRGB) + coverage alpha
#   dist/assets/foliage-cards-normal.bin.gz  tangent-space normal (x right, y up, z toward viewer) + alpha
# Usage: blender -b -P scripts/plates/bake-foliage-cards.py -- [--size 256] [--variants 4]
import bpy,bmesh,math,random,os,sys,gzip,struct
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from foliage import palmetto,variant_seed,leaf_material,CARD_FRAME
import numpy as np
from mathutils import Vector,Matrix
argv=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
opt={'size':'256','variants':'4','out':'dist/assets'}
for i in range(0,len(argv),2):opt[argv[i].lstrip('-')]=argv[i+1]
S,V=int(opt['size']),int(opt['variants'])

bpy.ops.wm.read_factory_settings(use_empty=True);scene=bpy.context.scene
mat=leaf_material()
cam=bpy.data.objects.new('cam',bpy.data.cameras.new('cam'));scene.collection.objects.link(cam);scene.camera=cam
cam.data.type='ORTHO';cam.data.ortho_scale=CARD_FRAME;cam.location=(0,-10,.75);cam.rotation_euler=(math.pi/2,0,0)  # looks along +Y; card plane is XZ
r=scene.render;r.engine='CYCLES';r.resolution_x=S;r.resolution_y=S;r.film_transparent=True;scene.cycles.samples=16;scene.cycles.use_denoising=False
scene.cycles.filter_width=1.0
vl=scene.view_layers[0];vl.use_pass_normal=True;vl.use_pass_diffuse_color=True
scene.use_nodes=True;ct=scene.node_tree;rl=ct.nodes['Render Layers'];raw=os.path.join(bpy.app.tempdir,'cards');os.makedirs(raw,exist_ok=True)
for pas in ['Image','Normal','DiffCol']:
 fo=ct.nodes.new('CompositorNodeOutputFile');fo.base_path=raw;fo.format.file_format='OPEN_EXR';fo.format.color_depth='32';fo.file_slots[0].path=pas+'_';ct.links.new(rl.outputs[pas],fo.inputs[0])
import glob
albedo=np.zeros((S,S*V,4),np.float32);normal=np.zeros((S,S*V,4),np.float32)
for v in range(V):
 for o in list(scene.objects):
  if o.type=='MESH':bpy.data.objects.remove(o)
 ob=bpy.data.objects.new('shrub',palmetto(variant_seed(v)));ob.data.materials.append(mat);scene.collection.objects.link(ob)
 for f in glob.glob(os.path.join(raw,'*.exr')):os.remove(f)
 bpy.ops.render.render()
 def load(p):img=bpy.data.images.load(glob.glob(os.path.join(raw,p+'_*.exr'))[0]);a=np.array(img.pixels[:],np.float32).reshape(S,S,-1);bpy.data.images.remove(img);return a
 im,nw,dc=load('Image'),load('Normal'),load('DiffCol');alpha=im[:,:,3]
 # world normal -> card tangent space (x right = +X, y up = +Z, z toward viewer = -Y)
 ts=np.dstack([nw[:,:,0],nw[:,:,2],-nw[:,:,1]]);ts[:,:,2]=np.abs(ts[:,:,2])  # double-sided leaves face the viewer
 albedo[:,v*S:(v+1)*S]=np.dstack([np.where(dc[:,:,:3]>0,dc[:,:,:3],0),alpha])
 normal[:,v*S:(v+1)*S]=np.dstack([ts*.5+.5,alpha])
def write(name,a,srgb):
 c=a.copy()
 # Bleed colour into transparent texels so filtering/mipmaps do not darken leaf edges.
 cov=c[:,:,3]>.01;fill=c[:,:,:3][cov].mean(0) if cov.any() else np.zeros(3);c[:,:,:3][~cov]=fill
 if srgb:x=np.clip(c[:,:,:3],0,1);c[:,:,:3]=np.where(x<=.0031308,x*12.92,1.055*np.power(x,1/2.4)-.055)
 u8=(np.clip(c,0,1)*255+.5).astype(np.uint8)  # rows bottom-up already (Blender pixel order)
 h,w=u8.shape[:2];open(os.path.join(opt['out'],name),'wb').write(gzip.compress(b'FCA1'+struct.pack('<II',w,h)+u8.tobytes(),9,mtime=0))
 print('wrote',name,w,h)
write('foliage-cards.bin.gz',albedo,True);write('foliage-cards-normal.bin.gz',normal,False)
# Review image (top-down PNG)
prev=bpy.data.images.new('prev',S*V,S,alpha=True);prev.pixels.foreach_set(np.ascontiguousarray(albedo).ravel());prev.filepath_raw=os.path.join(bpy.app.tempdir,'foliage-cards-preview.png');prev.file_format='PNG';prev.save();print('preview',prev.filepath_raw)
