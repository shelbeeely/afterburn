# Offline path-traced plates of the static launch site (Blender Cycles, headless).
# Input: world.glb + instances.json from scripts/plates/export-scene.mjs (exact runtime coordinates)
# and CC0 ambientCG texture sets (scripts/plates/fetch-textures.sh). The live simulation (vehicle,
# exhaust, steam, clouds, fire) is composited over these plates at runtime with the plate's depth.
#
# Usage:
#   blender -b -P scripts/plates/bake-plates.py -- --world DIR --textures DIR --out DIR
#     [--preset 1] [--camera x,y,z,lookX,lookY,lookZ,fov] [--res 480x720] [--samples 64]
# Coordinates in arguments are runtime (Three.js, y-up) and converted here: blender = (x, -z, y).
import bpy,bmesh,json,math,os,random,sys
from mathutils import Vector,Matrix
argv=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
opt={'preset':'1','camera':'180,20,330,0,28,0,40','res':'480x720','samples':'64'}
for i in range(0,len(argv),2):opt[argv[i].lstrip('-')]=argv[i+1]
WORLD,TEX,OUT=opt['world'],opt['textures'],opt['out'];os.makedirs(OUT,exist_ok=True)
def b(x,y,z):return Vector((x,-z,y))

# Weather presets mirrored from dist/atmosphere.js (sun colour and direction toward the sun).
PRESETS=[('coastal dawn',0xffd2a2,(-.6,.12,-.75),.52),('clear afternoon',0xfff2d6,(-.45,.65,-.5),.28),
 ('marine layer',0xe5e5d9,(-.5,.4,-.6),.74),('twilight',0xffb58e,(-.8,.035,-.6),.42),('night',0x8ca9d6,(-.6,.3,-.6),.38)]
name,suncol,sundir,cover=PRESETS[int(opt['preset'])]
# Light levels matching the live scene (dist/lighting.js). The sun is BAKE_SUN scaled like the live preset
# sun. Sky strength per preset gives the same sky:sun irradiance ratio as the live scene's sky fill
# (environment map + reduced hemisphere light): live sky fill on a horizontal surface
# (0.518, 0.576, 0.857, 0.292, 0.042) over live sun (5.12, 5.12, 2.4, 5.12, 0.8), times this bake's sun,
# divided by the Nishita sky's measured horizontal irradiance at strength 1 (4.67, 8.49, 8.51, 2.25, 7.15).
BAKE_SUN=6.5;LIVE_SUN=[1,1,1.5/3.2,1,.5/3.2][int(opt['preset'])]
SKY_STRENGTH=[.1407,.0861,.1279,.1645,.00746][int(opt['preset'])]
def srgb(h):
 c=[((h>>16)&255)/255,((h>>8)&255)/255,(h&255)/255];return [x/12.92 if x<=.04045 else ((x+.055)/1.055)**2.4 for x in c]

bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
bpy.ops.import_scene.gltf(filepath=os.path.join(WORLD,'world.glb'))

# ---------- materials: CC0 scanned PBR sets, box-projected in world space (no UVs needed) ----------
def tex(nodes,links,asset,channel,coord,scale,noncolor=True):
 path=os.path.join(TEX,asset,f'{asset}_2K-JPG_{channel}.jpg')
 if not os.path.exists(path):return None
 img=bpy.data.images.load(path,check_existing=True)
 if noncolor:img.colorspace_settings.name='Non-Color'
 n=nodes.new('ShaderNodeTexImage');n.image=img;n.projection='BOX';n.projection_blend=.25
 m=nodes.new('ShaderNodeMapping');m.inputs['Scale'].default_value=(1/scale,)*3
 links.new(coord.outputs['Object'],m.inputs['Vector']);links.new(m.outputs['Vector'],n.inputs['Vector']);return n
def pbr(mat,asset,scale,tint=None,rough_mul=1.,metal=None,mix_asset=None,mix_scale=None,mix_amount=None,desaturate=False):
 mat.use_nodes=True;nt=mat.node_tree;nodes,links=nt.nodes,nt.links;nodes.clear()
 out=nodes.new('ShaderNodeOutputMaterial');bsdf=nodes.new('ShaderNodeBsdfPrincipled');links.new(bsdf.outputs[0],out.inputs[0])
 coord=nodes.new('ShaderNodeTexCoord')
 col=tex(nodes,links,asset,'Color',coord,scale,False);rough=tex(nodes,links,asset,'Roughness',coord,scale);nor=tex(nodes,links,asset,'NormalGL',coord,scale)
 c_out=col.outputs['Color'];r_out=rough.outputs['Color'] if rough else None
 if desaturate:hs=nodes.new('ShaderNodeHueSaturation');hs.inputs['Saturation'].default_value=0;links.new(c_out,hs.inputs['Color']);c_out=hs.outputs[0]
 if mix_asset:
  # Large-scale noise mask blends a second material in (rust on paint, bare soil in grass).
  noise=nodes.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=mix_scale;noise.inputs['Detail'].default_value=8
  links.new(coord.outputs['Object'],noise.inputs['Vector'])
  ramp=nodes.new('ShaderNodeValToRGB');ramp.color_ramp.elements[0].position=.62-mix_amount*.25;ramp.color_ramp.elements[1].position=.68-mix_amount*.2  # mask covers about mix_amount of the surface
  links.new(noise.outputs['Fac'],ramp.inputs['Fac'])
  col2=tex(nodes,links,mix_asset,'Color',coord,scale,False);r2=tex(nodes,links,mix_asset,'Roughness',coord,scale)
  mc=nodes.new('ShaderNodeMix');mc.data_type='RGBA';links.new(ramp.outputs['Color'],mc.inputs['Factor']);links.new(c_out,mc.inputs[6]);links.new(col2.outputs['Color'],mc.inputs[7]);c_out=mc.outputs[2]
  if r_out and r2:mr=nodes.new('ShaderNodeMix');links.new(ramp.outputs['Color'],mr.inputs['Factor']);links.new(r_out,mr.inputs[2]);links.new(r2.outputs['Color'],mr.inputs[3]);r_out=mr.outputs[0]
 if tint:
  t=nodes.new('ShaderNodeMix');t.data_type='RGBA';t.blend_type='MULTIPLY';t.inputs['Factor'].default_value=1;links.new(c_out,t.inputs[6]);t.inputs[7].default_value=(*tint,1);c_out=t.outputs[2]
 links.new(c_out,bsdf.inputs['Base Color'])
 if r_out:
  mul=nodes.new('ShaderNodeMath');mul.operation='MULTIPLY';mul.inputs[1].default_value=rough_mul;links.new(r_out,mul.inputs[0]);links.new(mul.outputs[0],bsdf.inputs['Roughness'])
 if nor:nm=nodes.new('ShaderNodeNormalMap');links.new(nor.outputs['Color'],nm.inputs['Color']);links.new(nm.outputs[0],bsdf.inputs['Normal'])
 if metal is not None:bsdf.inputs['Metallic'].default_value=metal
 return bsdf
SAT=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','dist','assets','satellite')
def satellite_terrain(mat):
 """Ground colour from the live renderer's Sentinel-2 tiles (dist/satellite-terrain.js), mapped by world
 position (Blender x = east, y = north), near tile over far; the grass scan adds sub-pixel detail and
 water (tile alpha, NDWI) is glossy. Matches the live satellite ground so plates and live views agree."""
 mat.use_nodes=True;nt=mat.node_tree;N,L=nt.nodes,nt.links;N.clear()
 out=N.new('ShaderNodeOutputMaterial');bsdf=N.new('ShaderNodeBsdfPrincipled');L.new(bsdf.outputs[0],out.inputs[0])
 coord=N.new('ShaderNodeTexCoord');sep=N.new('ShaderNodeSeparateXYZ');L.new(coord.outputs['Object'],sep.inputs[0])
 def math(op,a,b=None):
  m=N.new('ShaderNodeMath');m.operation=op
  for k,v in enumerate((a,b)):
   if v is None:continue
   if isinstance(v,(int,float)):m.inputs[k].default_value=v
   else:L.new(v,m.inputs[k])
  return m.outputs[0]
 layers=[]
 for name,ext in (('far',40960),('near',10240)):
  u=math('ADD',math('DIVIDE',sep.outputs['X'],ext),.5);v=math('ADD',math('DIVIDE',sep.outputs['Y'],ext),.5)
  uv=N.new('ShaderNodeCombineXYZ');L.new(u,uv.inputs[0]);L.new(v,uv.inputs[1])
  img=N.new('ShaderNodeTexImage');img.image=bpy.data.images.load(os.path.join(SAT,name+'.webp'),check_existing=True);img.extension='EXTEND';img.interpolation='Cubic';L.new(uv.outputs[0],img.inputs[0])
  edge=math('MAXIMUM',math('ABSOLUTE',math('SUBTRACT',u,.5)),math('ABSOLUTE',math('SUBTRACT',v,.5)))
  w=N.new('ShaderNodeMapRange');w.interpolation_type='SMOOTHSTEP';w.inputs['From Min'].default_value=.38;w.inputs['From Max'].default_value=.5;w.inputs['To Min'].default_value=1;w.inputs['To Max'].default_value=0;L.new(edge,w.inputs['Value'])
  layers.append((img,w.outputs[0]))
 (far,_),(near,wn)=layers
 col=N.new('ShaderNodeMix');col.data_type='RGBA';L.new(wn,col.inputs['Factor']);L.new(far.outputs['Color'],col.inputs[6]);L.new(near.outputs['Color'],col.inputs[7])
 water=N.new('ShaderNodeMix');L.new(wn,water.inputs['Factor']);L.new(far.outputs['Alpha'],water.inputs[2]);L.new(near.outputs['Alpha'],water.inputs[3])
 grass=tex(N,L,'Grass004','Color',coord,2.5,False);bw=N.new('ShaderNodeRGBToBW');L.new(grass.outputs['Color'],bw.inputs[0])
 detail=math('MULTIPLY',bw.outputs[0],2.6) # grass scan luminance normalised to ~1: modulation, not tint
 det=N.new('ShaderNodeMix');det.data_type='RGBA';det.blend_type='MULTIPLY';L.new(math('SUBTRACT',1,water.outputs[0]),det.inputs['Factor']);L.new(col.outputs[2],det.inputs[6])
 dv=N.new('ShaderNodeCombineXYZ');[L.new(detail,dv.inputs[k]) for k in range(3)];L.new(dv.outputs[0],det.inputs[7])
 L.new(det.outputs[2],bsdf.inputs['Base Color'])
 r=N.new('ShaderNodeMix');L.new(water.outputs[0],r.inputs['Factor']);r.inputs[2].default_value=.95;r.inputs[3].default_value=.12;L.new(r.outputs[0],bsdf.inputs['Roughness'])
 bsdf.inputs['Specular IOR Level'].default_value=.15
 return bsdf
def plain(mat,color,rough,metal=0.):
 mat.use_nodes=True;bsdf=mat.node_tree.nodes.get('Principled BSDF');bsdf.inputs['Base Color'].default_value=(*color,1);bsdf.inputs['Roughness'].default_value=rough;bsdf.inputs['Metallic'].default_value=metal
for obj in list(scene.objects):
 if obj.type!='MESH':continue
 tag=obj.name.split('.')[0];mat=obj.data.materials[0] if obj.data.materials else bpy.data.materials.new(tag)
 if not obj.data.materials:obj.data.materials.append(mat)
 if tag=='concrete':pbr(mat,'Concrete034',3)
 elif tag=='refractory':pbr(mat,'Concrete034',3,tint=(.35,.33,.3))
 elif tag=='asphalt':pbr(mat,'Asphalt031',4)
 elif tag=='painted-steel':pbr(mat,'PaintedMetal006',2,tint=(1.1,1.12,1.1),mix_asset='Rust009',mix_scale=.08,mix_amount=.1,desaturate=True)
 elif tag=='bare-steel':pbr(mat,'Metal029',1.5,metal=1.)
 elif tag=='terrain':t=satellite_terrain(mat)
 elif tag=='white-paint':plain(mat,(.78,.78,.74),.32)
 elif tag=='rubber':plain(mat,(.02,.02,.02),.9)
 elif tag=='grating':plain(mat,(.25,.26,.27),.6,.8)
 elif tag=='cladding':plain(mat,(.6,.6,.57),.45,.2)
 for poly in obj.data.polygons:poly.use_smooth=False

# Horizon ground beyond the exported 18 km terrain.
bpy.ops.mesh.primitive_plane_add(size=160000,location=(0,0,-6));far=bpy.context.object;far.data.materials.append(bpy.data.materials['terrain'] if 'terrain' in bpy.data.materials else bpy.data.materials.new('far'))

# ---------- vegetation: grass blades + palmetto-like fan shrubs, instanced (cheap in Cycles) ----------
def blade_mesh(name,blades,height,width,spread):
 me=bpy.data.meshes.new(name);bm=bmesh.new();rng=random.Random(7)
 for i in range(blades):
  a=rng.random()*6.283;lean=spread*(.4+rng.random()*.6);h=height*(.6+rng.random()*.6);w=width*(.7+rng.random()*.6)
  d=Vector((math.cos(a),math.sin(a),0));side=Vector((-d.y,d.x,0))
  base=d*rng.random()*spread*.15;tip=base+d*lean+Vector((0,0,h));mid=base+d*lean*.35+Vector((0,0,h*.55))
  vs=[bm.verts.new(base-side*w),bm.verts.new(base+side*w),bm.verts.new(mid+side*w*.8),bm.verts.new(mid-side*w*.8),bm.verts.new(tip)]
  bm.faces.new(vs[:4]);bm.faces.new([vs[3],vs[2],vs[4]])
 bm.to_mesh(me);bm.free();return me
leaf=bpy.data.materials.new('leaf');leaf.use_nodes=True;lb=leaf.node_tree.nodes['Principled BSDF']
lb.inputs['Roughness'].default_value=.85;lb.inputs['Specular IOR Level'].default_value=.25;lb.inputs['Transmission Weight'].default_value=.0
lb.inputs['Subsurface Weight'].default_value=.15
info=leaf.node_tree.nodes.new('ShaderNodeObjectInfo');var=leaf.node_tree.nodes.new('ShaderNodeValToRGB')
var.color_ramp.elements[0].color=(.035,.06,.018,1);var.color_ramp.elements[1].color=(.12,.12,.045,1)
leaf.node_tree.links.new(info.outputs['Random'],var.inputs['Fac']);leaf.node_tree.links.new(var.outputs['Color'],lb.inputs['Base Color'])
shrub=bpy.data.objects.new('shrub-src',blade_mesh('shrub',90,1.1,.09,1.4));shrub.data.materials.append(leaf)
# Grass blades take the satellite albedo under them (instance attribute 'sat_color', stored by the scatter),
# with slight per-blade variation, so plate grass shares the live satellite ground's palette.
grass_mat=bpy.data.materials.new('grass');grass_mat.use_nodes=True;gb=grass_mat.node_tree.nodes['Principled BSDF']
gb.inputs['Roughness'].default_value=.85;gb.inputs['Specular IOR Level'].default_value=.25;gb.inputs['Subsurface Weight'].default_value=.12
gattr=grass_mat.node_tree.nodes.new('ShaderNodeAttribute');gattr.attribute_type='INSTANCER';gattr.attribute_name='sat_color'
ginfo=grass_mat.node_tree.nodes.new('ShaderNodeObjectInfo');gvar=grass_mat.node_tree.nodes.new('ShaderNodeMapRange');gvar.inputs['To Min'].default_value=1.9;gvar.inputs['To Max'].default_value=2.9  # x~2.4: the satellite albedo already includes canopy self-shadowing, which the 3D carpet adds again
grass_mat.node_tree.links.new(ginfo.outputs['Random'],gvar.inputs['Value'])
gmul=grass_mat.node_tree.nodes.new('ShaderNodeMix');gmul.data_type='RGBA';gmul.blend_type='MULTIPLY';gmul.inputs['Factor'].default_value=1
# Sample the satellite tile at each blade instance's own location (Object Info, per instance in Cycles).
gt=grass_mat.node_tree;gsep=gt.nodes.new('ShaderNodeSeparateXYZ');gt.links.new(ginfo.outputs['Location'],gsep.inputs[0])
gu=gt.nodes.new('ShaderNodeMath');gu.operation='MULTIPLY_ADD';gu.inputs[1].default_value=1/10240;gu.inputs[2].default_value=.5;gt.links.new(gsep.outputs['X'],gu.inputs[0])
gw=gt.nodes.new('ShaderNodeMath');gw.operation='MULTIPLY_ADD';gw.inputs[1].default_value=1/10240;gw.inputs[2].default_value=.5;gt.links.new(gsep.outputs['Y'],gw.inputs[0])
guv=gt.nodes.new('ShaderNodeCombineXYZ');gt.links.new(gu.outputs[0],guv.inputs[0]);gt.links.new(gw.outputs[0],guv.inputs[1])
gimgs=gt.nodes.new('ShaderNodeTexImage');gimgs.image=bpy.data.images.load(os.path.join(SAT,'near.webp'),check_existing=True);gimgs.extension='EXTEND';gt.links.new(guv.outputs[0],gimgs.inputs[0])
gt.links.new(gimgs.outputs['Color'],gmul.inputs[6]);gv=grass_mat.node_tree.nodes.new('ShaderNodeCombineXYZ')
for k in range(3):grass_mat.node_tree.links.new(gvar.outputs[0],gv.inputs[k])
grass_mat.node_tree.links.new(gv.outputs[0],gmul.inputs[7]);grass_mat.node_tree.links.new(gmul.outputs[2],gb.inputs['Base Color'])
grass=bpy.data.objects.new('grass-src',blade_mesh('grass',14,.45,.012,.25));grass.data.materials.append(grass_mat)
coll=bpy.data.collections.new('veg-src');scene.collection.children.link(coll);coll.objects.link(shrub);coll.objects.link(grass);coll.hide_render=False
for o in (shrub,grass):o.hide_render=True;o.location=(0,0,-1000)
# Shrubs: the live scene's foliage cards (dist/foliage-cards.js), as the same 3D palmettos the card atlas
# was rendered from: same variant seed, position, rotation, size and tint. A card instance is a
# CARD_FRAME-wide frame of `scale` metres whose base sits CARD_GROUND_V up the card.
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from foliage import palmetto,variant_seed,leaf_material,CARD_FRAME
CARD_GROUND_V=.18;palm_mat=leaf_material();palms={}
for k,inst in enumerate(json.load(open(os.path.join(WORLD,'instances.json')))):
 m=inst['matrix'];x,y,z=m[12],m[13],m[14];sx=math.hypot(m[0],m[1],m[2]);sy=math.hypot(m[4],m[5],m[6])
 if sx<1e-6:continue  # removed by the live scene's water mask (lagoons, ocean)
 if 'variant' in inst:
  v=int(inst['variant'])
  if v not in palms:palms[v]=palmetto(variant_seed(v));palms[v].materials.append(palm_mat)
  o=bpy.data.objects.new(f'palm{k}',palms[v]);o.location=b(x,y+sy*CARD_GROUND_V,z)
  o.scale=(sx/CARD_FRAME,sx/CARD_FRAME,sy/CARD_FRAME);o.rotation_euler[2]=-math.atan2(m[2],m[0]);o.color=(*inst['color'],1)
 else:
  o=bpy.data.objects.new(f'shrub{k}',shrub.data);o.location=b(x,y,z);o.scale=(sx*.8,sx*.8,sy*1.3);o.rotation_euler[2]=random.random()*6.28
 scene.collection.objects.link(o)
# Grass carpet near the camera via geometry-nodes point scatter on a patch of terrain.
cam_vals=[float(v) for v in opt['camera'].split(',')]
# Grass carpet near the camera: geometry-nodes scatter on the terrain itself (kept), within a radius.
terrain=next(o for o in scene.objects if o.name.startswith('terrain'))
gn=terrain.modifiers.new('scatter','NODES');ng=bpy.data.node_groups.new('scatter','GeometryNodeTree');gn.node_group=ng
ng.interface.new_socket('Geometry',in_out='INPUT',socket_type='NodeSocketGeometry');ng.interface.new_socket('Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
N=ng.nodes;L=ng.links;gi=N.new('NodeGroupInput');go=N.new('NodeGroupOutput')
pos=N.new('GeometryNodeInputPosition');gc=[float(v) for v in opt['grassCenter'].split(',')] if 'grassCenter' in opt else [cam_vals[0],cam_vals[2]]
dist_cam=N.new('ShaderNodeVectorMath');dist_cam.operation='DISTANCE';dist_cam.inputs[1].default_value=b(gc[0],0,gc[1])
dist_cam.inputs[1].default_value[2]=0;flat=N.new('ShaderNodeVectorMath');flat.operation='MULTIPLY';flat.inputs[1].default_value=(1,1,0)
lt=N.new('FunctionNodeCompare');lt.data_type='FLOAT';lt.operation='LESS_THAN';lt.inputs['B'].default_value=float(opt.get('grassRadius','260'))
L.new(pos.outputs[0],flat.inputs[0]);L.new(flat.outputs[0],dist_cam.inputs[0]);L.new(dist_cam.outputs['Value'],lt.inputs['A'])
dist=N.new('GeometryNodeDistributePointsOnFaces');dist.inputs['Density'].default_value=float(opt.get('grass','0'))  # off by default: plates show the satellite ground + palmettos like the live view (backlit 3D grass read near-black)
# Grass only where the satellite tile shows vegetation: not water, not bright hardstand, gravel or roads.
sat_img=bpy.data.images.load(os.path.join(SAT,'near.webp'),check_existing=True)
sp=N.new('ShaderNodeSeparateXYZ');L.new(pos.outputs[0],sp.inputs[0])
uu=N.new('ShaderNodeMath');uu.operation='MULTIPLY_ADD';uu.inputs[1].default_value=1/10240;uu.inputs[2].default_value=.5;L.new(sp.outputs['X'],uu.inputs[0])
vv=N.new('ShaderNodeMath');vv.operation='MULTIPLY_ADD';vv.inputs[1].default_value=1/10240;vv.inputs[2].default_value=.5;L.new(sp.outputs['Y'],vv.inputs[0])
suv=N.new('ShaderNodeCombineXYZ');L.new(uu.outputs[0],suv.inputs[0]);L.new(vv.outputs[0],suv.inputs[1])
gimg=N.new('GeometryNodeImageTexture');gimg.inputs['Image'].default_value=sat_img;gimg.extension='EXTEND';L.new(suv.outputs[0],gimg.inputs['Vector'])
lum=N.new('FunctionNodeSeparateColor');L.new(gimg.outputs['Color'],lum.inputs[0])  # green channel: dark in vegetation, bright in hardstand
veg=N.new('FunctionNodeCompare');veg.data_type='FLOAT';veg.operation='LESS_THAN';veg.inputs['B'].default_value=.2;L.new(lum.outputs['Green'],veg.inputs['A'])
dry=N.new('FunctionNodeCompare');dry.data_type='FLOAT';dry.operation='LESS_THAN';dry.inputs['B'].default_value=.5;L.new(gimg.outputs['Alpha'],dry.inputs['A'])
both=N.new('FunctionNodeBooleanMath');both.operation='AND';L.new(veg.outputs[0],both.inputs[0]);L.new(dry.outputs[0],both.inputs[1])
sel=N.new('FunctionNodeBooleanMath');sel.operation='AND';L.new(lt.outputs['Result'],sel.inputs[0]);L.new(both.outputs[0],sel.inputs[1])
L.new(sel.outputs[0],dist.inputs['Selection'])
inst=N.new('GeometryNodeInstanceOnPoints');oi=N.new('GeometryNodeObjectInfo');oi.inputs['Object'].default_value=grass
rot=N.new('FunctionNodeRandomValue');rot.data_type='FLOAT_VECTOR';rot.inputs['Max'].default_value=(0,0,6.28)
scl=N.new('FunctionNodeRandomValue');scl.inputs['Min'].default_value=.6;scl.inputs['Max'].default_value=1.6
join=N.new('GeometryNodeJoinGeometry')
L.new(gi.outputs[0],dist.inputs['Mesh']);store=N.new('GeometryNodeStoreNamedAttribute');store.data_type='FLOAT_COLOR';store.domain='POINT';store.inputs['Name'].default_value='sat_color'
L.new(dist.outputs['Points'],store.inputs['Geometry']);L.new(store.outputs['Geometry'],inst.inputs['Points']);L.new(oi.outputs['Geometry'],inst.inputs['Instance'])
L.new(gimg.outputs['Color'],store.inputs['Value'])  # satellite albedo under each grass point -> 'sat_color'
L.new(rot.outputs['Value'],inst.inputs['Rotation']);L.new(scl.outputs[1],inst.inputs['Scale'])
L.new(gi.outputs[0],join.inputs[0]);L.new(inst.outputs[0],join.inputs[0]);L.new(join.outputs[0],go.inputs[0])
terrain.data.materials.append(leaf)

# ---------- light: physical sky + sun matched to the preset ----------
d=Vector(sundir).normalized();bd=b(*d)
world=bpy.data.worlds.new('sky');scene.world=world;world.use_nodes=True;wn=world.node_tree.nodes;bg=wn['Background']
sky=wn.new('ShaderNodeTexSky');sky.sky_type='NISHITA';sky.sun_disc=False
sky.sun_elevation=math.asin(max(.01,d.y));sky.sun_rotation=math.atan2(bd.x,bd.y)*-1+math.pi/2  # sky only; the sun lamp carries direct light
sky.air_density=1.;sky.dust_density=.5+cover
world.node_tree.links.new(sky.outputs[0],bg.inputs[0]);bg.inputs[1].default_value=SKY_STRENGTH
sun=bpy.data.objects.new('sun',bpy.data.lights.new('sun','SUN'));scene.collection.objects.link(sun)
sun.data.energy=BAKE_SUN*LIVE_SUN;sun.data.color=srgb(suncol);sun.data.angle=math.radians(.53)
sun.rotation_euler=(-bd).to_track_quat('-Z','Y').to_euler()

# ---------- camera ----------
# preview: a perspective frame matching the runtime shot (vertical FOV like Three.js), for review.
# plate:   an equirectangular patch around a fixed shot position, for runtime compositing. Verified
#          against scene ray casts: longitude runs left->right over [lonMin,lonMax], latitude
#          bottom->top over [latMin,latMax], about the camera's horizontal forward with world up; the
#          depth pass is radial distance along the ray.
W,H=[int(v) for v in opt['res'].split('x')]
cx,cy,cz,lx,ly,lz,fov=cam_vals
mode=opt.get('mode','preview')
cam=bpy.data.objects.new('cam',bpy.data.cameras.new('cam'));scene.collection.objects.link(cam);scene.camera=cam
cam.location=b(cx,cy,cz);cam.data.clip_start=.5;cam.data.clip_end=200000
r=scene.render;r.engine='CYCLES';r.resolution_percentage=100
if mode=='plate':
 lon=[float(v) for v in opt.get('lon','-30,30').split(',')];lat=[float(v) for v in opt.get('lat','-25,22').split(',')];ppd=float(opt.get('ppd','30'))
 fwd=Vector((lx-cx,0,lz-cz)).normalized()  # runtime horizontal forward
 cam.rotation_euler=b(fwd.x,0,fwd.z).to_track_quat('-Z','Y').to_euler()  # local Y = world up: no roll
 c=cam.data;c.type='PANO';c.panorama_type='EQUIRECTANGULAR'
 c.longitude_min,c.longitude_max=[math.radians(v) for v in lon];c.latitude_min,c.latitude_max=[math.radians(v) for v in lat]
 W,H=int(round((lon[1]-lon[0])*ppd)),int(round((lat[1]-lat[0])*ppd));r.film_transparent=True
else:
 cam.rotation_euler=(b(lx,ly,lz)-cam.location).to_track_quat('-Z','Y').to_euler()
 cam.data.sensor_fit='VERTICAL';cam.data.angle_y=math.radians(fov)
r.resolution_x=W;r.resolution_y=H
scene.cycles.samples=int(opt['samples']);scene.cycles.use_denoising=True;scene.cycles.device='CPU'
# --device auto|cpu: use an NVIDIA GPU (OptiX, then CUDA) when one is present, e.g. a GPU Actions runner.
if opt.get('device','auto')=='auto':
 prefs=bpy.context.preferences.addons['cycles'].preferences
 for kind in ('OPTIX','CUDA','HIP','ONEAPI'):
  try:
   prefs.compute_device_type=kind;prefs.get_devices();gpus=[d for d in prefs.devices if d.type==kind]
   if gpus:
    for d in prefs.devices:d.use=d.type==kind
    scene.cycles.device='GPU';print('Cycles device',kind,[d.name for d in gpus]);break
  except Exception:pass
print('Cycles render device',scene.cycles.device)
scene.view_settings.view_transform='AgX';scene.view_settings.exposure=float(opt.get('exposure','-1'));scene.view_settings.look='AgX - Medium High Contrast'
vl=scene.view_layers[0];vl.use_pass_z=True;vl.use_pass_normal=True;vl.use_pass_diffuse_color=True
if mode=='preview':
 r.image_settings.file_format='PNG';r.image_settings.color_depth='8';r.filepath=os.path.join(OUT,'plate.png');bpy.ops.render.render(write_still=True);print('BAKED',OUT);raise SystemExit
# Plate: write every pass as float EXR through the compositor, then encode compact runtime files.
scene.use_nodes=True;nt=scene.node_tree;rl=nt.nodes['Render Layers'];raw=os.path.join(OUT,'raw');os.makedirs(raw,exist_ok=True)
for pas in ['Image','Depth','Normal','DiffCol']:
 fo=nt.nodes.new('CompositorNodeOutputFile');fo.base_path=raw;fo.format.file_format='OPEN_EXR';fo.format.color_depth='32';fo.file_slots[0].path=pas+'_';nt.links.new(rl.outputs[pas],fo.inputs[0])
bpy.ops.render.render()
import glob,numpy as np
def load(pas):
 img=bpy.data.images.load(sorted(glob.glob(os.path.join(raw,pas+'_*.exr')))[-1]);a=np.array(img.pixels[:],dtype=np.float32).reshape(H,W,-1);return a  # row 0 = bottom
beauty,depth,normal,albedo=load('Image'),load('Depth')[:,:,0],load('Normal'),load('DiffCol')
alpha=beauty[:,:,3];ground=alpha>.5
# Guard the projection the runtime relies on: ray-cast sample pixels with the documented mapping and
# compare with the depth pass (radial distance). Fails the bake on any convention drift.
dg=bpy.context.evaluated_depsgraph_get();F=b(fwd.x,0,fwd.z).normalized();U=Vector((0,0,1));R=F.cross(U).normalized();errors=[]
for k in range(40):
 i,j=random.randrange(W),random.randrange(H);lo=math.radians(lon[0]+(i+.5)/W*(lon[1]-lon[0]));la=math.radians(lat[0]+(j+.5)/H*(lat[1]-lat[0]))
 d_=(R*math.sin(lo)*math.cos(la)+U*math.sin(la)+F*math.cos(lo)*math.cos(la)).normalized();hit,loc,*_=scene.ray_cast(dg,cam.location,d_)
 if hit and depth[j,i]<1e5 and (loc-cam.location).length>2:errors.append(abs((loc-cam.location).length-depth[j,i])/depth[j,i])
errors.sort()
if not errors or errors[len(errors)//2]>.01:raise SystemExit('plate projection check failed: '+str(errors[:5]))
print('projection check: median relative depth error',errors[len(errors)//2],'of',len(errors))
lum=beauty[:,:,:3]@np.array([.2126,.7152,.0722],np.float32)
scale=float(.95/max(1e-4,np.percentile(lum[ground],99.8)))  # stored = linear radiance * scale
def save(name,rgba,lossless=False,colorspace='Non-Color'):
 img=bpy.data.images.new(name,W,H,alpha=True,float_buffer=False);img.colorspace_settings.name='Linear Rec.709' if colorspace=='sRGB' else 'Non-Color'
 img.pixels.foreach_set(np.ascontiguousarray(rgba,dtype=np.float32).ravel());img.filepath_raw=os.path.join(OUT,name)
 img.file_format='PNG' if lossless else 'WEBP';scene.render.image_settings.quality=92
 if colorspace=='sRGB':
  # Encode linear -> sRGB transfer explicitly (no view transform) so the runtime decodes plain sRGB.
  c=np.clip(rgba[:,:,:3],0,1);rgba=np.dstack([np.where(c<=.0031308,c*12.92,1.055*np.power(c,1/2.4)-.055),rgba[:,:,3]]);img.colorspace_settings.name='Non-Color';img.pixels.foreach_set(np.ascontiguousarray(rgba,dtype=np.float32).ravel())
 img.save(quality=90) if not lossless else img.save()
NEAR,FAR=.5,200000.
d=np.clip(np.where(ground,depth,FAR),NEAR,FAR);q=np.round(np.log2(d/NEAR)/np.log2(FAR/NEAR)*65535).astype(np.uint32)
save('depth.png',np.dstack([(q>>8)/255.,(q&255)/255.,np.zeros_like(d),ground.astype(np.float32)]),lossless=True)
save('beauty.webp',np.dstack([beauty[:,:,:3]*scale,alpha]),colorspace='sRGB')
save('albedo.webp',np.dstack([np.clip(albedo[:,:,:3],0,1)**(1/2.2),alpha]))
# World normals (Blender z-up) -> runtime y-up, packed 0..1.
n=normal[:,:,:3];nr=np.dstack([n[:,:,0],n[:,:,2],-n[:,:,1]]);save('normal.webp',np.dstack([nr*.5+.5,alpha]))  # lossy is fine for relighting
json.dump({'origin':[cx,cy,cz],'forward':[fwd.x,fwd.z],'lon':lon,'lat':lat,'size':[W,H],'near':NEAR,'far':FAR,'scale':scale,'preset':int(opt['preset']),
 'files':{'beauty':'beauty.webp','depth':'depth.png','albedo':'albedo.webp','normal':'normal.webp'},'rows':'image top = latitude max (GPU uv v=0 at latitude min)'},open(os.path.join(OUT,'plate.json'),'w'),indent=1)
print('BAKED',OUT,W,H,'scale',scale)
