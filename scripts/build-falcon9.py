"""Author the cinematic Falcon 9 representation. Run with Blender 4.3.2 --background --python.
Public dimensions constrain silhouette; small fittings are illustrative, not CAD.
Blender Z-up -> runtime Y-up. Stage 1 origin stays at its physical separation plane.
"""
import bpy, math, json, struct, gzip
from pathlib import Path
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[1]; OUT=ROOT/'dist/assets/falcon9';OUT.mkdir(parents=True,exist_ok=True)
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
MATS=[]
for name,col,metal,rough in [('paint',(.88,.88,.86,1),.04,.52),('carbon',(.025,.03,.035,1),.15,.58),('titanium',(.23,.25,.27,1),.85,.4),('nozzle',(.16,.12,.09,1),.8,.4),('interior',(.075,.085,.09,1),.65,.62),('insulation',(.62,.47,.2,1),.6,.52)]:
 m=bpy.data.materials.new(name);m.diffuse_color=col;m.use_nodes=True;bs=m.node_tree.nodes.get('Principled BSDF');bs.inputs['Base Color'].default_value=col;bs.inputs['Metallic'].default_value=metal;bs.inputs['Roughness'].default_value=rough;MATS.append(m)
objects=[];stage=0;lod=0
N=72
def finish(o,name,mat):
 o.name=f's{stage}_lod{lod}_{name}';o.data.materials.clear();o.data.materials.append(MATS[mat]);o['stage']=stage;o['lod']=lod;o['material']=mat;objects.append(o);return o
# Surface of revolution with explicit smooth normals and continuous cylindrical UVs.
def lathe(name,profile,mat=0,cx=0,cy=0,segments=None):
 n=segments or N;verts=[];uv=[]
 for r,z in profile:
  for i in range(n+1):
   a=i/n*math.tau;verts.append((cx+r*math.cos(a),cy+r*math.sin(a),z));uv.append((i/n,(z+(45.5 if stage else 0))/70))
 faces=[]
 for j in range(len(profile)-1):
  for i in range(n):
   a=j*(n+1)+i;faces.append((a,a+1,a+n+2,a+n+1))
 mesh=bpy.data.meshes.new(name);mesh.from_pydata(verts,[],faces);mesh.update();o=bpy.data.objects.new(name,mesh);bpy.context.collection.objects.link(o);layer=mesh.uv_layers.new();
 for poly in mesh.polygons:
  poly.use_smooth=True
  for li in poly.loop_indices:layer.data[li].uv=uv[mesh.loops[li].vertex_index]
 return finish(o,name,mat)
def box(name,loc,scale,mat=2,angle=0):
 bpy.ops.mesh.primitive_cube_add(size=1,location=loc);o=bpy.context.object;o.dimensions=scale;o.rotation_euler.z=angle;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True);return finish(o,name,mat)
def rod(name,a,b,r=.045,mat=2):
 direction=Vector(b)-Vector(a);bpy.ops.mesh.primitive_cylinder_add(vertices=8 if lod else 12,radius=r,depth=direction.length,location=(Vector(a)+Vector(b))/2);o=bpy.context.object;o.rotation_euler=direction.to_track_quat('Z','Y').to_euler();return finish(o,name,mat)
def ring(name,r,z,thick=.03,mat=2,cx=0,cy=0):
 return lathe(name,[(r-thick,z-thick),(r+thick,z-thick),(r+thick,z+thick),(r-thick,z+thick),(r-thick,z-thick)],mat,cx,cy)
def bell(name,cx,cy,z,r,length):
 # Exit lip, inner bell and a return surface give a real visible nozzle cavity.
 profile=[(r,z),(r*.88,z+length*.22),(r*.67,z+length*.52),(r*.39,z+length*.83),(r*.25,z+length),(r*.21,z+length),(r*.35,z+length*.83),(r*.63,z+length*.52),(r*.84,z+length*.22),(r-.025,z),(r,z)]
 lathe(name,profile,3,cx,cy,48 if lod==0 else 24 if lod==1 else 12)
 if lod==0:
  for j in range(7):
   t=j/7;radius=r*(1-.68*t);ring('cooling_band',radius,z+length*t,.012,2,cx,cy)
  lathe('chamber',[(r*.23,z+length),(r*.24,z+length+.55),(r*.16,z+length+.68)],2,cx,cy,16)
  rod('feed', (cx+r*.3,cy,z+length*.5),(cx+r*.3,cy,z+length+.8),.055)
def shell(name,r,a,b,mat=0):return lathe(name,[(r,a),(r,b)],mat)
# Three independently authored complexity levels, exported by material batch.
for lod in range(3):
 N=[72,40,20][lod];stage=0
 shell('tank_barrel',1.85,5.5,41.5)
 lathe('engine_skirt',[(1.70,3.65),(1.85,4.15),(1.85,5.5)],1)
 # Open composite interstage, inner wall and metallic separation lip.
 lathe('hollow_interstage',[(1.85,41.5),(1.85,45.5),(1.79,45.5),(1.79,41.7)],1)
 ring('separation_lip',1.82,45.48,.045)
 lathe('lox_dome',[(0,42.2),(.6,42.13),(1.2,41.95),(1.75,41.55)],4)
 lathe('octaweb',[(1.72,3.5),(1.72,3.7),(.01,3.7),(.01,3.5),(1.72,3.5)],4)
 centers=[(1.18*math.cos(i/8*math.tau),1.18*math.sin(i/8*math.tau)) for i in range(8)]+[(0,0)]
 for i,(x,y) in enumerate(centers):
  bell('merlin_'+str(i),x,y,2,.43,1.35)
  if lod<2:rod('engine_mount',(x,y,3.35),(x*.8,y*.8,4.6),.1,4)
 for i in range(4):
  a=i*math.pi/2+math.pi/4;ux,uy=math.cos(a),math.sin(a)
  # Tapered carbon-fiber landing leg, stowed tight along the barrel.
  tang=Vector((-uy,ux,0));rad=Vector((ux,uy,0));verts=[]
  for z,r,w in [(4.1,2.0,.6),(5.2,2.12,.66),(12.5,1.92,.24),(14.1,1.88,.08)]:
   for side in [-1,1]:verts.append(tuple(rad*r+tang*w*side+Vector((0,0,z))))
  faces=[(j*2,j*2+1,j*2+3,j*2+2) for j in range(3)];me=bpy.data.meshes.new('leg');me.from_pydata(verts,[],faces);ob=bpy.data.objects.new('leg',me);bpy.context.collection.objects.link(ob);finish(ob,'stowed_leg',1)
  if lod<2:
   rod('leg_actuator',(ux*2.04,uy*2.04,5.3),(ux*1.94,uy*1.94,12.3),.07,2)
   box('leg_hinge',(ux*1.91,uy*1.91,5.2),(.4,.4,.55),2,a)
  # Fin folded vertically against the interstage. Real holes remain at near/mid LOD.
  r=1.95;z=43.6
  if lod<2:
   for t in [-.55,.55]:
    start=rad*r+tang*t+Vector((0,0,z-.85));end=rad*r+tang*t+Vector((0,0,z+.85));rod('fin_frame',start,end,.055,2)
   for j in range(7):
    zz=z-.85+j*1.7/6;rod('fin_cross',rad*r-tang*.55+Vector((0,0,zz)),rad*r+tang*.55+Vector((0,0,zz)),.025,2)
   for j in range(1,6):
    tt=-.55+j*1.1/6;rod('fin_grid',rad*r+tang*tt+Vector((0,0,z-.85)),rad*r+tang*tt+Vector((0,0,z+.85)),.025,2)
  else:box('fin_far',(ux*r,uy*r,z),(.13,1.1,1.7),2,a)
  # Raceways and access fittings provide an asymmetric recognizable silhouette.
  if lod<2:box('raceway',(ux*1.86,uy*1.86,23.8),(.08,.18,35.0),0,a)
 if lod==0:
  for z in [5.5,7,15,22.6,30.5,41.4]:ring('tank_join',1.853,z,.012,0)
  for i in range(24):
   a=i/24*math.tau;rod('separation_pin',(1.8*math.cos(a),1.8*math.sin(a),45.15),(1.8*math.cos(a),1.8*math.sin(a),45.52),.035,2)
  for y in [8,18,34]:box('service_hatch',(0,-1.86,y),(.4,.035,.6),2)
 stage=1
 bell('merlin_vacuum',0,0,-2.8,1.45,2.7)
 lathe('vacuum_support',[(.7,-.1),(1.65,.35),(1.85,.8)],4)
 shell('second_stage',1.85,.8,11.4)
 ring('upper_attachment',1.85,.8,.045)
 if lod<2:
  for a in range(4):
   theta=a*math.pi/2;rod('vac_feed',(math.cos(theta)*.7,math.sin(theta)*.7,-.15),(math.cos(theta)*1.5,math.sin(theta)*1.5,1.8),.065,5)
  for z in [2.5,7.8,10.9]:ring('upper_tank_join',1.85,z,.012,0)
 # Tangent-ogive fairing profile instead of a cone. 5.2m diameter / 13.1m height.
 profile=[(1.85,11.4),(2.35,12.1),(2.6,12.8),(2.6,18.8),(2.56,19.6),(2.40,20.5),(2.12,21.5),(1.70,22.5),(1.12,23.5),(.55,24.2),(.12,24.47),(0,24.5)]
 lathe('ogive_fairing',profile,0)
 if lod<2:
  ring('fairing_base',2.58,12.8,.018,0)
  for i in range(2):
   a=i*math.pi;rod('fairing_seam',(2.605*math.cos(a),2.605*math.sin(a),12.8),(2.605*math.cos(a),2.605*math.sin(a),18.7),.012,2)
# Save an editable master before batching, plus a conventional review GLB.

# Export compact shared geometry buffers for the pinned browser runtime.
chunks=[];offset=0;manifest={'version':1,'height':70,'diameter':3.7,'stageOffset':45.5,'nozzleY':[2,-2.8],'lods':[],'materials':[m.name for m in MATS]}
deps=bpy.context.evaluated_depsgraph_get()
for lod in range(3):
 batches=[]
 for st in range(2):
  for mat in range(len(MATS)):
   pos=[];normal=[];uv=[];idx=[]
   for o in objects:
    if o['lod']!=lod or o['stage']!=st or o['material']!=mat:continue
    mesh=o.to_mesh();mesh.calc_loop_triangles();mapping={};matrix=o.matrix_world;nm=matrix.to_3x3().inverted().transposed();layer=mesh.uv_layers.active
    for tri in mesh.loop_triangles:
     for li in tri.loops:
      loop=mesh.loops[li];v=mesh.vertices[loop.vertex_index];n=nm@(v.normal if mesh.polygons[tri.polygon_index].use_smooth else mesh.polygons[tri.polygon_index].normal);n.normalize();pt=matrix@v.co;tex=layer.data[li].uv if layer else (0,0);key=tuple(round(float(t),6) for t in (*pt,*n,*tex))
      if key not in mapping:
       mapping[key]=len(pos)//3;pos.extend((pt.x,pt.z,-pt.y));normal.extend((n.x,n.z,-n.y));uv.extend(tex)
      idx.append(mapping[key])
    o.to_mesh_clear()
   if not idx:continue
   views={}
   for key,values,code in [('position',pos,'f'),('normal',normal,'f'),('uv',uv,'f'),('index',idx,'I')]:
    b=struct.pack('<'+str(len(values))+code,*values);views[key]={'offset':offset,'count':len(values)};chunks.append(b);offset+=len(b)
   batches.append({'stage':st,'material':mat,**views})
 manifest['lods'].append({'triangles':sum(b['index']['count']//3 for b in batches),'batches':batches})
blob=b''.join(chunks);(OUT/'model.bin.gz').write_bytes(gzip.compress(blob,compresslevel=9,mtime=0));(OUT/'model.json').write_text(json.dumps(manifest,separators=(',',':')))
# Attach baked source materials and place both stages in their assembled poses.
paint=MATS[0];nodes=paint.node_tree.nodes;links=paint.node_tree.links;bs=nodes.get('Principled BSDF')
for name in ['albedo','normal','orm']:
 path=OUT/(name+'.png')
 if not path.exists():continue
 tex=nodes.new('ShaderNodeTexImage');tex.image=bpy.data.images.load(str(path));tex.image.pack();tex.image.colorspace_settings.name='sRGB' if name=='albedo' else 'Non-Color'
 if name=='albedo':links.new(tex.outputs['Color'],bs.inputs['Base Color'])
 elif name=='normal':
  normal=nodes.new('ShaderNodeNormalMap');normal.inputs['Strength'].default_value=.65;links.new(tex.outputs['Color'],normal.inputs['Color']);links.new(normal.outputs['Normal'],bs.inputs['Normal'])
 else:
  separate=nodes.new('ShaderNodeSeparateColor');links.new(tex.outputs['Color'],separate.inputs['Color']);links.new(separate.outputs['Green'],bs.inputs['Roughness']);links.new(separate.outputs['Blue'],bs.inputs['Metallic'])
for o in objects:
 if o['stage']==1:o.location.z+=45.5
 o.hide_render=o['lod']!=0
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT/'sources/falcon9-master.blend'))
# Review GLB is near LOD only; runtime uses the same batched geometry, not this loader.
bpy.ops.object.select_all(action='DESELECT')
for o in objects:
 if o['lod']==0:o.select_set(True)
bpy.ops.export_scene.gltf(filepath=str(ROOT/'sources/falcon9-review.glb'),use_selection=True,export_format='GLB',export_yup=True)
print('FALCON_ASSET',[(x['triangles'],len(x['batches'])) for x in manifest['lods']],len(blob))
