# Saw-palmetto shrub generator shared by the foliage card atlas (bake-foliage-cards.py) and the plate
# bake (bake-plates.py), so live cards and pre-rendered plates show the same plants. Seeds:
# variant v uses seed 11 + 7v. Model units: metres at card scale 2.2 (see CARD_FRAME).
import bpy,bmesh,math,random
from mathutils import Vector
CARD_FRAME=2.2   # model units spanned by one atlas cell (orthographic camera width)
def variant_seed(v):return 11+7*int(v)
def palmetto(seed):
 """Fan fronds: a petiole rising outward, then 18-26 leaflets spread over ~200 degrees, drooping at the tips."""
 rng=random.Random(seed);bm=bmesh.new();cols=[]
 fronds=rng.randint(9,14)
 for f in range(fronds):
  az=rng.random()*6.283;tilt=math.radians(rng.uniform(25,70));L=rng.uniform(.45,.9);dead=rng.random()<.18
  out=Vector((math.cos(az),math.sin(az),0));base=Vector((0,0,.05))
  tip=base+out*L*math.sin(tilt)+Vector((0,0,L*math.cos(tilt)))
  side=Vector((-out.y,out.x,0))
  # petiole as a thin ribbon
  w=.012;vs=[bm.verts.new(base-side*w),bm.verts.new(base+side*w),bm.verts.new(tip+side*w*.6),bm.verts.new(tip-side*w*.6)];bm.faces.new(vs);cols.append((dead,True))
  # fan plane: spanned by the petiole direction and the side vector, tilted
  fwd=(tip-base).normalized();up=fwd.cross(side).normalized()
  n=rng.randint(18,26);spread=math.radians(rng.uniform(170,220));leaf=rng.uniform(.45,.75)
  for k in range(n):
   a=-spread/2+spread*k/(n-1)+rng.uniform(-.03,.03);d=(fwd*math.cos(a)+side*math.sin(a)).normalized()
   ll=leaf*rng.uniform(.8,1.1)*(1-.25*abs(a)/(spread/2));lw=.018*rng.uniform(.8,1.2)
   droop=rng.uniform(.15,.45)
   p0=tip;p1=tip+d*ll*.5+up*ll*.04;p2=tip+d*ll*.95-up*ll*droop*.5+Vector((0,0,-ll*droop*.3))
   s=(d.cross(up)).normalized()
   q=[bm.verts.new(p0-s*lw*.3),bm.verts.new(p0+s*lw*.3),bm.verts.new(p1+s*lw),bm.verts.new(p1-s*lw)]
   bm.faces.new(q);cols.append((dead,False))
   q2=[q[3],q[2],bm.verts.new(p2+s*lw*.15),bm.verts.new(p2-s*lw*.15)];bm.faces.new(q2);cols.append((dead,False))
 me=bpy.data.meshes.new(f'palmetto{seed}');bm.to_mesh(me);bm.free()
 # Per-face colour: live leaflets vary green/olive, dead fronds straw brown, petioles darker.
 attr=me.color_attributes.new('Col','FLOAT_COLOR','CORNER')
 for poly,(dead,stem) in zip(me.polygons,cols):
  if dead:c=(rng.uniform(.25,.4),rng.uniform(.18,.27),rng.uniform(.07,.11))
  elif stem:c=(.06,.08,.035)
  else:t=rng.random();c=(.05+.07*t,.09+.06*t,.03+.015*t)
  for li in poly.loop_indices:attr.data[li].color=(*c,1)
 return me


def leaf_material(name='palmetto-leaf'):
 """Vertex colour from palmetto(), multiplied by the object's colour (per-instance tint)."""
 if name in bpy.data.materials:return bpy.data.materials[name]
 mat=bpy.data.materials.new(name);mat.use_nodes=True;nt=mat.node_tree;bsdf=nt.nodes['Principled BSDF']
 ca=nt.nodes.new('ShaderNodeVertexColor');ca.layer_name='Col';info=nt.nodes.new('ShaderNodeObjectInfo')
 mix=nt.nodes.new('ShaderNodeMix');mix.data_type='RGBA';mix.blend_type='MULTIPLY';mix.inputs['Factor'].default_value=1
 nt.links.new(ca.outputs['Color'],mix.inputs[6]);nt.links.new(info.outputs['Color'],mix.inputs[7]);nt.links.new(mix.outputs[2],bsdf.inputs['Base Color'])
 bsdf.inputs['Roughness'].default_value=.7;bsdf.inputs['Specular IOR Level'].default_value=.3;return mat
