"""Blender 4.3.2: offline Mantaflow combustion solve, then wavelet turbulence.
Run: OMP_NUM_THREADS=6 blender -b -t 6 --python scripts/bake-failure-fluid.py -- /absolute/cache
Export with: python scripts/bake-failure.py /absolute/cache
"""
import bpy, sys
from pathlib import Path
cache=Path(sys.argv[sys.argv.index('--')+1]).resolve();cache.mkdir(parents=True,exist_ok=True)
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
scene=bpy.context.scene;scene.frame_start=1;scene.frame_end=96;scene.render.fps=24
bpy.ops.mesh.primitive_cube_add(size=2,location=(0,0,5));domain=bpy.context.object;domain.name='Combustion domain';domain.scale=(8,8,8);bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
m=domain.modifiers.new('Mantaflow fire','FLUID');m.fluid_type='DOMAIN';bpy.context.view_layer.update();m.show_viewport=False;s=m.domain_settings;s.domain_type='GAS';s.resolution_max=80;s.cache_type='MODULAR';s.cache_resumable=True;s.cache_directory=str(cache);s.cache_frame_start=1;s.cache_frame_end=96;s.cache_data_format='UNI';s.cache_noise_format='UNI';s.use_noise=True;s.noise_scale=2;s.vorticity=.2;s.flame_vorticity=.6;s.alpha=.025;s.beta=.025;s.burning_rate=1.1;s.flame_smoke=.65;s.flame_ignition=1.0;s.flame_max_temp=3.;s.time_scale=1.;s.timesteps_max=6
# A short central release followed by three asymmetric fuel-fed lobes.
for i,(position,radius,velocity,stop) in enumerate([((0,0,5),1.65,(0,0,1.5),10),((-1.2,.3,4.2),.85,(-1,.4,.8),27),((.8,-.7,4.5),.9,(1,-.6,1),32),((.2,1.0,4.0),.8,(.4,1,.8),22)]):
 bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2,radius=radius,location=position);o=bpy.context.object;o.name='Fuel release '+str(i);m=o.modifiers.new('Fuel inflow','FLUID');m.fluid_type='FLOW';bpy.context.view_layer.update();f=m.flow_settings;f.flow_type='BOTH';f.flow_behavior='INFLOW';f.fuel_amount=1.8;f.density=.65;f.temperature=2.;f.use_initial_velocity=True;f.velocity_coord=velocity;f.surface_distance=1.5;f.use_inflow=True;f.keyframe_insert(data_path='use_inflow',frame=1);f.keyframe_insert(data_path='use_inflow',frame=stop);f.use_inflow=False;f.keyframe_insert(data_path='use_inflow',frame=stop+1)
bpy.ops.object.effector_add(type='TURBULENCE',location=(0,0,5));bpy.context.object.field.strength=.12;bpy.context.object.field.size=1.2;bpy.context.object.field.seed=702
domain.modifiers[0].show_viewport=True;bpy.context.view_layer.objects.active=domain;domain.select_set(True)
bpy.ops.wm.save_as_mainfile(filepath=str(cache/'failure-fluid.blend'))
print('BAKE DATA',flush=True);bpy.ops.fluid.bake_data();print('BAKE NOISE',flush=True);bpy.ops.fluid.bake_noise();bpy.ops.wm.save_as_mainfile(filepath=str(cache/'failure-fluid.blend'));print('FLUID COMPLETE',flush=True)
