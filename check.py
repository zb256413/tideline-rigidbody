"""Read-only disk check for TIDELINE. Run from Blender 4.5.18 with factory preferences.
The two optional variants reset the simulation in RAM only, then exit without saving.
"""
from pathlib import Path
import bpy,math,json,sys
from mathutils import Vector
root=Path(__file__).resolve().parent
src=root/'TIDELINE.blend'
assert src.is_file()
args=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
assert args in ([],['--replay'],['--gap'])
bpy.ops.wm.open_mainfile(filepath=str(src),load_ui=False,use_scripts=False)
s=bpy.context.scene;d=bpy.data;world=s.rigidbody_world;cache=world.point_cache
assert s.frame_start==1 and s.frame_end==300 and s.render.fps==30 and s.render.fps_base==1
assert cache.is_baked and cache.frame_start==1 and cache.frame_end==300 and not cache.use_disk_cache
assert not d.libraries and not d.texts and not d.sounds and not d.movieclips
assert not [a for a in d.images if a.source=='FILE' and not a.packed_file]
assert not [a for a in d.fonts if a.filepath!='<builtin>' and not a.packed_file]
assert not [o for o in s.objects if o.animation_data and o.animation_data.drivers]
s.frame_set(1)
lanes={k:sorted([o for o in s.objects if o.get('lane')==k],key=lambda x:x['rank']) for k in 'ABCD'}
tiles=sum(lanes.values(),[])
assert [len(t) for t in lanes.values()]==[7,31,31,7]
for k,items in lanes.items():
    assert [o['rank'] for o in items]==list(range(1,len(items)+1))
    for o in items:
        assert o.type=='MESH' and o.rigid_body.type=='ACTIVE' and not o.rigid_body.kinematic
        assert o.rigid_body.collision_shape=='BOX' and o.animation_data is None
        assert {'BEVEL','WEIGHTED_NORMAL'}=={m.type for m in o.modifiers}
        assert o.active_material and o.active_material.use_nodes and len(o.active_material.node_tree.nodes)>8
        assert max(abs(a-1) for a in o.scale)<.00001 and o.parent is None
rigid=[o for o in s.objects if o.rigid_body]
passive=[o for o in rigid if o.rigid_body.type=='PASSIVE']
keys=[o for o in rigid if o.rigid_body.kinematic]
hinges=[o.rigid_body_constraint for o in s.objects if o.rigid_body_constraint]
assert len(rigid)==79 and len(passive)==1 and len(keys)==1 and len(hinges)==1
assert hinges[0].type=='HINGE' and hinges[0].object1==passive[0] and hinges[0].enabled
bell=hinges[0].object2
assert bell.rigid_body and not bell.rigid_body.kinematic and not bell.animation_data
assert [o.name.split()[0] for o in tiles if o['gate']]==['A.07','D.01']
assert len(d.cameras)==7 and s.camera.name.startswith('01 ') and d.cameras.get('07 | Inspection cut')
assert keys[0].animation_data and keys[0].animation_data.action
print('TIDE_STRUCTURE',json.dumps(dict(objects=len(s.objects),materials=len(d.materials),rigid=len(rigid),simulation=len(tiles)+1,pistons=1,hinges=1,cache=cache.is_baked,cameras=len(d.cameras),lights=len(d.lights),animated=[o.name for o in s.objects if o.animation_data and o.animation_data.action],modifiers=sum(len(t.modifiers) for t in tiles)),ensure_ascii=True),flush=True)
if args:
    bpy.ops.ptcache.free_bake_all()
    assert not cache.is_baked
    s.frame_set(1)
    if '--gap' in args:
        for o in lanes['B'][13:17]:
            bpy.context.view_layer.objects.active=o;o.select_set(True)
            bpy.ops.rigidbody.object_remove();o.select_set(False);o.location.z=-5
rates={k:[None]*len(col) for k,col in lanes.items()}
pre=0.;bottom=10;top=-10;maxsway=0;peak=0;swingAt=None;final=[];prevN=0
for f in range(1,301):
    s.frame_set(f)
    seen=[]
    for k,col in lanes.items():
        for j,o in enumerate(col):
            if args==['--gap'] and k=='B' and 13<=j<17:continue
            z=(o.matrix_world.to_quaternion()@Vector((0,0,1))).z
            angle=math.degrees(math.acos(max(-1,min(z,1))))
            if f<=26:pre=max(pre,angle)
            if angle>30 and rates[k][j] is None:rates[k][j]=f
            if angle>45:seen.append(o.name)
            lo=o.matrix_world.translation
            assert -6.6<lo.x<6.6 and -3.42<lo.y<3.42 and -.001<lo.z<.7
            bottom=min(bottom,lo.z);top=max(top,lo.z)
    swing=abs(math.degrees(bell.matrix_world.to_euler().y))
    if swing>maxsway:maxsway=swing;peak=f
    if swingAt is None and swing>5:swingAt=f
    if f==300:final=seen
assert pre<1.0
assert 210<=swingAt<=270 and maxsway>23.
for k,arr in rates.items():
    if args==['--gap'] and k=='B':
        assert arr[12] is not None and all(i is None for i in arr[13:])
        arr=arr[:13]
    assert all(i is not None for i in arr)
    assert all(y>=x for x,y in zip(arr,arr[1:]))
assert rates['A'][-1]<min(rates[k][0] for k in 'BC')
assert rates['C'][-1]<=rates['D'][0] and rates['D'][0]<swingAt
if args!=['--gap']:
    assert rates['B'][-1]<=rates['D'][0]
    assert len(final)==76
else:assert len(final)==58
summary=dict(test='cache' if not args else args[0][2:],lanes=rates,pre=round(pre,4),firstSwing=swingAt,peakFrame=peak,peakDegrees=round(maxsway,4),endCount=len(final),lowestCenter=round(bottom,4),highestCenter=round(top,4))
print('TIDE_OK',json.dumps(summary),flush=True)
