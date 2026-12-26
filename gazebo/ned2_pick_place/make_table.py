import os

import bpy

bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete()


def part(size, location):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location)
    obj = bpy.context.object
    obj.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bevel = obj.modifiers.new("bevel", "BEVEL")
    bevel.width = 0.006
    bevel.segments = 3


part((0.8, 0.8, 0.04), (0.15, 0, -0.02))
for x in (-0.21, 0.51):
    for y in (-0.36, 0.36):
        part((0.05, 0.05, 0.36), (x, y, -0.22))

out = os.path.expanduser("~/ned2_pick_place/table.stl")
bpy.ops.wm.stl_export(filepath=out, apply_modifiers=True)
print("Saved", out)
