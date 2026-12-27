"""Build a jointed, animated UR3 model in Blender (4.2 or newer, including 5.x).

Missing meshes are downloaded automatically (internet needed the first time).
Run:
  blender --python build_ur3.py
or paste it into the Scripting tab and press Run.
"""
import math
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import bpy
from mathutils import Euler, Matrix, Vector

# Folder of this script, or ~/ur3_blender when run from Blender's Text Editor
script = Path(globals().get("__file__", ""))
HERE = script.resolve().parent if script.is_file() else Path.home() / "ur3_blender"
MESHES = HERE / "ur3_meshes"
URL = ("https://raw.githubusercontent.com/UniversalRobots/"
       "Universal_Robots_ROS2_Description/rolling/meshes/ur3/visual/")
OUTPUT = HERE / "ur3_robot.blend"
H, P = math.pi / 2, math.pi

# joint name, link name, joint origin (xyz, rpy)
CHAIN = [
    ("shoulder_pan_joint", "shoulder", (0, 0, 0.1519), (0, 0, 0)),
    ("shoulder_lift_joint", "upperarm", (0, 0, 0), (H, 0, 0)),
    ("elbow_joint", "forearm", (-0.24365, 0, 0), (0, 0, 0)),
    ("wrist_1_joint", "wrist1", (-0.21325, 0, 0.11235), (0, 0, 0)),
    ("wrist_2_joint", "wrist2", (0, -0.08535, 0), (H, 0, 0)),
    ("wrist_3_joint", "wrist3", (0, 0.0819, 0), (H, P, P)),
]
# where each mesh sits inside its link (xyz, rpy)
OFFSETS = {
    "base": ((0, 0, 0), (0, 0, P)),
    "shoulder": ((0, 0, 0), (0, 0, P)),
    "upperarm": ((0, 0, 0.1198), (H, 0, -H)),
    "forearm": ((0, 0, 0.0275), (H, 0, -H)),
    "wrist1": ((0, 0, -0.085), (H, 0, 0)),
    "wrist2": ((0, 0, -0.083), (0, 0, 0)),
    "wrist3": ((0, -0.002, -0.082), (H, 0, 0)),
}
POSES = [[0, -90, 0, -90, 0, 0],            # degrees
         [30, -60, 80, -110, -90, 0],
         [-45, -75, 100, -115, -90, 45],
         [0, -90, 0, -90, 0, 0]]


def transform(xyz, rpy):
    return Matrix.Translation(xyz) @ Euler(rpy, "XYZ").to_matrix().to_4x4()


def add_object(name, data=None, parent=None, matrix=None):
    obj = bpy.data.objects.new(name, data)
    scene.collection.objects.link(obj)
    obj.parent = parent
    if matrix is not None:
        obj.matrix_basis = matrix
    return obj


NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def material(doc, material_id):
    """Create a Blender material with the diffuse colour from the file."""
    mat = bpy.data.materials.new(material_id)
    link = doc.find(f".//c:material[@id='{material_id}']/c:instance_effect", NS)
    color = doc.find(f".//c:effect[@id='{link.get('url')[1:]}']"
                     "//c:diffuse/c:color", NS)
    if color is not None:
        rgba = [float(v) for v in color.text.split()]
        mat.diffuse_color = rgba
        mat.use_nodes = True
        for node in mat.node_tree.nodes:
            if node.type == "BSDF_PRINCIPLED":
                node.inputs["Base Color"].default_value = rgba
    return mat


def add_mesh(link, parent):
    """Read a Collada file directly (Blender 5 has no Collada importer)."""
    doc = ET.parse(MESHES / f"{link}.dae").getroot()
    for node in doc.iterfind(".//c:visual_scene//c:node", NS):
        instance = node.find("c:instance_geometry", NS)
        if instance is None:
            continue
        values = node.find("c:matrix", NS).text.split()
        world = Matrix([[float(v) for v in values[i:i + 4]]
                        for i in range(0, 16, 4)])
        targets = {m.get("symbol"): m.get("target")[1:]
                   for m in instance.iterfind(".//c:instance_material", NS)}
        geometry = doc.find(
            f".//c:geometry[@id='{instance.get('url')[1:]}']/c:mesh", NS)
        position = geometry.find(
            "c:vertices/c:input[@semantic='POSITION']", NS).get("source")[1:]
        numbers = [float(v) for v in geometry.find(
            f"c:source[@id='{position}']/c:float_array", NS).text.split()]
        verts = [numbers[i:i + 3] for i in range(0, len(numbers), 3)]

        data = bpy.data.meshes.new(f"{link}_mesh")
        faces, face_materials = [], []
        groups = (geometry.findall("c:triangles", NS)
                  + geometry.findall("c:polylist", NS))
        for slot, tris in enumerate(groups):
            inputs = tris.findall("c:input", NS)
            stride = 1 + max(int(i.get("offset")) for i in inputs)
            offset = next(int(i.get("offset")) for i in inputs
                          if i.get("semantic") == "VERTEX")
            index = [int(v) for v in tris.find("c:p", NS).text.split()]
            corners = index[offset::stride]
            sizes = tris.find("c:vcount", NS)     # only in <polylist>
            sizes = ([int(v) for v in sizes.text.split()] if sizes is not None
                     else [3] * (len(corners) // 3))
            new, start = [], 0
            for size in sizes:
                new.append(corners[start:start + size])
                start += size
            faces += new
            face_materials += [slot] * len(new)
            data.materials.append(material(doc, targets[tris.get("material")]))

        data.from_pydata(verts, [], faces)
        data.polygons.foreach_set("material_index", face_materials)
        data.polygons.foreach_set("use_smooth", [True] * len(faces))
        data.set_sharp_from_angle(angle=math.radians(35))
        data.transform(world)
        add_object(f"{link}_mesh", data, parent, transform(*OFFSETS[link]))


MESHES.mkdir(parents=True, exist_ok=True)
for link in OFFSETS:
    path = MESHES / f"{link}.dae"
    if not path.exists():
        print("Downloading", path.name)
        urllib.request.urlretrieve(URL + path.name, path)

# Build in a new scene so nothing in the open file is deleted
scene = bpy.data.scenes.new("UR3")
if bpy.context.window:
    bpy.context.window.scene = scene

# Robot: base, then each joint as a child of the previous one
root = add_object("UR3")
base = add_object("base_link_inertia", parent=root,
                  matrix=Matrix.Rotation(P, 4, "Z"))
add_mesh("base", base)

parent, joints = base, []
for joint_name, link, xyz, rpy in CHAIN:
    origin = add_object(joint_name + "_origin", parent=parent,
                        matrix=transform(xyz, rpy))
    origin.empty_display_size = 0.02
    joint = add_object(joint_name, parent=origin)
    joint.empty_display_size = 0.08
    joint.lock_location = joint.lock_scale = (True, True, True)
    joint.lock_rotation = (True, True, False)   # rotate about Z only
    add_mesh(link, joint)
    joints.append(joint)
    parent = joint

tool = add_object("tool0", parent=parent)
tool.empty_display_type, tool.empty_display_size = "ARROWS", 0.06

# Animation: 2 seconds between poses
for i, pose in enumerate(POSES):
    for joint, angle in zip(joints, pose):
        joint.rotation_euler.z = math.radians(angle)
        joint.keyframe_insert("rotation_euler", index=2, frame=1 + 60 * i)
scene.render.fps = 30
scene.frame_start, scene.frame_end = 1, 1 + 60 * (len(POSES) - 1)
scene.frame_set(1)

# Camera and light
camera = add_object("Camera", bpy.data.cameras.new("Camera"))
camera.location = (1.1, -1.1, 0.75)
direction = Vector((0, 0, 0.25)) - camera.location
camera.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
scene.camera = camera
sun = add_object("Sun", bpy.data.lights.new("Sun", "SUN"))
sun.data.energy = 3
sun.rotation_euler = (math.radians(35), math.radians(25), 0)

bpy.ops.wm.save_as_mainfile(filepath=str(OUTPUT), copy=True)
print("Saved", OUTPUT)
