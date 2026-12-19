"""Makes tests/data/windmill.fbx, windmill.glb and windmill.json: an animated scene and where Blender puts it.

   blender --background --factory-startup --python tests/blender_reference.py

The scene is made from nothing here, so the two files can be made again with any Blender that has
the FBX exporter. tests/animation_test.py then compares dxmdump with the positions in the .json.

In the scene: a windmill whose tower turns slowly while its sails spin about the hub, a car that
drives off with four spinning wheels (two of them mirrored copies), and a lift that eases up and
grows.
"""
import json
import math
import os

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "data")
FIRST, LAST, FPS = 1, 49, 24
CHECKED = [1, 2, 7, 13, 20, 25, 33, 41, 48, 49]

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.frame_start, scene.frame_end = FIRST, LAST
scene.render.fps, scene.render.fps_base = FPS, 1.0


PAINT = bpy.data.materials.new("paint")


def box(name, size, location=(0, 0, 0), rotation=(0, 0, 0), scale=(1, 1, 1), parent=None):
    mesh = bpy.data.meshes.new(name)
    x, y, z = (s / 2 for s in size)
    # a lopsided box, so that a part turned the wrong way cannot pass for the right one
    points = [(-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z), (-x, -y, z), (x * 0.6, -y, z), (x * 0.6, y * 0.8, z), (-x, y * 0.8, z)]
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    mesh.from_pydata(points, [], faces)
    mesh.materials.append(PAINT)
    return place(bpy.data.objects.new(name, mesh), location, rotation, scale, parent)


def empty(name, location=(0, 0, 0), parent=None):
    return place(bpy.data.objects.new(name, None), location, (0, 0, 0), (1, 1, 1), parent)


def place(obj, location, rotation, scale, parent):
    scene.collection.objects.link(obj)
    obj.location, obj.scale = location, scale
    obj.rotation_euler = [math.radians(a) for a in rotation]
    obj.parent = parent
    return obj


def key(obj, path, frame, value, index=-1):
    if index < 0:
        setattr(obj, path, value)
    else:
        getattr(obj, path)[index] = value
    obj.keyframe_insert(path, index=index, frame=frame)


def linear(obj):
    for fcurve in curves(obj):
        for point in fcurve.keyframe_points:
            point.interpolation = "LINEAR"


def curves(obj):
    action = obj.animation_data.action
    if hasattr(action, "fcurves") and len(getattr(action, "layers", [])) == 0:
        return list(action.fcurves)
    found = []
    for layer in action.layers:  # Blender 4.4 and later keep curves in layers, strips and slots
        for strip in layer.strips:
            for bag in strip.channelbags:
                found.extend(bag.fcurves)
    return found


# windmill
tower = box("tower", (1, 1, 6), location=(0, 0, 3))
key(tower, "rotation_euler", FIRST, 0.0, 2)
key(tower, "rotation_euler", LAST, math.radians(40), 2)
linear(tower)
hub = empty("hub", location=(0, -0.8, 2.5), parent=tower)
key(hub, "rotation_euler", FIRST, 0.0, 1)
key(hub, "rotation_euler", LAST, math.radians(360), 1)
linear(hub)
for i in range(4):
    angle = i * 90 + 15
    reach = 1.6
    box(f"sail{i}", (0.6, 0.1, 2.8), parent=hub, rotation=(0, angle, 0),
        location=(reach * math.sin(math.radians(angle)), 0, reach * math.cos(math.radians(angle))))

# car
car = box("car", (4, 1.8, 1), location=(6, 4, 0.9))
key(car, "location", FIRST, 6.0, 0)
key(car, "location", LAST, 16.0, 0)
key(car, "rotation_euler", 25, 0.0, 2)
key(car, "rotation_euler", LAST, math.radians(-35), 2)
for i, (x, y) in enumerate(((1.3, 1.0), (-1.3, 1.0), (1.3, -1.0), (-1.3, -1.0))):
    # the wheels on one side are mirrored copies of the other side, as people model them
    wheel = box(f"wheel{i}", (0.8, 0.3, 0.8), parent=car, location=(x, y, -0.5), scale=(1, 1 if y > 0 else -1, 1))
    key(wheel, "rotation_euler", FIRST, 0.0, 1)
    key(wheel, "rotation_euler", LAST, math.radians(720), 1)
    linear(wheel)

# lift: default easing, so the keys in the file are not on a straight line
lift = box("lift", (2, 2, 0.3), location=(-6, 2, 0.15))
key(lift, "location", FIRST, 0.15, 2)
key(lift, "location", LAST, 4.0, 2)
key(lift, "scale", FIRST, (1, 1, 1))
key(lift, "scale", LAST, (1.5, 0.5, 2))

os.makedirs(OUT, exist_ok=True)
bpy.ops.export_scene.fbx(filepath=os.path.join(OUT, "windmill.fbx"), object_types={"MESH", "EMPTY"}, bake_anim=True,
                         bake_anim_use_nla_strips=False, bake_anim_use_all_actions=False, bake_anim_step=1.0,
                         bake_anim_simplify_factor=0.0, add_leaf_bones=False)
# the same scene once more as GLB, with a key on every frame like the FBX
bpy.ops.export_scene.gltf(filepath=os.path.join(OUT, "windmill.glb"), export_format="GLB", export_animations=True,
                          export_force_sampling=True, export_frame_range=True, export_apply=False,
                          export_animation_mode="SCENE", export_anim_scene_split_object=False)  # one animation for the whole scene

frames = []
for frame in CHECKED:
    scene.frame_set(frame)
    graph = bpy.context.evaluated_depsgraph_get()
    objects = {}
    for obj in scene.objects:
        if obj.type != "MESH":
            continue
        world = obj.evaluated_get(graph).matrix_world
        objects[obj.name] = [[round(c, 6) for c in world @ v.co] for v in obj.data.vertices]
    frames.append({"frame": frame, "seconds": (frame - FIRST) / FPS, "objects": objects})

with open(os.path.join(OUT, "windmill.json"), "w", encoding="utf-8", newline="\n") as f:
    json.dump({"files": ["windmill.fbx", "windmill.glb"], "blender": bpy.app.version_string, "tolerance": 0.00002, "frames": frames}, f, separators=(",", ":"))
print("wrote", OUT)
