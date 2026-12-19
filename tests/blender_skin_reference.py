"""Makes tests/data/flag.glb, flag.fbx and flag.json: meshes that bend, and where Blender puts their vertices.

   blender --background --factory-startup --python tests/blender_skin_reference.py

Like blender_reference.py, but for skin. In the scene: a flag on a pole whose cloth follows a chain of
four bones, an arm with three bones where some vertices follow all three, and a lantern that
hangs from the last bone of the arm without bending. The skeleton of the arm is itself moved, turned
and scaled, and one of its bones stretches.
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
CLOTH = bpy.data.materials.new("cloth")


def link(obj, location=(0, 0, 0), rotation=(0, 0, 0), scale=(1, 1, 1), parent=None):
    scene.collection.objects.link(obj)
    obj.location, obj.scale = location, scale
    obj.rotation_euler = [math.radians(a) for a in rotation]
    obj.parent = parent
    return obj


def skeleton(name, bones, **placing):
    """bones: (name, head, tail, parent name or None), in the armature's own space."""
    obj = link(bpy.data.objects.new(name, bpy.data.armatures.new(name)), **placing)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode="EDIT")
    for bone_name, head, tail, parent in bones:
        bone = obj.data.edit_bones.new(bone_name)
        bone.head, bone.tail = head, tail
        if parent:
            bone.parent = obj.data.edit_bones[parent]
    bpy.ops.object.mode_set(mode="OBJECT")
    for bone in obj.pose.bones:
        bone.rotation_mode = "XYZ"
    return obj


def skinned(name, points, faces, weights, rig, location=(0, 0, 0)):
    """weights: for each point, {bone name: weight}. The weights of a point add up to 1."""
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, [], faces)
    mesh.materials.append(CLOTH)
    obj = link(bpy.data.objects.new(name, mesh), location=location, parent=rig)
    for i, by_bone in enumerate(weights):
        assert abs(sum(by_bone.values()) - 1) < 1e-9 and len(by_bone) <= 4
        for bone, weight in by_bone.items():
            group = obj.vertex_groups.get(bone) or obj.vertex_groups.new(name=bone)
            group.add([i], weight, "REPLACE")
    obj.modifiers.new("Armature", "ARMATURE").object = rig
    return obj


def key(target, path, frame, value, index=-1):
    if index < 0:
        setattr(target, path, value)
    else:
        getattr(target, path)[index] = value
    target.keyframe_insert(path, index=index, frame=frame)


# flag: a pole that stands still and a cloth of 8 x 4 squares that waves
flag_rig = skeleton("flag_rig", [("pole", (0, 0, 0), (0, 0, 3), None)] +
                    [(f"cloth{i}", (0.5 * i, 0, 2.5), (0.5 * (i + 1), 0, 2.5), f"cloth{i - 1}" if i else "pole") for i in range(4)],
                    location=(-4, 1, 0))
points, faces, weights = [], [], []
for row in range(5):
    for col in range(9):
        x = 0.25 * col
        points.append((x, 0.0, 2.0 + 0.25 * row))
        # between the middles of two bones the cloth follows both, so it bends instead of folding
        at = min(max(x / 0.5 - 0.5, 0.0), 3.0)
        low, part = min(int(at), 2), at - min(int(at), 2)
        weights.append({f"cloth{low}": 1 - part, f"cloth{low + 1}": part} if 0 < part < 1 else {f"cloth{low + (1 if part >= 1 else 0)}": 1.0})
for row in range(4):
    for col in range(8):
        a = row * 9 + col
        faces.append((a, a + 1, a + 10, a + 9))
skinned("flag", points, faces, weights, flag_rig)
for i in range(4):
    bone = flag_rig.pose.bones[f"cloth{i}"]
    for frame, angle in ((FIRST, 0), (13, 25 + 5 * i), (25, 0), (37, -25 - 5 * i), (LAST, 0)):
        key(bone, "rotation_euler", frame, math.radians(angle), 2)
    key(bone, "rotation_euler", FIRST, 0.0, 0)
    key(bone, "rotation_euler", LAST, math.radians(12 * i), 0)

# arm: the skeleton is placed, turned and scaled, the mesh is offset inside it, and the middle bone stretches
arm_rig = skeleton("arm_rig", [("upper", (0, 0, 0), (0, 0, 1), None), ("lower", (0, 0, 1), (0, 0, 2), "upper"), ("hand", (0, 0, 2), (0, 0.4, 2.5), "lower")],
                   location=(3, -2, 0.5), rotation=(20, 0, 35), scale=(1.5, 1.5, 1.5))
points, faces, weights = [], [], []
RINGS, SIDES = 11, 6
for ring in range(RINGS):
    z = 2.6 * ring / (RINGS - 1)
    for side in range(SIDES):
        angle = 2 * math.pi * side / SIDES
        points.append((0.25 * math.cos(angle) + 0.1, 0.2 * math.sin(angle), z - 0.05))
        # between elbow and wrist all three bones pull
        raw = {"upper": max(0.0, 1.9 - z), "lower": max(0.0, 1 - abs(z - 1.4)), "hand": max(0.0, z - 1.6)}
        raw = {bone: weight for bone, weight in raw.items() if weight > 0}
        total = sum(raw.values())
        weights.append({bone: weight / total for bone, weight in raw.items()})
for ring in range(RINGS - 1):
    for side in range(SIDES):
        a, b = ring * SIDES + side, ring * SIDES + (side + 1) % SIDES
        faces.append((a, b, b + SIDES, a + SIDES))
skinned("arm", points, faces, weights, arm_rig, location=(0.05, 0, 0))
key(arm_rig, "location", FIRST, 3.0, 0)
key(arm_rig, "location", LAST, 5.0, 0)
key(arm_rig, "rotation_euler", FIRST, math.radians(35), 2)
key(arm_rig, "rotation_euler", LAST, math.radians(125), 2)
key(arm_rig.pose.bones["upper"], "rotation_euler", FIRST, 0.0, 0)
key(arm_rig.pose.bones["upper"], "rotation_euler", LAST, math.radians(50), 0)
key(arm_rig.pose.bones["lower"], "rotation_euler", FIRST, (0, 0, 0))
key(arm_rig.pose.bones["lower"], "rotation_euler", 25, (math.radians(70), math.radians(20), 0))
key(arm_rig.pose.bones["lower"], "rotation_euler", LAST, (math.radians(-30), 0, math.radians(40)))
key(arm_rig.pose.bones["lower"], "scale", FIRST, (1, 1, 1))
key(arm_rig.pose.bones["lower"], "scale", LAST, (1, 1.4, 1))
key(arm_rig.pose.bones["hand"], "location", FIRST, (0, 0, 0))
key(arm_rig.pose.bones["hand"], "location", LAST, (0.1, 0.2, 0))
key(arm_rig.pose.bones["hand"], "rotation_euler", FIRST, 0.0, 1)
key(arm_rig.pose.bones["hand"], "rotation_euler", LAST, math.radians(90), 1)

# lantern: an ordinary part that hangs from a bone
mesh = bpy.data.meshes.new("lantern")
mesh.from_pydata([(-0.1, -0.1, 0), (0.1, -0.1, 0), (0.1, 0.1, 0), (-0.1, 0.1, 0), (-0.1, -0.1, 0.3), (0.06, -0.1, 0.3), (0.06, 0.08, 0.3), (-0.1, 0.08, 0.3)], [],
                 [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)])
mesh.materials.append(CLOTH)
lantern = link(bpy.data.objects.new("lantern", mesh), location=(0, 0.1, 0.2), parent=arm_rig)
lantern.parent_type, lantern.parent_bone = "BONE", "hand"

# The files hold the scene as it stands when it is written. At the first frame no bone is bent yet, so a
# reader that ignores the skeletons and one that poses them at rest must put every vertex in the same place.
scene.frame_set(FIRST)
os.makedirs(OUT, exist_ok=True)
bpy.ops.export_scene.fbx(filepath=os.path.join(OUT, "flag.fbx"), object_types={"MESH", "EMPTY", "ARMATURE"}, bake_anim=True,
                         bake_anim_use_nla_strips=False, bake_anim_use_all_actions=False, bake_anim_step=1.0,
                         bake_anim_simplify_factor=0.0, add_leaf_bones=False)
bpy.ops.export_scene.gltf(filepath=os.path.join(OUT, "flag.glb"), export_format="GLB", export_animations=True,
                          export_force_sampling=True, export_frame_range=True, export_apply=False,
                          export_animation_mode="SCENE", export_anim_scene_split_object=False)

frames = []
for frame in CHECKED:
    scene.frame_set(frame)
    graph = bpy.context.evaluated_depsgraph_get()
    objects = {}
    for obj in scene.objects:
        if obj.type != "MESH":
            continue
        bent = obj.evaluated_get(graph)
        shape = bent.to_mesh()
        objects[obj.name] = [[round(c, 6) for c in bent.matrix_world @ v.co] for v in shape.vertices]
        bent.to_mesh_clear()
    frames.append({"frame": frame, "seconds": (frame - FIRST) / FPS, "objects": objects})

with open(os.path.join(OUT, "flag.json"), "w", encoding="utf-8", newline="\n") as f:
    # The first bone of the cloth rests turned a quarter round, which is where the three angles FBX stores are at
    # their least exact: Blender writes that bone's turn about 0.000004 radians off, 0.03 mm at the tip of the flag.
    # The GLB of the same scene holds the turn itself and stays inside the usual tolerance.
    json.dump({"files": ["flag.fbx", "flag.glb"], "blender": bpy.app.version_string, "tolerance": 0.00002,
               "tolerances": {"flag.fbx": 0.00005}, "frames": frames}, f, separators=(",", ":"))
print("wrote", OUT)
