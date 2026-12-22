"""Checks movable parts and their animations.

   animation_test.py <dxmdump.exe> [reference.json ...]

1. Synthetic files: a wheel on a moving car and similar cases. Where each vertex should be at a
   given time is worked out here, in the file's own space with the file's own angles, and compared
   with what dxmdump writes after dxm::Pose has placed the parts.
2. reference.json files, written by tests/blender_reference.py: where Blender itself puts every
   vertex of a scene at each frame, next to the FBX and the GLB it exported from that scene.
"""
import json
import math
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mesh_test import P, area_vector, close, convert, dot, geo, rot, write_fbx  # noqa: E402
import glb_test  # noqa: E402

TICKS = 46186158000  # FBX time units in a second
SQUARE = [[-1.0, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]]


class Part:
    def __init__(self, name, parent=None, t=(0, 0, 0), r=(0, 0, 0), s=(1, 1, 1), pre=(0, 0, 0), points=None):
        self.name, self.parent, self.t, self.r, self.s, self.pre, self.points = name, parent, t, r, s, pre, points
        self.curves = {}  # (channel, axis) -> [(seconds, value)]

    def animate(self, channel, axis, keys):
        self.curves[(channel, axis)] = keys
        return self

    def value(self, channel, time):
        rest = {"T": self.t, "R": self.r, "S": self.s}[channel]
        out = list(rest)
        for axis in range(3):
            keys = self.curves.get((channel, axis))
            if not keys:
                continue
            if time <= keys[0][0]:
                out[axis] = keys[0][1]
            elif time >= keys[-1][0]:
                out[axis] = keys[-1][1]
            else:
                for (t0, v0), (t1, v1) in zip(keys, keys[1:]):
                    if t0 <= time <= t1:
                        out[axis] = v0 + (v1 - v0) * (time - t0) / (t1 - t0)
                        break
        return out

    def place(self, p, time):
        """A point of this part in the file's world space."""
        node = self
        while node:
            t, r, s = (node.value(c, time) for c in "TRS")
            p = rot(node.pre)(rot(r)([a * b for a, b in zip(p, s)]))
            p = [a + b for a, b in zip(p, t)]
            node = node.parent
        return p


def scene(parts, settings=(), unit=1.0):  # unit: centimetres in one unit of the file
    objs, conns = [], []
    ids = {id(p): 100 + i for i, p in enumerate(parts)}
    next_id = [1000]

    def new_id():
        next_id[0] += 1
        return next_id[0]

    stack, layer = new_id(), new_id()
    objs.append(("AnimationStack", [stack, b"Take 001\0\1AnimStack", ""], []))
    objs.append(("AnimationLayer", [layer, b"Base\0\1AnimLayer", ""], []))
    conns.append(("C", ["OO", layer, stack], []))
    for part in parts:
        mid = ids[id(part)]
        props = [P("Lcl Translation", *map(float, part.t)), P("Lcl Rotation", *map(float, part.r)), P("Lcl Scaling", *map(float, part.s))]
        if any(part.pre):
            props.append(P("PreRotation", *map(float, part.pre)))
        objs.append(("Model", [mid, part.name.encode() + b"\0\1Model", "Mesh"], [("Properties70", [], props)]))
        conns.append(("C", ["OO", mid, ids[id(part.parent)] if part.parent else 0], []))
        if part.points:
            gid = new_id()
            objs.append(("Geometry", [gid, b"g\0\1Geometry", "Mesh"], geo(part.points, [list(range(len(part.points)))])))
            conns.append(("C", ["OO", gid, mid], []))
        for channel, prop in (("T", "Lcl Translation"), ("R", "Lcl Rotation"), ("S", "Lcl Scaling")):
            if not any(c == channel for c, _ in part.curves):
                continue
            cn = new_id()
            rest = {"T": part.t, "R": part.r, "S": part.s}[channel]
            # the curve node repeats the rest value of every axis, animated or not
            objs.append(("AnimationCurveNode", [cn, channel.encode() + b"\0\1AnimCurveNode", ""],
                         [("Properties70", [], [P("d|" + "XYZ"[a], float(rest[a])) for a in range(3)])]))
            conns.append(("C", ["OO", cn, layer], []))
            conns.append(("C", ["OP", cn, mid, prop], []))
            for axis in range(3):
                keys = part.curves.get((channel, axis))
                if not keys:
                    continue
                curve = new_id()
                objs.append(("AnimationCurve", [curve, b"\0\1AnimCurve", ""],
                             [("KeyTime", [("l", [round(t * TICKS) for t, _ in keys])], []),
                              ("KeyValueFloat", [("f", [float(v) for _, v in keys])], [])]))
                conns.append(("C", ["OP", curve, cn, "d|" + "XYZ"[axis]], []))
    return [("GlobalSettings", [], [("Properties70", [], [P("UnitScaleFactor", unit), *settings])]),
            ("Objects", [], objs), ("Connections", [], conns)]


def check(exe, path, name, parts, times, to_output, duration, eps=2e-5, **k):
    write_fbx(path, scene(parts, **k))
    with_mesh = [p for p in parts if p.points]
    for time in times:
        meshes = convert(exe, path, "--pose", repr(float(time)))
        assert [m[0] for m in meshes] == [p.name for p in with_mesh], f"{name}: meshes {[m[0] for m in meshes]}"
        for part, (_, tris) in zip(with_mesh, meshes):
            want = [to_output(part.place(p, min(max(time, 0), duration))) for p in part.points]
            size = max(1.0, max(abs(c) for p in want for c in p))
            got = [corner[0] for _, tri in tris for corner in tri]
            for g in got:
                assert any(close(g, w, eps * size) for w in want), f"{name}, {part.name} at {time}s: {g} is not one of {want}"
            for w in want:
                assert any(close(g, w, eps * size) for g in got), f"{name}, {part.name} at {time}s: nothing at {w}"
            # the stored normals must still agree with the way the triangles face once the part has moved
            for _, tri in tris:
                facing = area_vector([(None, tri)])
                assert all(dot(facing, corner[1]) > 0 for corner in tri), f"{name}, {part.name} at {time}s: a triangle faces away from its normal"
    print(f"{name}: ok at {len(times)} times")


def synthetic(exe, tmp):
    path = os.path.join(tmp, "anim.fbx")

    def y_up(scale):
        return lambda p: [p[0] * scale, p[1] * scale, -p[2] * scale]

    # a wheel turning about its own axle while the car it belongs to drives off and turns
    car = Part("car", t=(100, 0, 0), points=SQUARE).animate("T", 2, [(0, 0), (2, 500)]).animate("R", 1, [(0, 0), (1, 0), (2, 90)])
    wheel = Part("wheel", car, t=(80, 30, 60), points=SQUARE).animate("R", 0, [(0, 0), (2, 720)])
    check(exe, path, "wheel on a moving car", [car, wheel], [0, 0.1, 0.37, 1, 1.5, 1.99, 2], y_up(0.01), 2)

    # two keys a whole turn apart: the angle has to go round, not stay put
    sails = Part("sails", t=(0, 200, 0), points=SQUARE).animate("R", 2, [(0, 0), (4, 360)])
    check(exe, path, "full turn between two keys", [sails], [0, 0.5, 1, 2.2, 3.9, 4], y_up(0.01), 4)

    # all three angles at once, on a part that has a rest rotation and an uneven scale
    tumble = Part("tumble", t=(5, 6, 7), r=(10, 20, 30), s=(1, 2, 0.5), points=SQUARE)
    tumble.animate("R", 0, [(0, 10), (1, 130)]).animate("R", 1, [(0, 20), (0.5, -70), (1, 20)]).animate("R", 2, [(0.25, 30), (1, 200)])
    check(exe, path, "three angles at once", [tumble], [0, 0.2, 0.25, 0.5, 0.8, 1], y_up(0.01), 1)

    # only one axis has a curve: the other two keep the rest value. Growing and shrinking too
    lift = Part("lift", t=(10, 20, 30), points=SQUARE).animate("T", 1, [(0, 20), (1, 120)]).animate("S", 0, [(0, 1), (1, 3)])
    check(exe, path, "one animated axis, scale", [lift], [0, 0.5, 1], y_up(0.01), 1)

    # before the first key and after the last, the nearest key holds
    check(exe, path, "outside the animation", [lift], [-1, 5], y_up(0.01), 1)

    # a parent that is mirrored and one that never moves, with the animated part two levels down
    root = Part("root", s=(-1, 1, 1), t=(0, 0, 50), points=SQUARE)
    arm = Part("arm", root, t=(100, 0, 0), r=(0, 45, 0))
    hand = Part("hand", arm, t=(50, 0, 0), points=SQUARE).animate("R", 0, [(0, 0), (1, 180)])
    check(exe, path, "mirrored parent, still parent", [root, arm, hand], [0, 0.3, 1], y_up(0.01), 1)

    # an exporter's fixed rotation in front of the animated one
    pre = Part("pre", pre=(-90, 0, 0), t=(0, 10, 0), points=SQUARE).animate("R", 2, [(0, 0), (1, 90)])
    check(exe, path, "PreRotation", [pre], [0, 0.5, 1], y_up(0.01), 1)

    # a Z-up file in metres
    zup = [P("UpAxis", 2), P("UpAxisSign", 1), P("FrontAxis", 1), P("FrontAxisSign", -1), P("CoordAxis", 0), P("CoordAxisSign", 1)]
    spin = Part("spin", t=(1, 2, 3), points=SQUARE).animate("R", 2, [(0, 0), (1, 170)]).animate("T", 2, [(0, 3), (1, 5)])
    check(exe, path, "Z-up file", [spin], [0, 0.5, 1], lambda p: [p[0], p[2], p[1]], 1, settings=zup, unit=100.0)

    # a model without animation still gets its parts, and they rest where the baked model has them
    still = Part("still", t=(1, 2, 3), r=(0, 30, 0), points=SQUARE)
    write_fbx(path, scene([still]))
    baked, posed = convert(exe, path), convert(exe, path, "--pose", "rest")
    assert all(close(a[0], b[0], 1e-6) for (_, x), (_, y) in zip(baked[0][1], posed[0][1]) for a, b in zip(x, y)), "rest pose differs from the baked model"
    print("no animation: ok")


def slerp(a, b, f):
    d = sum(x * y for x, y in zip(a, b))
    if d < 0:
        b, d = [-x for x in b], -d
    angle = math.acos(min(d, 1.0))
    if angle < 1e-9:
        return list(a)
    return [(math.sin((1 - f) * angle) * x + math.sin(f * angle) * y) / math.sin(angle) for x, y in zip(a, b)]


def sample(channel, time):
    """glTF's rules for one channel, written out from the specification."""
    times, values, mode, path = channel["times"], channel["values"], channel.get("mode", "LINEAR"), channel["path"]
    key = (lambda i: values[i * 3 + 1]) if mode == "CUBICSPLINE" else (lambda i: values[i])
    if time <= times[0]:
        return list(key(0))
    if time >= times[-1]:
        return list(key(len(times) - 1))
    i = max(k for k in range(len(times)) if times[k] <= time)
    span = times[i + 1] - times[i]
    f = (time - times[i]) / span
    if mode == "STEP":
        return list(key(i))
    if mode == "CUBICSPLINE":
        out = [(2 * f ** 3 - 3 * f ** 2 + 1) * p0 + (f ** 3 - 2 * f ** 2 + f) * span * m0 + (-2 * f ** 3 + 3 * f ** 2) * p1 + (f ** 3 - f ** 2) * span * m1
               for p0, m0, p1, m1 in zip(key(i), values[i * 3 + 2], key(i + 1), values[(i + 1) * 3])]
        if path == "rotation":
            n = math.sqrt(sum(x * x for x in out))
            out = [x / n for x in out]
        return out
    if path == "rotation":
        return slerp(key(i), key(i + 1), f)
    return [a + (b - a) * f for a, b in zip(key(i), key(i + 1))]


def quat(axis, degrees):
    h = math.radians(degrees) / 2
    return [math.sin(h) * c for c in axis] + [math.cos(h)]


def glb_check(exe, path, name, nodes, channels, times, eps=2e-5):
    """nodes: glTF nodes, the ones with "mesh": 0 carry a quad. channels: dicts with node, path, times, values, mode."""
    g = glb_test.quad()
    g.j["nodes"] = nodes
    children = {c for n in nodes for c in n.get("children", [])}
    g.j["scenes"] = [{"nodes": [i for i in range(len(nodes)) if i not in children]}]
    samplers, links = [], []
    for c in channels:
        samplers.append({"input": g.add(c["times"], "SCALAR"), "output": g.add(c["values"], "VEC4" if c["path"] == "rotation" else "VEC3"),
                         "interpolation": c.get("mode", "LINEAR")})
        links.append({"sampler": len(samplers) - 1, "target": {"node": c["node"], "path": c["path"]}})
    g.j["animations"] = [{"name": "move", "samplers": samplers, "channels": links}]
    open(path, "wb").write(g.bytes())
    begin = min(c["times"][0] for c in channels)
    parent = {c: i for i, n in enumerate(nodes) for c in n.get("children", [])}
    key = {"translation": "translation", "rotation": "rotation", "scale": "scale"}
    for time in times:
        posed = {m[0]: m[1] for m in convert(exe, path, "--pose", repr(float(time)))}
        for i, n in enumerate(nodes):
            if "mesh" not in n:
                continue
            world, at = glb_test.IDENTITY, i
            while at is not None:
                moved = dict(nodes[at])
                for c in channels:
                    if c["node"] == at:
                        moved[key[c["path"]]] = sample(c, begin + time)
                world = glb_test.mul(glb_test.local(moved), world)
                at = parent.get(at)
            want = [[sum(world[r][k] * (p + [1])[k] for k in range(4)) for r in range(3)] for p in glb_test.QUAD]
            want = [[p[0], p[1], -p[2]] for p in want]
            got = [corner[0] for _, tri in posed[n["name"]] for corner in tri]
            size = max(1.0, max(abs(x) for p in want for x in p))
            for p in got:
                assert any(close(p, w, eps * size) for w in want), f"{name}, {n['name']} at {time}s: {p} is not one of {want}"
            for w in want:
                assert any(close(p, w, eps * size) for p in got), f"{name}, {n['name']} at {time}s: nothing at {w}"
            for _, tri in posed[n["name"]]:
                facing = area_vector([(None, tri)])
                assert all(dot(facing, corner[1]) > 0 for corner in tri), f"{name}, {n['name']} at {time}s: a triangle faces away from its normal"
    print(f"{name}: ok at {len(times)} times")


def synthetic_glb(exe, tmp):
    path = os.path.join(tmp, "anim.glb")
    z = [0, 0, 1]
    # a part turning on a part that drives off; three keys take the turn all the way round
    nodes = [{"name": "car", "mesh": 0, "children": [1]}, {"name": "wheel", "mesh": 0, "translation": [2, 1, 0.5]}]
    turn = {"node": 1, "path": "rotation", "times": [0, 1, 2, 3], "values": [quat(z, 0), quat(z, 120), quat(z, 240), quat(z, 360)]}
    drive = {"node": 0, "path": "translation", "times": [0, 3], "values": [[0, 0, 0], [9, 0, 3]]}
    glb_check(exe, path, "GLB: wheel on a moving car", nodes, [turn, drive], [0, 0.4, 1, 1.7, 2.5, 3])

    # the value holds until the next key and then jumps
    jump = {"node": 0, "path": "translation", "times": [0, 1, 2], "values": [[0, 0, 0], [1, 2, 3], [5, 5, 5]], "mode": "STEP"}
    glb_check(exe, path, "GLB: step", [{"name": "car", "mesh": 0}], [jump], [0, 0.5, 0.99, 1.01, 1.5, 2])

    # a curve through the keys; each key is in-tangent, value, out-tangent
    curve = {"node": 0, "path": "translation", "times": [0, 1, 2.5], "mode": "CUBICSPLINE",
             "values": [[0, 0, 0], [0, 0, 0], [3, 0, 0], [0, 4, 0], [1, 2, 0], [0, -2, 1], [1, 1, 1], [4, 0, 2], [0, 0, 0]]}
    grow = {"node": 0, "path": "scale", "times": [0, 2.5], "values": [[1, 1, 1], [2, 0.5, 3]]}
    glb_check(exe, path, "GLB: cubic spline, scale", [{"name": "car", "mesh": 0}], [curve, grow], [0, 0.3, 1, 1.4, 2.2, 2.5], eps=2e-3)

    # a mirrored parent given as a matrix, a still node in between, and keys that do not start at zero
    nodes = [{"name": "root", "mesh": 0, "children": [1], "matrix": [-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 3, 0, 1, 1]},
             {"name": "arm", "children": [2], "translation": [1, 0, 0], "rotation": quat([0, 1, 0], 45)},
             {"name": "hand", "mesh": 0, "translation": [0.5, 0, 0], "scale": [1, 2, 1]}]
    wave = {"node": 2, "path": "rotation", "times": [1, 2], "values": [quat([1, 0, 0], 0), quat([1, 0, 0], 170)]}
    glb_check(exe, path, "GLB: mirrored parent, late start", nodes, [wave], [0, 0.25, 0.5, 1])

    # no animation: the parts rest where the fixed model has them
    g = glb_test.quad(translation=[1, 2, 3], rotation=quat(z, 30))
    open(path, "wb").write(g.bytes())
    fixed, posed = convert(exe, path), convert(exe, path, "--pose", "rest")
    assert all(close(a[0], b[0], 1e-6) for (_, x), (_, y) in zip(fixed[0][1], posed[0][1]) for a, b in zip(x, y)), "GLB rest pose differs from the fixed model"
    print("GLB: no animation: ok")


def damaged(exe, tmp):
    """Nonsense in every place the animation code reads from. Anything goes except a crash or a hang."""
    import random
    import subprocess
    path = os.path.join(tmp, "damaged.fbx")
    rng = random.Random(7)
    wild = [0, 1, -1, 2 ** 62, -2 ** 62, 2 ** 63 - 1, -2 ** 63, TICKS, 3 * TICKS]
    odd = [0.0, 1.0, -1.0, 1e30, -1e30, float("inf"), float("-inf"), float("nan"), 360.0, 1e-30]
    runs = 0
    for _ in range(150):
        a = Part("a", points=SQUARE)
        b = Part("b", a, t=(1, 2, 3), points=SQUARE)
        for part in (a, b):
            for channel in "TRS":
                for axis in range(3):
                    if rng.random() < 0.5:
                        part.curves[(channel, axis)] = [(0, 0)] * rng.randrange(0, 6)
        top = scene([a, b])
        objects, links = top[1][2], top[2][2]
        for o in objects:
            if o[0] == "AnimationCurve":
                n = len(o[2][0][1][0][1])
                o[2][0][1][0] = ("l", [rng.choice(wild) for _ in range(rng.choice([n, n + 3, 0]))])
                o[2][1][1][0] = (rng.choice("fd"), [rng.choice(odd) for _ in range(rng.choice([n, n + 2, 0]))])
                if rng.random() < 0.2:
                    del o[2][rng.randrange(2)]
        for c in links:
            if rng.random() < 0.15:
                c[1][rng.choice([1, 2])] = rng.choice([o[1][0] for o in objects] + [0, 999999])  # also makes cycles
        write_fbx(path, top)
        for opts in (["--pose", "0.5"], ["--mesh", "--nodes"]):
            r = subprocess.run([exe, path, "--obj", *opts] if opts[0] == "--pose" else [exe, path, *opts], capture_output=True, timeout=60)
            assert r.returncode in (0, 1), f"crashed with {r.returncode:#x} on damaged case {runs}"
            runs += 1
    print(f"damaged animations: ok, {runs} runs without a crash")


def damaged_glb(exe, tmp):
    """The same for GLB: animations that point nowhere, run backwards or are cut short."""
    import copy
    import random
    import subprocess
    path = os.path.join(tmp, "damaged.glb")
    rng = random.Random(11)
    z = [0, 0, 1]
    runs = loaded = 0
    for _ in range(150):
        g = glb_test.quad()
        g.j["nodes"] = [{"name": "a", "mesh": 0, "children": [1]}, {"name": "b", "mesh": 0, "translation": [1, 0, 0]}]
        times = [g.add(sorted(rng.uniform(0, 3) for _ in range(rng.randrange(1, 6))), "SCALAR"), g.add([3, 1, 2], "SCALAR"),
                 g.add([0, float("nan"), float("inf")], "SCALAR"), g.add([0, 1, 2], "SCALAR", 5123)]
        values = [g.add([[rng.uniform(-9, 9)] * 3 for _ in range(6)]), g.add([quat(z, rng.uniform(0, 400)) for _ in range(6)], "VEC4"),
                  g.add([[float("nan"), 1e30, -1e30]] * 4), g.add([[0, 0, 0, 0]] * 5, "VEC4"), g.add([[1, 2]] * 5, "VEC2")]
        samplers = [{"input": rng.choice(times + [99, -1]), "output": rng.choice(values + [99]),
                     "interpolation": rng.choice(["LINEAR", "STEP", "CUBICSPLINE", "nonsense"])} for _ in range(4)]
        channels = [{"sampler": rng.choice([0, 1, 2, 3, 7]), "target": {"node": rng.choice([0, 1, 1, 5]),
                                                                       "path": rng.choice(["translation", "rotation", "scale", "weights", "x"])}}
                    for _ in range(rng.randrange(1, 7))]
        g.j["animations"] = [{"samplers": samplers, "channels": channels}]
        if rng.random() < 0.2:
            g.j["nodes"][1]["children"] = [0]  # a loop in the hierarchy
        if rng.random() < 0.2:
            g.j["animations"] = copy.deepcopy(g.j["animations"]) * 3 + [{}, {"channels": 5}]
        data = g.bytes()
        if rng.random() < 0.2:
            data = data[:len(data) - rng.randrange(1, 200)]  # the keys run past the end of the file
            data = data[:8] + (len(data)).to_bytes(4, "little") + data[12:]
        open(path, "wb").write(data)
        for opts in (["--obj", "--pose", "0.7"], ["--mesh", "--nodes"]):
            r = subprocess.run([exe, path, *opts], capture_output=True, timeout=60)
            assert r.returncode in (0, 1), f"crashed with {r.returncode:#x} on damaged GLB case {runs}"
            runs += 1
            loaded += r.returncode == 0
    print(f"damaged GLB animations: ok, {runs} runs without a crash, {loaded} of them loaded")


SKIN_FAULTS = ("skin", "joint", "weights", "bent vertex")  # what cpp14_test.exe says when a skin is not well formed


def well_formed(exe, path, what):
    """Whatever the file says, a skin that is handed out has to be usable: joints that exist, weights that add up
    to 1, bent vertices that are numbers. cpp14_test.exe checks that; its other complaints do not count here."""
    api = os.path.join(os.path.dirname(exe), "cpp14_test.exe")
    if not os.path.exists(api):
        return
    r = subprocess.run([api, path], capture_output=True, timeout=60)
    text = r.stdout.decode(errors="replace").lower()  # "keepSkin gives different meshes" counts too
    assert r.returncode in (0, 1) and not any(f in text for f in SKIN_FAULTS), f"{what}: {r.returncode:#x} {text}"


def damaged_skin(exe, tmp):
    """FBX skins with nonsense in them: weights that are not numbers, points and bones that do not exist, arrays
    of the wrong length, links that go nowhere. Anything goes except a crash, a hang or a skin that cannot be used."""
    import random
    path = os.path.join(tmp, "damaged_skin.fbx")
    rng = random.Random(23)
    odd = [0.0, 1.0, -1.0, 0.5, 1e30, -1e30, float("inf"), float("nan"), 1e-30]
    runs = skinned = 0
    for _ in range(150):
        root = Part("mesh", points=SQUARE, t=(1, 2, 3))
        bones = [Part(f"bone{i}", None if i == 0 else None, t=(i, 0, 0), r=(0, 0, 30 * i)) for i in range(rng.randrange(1, 7))]
        for i, b in enumerate(bones[1:], 1):
            b.parent = bones[rng.randrange(i)]
            if rng.random() < 0.5:
                b.animate("R", 2, [(0, 0), (1, 90)])
        top = scene([root, *bones])
        objects, links = top[1][2], top[2][2]
        geometry = next(o[1][0] for o in objects if o[0] == "Geometry")
        ids = {o[1][1].split(b"\0")[0].decode(): o[1][0] for o in objects if o[0] == "Model"}
        skin = 5000
        objects.append(("Deformer", [skin, b"\0\1Deformer", "Skin"], []))
        links.append(("C", ["OO", skin, geometry], []))
        damage = rng.random() < 0.8
        for i, b in enumerate(bones):
            n = rng.randrange(0, 5)
            points = rng.sample(range(4), n)
            weights = [rng.uniform(0.1, 1) for _ in points]
            matrix = [1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, -float(i), 0, 0, 1]
            if damage and rng.random() < 0.4:
                points = [rng.choice([0, 3, 4, -1, 2 ** 31 - 1, -2 ** 31]) for _ in range(rng.randrange(0, 9))]
            if damage and rng.random() < 0.4:
                weights = [rng.choice(odd) for _ in range(rng.randrange(0, 9))]
            if damage and rng.random() < 0.3:
                matrix = [rng.choice(odd) for _ in range(rng.choice([16, 16, 0, 7, 20]))]
            cluster = 5001 + i
            children = [("Indexes", [("i", points)], []), ("Weights", [("d", weights)], []), ("Transform", [("d", matrix)], []),
                        ("TransformLink", [("d", matrix)], [])]
            if damage and rng.random() < 0.2:
                del children[rng.randrange(len(children))]
            objects.append(("Deformer", [cluster, b"\0\1SubDeformer", "Cluster"], children))
            links.append(("C", ["OO", cluster, skin], []))
            if not (damage and rng.random() < 0.15):
                links.append(("C", ["OO", ids[b.name], cluster], []))
        if damage:
            for c in links:
                if rng.random() < 0.1:
                    c[1][rng.choice([1, 2])] = rng.choice([o[1][0] for o in objects] + [0, 999999])
        write_fbx(path, top)
        for opts in (["--obj", "--pose", "0.5"], ["--mesh", "--skin"]):
            r = subprocess.run([exe, path, *opts], capture_output=True, timeout=60)
            assert r.returncode in (0, 1), f"crashed with {r.returncode:#x} on damaged skin {runs}"
            runs += 1
            skinned += b"joints" in r.stdout
        well_formed(exe, path, f"damaged skin {runs}")
    assert skinned > 20, f"only {skinned} of the damaged skins were read at all"
    print(f"damaged skins: ok, {runs} runs without a crash, {skinned} with a skin")


def damaged_skin_glb(exe, tmp):
    """The same for GLB."""
    import random
    path = os.path.join(tmp, "damaged_skin.glb")
    rng = random.Random(29)
    odd = [0.0, 1.0, -1.0, 0.5, 1e30, float("inf"), float("nan")]
    identity = [1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    runs = skinned = 0
    for _ in range(150):
        g = glb_test.quad()
        count = rng.randrange(1, 6)
        g.j["nodes"] = [{"name": "mesh", "mesh": 0, "skin": 0}] + [{"name": f"bone{i}", "translation": [i, 0, 0]} for i in range(count)]
        for i in range(1, count):
            g.j["nodes"][1 + rng.randrange(i)].setdefault("children", []).append(1 + i)
        g.j["scenes"] = [{"nodes": [0, 1]}]
        damage = rng.random() < 0.8
        wrong = lambda chance: damage and rng.random() < chance
        joints = [[rng.randrange(count) for _ in range(4)] for _ in range(4)]
        weights = [[rng.uniform(0, 1) for _ in range(4)] for _ in range(4)]
        if wrong(0.3):
            joints = [[rng.choice([0, count, 255]) for _ in range(4)] for _ in range(rng.choice([4, 2, 9]))]
        if wrong(0.3):
            weights = [[rng.choice(odd) for _ in range(4)] for _ in range(rng.choice([4, 1, 7]))]
        attributes = g.j["meshes"][0]["primitives"][0]["attributes"]
        attributes["JOINTS_0"] = g.add(joints, "VEC4", rng.choice([5121, 5123]) if not wrong(0.1) else 5126)
        attributes["WEIGHTS_0"] = g.add(weights, "VEC4") if not wrong(0.1) else g.add([[1, 2]] * 4, "VEC2")
        if wrong(0.2):
            attributes["JOINTS_1"], attributes["WEIGHTS_1"] = attributes["JOINTS_0"], attributes["WEIGHTS_0"]
        if wrong(0.1):
            del attributes[rng.choice(["JOINTS_0", "WEIGHTS_0"])]
        inverse = [[rng.choice(odd) for _ in range(16)] if wrong(0.2) else identity for _ in range(count if not wrong(0.2) else rng.randrange(0, 9))]
        g.j["skins"] = [{"joints": [1 + i for i in range(count)], "inverseBindMatrices": g.add(inverse, "MAT4") if inverse else 99}]
        if wrong(0.2):
            g.j["skins"][0]["joints"] = [rng.choice([0, 1, count, 99, -1]) for _ in range(rng.randrange(0, 8))]
        if wrong(0.1):
            del g.j["skins"][0]["inverseBindMatrices"]
        if wrong(0.1):
            g.j["nodes"][0]["skin"] = rng.choice([1, -1, 99])
        if wrong(0.1):
            g.j["nodes"][count].setdefault("children", []).append(1)  # the bones form a loop
        if rng.random() < 0.5:
            t = g.add([0, 1], "SCALAR")
            g.j["animations"] = [{"samplers": [{"input": t, "output": g.add([[0, 0, 0, 1], [0, 0, 0.7071068, 0.7071068]], "VEC4")}],
                                  "channels": [{"sampler": 0, "target": {"node": rng.randrange(1, count + 1), "path": "rotation"}}]}]
        data = g.bytes()
        if wrong(0.15):
            data = data[:len(data) - rng.randrange(1, 120)]
            data = data[:8] + (len(data)).to_bytes(4, "little") + data[12:]
        open(path, "wb").write(data)
        for opts in (["--obj", "--pose", "0.5"], ["--mesh", "--skin"]):
            r = subprocess.run([exe, path, *opts], capture_output=True, timeout=60)
            assert r.returncode in (0, 1), f"crashed with {r.returncode:#x} on damaged GLB skin {runs}"
            runs += 1
            skinned += b"joints" in r.stdout
        well_formed(exe, path, f"damaged GLB skin {runs}")
    assert skinned > 20, f"only {skinned} of the damaged GLB skins were read at all"
    print(f"damaged GLB skins: ok, {runs} runs without a crash, {skinned} with a skin")


def blender(exe, reference):
    data = json.load(open(reference, encoding="utf-8"))
    for name in data["files"]:
        path = os.path.join(os.path.dirname(os.path.abspath(reference)), name)
        worst = 0.0
        tolerance = data.get("tolerances", {}).get(name, data["tolerance"])
        for frame in data["frames"]:
            meshes = dict()
            for mesh, tris in convert(exe, path, "--pose", repr(float(frame["seconds"]))):
                meshes.setdefault(mesh, []).extend(corner[0] for _, tri in tris for corner in tri)
            assert set(meshes) == set(frame["objects"]), (sorted(meshes), sorted(frame["objects"]))
            for mesh, points in frame["objects"].items():
                # Blender is Z up and right-handed: its (x, y, z) is our (x, z, y)
                want = [[p[0], p[2], p[1]] for p in points]
                for g in meshes[mesh]:
                    d = min(math.dist(g, w) for w in want)
                    worst = max(worst, d)
                    assert d < tolerance, f"{name}, {mesh} at frame {frame['frame']}: {g} is {d:.6f} m from the nearest Blender vertex"
                for w in want:
                    assert min(math.dist(g, w) for g in meshes[mesh]) < tolerance, f"{name}, {mesh} at frame {frame['frame']}: nothing at {w}"
        print(f"{name}: ok, {len(data['frames'])} frames, {len(data['frames'][0]['objects'])} objects, "
              f"largest distance from Blender {worst * 1000:.4f} mm")


def shader(view, reference):
    """A mesh that bends is bent by the viewer's shader. The same moment bent on the CPU and drawn as a still
    mesh has to give the same picture; the debug layer must stay quiet."""
    with open(reference, encoding="utf-8") as f:
        data = json.load(f)
    with tempfile.TemporaryDirectory() as tmp:
        for name in data["files"]:
            path = os.path.join(os.path.dirname(reference), name)
            if b"skin" not in subprocess.run([os.path.join(os.path.dirname(view), "dxmdump.exe"), path, "--mesh", "--skin"], capture_output=True, timeout=120).stdout:
                continue
            worst = 0
            for seconds in ("0", "0.5", "1.3", "1.9"):
                shots = []
                for opts in ((), ("--cpu-skin",)):
                    shot = os.path.join(tmp, "shot.bmp")
                    r = subprocess.run([view, path, "--shot", shot, "--time", seconds, "--debug", *opts], capture_output=True, timeout=120)
                    assert r.returncode == 0, f"{name} at {seconds} s {opts}: {r.stdout.decode(errors='replace')} {r.stderr.decode(errors='replace')}"
                    with open(shot, "rb") as f:
                        shots.append(f.read()[54:])
                gpu, cpu = shots
                assert sum(1 for i in range(0, len(gpu), 4) if gpu[i:i + 4] != gpu[:4]) > 1000, f"{name} at {seconds} s: nothing drawn"
                differing = sum(1 for i in range(0, len(gpu), 4) if gpu[i:i + 3] != cpu[i:i + 3])
                assert differing <= 20 and max(abs(a - b) for a, b in zip(gpu, cpu)) <= 2, f"{name} at {seconds} s: {differing} pixels differ between the shader and the CPU"
                worst = max(worst, differing)
            print(f"{name}: ok, the shader bends it as the CPU does, at most {worst} pixels apart")
            # Everything the panel can switch on, and the panel itself, without a complaint from the debug layer.
            shot, panel = os.path.join(tmp, "shot.bmp"), os.path.join(tmp, "panel.png")
            plain = subprocess.run([view, path, "--shot", shot, "--time", "1.3"], capture_output=True, timeout=120)
            assert plain.returncode == 0
            with open(shot, "rb") as f:
                before = f.read()
            for opts in (["--grid", "--bones"], ["--axes"], ["--wire", "--uv"], ["--no-texture", "--only", "0"]):
                r = subprocess.run([view, path, "--shot", shot, "--panel-shot", panel, "--time", "1.3", "--debug", *opts], capture_output=True, timeout=120)
                assert r.returncode == 0, f"{name} {opts}: {r.stdout.decode(errors='replace')} {r.stderr.decode(errors='replace')}"
                with open(shot, "rb") as f:
                    assert f.read() != before, f"{name}: {opts} changes nothing in the picture"
                assert os.path.getsize(panel) > 5000, f"{name}: the panel is empty"
            print(f"{name}: ok, grid, axes, skeleton, wireframe, UV squares and the panel are drawn")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    exe = os.path.abspath(sys.argv[1])
    with tempfile.TemporaryDirectory() as tmp:
        synthetic(exe, tmp)
        synthetic_glb(exe, tmp)
        damaged(exe, tmp)
        damaged_glb(exe, tmp)
        damaged_skin(exe, tmp)
        damaged_skin_glb(exe, tmp)
    for ref in (a for a in sys.argv[2:] if a != "--no-gpu"):
        blender(exe, ref)
        view = os.path.join(os.path.dirname(exe), "dxmview.exe")
        if "--no-gpu" in sys.argv[2:]:
            print(f"{os.path.basename(ref)}: shader skipped, --no-gpu")
        elif os.path.exists(view):
            shader(view, ref)
