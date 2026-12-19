"""Checks movable parts and their animations.

   animation_test.py <dxmdump.exe> [reference.json ...]

1. Synthetic files: a wheel on a moving car and similar cases. Where each vertex should be at a
   given time is worked out here, in the file's own space with the file's own angles, and compared
   with what dxmdump writes after dxm::Pose has placed the parts.
2. reference.json files, written by tests/blender_reference.py: where Blender itself puts every
   vertex of a scene at each frame, next to the FBX it exported from that scene.
"""
import json
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mesh_test import P, area_vector, close, convert, dot, geo, rot, write_fbx  # noqa: E402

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


def blender(exe, reference):
    data = json.load(open(reference, encoding="utf-8"))
    path = os.path.join(os.path.dirname(os.path.abspath(reference)), data["fbx"])
    worst = 0.0
    for frame in data["frames"]:
        meshes = dict()
        for name, tris in convert(exe, path, "--pose", repr(float(frame["seconds"]))):
            meshes.setdefault(name, []).extend(corner[0] for _, tri in tris for corner in tri)
        assert set(meshes) == set(frame["objects"]), (sorted(meshes), sorted(frame["objects"]))
        for name, points in frame["objects"].items():
            # Blender is Z up and right-handed: its (x, y, z) is our (x, z, y)
            want = [[p[0], p[2], p[1]] for p in points]
            for g in meshes[name]:
                d = min(math.dist(g, w) for w in want)
                worst = max(worst, d)
                assert d < data["tolerance"], f"{name} at frame {frame['frame']}: {g} is {d:.6f} m from the nearest Blender vertex"
            for w in want:
                assert min(math.dist(g, w) for g in meshes[name]) < data["tolerance"], f"{name} at frame {frame['frame']}: nothing at {w}"
    print(f"{os.path.basename(reference)}: ok, {len(data['frames'])} frames, {len(data['frames'][0]['objects'])} objects, "
          f"largest distance from Blender {worst * 1000:.4f} mm")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    exe = os.path.abspath(sys.argv[1])
    with tempfile.TemporaryDirectory() as tmp:
        synthetic(exe, tmp)
        damaged(exe, tmp)
    for ref in sys.argv[2:]:
        blender(exe, ref)
