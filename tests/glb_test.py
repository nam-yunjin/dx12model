"""Checks dx12model's GLB loading against an independent Python implementation.

    python -I tests/glb_test.py build/dxmdump.exe [model.glb ...]

1. Small GLB files written here: index and component types, strips, node transforms, skins, textures,
   unsupported features, and hundreds of damaged files. Rendering checks use dxmview.exe next to dxmdump.exe.
2. For each given model, recomputes every triangle from the raw file and compares it with the output.
"""
import json
import math
import os
import random
import struct
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mesh_test import close, convert, cross, dot, sub, unit  # noqa: E402
from texture_test import BLUE, GREEN, GREY, RED, Frame, lit, png  # noqa: E402

CODES = {5120: "b", 5121: "B", 5122: "h", 5123: "H", 5125: "I", 5126: "f"}
SIZES = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
IDENTITY = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


class Glb:
    def __init__(self):
        self.bin, self.buffer = b"", {}
        self.j = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0, "name": "n"}],
                  "meshes": [], "accessors": [], "bufferViews": []}

    def view(self, data, **extra):
        self.bin += bytes(-len(self.bin) % 4)
        self.j["bufferViews"].append({"buffer": 0, "byteOffset": len(self.bin), "byteLength": len(data), **extra})
        self.bin += data
        return len(self.j["bufferViews"]) - 1

    def add(self, rows, kind="VEC3", component=5126, normalized=False, gap=0):
        fmt = f"<{SIZES[kind]}{CODES[component]}"
        data = b"".join(struct.pack(fmt, *(r if isinstance(r, (list, tuple)) else [r])) + b"\xee" * gap for r in rows)
        stride = {"byteStride": struct.calcsize(fmt) + gap} if gap else {}
        a = {"bufferView": self.view(data, **stride), "componentType": component, "count": len(rows), "type": kind}
        if normalized:
            a["normalized"] = True
        self.j["accessors"].append(a)
        return len(self.j["accessors"]) - 1

    def mesh(self, *primitives):
        self.j["meshes"].append({"primitives": list(primitives)})
        return self

    def bytes(self):
        self.bin += bytes(-len(self.bin) % 4)
        self.j["buffers"] = [{"byteLength": len(self.bin), **self.buffer}]
        text = json.dumps(self.j).encode()
        text += b" " * (-len(text) % 4)
        body = struct.pack("<II", len(text), 0x4E4F534A) + text + struct.pack("<II", len(self.bin), 0x004E4942) + self.bin
        return struct.pack("<III", 0x46546C67, 2, 12 + len(body)) + body


QUAD = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]
QUAD_UV = [[0, 1], [1, 1], [1, 0], [0, 0]]
INDICES = [0, 1, 2, 0, 2, 3]


def quad(index_type=5123, uv=True, normal=True, **node):
    g = Glb()
    attributes = {"POSITION": g.add(QUAD)}
    if normal:
        attributes["NORMAL"] = g.add([[0, 0, 1]] * 4)
    if uv:
        attributes["TEXCOORD_0"] = g.add(QUAD_UV, "VEC2")
    g.mesh({"attributes": attributes, "indices": g.add(INDICES, "SCALAR", index_type)})
    g.j["nodes"][0].update(node)
    return g


def area(tris):
    total = [0, 0, 0]
    for _, t in tris:
        total = [a + b / 2 for a, b in zip(total, cross(sub(t[1][0], t[0][0]), sub(t[2][0], t[0][0])))]
    return total


def corners(tris):
    return sorted({tuple(round(x, 5) + 0.0 for x in c[0]) for _, t in tris for c in t})


def synthetic(exe, tmp):
    path = os.path.join(tmp, "case.glb")

    def run(g):
        open(path, "wb").write(g.bytes())
        return convert(exe, path)

    def tris(g):
        m = run(g)
        assert len(m) == 1, f"expected one mesh, got {len(m)}"
        return m[0][1]

    def text(data):
        open(path, "wb").write(data if isinstance(data, bytes) else data.bytes())
        r = subprocess.run([exe, path, "--mesh"], capture_output=True, timeout=60)
        return r.returncode, (r.stdout + r.stderr).decode("utf-8", "replace")

    flipped = sorted((float(x), float(y), 0.0) for x, y, _ in QUAD)
    for kind in (5121, 5123, 5125):
        t = tris(quad(kind))
        assert len(t) == 2 and corners(t) == flipped and close(area(t), [0, 0, -1], 1e-6), "must face the viewer, clockwise"
        for _, tri in t:
            for p, n, uv, tan in tri:
                assert close(n, [0, 0, -1], 1e-6) and close(uv, [p[0], 1 - p[1]], 1e-6) and close(tan, [1, 0, 0, tan[3]], 1e-6)
    flat = tris(quad(normal=False))
    assert all(close(c[1], [0, 0, -1], 1e-6) for _, t in flat for c in t), "generated normals"

    for mode, order in ((4, INDICES), (5, [0, 1, 3, 2]), (6, [0, 1, 2, 3])):
        for indexed in (False, True):
            g = Glb()
            points = QUAD if indexed else [QUAD[i] for i in order]
            p = {"attributes": {"POSITION": g.add(points, gap=4)}, "mode": mode}
            if indexed:
                p["indices"] = g.add(order, "SCALAR", 5121)
            t = tris(g.mesh(p))
            assert len(t) == 2 and corners(t) == flipped and close(area(t), [0, 0, -1], 1e-6), (mode, indexed)
    for component, top in ((5121, 255), (5123, 65535)):
        g = Glb()
        a = {"POSITION": g.add(QUAD, component=5122, gap=2), "NORMAL": g.add([[0, 0, 127]] * 4, component=5120, normalized=True, gap=1),
             "TEXCOORD_0": g.add([[u * top, v * top] for u, v in QUAD_UV], "VEC2", component, True)}
        t = tris(g.mesh({"attributes": a, "indices": g.add(INDICES, "SCALAR", 5123)}))
        assert all(close(c[2], [c[0][0], 1 - c[0][1]], 1e-5) and close(c[1], [0, 0, -1], 1e-5) for _, tri in t for c in tri), component

    h = math.sqrt(0.5)
    g = quad()
    g.j["nodes"] = [{"children": [1], "translation": [10, 0, 0], "rotation": [0, h, 0, h]}, {"mesh": 0, "scale": [2, 1, 1]}]
    t = tris(g)
    assert corners(t) == [(10, 0, 0), (10, 0, 2), (10, 1, 0), (10, 1, 2)] and close(area(t), [2, 0, 0], 1e-5), (corners(t), area(t))
    m = tris(quad(matrix=[0, 0, -2, 0, 0, 1, 0, 0, 1, 0, 0, 0, 10, 0, 0, 1]))
    assert corners(m) == corners(t) and close(area(m), area(t), 1e-5)
    t = tris(quad(scale=[-1, 1, 1]))
    assert close(area(t), [0, 0, -1], 1e-6) and close(t[0][1][0][1], [0, 0, -1], 1e-6), "mirrored node must still face outward"
    g = quad()
    g.j["nodes"] = [{"mesh": 0}, {"mesh": 0}, {"mesh": 0}]
    g.j["scenes"] = [{"nodes": [0]}, {"nodes": [0, 1]}]
    g.j["scene"] = 1
    assert len(run(g)) == 2, "only nodes of the default scene are drawn"

    g = quad(translation=[99, 0, 0], skin=0)
    a = g.j["meshes"][0]["primitives"][0]["attributes"]
    a["JOINTS_0"] = g.add([[0, 1, 0, 0]] * 4, "VEC4", 5121)
    a["WEIGHTS_0"] = g.add([[1, 0, 0, 0], [1, 0, 0, 0], [0, 1, 0, 0], [.5, .5, 0, 0]], "VEC4")
    bind = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, -5, 0, 0, 1]
    g.j["nodes"] += [{"translation": [5, 0, 0], "children": [2]}, {"translation": [0, 2, 0]}]
    g.j["skins"] = [{"joints": [1, 2], "inverseBindMatrices": g.add([bind, bind], "MAT4")}]
    t = tris(g)
    assert corners(t) == [(0, 0, 0), (0, 2, 0), (1, 0, 0), (1, 3, 0)], corners(t)

    g = quad()
    p = g.j["meshes"][0]["primitives"][0]
    g.j["materials"] = [{"name": "A"}, {"name": "B"}]
    g.j["meshes"][0]["primitives"] = [{**p, "material": 0}, {**p, "material": 1}, {**p, "material": 0}]
    assert [m for m, _ in tris(g)] == ["A"] * 4 + ["B"] * 2 and "6 in 2 draw calls" in text(g)[1]

    def broken(change):
        g = quad()
        change(g.j, g.j["meshes"][0]["primitives"][0])
        return text(g)
    for what, change, message in (
            ("draco", lambda j, p: p.update(extensions={"KHR_draco_mesh_compression": {}}), "Draco-compressed part skipped"),
            ("sparse", lambda j, p: j["accessors"][0].update(sparse={"count": 1}), "unsupported or damaged vertex data"),
            ("range", lambda j, p: j["accessors"][0].update(count=5), "unsupported or damaged vertex data"),
            ("negative", lambda j, p: j["accessors"][0].update(byteOffset=-4, count=4000000000), "unsupported or damaged vertex data"),
            ("lines", lambda j, p: p.update(mode=1), "points and lines skipped"),
            ("flat node", lambda j, p: j["nodes"][0].update(scale=[0, 0, 0]), "singular"),
            ("points", lambda j, p: p.update(mode=0), "points and lines skipped")):
        code, out = broken(change)
        assert code == 0 and message in out, (what, code, out)
    g = quad()
    g.buffer = {"uri": "other.bin"}
    assert "unsupported or damaged vertex data" in text(g)[1], "vertex data outside the GLB"
    code, out = broken(lambda j, p: j.update(extensionsRequired=["KHR_draco_mesh_compression"]))
    assert code == 1 and "KHR_draco_mesh_compression" in out, out
    g = quad()
    g.j["nodes"] = [{"mesh": 0, "children": [1]}, {"children": [0]}]
    assert text(g)[0] == 0, "cyclic hierarchy"
    g = quad(name="한글 \U0001F697 \"이름\"")
    assert run(g)[0][0] == "한글 \U0001F697 \"이름\""
    data = quad().bytes()
    assert text(data[:40])[0] == 1 and text(b"glTF")[0] == 1 and text(data[:4] + struct.pack("<I", 1) + data[8:])[0] == 1
    print("synthetic cases: ok")


def rendering(view, tmp):
    """The picture from texture_test on a GLB square, plus tint, sharing and double-sided materials."""
    path, shot = os.path.join(tmp, "view.glb"), os.path.join(tmp, "view.bmp")

    def run(g, *opts):
        open(path, "wb").write(g.bytes())
        r = subprocess.run([view, path, "--shot", shot, "--yaw", "0", "--pitch", "0", "--debug", *opts], capture_output=True, timeout=120)
        assert r.returncode == 0, r
        return Frame(shot)

    def textured(embedded=True, info=None, **material):
        g = quad()
        g.j["meshes"][0]["primitives"][0]["material"] = 0
        g.j["materials"] = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0, **(info or {})}, **material}}]
        g.j["textures"] = [{"source": 0}]
        g.j["images"] = [{"bufferView": g.view(png()), "mimeType": "image/png"} if embedded else {"uri": "my%20%ED%8C%8C%EC%9D%BC.png"}]
        return g

    def expect(frame, colours, what, scale=(1, 1, 1)):
        for (dx, dy), c in zip(((-.15, -.15), (.15, -.15), (-.15, .15), (.15, .15)), colours):
            want = [v * s ** (1 / 2.2) for v, s in zip(lit(c), scale)]
            assert all(abs(a - b) <= 2 for a, b in zip(frame.at(dx, dy), want)), (what, frame.at(dx, dy), want)

    expect(run(textured()), (RED, GREEN, BLUE, GREY), "embedded")
    open(os.path.join(tmp, "my 파일.png"), "wb").write(png())
    expect(run(textured(False)), (RED, GREEN, BLUE, GREY), "external, percent-encoded name")
    expect(run(textured(baseColorFactor=[.5, .25, 1, 1])), (RED, GREEN, BLUE, GREY), "tint", (.5, .25, 1))
    moved = {"extensions": {"KHR_texture_transform": {"offset": [0.5, 0]}}}
    expect(run(textured(info=moved)), (GREEN, RED, GREY, BLUE), "texture offset")
    turned = {"extensions": {"KHR_texture_transform": {"offset": [0, 1], "rotation": math.pi / 2}}}  # u' = v, v' = 1 - u
    expect(run(textured(info=turned)), (BLUE, RED, GREY, GREEN), "texture rotation")

    back = textured()
    sky = run(back, "--yaw", "180").at(.1, .1)
    back.j["materials"][0]["doubleSided"] = True
    assert run(back, "--yaw", "180").at(.1, .1) != sky, "double-sided back face must be visible"
    back.j["materials"][0]["doubleSided"] = False
    assert run(back, "--yaw", "180").at(.1, .1) == sky

    def faded(mode, **extra):
        g = textured(baseColorFactor=[1, 1, 1, 0.4])
        g.j["materials"][0].update(alphaMode=mode, **extra)
        return run(g)
    expect(faded("OPAQUE"), (RED, GREEN, BLUE, GREY), "OPAQUE ignores alpha")
    expect(faded("MASK", alphaCutoff=0.3), (RED, GREEN, BLUE, GREY), "MASK above the cutoff")
    assert faded("MASK").at(.15, .15) == sky, "MASK below the default cutoff of 0.5"
    got, want = faded("BLEND").at(.15, .15), [0.4 * a + 0.6 * b for a, b in zip(lit(GREY), sky)]
    assert all(abs(a - b) <= 2 for a, b in zip(got, want)), ("BLEND", got, want)
    print("rendering: ok")


def damaged(exe, tmp):
    g = quad(skin=0)
    a = g.j["meshes"][0]["primitives"][0]["attributes"]
    a["JOINTS_0"] = g.add([[0, 0, 0, 0]] * 4, "VEC4", 5121)
    a["WEIGHTS_0"] = g.add([[1, 0, 0, 0]] * 4, "VEC4")
    g.j["skins"] = [{"joints": [0], "inverseBindMatrices": g.add([[r == c for c in range(4) for r in range(4)]], "MAT4")}]
    g.j["materials"] = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}]
    g.j["meshes"][0]["primitives"][0]["material"] = 0
    g.j["textures"], g.j["images"] = [{"source": 0}], [{"bufferView": g.view(png()), "mimeType": "image/png"}]
    good = g.bytes()
    rng = random.Random(1)
    json_end = 20 + struct.unpack_from("<I", good, 12)[0]

    def case(i):
        data = bytearray(good)
        if i % 4 == 0:
            data = data[:rng_cuts[i]]
            struct.pack_into("<I", data, 8, len(data)) if len(data) >= 12 else None
        else:
            for pos, byte in changes[i]:
                data[pos] = byte
        path = os.path.join(tmp, f"bad{i}.glb")
        open(path, "wb").write(data)
        code = subprocess.run([exe, path, "--mesh"], capture_output=True, timeout=60).returncode
        assert code in (0, 1), f"case {i} crashed with {code:#x}"
        os.remove(path)
        return code

    count = 800
    rng_cuts = [rng.randrange(1, len(good)) for _ in range(count)]
    digits = [i for i in range(20, json_end) if 48 <= good[i] < 58]
    changes = [[(rng.choice(digits), rng.choice(b"0123456789-")) for _ in range(rng.randrange(1, 4))] if i % 4 < 3
               else [(rng.randrange(12, len(good)), rng.randrange(256)) for _ in range(6)] for i in range(count)]
    with ThreadPoolExecutor(6) as pool:
        codes = list(pool.map(case, range(count)))
    print(f"damaged files: ok, {codes.count(1)} rejected and {codes.count(0)} loaded without a crash")


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def local(n):
    if "matrix" in n:
        return [[n["matrix"][c * 4 + r] for c in range(4)] for r in range(4)]
    x, y, z, w = n.get("rotation", (0, 0, 0, 1))
    s, t = n.get("scale", (1, 1, 1)), n.get("translation", (0, 0, 0))

    def turn(v):  # q * v * q^-1, written as v + 2w(q x v) + 2 q x (q x v)
        a = cross([x, y, z], v)
        b = cross([x, y, z], a)
        return [v[i] + 2 * (w * a[i] + b[i]) for i in range(3)]
    axes = [turn([s[0], 0, 0]), turn([0, s[1], 0]), turn([0, 0, s[2]])]
    return [[axes[0][r], axes[1][r], axes[2][r], t[r]] for r in range(3)] + [[0, 0, 0, 1]]


def check_model(exe, path, *opts):
    buf = open(path, "rb").read()
    n = struct.unpack_from("<I", buf, 12)[0]
    j = json.loads(buf[20:20 + n])
    data = buf[28 + n:]

    def read(i):
        a = j["accessors"][i]
        v = j["bufferViews"][a["bufferView"]]
        fmt = f"<{SIZES[a['type']]}{CODES[a['componentType']]}"
        start, step = v.get("byteOffset", 0) + a.get("byteOffset", 0), v.get("byteStride", struct.calcsize(fmt))
        top = {5121: 255, 5123: 65535}.get(a["componentType"]) if a.get("normalized") else None
        rows = [struct.unpack_from(fmt, data, start + k * step) for k in range(a["count"])]
        return [[x / top for x in r] for r in rows] if top else rows

    nodes, world, order = j["nodes"], {}, []

    def walk(i, parent):
        world[i] = mul(parent, local(nodes[i]))
        order.append(i)
        for c in nodes[i].get("children", []):
            walk(c, world[i])
    sys.setrecursionlimit(10000)
    for r in j["scenes"][j.get("scene", 0)]["nodes"]:
        walk(r, IDENTITY)

    def det3(m):
        return dot(cross([m[r][0] for r in range(3)], [m[r][1] for r in range(3)]), [m[r][2] for r in range(3)])

    def normal_of(m, v):
        c = [[m[r][k] for r in range(3)] for k in range(3)]
        cof = [cross(c[1], c[2]), cross(c[2], c[0]), cross(c[0], c[1])]
        r = unit([sum(cof[k][i] * v[k] for k in range(3)) for i in range(3)])
        return r and [x * (1 if det3(m) > 0 else -1) for x in (r[0], r[1], -r[2])]

    out, total, skinned = iter(convert(exe, path, "--keep-degenerate", *opts)), 0, 0
    for i in order:
        node = nodes[i]
        if "mesh" not in node:
            continue
        skin = None
        if "skin" in node:
            s = j["skins"][node["skin"]]
            inverse = read(s["inverseBindMatrices"])
            skin = [mul(world[b], [[m[c * 4 + r] for c in range(4)] for r in range(4)]) for b, m in zip(s["joints"], inverse)]
            skinned += 1
        mirrored = det3(skin[0] if skin else world[i]) < 0
        want = {}
        for p in j["meshes"][node["mesh"]]["primitives"]:
            a = p["attributes"]
            assert p.get("mode", 4) == 4, "reference handles triangle lists only"
            pos, nor = read(a["POSITION"]), read(a["NORMAL"])
            uv = read(a["TEXCOORD_0"]) if "TEXCOORD_0" in a else [(0, 0)] * len(pos)
            joints, weights = (read(a["JOINTS_0"]), read(a["WEIGHTS_0"])) if skin else (None, None)
            verts = []
            for k, v in enumerate(pos):
                m = world[i]
                if skin:
                    w = sum(weights[k])
                    m = [[sum(weights[k][q] / w * skin[joints[k][q]][r][c] for q in range(4)) for c in range(4)] for r in range(4)]
                q = [sum(m[r][c] * v[c] for c in range(3)) + m[r][3] for r in range(3)]
                verts.append(([q[0], q[1], -q[2]], normal_of(m, nor[k]), uv[k]))
            idx = [x[0] for x in read(p["indices"])] if "indices" in p else range(len(pos))
            for t in range(0, len(idx) - 2, 3):
                tri = [verts[idx[t]], verts[idx[t + 1]], verts[idx[t + 2]]]
                want.setdefault(p.get("material"), []).append(tri if mirrored else [tri[0], tri[2], tri[1]])
        want = [t for part in want.values() for t in part]
        name, got = next(out)
        assert name == (node.get("name") or j["meshes"][node["mesh"]].get("name") or f"mesh {node['mesh']}"), name
        assert len(got) == len(want), (name, len(got), len(want))
        size = max(1e-9, max(abs(x) for t in want for c in t for x in c[0]))
        for (_, g), w in zip(got, want):
            for (gp, gn, gu, _), (wp, wn, wu) in zip(g, w):
                assert close(gp, wp, size * 2e-6) and close(gu, wu, 1e-4 * max(1, *map(abs, wu))), (name, gp, wp, gu, wu)
                assert wn is None or close(gn, wn, 1e-3), (name, gn, wn)
        total += len(got)
    assert next(out, None) is None, "extra meshes"
    print(f"{os.path.basename(path)}: ok, {total} triangles" + (f", {skinned} skinned meshes" if skinned else ""))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    exe = os.path.abspath(sys.argv[1])
    models = [p for p in sys.argv[2:] if p != "--no-gpu"]
    with tempfile.TemporaryDirectory() as tmp:
        synthetic(exe, tmp)
        if "--no-gpu" in sys.argv[2:]:
            print("rendering: skipped, --no-gpu")
        else:
            rendering(os.path.join(os.path.dirname(exe), "dxmview.exe"), tmp)
        damaged(exe, tmp)
    for p in models:
        check_model(exe, p)
        check_model(exe, p, "--pose", "rest")  # as movable parts put back where they rest
