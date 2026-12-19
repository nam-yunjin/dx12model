"""Checks dx12model's mesh conversion against an independent Python implementation.

    python -I tests/mesh_test.py build/dxmdump.exe [model.fbx ...]

1. Writes small synthetic FBX files that cover what the sample files do not:
   every mapping/reference mode, concave polygons, pivots, Z-up files, mirrored nodes.
2. For each given model, recomputes every polygon from the raw file and compares it
   with the triangles dx12model produced (positions, normals, UVs, winding, material).
"""
import math
import os
import struct
import subprocess
import sys
import tempfile
import zlib


def read_fbx(path):
    buf = open(path, "rb").read()
    wide = struct.unpack_from("<I", buf, 23)[0] >= 7500
    fmt = "<QQQB" if wide else "<IIIB"
    scalar = {"Y": "<h", "C": "<B", "I": "<i", "L": "<q", "F": "<f", "D": "<d"}
    array = {"f": "f", "d": "d", "l": "q", "i": "i", "b": "B"}

    def node(pos):
        end, count, _, nlen = struct.unpack_from(fmt, buf, pos)
        pos += struct.calcsize(fmt)
        if end == 0:
            return None, pos
        name = buf[pos:pos + nlen].decode()
        pos += nlen
        props = []
        for _ in range(count):
            t = chr(buf[pos])
            pos += 1
            if t in scalar:
                props.append(struct.unpack_from(scalar[t], buf, pos)[0])
                pos += struct.calcsize(scalar[t])
            elif t in "SR":
                n = struct.unpack_from("<I", buf, pos)[0]
                props.append(buf[pos + 4:pos + 4 + n])
                pos += 4 + n
            else:
                n, enc, size = struct.unpack_from("<III", buf, pos)
                raw = buf[pos + 12:pos + 12 + size]
                props.append(struct.unpack(f"<{n}{array[t]}", zlib.decompress(raw) if enc else raw))
                pos += 12 + size
        kids = []
        while pos < end:
            k, pos = node(pos)
            if k is None:
                break
            kids.append(k)
        return (name, props, kids), pos

    top, pos = [], 27
    while True:
        n, pos = node(pos)
        if n is None:
            return ("", [], top)
        top.append(n)


def write_fbx(path, top):
    def prop(v):
        if isinstance(v, str):
            v = v.encode()
        if isinstance(v, bytes):
            return b"S" + struct.pack("<I", len(v)) + v
        if isinstance(v, int):
            return b"L" + struct.pack("<q", v)
        if isinstance(v, float):
            return b"D" + struct.pack("<d", v)
        if isinstance(v, tuple):  # (type letter, values): the array types a plain list cannot name
            raw = struct.pack(f"<{len(v[1])}{'q' if v[0] == 'l' else v[0]}", *v[1])
            return v[0].encode() + struct.pack("<III", len(v[1]), 0, len(raw)) + raw
        t = "d" if isinstance(v[0], float) else "i"
        raw = struct.pack(f"<{len(v)}{t}", *v)
        z = zlib.compress(raw)
        return t.encode() + struct.pack("<III", len(v), 1, len(z)) + z

    def node(n, pos):
        name, props, kids = n
        body = b"".join(map(prop, props))
        head = 13 + len(name)
        out = b""
        for k in kids:
            out += node(k, pos + head + len(body) + len(out))
        if kids:
            out += bytes(13)
        return struct.pack("<IIIB", pos + head + len(body) + len(out), len(props), len(body), len(name)) + name.encode() + body + out

    data = b"Kaydara FBX Binary  \x00\x1a\x00" + struct.pack("<I", 7400)
    for n in top:
        data += node(n, len(data))
    open(path, "wb").write(data + bytes(13))


def child(n, name):
    return next((k for k in n[2] if k[0] == name), None)


def value(n, name):
    c = child(n, name)
    return c[1][0] if c else None


def p70(n, name, default):
    for p in (child(n, "Properties70") or ("", [], []))[2]:
        if p[1][0] == name.encode():
            v = p[1][4:]
            return v[0] if len(v) == 1 else v
    return default


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def unit(a):
    n = math.sqrt(dot(a, a))
    return [x / n for x in a] if n > 1e-30 else None


def rot(e):
    """Euler XYZ applied to a vector, X first."""
    def f(v):
        x, y, z = v
        a, b, c = (math.radians(d) for d in e)
        y, z = y * math.cos(a) - z * math.sin(a), y * math.sin(a) + z * math.cos(a)
        x, z = x * math.cos(b) + z * math.sin(b), -x * math.sin(b) + z * math.cos(b)
        x, y = x * math.cos(c) - y * math.sin(c), x * math.sin(c) + y * math.cos(c)
        return [x, y, z]
    return f


def convert(exe, path, *opts):
    r = subprocess.run([exe, path, "--obj", *opts], capture_output=True)
    assert r.returncode == 0, r.stderr
    v, vn, vt, tan, meshes = [], [], [], [], []
    for line in r.stdout.decode("utf-8", "replace").splitlines():
        k, _, rest = line.partition(" ")
        if k == "o":
            meshes.append((rest, []))
        elif k == "v":
            v.append([float(x) for x in rest.split()])
        elif k == "vn":
            vn.append([float(x) for x in rest.split()])
        elif k == "vt":
            vt.append([float(x) for x in rest.split()])
        elif k == "#":
            tan.append([float(x) for x in rest.split()[1:]])
        elif k == "usemtl":
            mtl = rest
        elif k == "f":
            ids = [int(c.split("/")[0]) - 1 for c in rest.split()]
            meshes[-1][1].append((mtl, [(v[i], vn[i], vt[i], tan[i]) for i in ids]))
    return meshes


def close(a, b, eps):
    return all(abs(x - y) <= eps for x, y in zip(a, b))


def P(name, *v):
    return ("P", [name, "", "", "", *v], [])


def scene(geometry, model_props=(), settings=(), materials=0):
    objs = [("Geometry", [1, b"g\0\1Geometry", "Mesh"], geometry),
            ("Model", [2, b"m\0\1Model", "Mesh"], [("Properties70", [], list(model_props))])]
    conns = [("C", ["OO", 2, 0], []), ("C", ["OO", 1, 2], [])]
    for i in range(materials):
        objs.append(("Material", [10 + i, f"mat{i}\0\1Material".encode(), ""], []))
        conns.append(("C", ["OO", 10 + i, 2], []))
    return [("GlobalSettings", [], [("Properties70", [], [P("UnitScaleFactor", 100.0), *settings])]),
            ("Objects", [], objs), ("Connections", [], conns)]


def layer(kind, values, mapping, ref, data, index=None):
    kids = [("MappingInformationType", [mapping], []), ("ReferenceInformationType", [ref], []), (values, [data], [])]
    if index:
        kids.append((values + ("sIndex" if values == "Normal" else "Index"), [index], []))
    return (kind, [0], kids)


QUADS = [[0.0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [2, 0, 0], [2, 1, 0]]


def geo(points, polys, *layers):
    idx = [i if k < len(p) - 1 else ~i for p in polys for k, i in enumerate(p)]
    return [("Vertices", [[float(c) for p in points for c in p]], []), ("PolygonVertexIndex", [idx], []), *layers]


def area_vector(tris):
    total = [0, 0, 0]
    for _, t in tris:
        c = cross(sub(t[1][0], t[0][0]), sub(t[2][0], t[0][0]))
        total = [a + b / 2 for a, b in zip(total, c)]
    return total


def synthetic(exe, tmp):
    path = os.path.join(tmp, "case.fbx")

    def run(*a, **k):
        write_fbx(path, scene(*a, **k))
        m = convert(exe, path)
        assert len(m) == 1, "expected one mesh"
        return m[0][1]

    polys = [[0, 1, 2, 3], [1, 4, 5, 2]]
    corners = [i for p in polys for i in p]
    uv = [[i / 8, i / 4] for i in range(6)]
    flat = [c for p in uv for c in p]
    per_corner = [c for i in corners for c in uv[i]]
    modes = {
        ("ByVertice", "Direct"): (flat, None), ("ByVertice", "IndexToDirect"): (flat, [0, 1, 2, 3, 4, 5]),
        ("ByPolygonVertex", "Direct"): (per_corner, None), ("ByPolygonVertex", "IndexToDirect"): (flat, corners),
    }
    for (mapping, ref), (data, index) in modes.items():
        tris = run(geo(QUADS, polys, layer("LayerElementUV", "UV", mapping, ref, data, index)))
        assert len(tris) == 4
        for _, t in tris:
            for pos, n, got, tan in t:
                i = next(i for i, q in enumerate(QUADS) if close([q[0], q[1], -q[2]], pos, 1e-6))
                assert close(got, [uv[i][0], 1 - uv[i][1]], 1e-6), (mapping, ref)
                assert close(n, [0, 0, -1], 1e-6), "generated normal must face the viewer"
        assert close(area_vector(tris), [0, 0, -2], 1e-6), "front faces must be clockwise"

    for mapping, mats, want in (("ByPolygon", [1, 0], [1, 1]), ("AllSame", [1], [0, 2])):
        g = geo(QUADS, polys, ("LayerElementMaterial", [0], [("MappingInformationType", [mapping], []), ("Materials", [mats], [])]))
        tris = run(g, materials=2)
        assert [sum(m == f"mat{i}" for m, _ in tris) // 2 for i in range(2)] == want, mapping

    ell = [[2, 2, 0], [0, 2, 0], [0, 0, 0], [1, 0, 0], [1, 1, 0], [2, 1, 0]]
    for shift in range(6):
        tris = run(geo(ell, [[(i + shift) % 6 for i in range(6)]]))
        areas = [cross(sub(t[1][0], t[0][0]), sub(t[2][0], t[0][0]))[2] / 2 for _, t in tris]
        assert len(tris) == 4 and all(a < 0 for a in areas) and abs(sum(areas) + 3) < 1e-6, areas
    dart = [[0, 0, 0], [2, 1, 0], [0, 2, 0], [0.5, 1, 0]]
    for shift in range(4):
        tris = run(geo(dart, [[(i + shift) % 4 for i in range(4)]]))
        areas = [cross(sub(t[1][0], t[0][0]), sub(t[2][0], t[0][0]))[2] / 2 for _, t in tris]
        assert all(a < 0 for a in areas) and abs(sum(areas) + 1.5) < 1e-6, areas

    tri = geo([[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2]])
    t = run(tri, [P("Lcl Rotation", 0.0, 0.0, 90.0), P("RotationPivot", 1.0, 0.0, 0.0)])[0][1]
    assert any(close(c[0], [1, -1, 0], 1e-6) for c in t) and any(close(c[0], [1, 0, 0], 1e-6) for c in t)
    # pre-rotation is applied after Lcl Rotation: X90 then Z90 takes +Y to +Z, which is -Z in the output
    t = run(tri, [P("Lcl Rotation", 90.0, 0.0, 0.0), P("PreRotation", 0.0, 0.0, 90.0)])[0][1]
    assert any(close(c[0], [0, 0, -1], 1e-6) for c in t) and any(close(c[0], [0, 1, 0], 1e-6) for c in t)
    tris = run(geo(QUADS, polys), [P("Lcl Scaling", -1.0, 1.0, 1.0)])
    assert close(area_vector(tris), [0, 0, -2], 1e-6) and close(tris[0][1][0][1], [0, 0, -1], 1e-6)
    zup = [P("UpAxis", 2), P("UpAxisSign", 1), P("FrontAxis", 1), P("FrontAxisSign", -1), P("CoordAxis", 0), P("CoordAxisSign", 1)]
    t = run(geo(QUADS, polys), settings=zup)
    assert close(area_vector(t), [0, 2, 0], 1e-6), "a floor in a Z-up file must face +Y"
    tris = run(geo(QUADS, [[0, 1, 2, 3], [0, 1, 99], [1, 4, 5, 2], [0, 0, 1]]))
    assert len(tris) == 4
    # Three points on a line, far from the origin and turned: after the transform they are no longer exactly on
    # a line, and the triangle still has to be recognised as having no area. Fixed in place or as a movable part.
    line = [[0.0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0.3, 0.1, 0.7], [0.6, 0.2, 1.4], [1.5, 0.5, 3.5]]
    far = [P("Lcl Translation", 123456.7, -98765.4, 55555.5), P("Lcl Rotation", 33.0, 17.0, 5.0), P("Lcl Scaling", 0.37, 0.37, 0.37)]
    write_fbx(path, scene(geo(line, [[0, 1, 2, 3], [4, 5, 6]]), model_props=far))
    for opts in ((), ("--nodes",)):
        m = convert(exe, path, *opts)
        assert len(m) == 1 and len(m[0][1]) == 2, f"a triangle without area was kept {opts}: {len(m[0][1])} triangles"
    print("synthetic cases: ok")


def check_model(exe, path, *opts):
    root = read_fbx(path)
    objects = {o[1][0]: o for o in child(root, "Objects")[2]}
    links = [c[1] for c in child(root, "Connections")[2] if c[1][0] == b"OO"]
    # a bone is also linked to the skin cluster that follows it, which is not its parent
    parent = {c[1]: c[2] for c in links if c[1] in objects and objects[c[1]][0] == "Model" and c[2] in objects and objects[c[2]][0] == "Model"}
    unit_scale = p70(child(root, "GlobalSettings"), "UnitScaleFactor", 1.0) * 0.01
    meshes = iter(convert(exe, path, "--keep-degenerate", *opts))
    total = polygons = agree = 0

    for mid, model in objects.items():
        geoms = [c[1] for c in links if c[2] == mid and objects[c[1]][0] == "Geometry"]
        if model[0] != "Model" or not geoms:
            continue
        chain, node = [], mid
        while node:
            o = objects[node]
            for name in ("PreRotation", "PostRotation", "RotationPivot", "ScalingPivot", "GeometricTranslation", "GeometricRotation"):
                assert not any(p70(o, name, (0, 0, 0))), "reference does not handle pivots"
            chain.append((rot(p70(o, "Lcl Rotation", (0, 0, 0))), p70(o, "Lcl Scaling", (1, 1, 1)), p70(o, "Lcl Translation", (0, 0, 0))))
            node = parent.get(node, 0)

        def to_world(p):
            for r, s, t in chain:
                p = [a + b for a, b in zip(r([a * b for a, b in zip(p, s)]), t)]
            return [p[0] * unit_scale, p[1] * unit_scale, -p[2] * unit_scale]

        def normal_to_world(n):
            for r, s, _ in chain:
                n = r([a / b for a, b in zip(n, s)])
            return unit([n[0], n[1], -n[2]])

        mirrored = math.prod(x for _, s, _ in chain for x in s) < 0
        g = objects[geoms[0]]
        raw = value(g, "Vertices")
        points = [to_world(raw[i:i + 3]) for i in range(0, len(raw), 3)]
        size = max(abs(c) for p in points for c in p)
        ln, lu, lm = (child(g, "LayerElement" + k) for k in ("Normal", "UV", "Material"))
        nv, ni = value(ln, "Normals"), value(ln, "NormalsIndex")
        normals = [normal_to_world(nv[i:i + 3]) for i in range(0, len(nv), 3)]
        uvv, uvi = (value(lu, "UV"), value(lu, "UVIndex")) if lu else (None, None)
        mats = value(lm, "Materials")
        names = [objects[c[1]][1][1].split(b"\0")[0].decode() for c in links if c[2] == mid and objects[c[1]][0] == "Material"]

        by_mat, face = {}, []
        count = 0
        for c, i in enumerate(value(g, "PolygonVertexIndex")):
            uv = (uvv[uvi[c] * 2], 1 - uvv[uvi[c] * 2 + 1]) if lu else (0, 0)
            face.append((points[~i if i < 0 else i], normals[ni[c]], uv))
            if i < 0:
                by_mat.setdefault(mats[count] if len(mats) > 1 else mats[0], []).append(face)
                face = []
                count += 1
        polygons += count

        name, tris = next(meshes)
        assert name == model[1][1].split(b"\0")[0].decode(), name
        pos = 0
        for m in sorted(by_mat):
            for face in by_mat[m]:
                part = tris[pos:pos + len(face) - 2]
                pos += len(face) - 2
                used = set()
                for mtl, t in part:
                    assert mtl == names[m], (mtl, names[m])
                    for p, n, uv, tan in t:
                        hit = [k for k, f in enumerate(face) if close(p, f[0], size * 1e-6) and close(uv, f[2], 1e-5) and (f[1] is None or close(n, f[1], 1e-5))]
                        assert hit, f"triangle corner {p} {n} {uv} not in its polygon"
                        used.update(hit)
                        assert abs(dot(n, n) - 1) < 1e-4 and abs(dot(tan[:3], tan[:3]) - 1) < 1e-4 and abs(dot(n, tan[:3])) < 1e-4
                        assert abs(tan[3]) == 1
                    fn = unit(cross(sub(t[1][0], t[0][0]), sub(t[2][0], t[0][0])))
                    total += 1
                    agree += fn is None or dot(fn, [sum(c[1][k] for c in t) for k in range(3)]) > 0
                assert len(used) == len(face), "polygon corner lost in triangulation"
                # signed area is the same for any triangulation; D3D order is the reverse of FBX order
                want = [0, 0, 0]
                for k in range(1, len(face) - 1):
                    c = cross(sub(face[k][0], face[0][0]), sub(face[k + 1][0], face[0][0]))
                    want = [a + b / 2 * (1 if mirrored else -1) for a, b in zip(want, c)]
                scale = max(math.dist(face[0][0], f[0]) for f in face)
                assert close(area_vector(part), want, 1e-5 * scale * size + 1e-12), (area_vector(part), want)
        assert pos == len(tris), "extra triangles"
    assert next(meshes, None) is None, "extra meshes"
    print(f"{os.path.basename(path)}{' ' + ' '.join(opts) if opts else ''}: ok, {polygons} polygons, {total} triangles, "
          f"{100 * agree / total:.2f}% face the same way as their normals")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    exe = os.path.abspath(sys.argv[1])
    with tempfile.TemporaryDirectory() as tmp:
        synthetic(exe, tmp)
    for p in sys.argv[2:]:
        check_model(exe, p)
        # as movable parts put back where they rest, the model must be the same one
        check_model(exe, p, "--pose", "rest")
