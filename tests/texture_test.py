"""Checks dx12model's textures from file to screen.

    python -I tests/texture_test.py build/dxmview.exe [folder with .dds files]

Draws a square with known images and compares pixels of the rendered frame with values computed here:
orientation, sRGB, every file format, embedded images, file lookup, mip levels, damaged files and transparency.
With a folder, additionally uploads every .dds in it.
"""
import math
import os
import struct
import subprocess
import sys
import tempfile
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mesh_test import QUADS, geo, layer, scene, write_fbx  # noqa: E402

RED, GREEN, BLUE, GREY = (200, 30, 30), (30, 200, 30), (30, 30, 200), (128, 128, 128)
N = 8


def picture(x, y):
    """Top left red, top right green, bottom left blue, bottom right grey."""
    return ((RED, GREEN), (BLUE, GREY))[y >= N // 2][x >= N // 2]


def cut(x):
    """Alpha of the pictures used for transparency: the left half is see-through."""
    return 0 if x < N // 2 else 255


def png(alpha=None):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    rows = b"".join(b"\0" + bytes(c for x in range(N) for c in picture(x, y) + ((alpha(x),) if alpha else ())) for y in range(N))
    head = struct.pack(">IIBBBBB", N, N, 8, 6 if alpha else 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b"")


def tga(bytes_per_pixel=3, rle=False, top_down=False, alpha=lambda x: 255):
    out = struct.pack("<BBBHHBHHHHBB", 0, 0, 10 if rle else 2, 0, 0, 0, 0, 0, N, N, bytes_per_pixel * 8,
                      (0x20 if top_down else 0) | (8 if bytes_per_pixel == 4 else 0))
    for y in range(N) if top_down else reversed(range(N)):
        row = [bytes(reversed(picture(x, y))) + bytes([alpha(x)]) * (bytes_per_pixel - 3) for x in range(N)]
        if rle:
            out += bytes([0x80 | (N // 2 - 1)]) + row[0] + bytes([N // 2 - 1]) + b"".join(row[N // 2:])
        else:
            out += b"".join(row)
    return out


def dds(width, height, levels, pixel_format, extra=b""):
    head = struct.pack("<7I", 124, 0x1007, height, width, 0, 0, len(levels)) + bytes(44) + pixel_format + struct.pack("<5I", 0x1000, 0, 0, 0, 0)
    return b"DDS " + head + extra + b"".join(levels)


def fourcc(cc):
    return struct.pack("<2I4s5I", 32, 4, cc, 0, 0, 0, 0, 0)


BGRA = struct.pack("<8I", 32, 0x41, 0, 32, 0xFF0000, 0xFF00, 0xFF, 0xFF000000)


BLOCKS = ((RED, 0), (GREEN, N // 2), (BLUE, 0), (GREY, N // 2))  # colour and x of the four 4x4 blocks of the picture


def bc1(alpha=None):
    def block(c, x):
        v = round(c[0] * 31 / 255) << 11 | round(c[1] * 63 / 255) << 5 | round(c[2] * 31 / 255)
        return struct.pack("<HHI", v, v, 0 if not alpha or alpha(x) else 0xFFFFFFFF)  # equal colours: index 3 is transparent
    return b"".join(block(c, x) for c, x in BLOCKS)


def bc3(alpha):
    return b"".join(bytes([alpha(x), alpha(x)]) + bytes(6) + bc1()[i * 8:i * 8 + 8] for i, (_, x) in enumerate(BLOCKS))


def bc7(alpha):
    """Mode 6 blocks of one colour: 7 bits per channel for each end point, then one shared low bit."""
    out = b""
    for c, x in BLOCKS:
        low = alpha(x) & 1
        block = 1 << 6 | low << 63 | low << 64
        for i, v in enumerate((*c, alpha(x))):
            block |= (v >> 1) << (7 + 14 * i) | (v >> 1) << (14 + 14 * i)
        out += block.to_bytes(16, "little")
    return out


def bgra(alpha=lambda x: 255):
    return b"".join(bytes(reversed(picture(x, y))) + bytes([alpha(x)]) for y in range(N) for x in range(N))


def lit(c):
    """What dxmview shows for an sRGB texel on a surface facing the camera."""
    sun = 0.5 / math.sqrt(0.4 ** 2 + 0.8 ** 2 + 0.5 ** 2) * 0.65
    out = []
    for v, ambient in zip(c, (0.32, 0.335, 0.39)):
        v /= 255
        v = v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4
        out.append(255 * min(1, v * (ambient + sun)) ** (1 / 2.2))
    return out


class Frame:
    def __init__(self, path):
        data = open(path, "rb").read()
        self.start = struct.unpack_from("<I", data, 10)[0]
        self.w, h = struct.unpack_from("<ii", data, 18)
        self.h = abs(h)
        self.data = data

    def at(self, dx, dy):
        x, y = int(self.w / 2 + dx * self.h), int(self.h / 2 + dy * self.h)
        i = self.start + (y * self.w + x) * 4
        return tuple(reversed(self.data[i:i + 3]))


def square(textures, tile=1.0, material_of_texture=None):
    """One quad; textures is a list of (id, RelativeFilename, embedded bytes or None)."""
    uv = [[0.0, 0.0], [tile, 0.0], [tile, tile], [0.0, tile]]
    count = max(1, len(textures))
    top = scene(geo(QUADS[:4], [[0, 1, 2, 3]], layer("LayerElementUV", "UV", "ByPolygonVertex", "Direct", [c for p in uv for c in p])), materials=count)
    objects, links = top[1][2], top[2][2]
    for i, (tid, name, content) in enumerate(textures):
        objects.append(("Texture", [tid, b"t\0\1Texture", ""], [("FileName", ["Z:\\artist\\" + name], []), ("RelativeFilename", [name], [])]))
        links.append(("C", ["OP", tid, 10 + i, "DiffuseColor"], []))
        if content is not None:
            objects.append(("Video", [tid + 500, b"v\0\1Video", "Clip"], [("Content", [content], [])]))
            links.append(("C", ["OO", tid + 500, tid], []))
    return top


def main(exe, dds_dir):
    with tempfile.TemporaryDirectory() as tmp:
        model, shot = os.path.join(tmp, "case.fbx"), os.path.join(tmp, "shot.bmp")

        def run(top, *opts):
            write_fbx(model, top)
            r = subprocess.run([exe, model, "--shot", shot, "--yaw", "0", "--pitch", "0", "--debug", *opts], capture_output=True, timeout=120)
            text = (r.stdout + r.stderr).decode("utf-8", "replace")
            assert r.returncode == 0, text
            return Frame(shot), text

        def expect_picture(frame, what, eps=2):
            for dx, dy, c in ((-.15, -.15, RED), (.15, -.15, GREEN), (-.15, .15, BLUE), (.15, .15, GREY)):
                got, want = frame.at(dx, dy), lit(c)
                assert all(abs(a - b) <= eps for a, b in zip(got, want)), f"{what}: {got} instead of {[round(v) for v in want]}"

        def put(name, data):
            path = os.path.join(tmp, name)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            open(path, "wb").write(data)
            return path

        dx10 = struct.pack("<5I", 72, 3, 0, 1, 0)
        formats = {
            "a.png": png(), "a24.tga": tga(), "a32.tga": tga(4), "rle.tga": tga(rle=True), "rle32.tga": tga(4, True, True), "top.tga": tga(top_down=True),
            "bc1.dds": dds(N, N, [bc1()], fourcc(b"DXT1")), "dx10.dds": dds(N, N, [bc1()], fourcc(b"DX10"), dx10), "bgra.dds": dds(N, N, [bgra()], BGRA),
        }
        for name, data in formats.items():
            eps = 8 if b"DX" in data[84:88] else 2  # BC1 stores 5 or 6 bits per channel
            expect_picture(run(square([(100, name, data)]))[0], "embedded " + name, eps)
            path = put(name, data)
            expect_picture(run(square([(100, name, None)]))[0], "file " + name, eps)
            os.remove(path)

        put("sub/a.png", png())
        expect_picture(run(square([(100, "sub\\a.png", None)]))[0], "sub folder")
        put("extra/텍스처.png", png())
        expect_picture(run(square([(100, "..\\old\\텍스처.png", None)]), "--textures", os.path.join(tmp, "extra"))[0], "extra folder")
        put("b.dds", formats["bgra.dds"])
        expect_picture(run(square([(100, "C:\\artist\\b.tga", None)]))[0], "converted .dds")
        expect_picture(run(square([(100, "b.dds", b"not an image at all")]))[0], "damaged embedded image, file next to the model")
        print("formats and lookup: ok")

        plain = run(square([]))[0].at(0.1, 0.1)
        bad = {"cut png": png()[:60], "cut dds": formats["bc1.dds"][:140], "dds header only": b"DDS ", "cut rle": formats["rle.tga"][:40],
               "huge dds": dds(1 << 20, 1 << 20, [b""], BGRA), "odd bc1": dds(6, 6, [bytes(32)], fourcc(b"DXT1")), "cube": dds(8, 8, [bytes(32)], fourcc(b"DXT1"))[:112] + struct.pack("<I", 0x200) + bytes(44),
               "unknown format": dds(8, 8, [bytes(64)], fourcc(b"ABCD")), "one byte": b"\0"}
        for what, data in [*bad.items(), ("missing", None)]:
            frame, text = run(square([(100, "nowhere.png", data)]))
            assert frame.at(0.1, 0.1) == plain and "warning: nowhere.png" in text and "0 of 1 textures" in text, (what, text)
        cuts = [data[:n] for data in (png(), formats["rle.tga"], formats["bc1.dds"], formats["dx10.dds"]) for n in range(1, len(data))]
        write_fbx(model, square([(1000 + 2 * i, f"cut{i}", data) for i, data in enumerate(cuts)]))
        r = subprocess.run([os.path.join(os.path.dirname(exe), "dxmdump.exe"), model, "--mesh"], capture_output=True, timeout=120)
        assert r.returncode == 0 and r.stdout.count(b", not loaded") == len(cuts), (r.returncode, r.stdout[-2000:])
        print("damaged files: ok")

        put("same.png", png())
        assert "1 of 1 textures" in run(square([(100, "same.png", None), (101, "same.png", None)]))[1]
        assert "2 of 2 textures" in run(square([(100, "x.png", png()), (101, "x.png", png())]))[1], "different embedded images must stay separate"

        # a fine black/white pattern seen from far must average in linear light (188), not in sRGB (128)
        rows = b"".join(bytes(255 * ((x + y) & 1) for x in range(64) for _ in range(3)) for y in range(64))
        checker = struct.pack("<BBBHHBHHHHBB", 0, 0, 2, 0, 0, 0, 0, 0, 64, 64, 24, 0) + rows
        got, want = run(square([(100, "c.tga", checker)], tile=64.0))[0].at(0.1, 0.1), lit((188, 188, 188))
        assert all(abs(a - b) <= 2 for a, b in zip(got, want)), ("mip levels", got, want)
        print("sharing and mip levels: ok")

        dump = os.path.join(os.path.dirname(exe), "dxmdump.exe")

        def described(top):
            write_fbx(model, top)
            r = subprocess.run([dump, model, "--mesh"], capture_output=True, timeout=120)
            assert r.returncode == 0, r
            return r.stdout.decode("utf-8", "replace")

        def with_material(top, *props):
            next(o for o in top[1][2] if o[0] == "Material")[2].append(("Properties70", [], list(props)))
            return top

        # a texture with see-through texels cuts holes, whether the file says so or not
        sky = run(square([]))[0].at(-0.8, -0.45)
        bc7_head = struct.pack("<5I", 98, 3, 0, 1, 0)
        holes = {"cut.png": png(cut), "cut.tga": tga(4, alpha=cut), "cut_rle.tga": tga(4, True, True, cut), "cut_bgra.dds": dds(N, N, [bgra(cut)], BGRA),
                 "cut_bc1.dds": dds(N, N, [bc1(cut)], fourcc(b"DXT1")), "cut_bc3.dds": dds(N, N, [bc3(cut)], fourcc(b"DXT5")),
                 "cut_bc7.dds": dds(N, N, [bc7(cut)], fourcc(b"DX10"), bc7_head)}
        for name, data in holes.items():
            frame = run(square([(100, name, data)]))[0]
            eps = 8 if "bc1" in name or "bc3" in name else 2
            for dx, dy, c in ((.15, -.15, GREEN), (.15, .15, GREY)):
                assert all(abs(a - b) <= eps for a, b in zip(frame.at(dx, dy), lit(c))), (name, frame.at(dx, dy), lit(c))
            assert frame.at(-.15, -.15) == sky and frame.at(-.15, .15) == sky, (name, "the left half must be cut out", frame.at(-.15, .15), sky)
            assert "alpha        mat0: mask, cutoff 0.5" in described(square([(100, name, data)])), name
        solid = {"full_bc3.dds": dds(N, N, [bc3(lambda x: 255)], fourcc(b"DXT5")), "full_bc7.dds": dds(N, N, [bc7(lambda x: 255)], fourcc(b"DX10"), bc7_head),
                 "full.tga": tga(4), "full.png": png(lambda x: 255)}
        for name, data in solid.items():
            expect_picture(run(square([(100, name, data)]))[0], name, 8 if "bc3" in name else 2)
            assert "alpha   " not in described(square([(100, name, data)])), name

        def linked(other):
            top = square([(100, "nowhere.png", None), (102, other, None)])
            top[2][2][-1] = ("C", ["OP", 102, 10, "TransparentColor"], [])
            return described(top)
        assert "alpha        mat0: mask" in linked("nowhere.png"), "the colour texture is also linked as opacity"
        assert "alpha   " not in linked("other.png") and "opacity texture" in linked("other.png")

        # material opacity blends
        P = lambda name, *v: ("P", [name, "", "", "", *v], [])  # noqa: E731
        for props, want in (([P("Opacity", 0.5)], 0.5), ([P("TransparencyFactor", 0.25)], 0.75), ([P("TransparencyFactor", 1.0), P("TransparentColor", 0.5, 0.5, 0.5)], 0.5),
                            ([P("TransparencyFactor", 1.0), P("TransparentColor", 0.0, 0.0, 0.0)], None), ([P("TransparencyFactor", 1.0)], None),
                            ([P("Opacity", 1.0), P("TransparencyFactor", 0.0)], None)):
            text = described(with_material(square([]), *props))
            assert (f"alpha        mat0: blend, {want:g}" in text) if want else "alpha   " not in text, (props, text)
        solid_grey = run(square([]))[0].at(.1, .1)
        glass = run(with_material(square([]), P("Opacity", 0.5)))[0].at(.1, .1)
        assert all(abs(g - (a + b) / 2) <= 2 for g, a, b in zip(glass, solid_grey, sky)), ("blend", glass, solid_grey, sky)
        print("transparency: ok")

        if dds_dir:
            names = sorted(n for n in os.listdir(dds_dir) if n.lower().endswith(".dds"))
            _, text = run(square([(1000 + 2 * i, n, None) for i, n in enumerate(names)]), "--textures", dds_dir)
            skipped = [line for line in text.splitlines() if line.startswith("warning") and ".dds" in line]
            print(f"{len(names)} files from {os.path.basename(dds_dir)}: {len(names) - len(skipped)} on the GPU")
            assert f"{len(names) - len(skipped)} of {len(names)} textures" in text, text
            print("\n".join(skipped))


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    main(os.path.abspath(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else None)
