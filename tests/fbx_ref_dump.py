"""Reference FBX binary dumper, written independently of the C++ reader.

Prints the same canonical form as `dxmdump --canon`, using Python's zlib for
decompression, so diffing the two outputs checks the C++ parser and its
hand-written inflate against a known-good decoder.

    python -I tests/fbx_ref_dump.py model.fbx > ref.txt
"""
import struct
import sys
import zlib

ELEM = {"f": ("f", 4), "d": ("d", 8), "l": ("q", 8), "i": ("i", 4), "b": ("B", 1)}


def fnv1a(data: bytes) -> int:
    h = 0xCBF29CE484222325
    for c in data:
        h = ((h ^ c) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def read_prop(buf, pos):
    t = chr(buf[pos])
    pos += 1
    if t == "Y":
        return f"Y{struct.unpack_from('<h', buf, pos)[0]}", pos + 2
    if t == "C":
        return f"C{buf[pos]}", pos + 1
    if t == "I":
        return f"I{struct.unpack_from('<i', buf, pos)[0]}", pos + 4
    if t == "L":
        return f"L{struct.unpack_from('<q', buf, pos)[0]}", pos + 8
    if t == "F":
        return f"F{struct.unpack_from('<I', buf, pos)[0]:08x}", pos + 4
    if t == "D":
        return f"D{struct.unpack_from('<Q', buf, pos)[0]:016x}", pos + 8
    if t in "SR":
        (n,) = struct.unpack_from("<I", buf, pos)
        pos += 4
        return f"{t}{n}:{fnv1a(buf[pos:pos + n]):016x}", pos + n
    if t in ELEM:
        count, enc, stored = struct.unpack_from("<III", buf, pos)
        pos += 12
        raw = buf[pos:pos + stored]
        data = zlib.decompress(raw) if enc == 1 else raw
        assert len(data) == count * ELEM[t][1], "array size mismatch"
        return f"{t}{count}:{fnv1a(data):016x}", pos + stored
    raise ValueError(f"unknown property type {t!r} at {pos - 1}")


def read_node(buf, pos, wide, depth, out):
    fmt, hdr = ("<QQQ", 24) if wide else ("<III", 12)
    end, nprops, plen = struct.unpack_from(fmt, buf, pos)
    pos += hdr
    name_len = buf[pos]
    pos += 1
    if end == 0 and nprops == 0 and plen == 0 and name_len == 0:
        return pos, True
    name = buf[pos:pos + name_len].decode("latin-1")
    pos += name_len
    tokens = []
    for _ in range(nprops):
        tok, pos = read_prop(buf, pos)
        tokens.append(tok)
    out.append(" " * (depth * 2) + name + ":" + "".join(" " + t for t in tokens))
    while pos < end:
        pos, null = read_node(buf, pos, wide, depth + 1, out)
        if null:
            break
    assert pos == end, f"node {name} ends at {pos}, expected {end}"
    return pos, False


def main():
    with open(sys.argv[1], "rb") as f:
        buf = f.read()
    assert buf[:21] == b"Kaydara FBX Binary  \x00", "not a binary FBX"
    (version,) = struct.unpack_from("<I", buf, 23)
    wide = version >= 7500
    out = []
    pos = 27
    while pos < len(buf):
        pos, null = read_node(buf, pos, wide, 0, out)
        if null:
            break
    sys.stdout.write("\n".join(out) + "\n")


if __name__ == "__main__":
    main()
