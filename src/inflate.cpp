#include "inflate.h"

#include <cstring>

namespace dxm::detail {
namespace {
constexpr int kFastBits = 10;
constexpr int kMaxBits = 15;

struct Huffman {
    // entry = (codeLength << 9) | symbol; 0 means "code longer than kFastBits or unused"
    uint16_t fast[1 << kFastBits];
    uint16_t count[kMaxBits + 1];
    uint16_t symbol[288];
};

bool BuildHuffman(Huffman& h, const uint8_t* lengths, int n)
{
    std::memset(h.count, 0, sizeof h.count);
    for (int i = 0; i < n; ++i) h.count[lengths[i]]++;
    h.count[0] = 0;

    int left = 1;
    for (int len = 1; len <= kMaxBits; ++len) {
        left = (left << 1) - h.count[len];
        if (left < 0) return false;
    }

    uint16_t offs[kMaxBits + 2] = {};
    for (int len = 1; len < kMaxBits; ++len) offs[len + 1] = uint16_t(offs[len] + h.count[len]);
    for (int sym = 0; sym < n; ++sym)
        if (lengths[sym]) h.symbol[offs[lengths[sym]]++] = uint16_t(sym);

    std::memset(h.fast, 0, sizeof h.fast);
    uint32_t next[kMaxBits + 1] = {};
    uint32_t code = 0;
    for (int len = 1; len <= kMaxBits; ++len) {
        code = (code + h.count[len - 1]) << 1;
        next[len] = code;
    }
    for (int sym = 0; sym < n; ++sym) {
        const int len = lengths[sym];
        if (!len) continue;
        const uint32_t c = next[len]++;
        if (len > kFastBits) continue;
        uint32_t rev = 0; // deflate packs Huffman codes MSB-first into an LSB-first stream
        for (int i = 0; i < len; ++i) rev |= ((c >> i) & 1u) << (len - 1 - i);
        for (uint32_t r = rev; r < (1u << kFastBits); r += (1u << len))
            h.fast[r] = uint16_t((len << 9) | sym);
    }
    return true;
}

struct Bits {
    const uint8_t* p;
    const uint8_t* end;
    uint64_t buf = 0;
    int cnt = 0;
    int pad = 0;
    bool bad = false;

    void Refill()
    {
        while (cnt <= 56) {
            if (p < end) buf |= uint64_t(*p++) << cnt;
            else ++pad;
            cnt += 8;
        }
    }
    uint32_t Peek(int n)
    {
        if (cnt < n) Refill();
        return uint32_t(buf & ((uint64_t(1) << n) - 1));
    }
    void Drop(int n)
    {
        buf >>= n;
        cnt -= n;
        if (cnt < pad * 8) bad = true; // consumed bits that were never in the input
    }
    uint32_t Get(int n)
    {
        const uint32_t v = Peek(n);
        Drop(n);
        return v;
    }
};

int Decode(Bits& b, const Huffman& h)
{
    const uint32_t e = h.fast[b.Peek(kFastBits)];
    if (e) {
        b.Drop(int(e >> 9));
        return int(e & 511);
    }
    int code = 0, first = 0, index = 0;
    for (int len = 1; len <= kMaxBits; ++len) {
        code |= int(b.Get(1));
        const int c = h.count[len];
        if (code - c < first) return h.symbol[index + (code - first)];
        index += c;
        first = (first + c) << 1;
        code <<= 1;
    }
    return -1;
}

const uint16_t kLenBase[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
                               35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
const uint8_t kLenExtra[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
                               3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
const uint16_t kDistBase[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
                                193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097,
                                6145, 8193, 12289, 16385, 24577};
const uint8_t kDistExtra[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6,
                                6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
const uint8_t kCodeLenOrder[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};

struct FixedTables {
    Huffman lit, dist;
    FixedTables()
    {
        uint8_t l[288];
        for (int i = 0; i < 144; ++i) l[i] = 8;
        for (int i = 144; i < 256; ++i) l[i] = 9;
        for (int i = 256; i < 280; ++i) l[i] = 7;
        for (int i = 280; i < 288; ++i) l[i] = 8;
        BuildHuffman(lit, l, 288);
        uint8_t d[30];
        std::memset(d, 5, sizeof d);
        BuildHuffman(dist, d, 30);
    }
};

const FixedTables& Fixed()
{
    static const FixedTables t;
    return t;
}

bool ReadDynamic(Bits& b, Huffman& lit, Huffman& dist)
{
    const int nlen = int(b.Get(5)) + 257;
    const int ndist = int(b.Get(5)) + 1;
    const int ncode = int(b.Get(4)) + 4;
    if (nlen > 286 || ndist > 30) return false;

    uint8_t clen[19] = {};
    for (int i = 0; i < ncode; ++i) clen[kCodeLenOrder[i]] = uint8_t(b.Get(3));
    Huffman lencode;
    if (!BuildHuffman(lencode, clen, 19)) return false;

    uint8_t lengths[286 + 30] = {};
    int idx = 0;
    while (idx < nlen + ndist) {
        const int sym = Decode(b, lencode);
        if (sym < 0 || b.bad) return false;
        if (sym < 16) {
            lengths[idx++] = uint8_t(sym);
            continue;
        }
        uint8_t v = 0;
        int rep;
        if (sym == 16) {
            if (idx == 0) return false;
            v = lengths[idx - 1];
            rep = 3 + int(b.Get(2));
        } else if (sym == 17) {
            rep = 3 + int(b.Get(3));
        } else {
            rep = 11 + int(b.Get(7));
        }
        if (idx + rep > nlen + ndist) return false;
        while (rep--) lengths[idx++] = v;
    }
    if (b.bad || lengths[256] == 0) return false;
    return BuildHuffman(lit, lengths, nlen) && BuildHuffman(dist, lengths + nlen, ndist);
}
}

uint32_t Adler32(const uint8_t* data, size_t len)
{
    uint32_t a = 1, b = 0;
    while (len) {
        size_t n = len < 5552 ? len : 5552; // largest n keeping b below 2^32
        len -= n;
        while (n--) {
            a += *data++;
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    return (b << 16) | a;
}

bool ZlibInflate(const uint8_t* src, size_t srcLen, uint8_t* dst, size_t dstLen, bool verifyAdler32)
{
    if (srcLen < 2) return false;
    const uint32_t cmf = src[0], flg = src[1];
    if ((cmf & 15) != 8 || (cmf >> 4) > 7 || ((cmf << 8) | flg) % 31 != 0 || (flg & 0x20)) return false;

    Bits b{src + 2, src + srcLen};
    size_t out = 0;
    Huffman dynLit, dynDist;

    bool last;
    do {
        last = b.Get(1) != 0;
        const uint32_t type = b.Get(2);
        if (type == 0) {
            b.Drop(b.cnt & 7);
            uint32_t len = b.Get(16);
            const uint32_t nlen = b.Get(16);
            if (b.bad || len != (~nlen & 0xFFFFu) || dstLen - out < len) return false;
            while (len && b.cnt >= 8) {
                dst[out++] = uint8_t(b.Get(8));
                --len;
            }
            if (b.bad || size_t(b.end - b.p) < len) return false;
            std::memcpy(dst + out, b.p, len);
            b.p += len;
            out += len;
            continue;
        }

        const Huffman* lit;
        const Huffman* dist;
        if (type == 1) {
            lit = &Fixed().lit;
            dist = &Fixed().dist;
        } else if (type == 2) {
            if (!ReadDynamic(b, dynLit, dynDist)) return false;
            lit = &dynLit;
            dist = &dynDist;
        } else {
            return false;
        }

        for (;;) {
            int sym = Decode(b, *lit);
            if (sym < 256) {
                if (sym < 0 || out >= dstLen) return false;
                dst[out++] = uint8_t(sym);
            } else if (sym == 256) {
                break;
            } else {
                sym -= 257;
                if (sym >= 29) return false;
                const size_t len = kLenBase[sym] + b.Get(kLenExtra[sym]);
                const int ds = Decode(b, *dist);
                if (ds < 0 || ds >= 30) return false;
                const size_t d = kDistBase[ds] + b.Get(kDistExtra[ds]);
                if (d > out || dstLen - out < len) return false;
                uint8_t* o = dst + out;
                const uint8_t* s = o - d;
                for (size_t i = 0; i < len; ++i) o[i] = s[i]; // byte copy: source may overlap
                out += len;
            }
            if (b.bad) return false;
        }
    } while (!last);

    if (out != dstLen) return false;
    if (verifyAdler32) {
        b.Drop(b.cnt & 7);
        uint32_t expected = 0;
        for (int i = 0; i < 4; ++i) expected = (expected << 8) | b.Get(8);
        if (b.bad || expected != Adler32(dst, dstLen)) return false;
    }
    return true;
}
}
