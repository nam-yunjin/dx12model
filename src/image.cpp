#include "dx12model/image.h"

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wincodec.h>
#include <wrl/client.h>

// so that a project using the library does not have to name these itself
#pragma comment(lib, "windowscodecs.lib")
#pragma comment(lib, "ole32.lib")

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dxm {
namespace {
using Microsoft::WRL::ComPtr;

constexpr uint32_t kMaxSize = 16384;

uint32_t Read32(const uint8_t* p)
{
    uint32_t v;
    std::memcpy(&v, p, 4);
    return v;
}

uint32_t BlockBytes(DXGI_FORMAT f)
{
    if (f >= DXGI_FORMAT_BC1_TYPELESS && f <= DXGI_FORMAT_BC1_UNORM_SRGB) return 8;
    if (f >= DXGI_FORMAT_BC4_TYPELESS && f <= DXGI_FORMAT_BC4_SNORM) return 8;
    if (f >= DXGI_FORMAT_BC2_TYPELESS && f <= DXGI_FORMAT_BC5_SNORM) return 16;
    if (f >= DXGI_FORMAT_BC6H_TYPELESS && f <= DXGI_FORMAT_BC7_UNORM_SRGB) return 16;
    return 0;
}

bool Is32Bit(DXGI_FORMAT f)
{
    return f == DXGI_FORMAT_R8G8B8A8_UNORM || f == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB || f == DXGI_FORMAT_B8G8R8A8_UNORM ||
           f == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB || f == DXGI_FORMAT_B8G8R8X8_UNORM || f == DXGI_FORMAT_B8G8R8X8_UNORM_SRGB;
}

DXGI_FORMAT LegacyDdsFormat(const uint8_t* pixelFormat)
{
    const uint32_t flags = Read32(pixelFormat + 4);
    if (flags & 0x4) { // DDPF_FOURCC
        const auto is = [&](const char* cc) { return !std::memcmp(pixelFormat + 8, cc, 4); };
        if (is("DXT1")) return DXGI_FORMAT_BC1_UNORM;
        if (is("DXT2") || is("DXT3")) return DXGI_FORMAT_BC2_UNORM;
        if (is("DXT4") || is("DXT5")) return DXGI_FORMAT_BC3_UNORM;
        if (is("ATI1") || is("BC4U")) return DXGI_FORMAT_BC4_UNORM;
        if (is("ATI2") || is("BC5U")) return DXGI_FORMAT_BC5_UNORM;
        return DXGI_FORMAT_UNKNOWN;
    }
    if (!(flags & 0x40) || Read32(pixelFormat + 12) != 32) return DXGI_FORMAT_UNKNOWN; // DDPF_RGB, 32 bits only
    const bool alpha = (flags & 0x1) && Read32(pixelFormat + 28) == 0xFF000000u;
    if (Read32(pixelFormat + 16) == 0x00FF0000u) return alpha ? DXGI_FORMAT_B8G8R8A8_UNORM : DXGI_FORMAT_B8G8R8X8_UNORM;
    return Read32(pixelFormat + 16) == 0x000000FFu && alpha ? DXGI_FORMAT_R8G8B8A8_UNORM : DXGI_FORMAT_UNKNOWN;
}

bool DecodeDds(const uint8_t* data, size_t size, Image& out, std::string& error)
{
    const auto fail = [&](const char* why) { error = why; return false; };
    size_t pos = 128;
    if (size < pos) return fail("DDS header is cut off");
    out.height = Read32(data + 12);
    out.width = Read32(data + 16);
    const uint32_t mips = std::max(1u, Read32(data + 28));
    if ((Read32(data + 112) & 0x200200) != 0) return fail("cube and volume DDS textures are not supported"); // CUBEMAP | VOLUME
    if (!std::memcmp(data + 84, "DX10", 4)) {
        if (size < pos + 20) return fail("DDS header is cut off");
        if (Read32(data + 132) != 3 || (Read32(data + 136) & 0x4) || Read32(data + 140) != 1) return fail("only single 2D DDS textures are supported");
        out.format = DXGI_FORMAT(Read32(data + 128));
        pos += 20;
    } else {
        out.format = LegacyDdsFormat(data + 76);
    }
    const uint32_t block = BlockBytes(out.format);
    if (!block && !Is32Bit(out.format)) return fail("unsupported DDS pixel format");
    if (!out.width || !out.height || out.width > kMaxSize || out.height > kMaxSize) return fail("invalid DDS size");
    if (block && (out.width % 4 || out.height % 4)) return fail("block-compressed DDS size must be a multiple of 4");

    const size_t begin = pos;
    for (uint32_t i = 0, w = out.width, h = out.height; i < mips; ++i) {
        const uint32_t rowBytes = block ? (w + 3) / 4 * block : w * 4, rows = block ? (h + 3) / 4 : h;
        if (size - pos < size_t(rowBytes) * rows) return fail("DDS pixel data is cut off");
        out.levels.push_back({pos - begin, rowBytes, rows});
        pos += size_t(rowBytes) * rows;
        if (w == 1 && h == 1) break;
        w = std::max(1u, w / 2);
        h = std::max(1u, h / 2);
    }
    out.pixels.assign(data + begin, data + pos);
    return true;
}

bool LooksLikeTga(const uint8_t* d, size_t size) // TGA has no signature, so check every header field
{
    return size > 18 && d[1] == 0 && (d[2] == 2 || d[2] == 3 || d[2] == 10 || d[2] == 11) &&
           ((d[2] & 7) == 3 ? d[16] == 8 : d[16] == 24 || d[16] == 32);
}

bool DecodeTga(const uint8_t* d, size_t size, Image& out, std::string& error)
{
    const auto fail = [&](const char* why) { error = why; return false; };
    const uint32_t w = d[12] | d[13] << 8, h = d[14] | d[15] << 8, bytes = d[16] / 8u;
    const bool rle = d[2] >= 10, topDown = d[17] & 0x20, rightToLeft = d[17] & 0x10;
    const bool alpha = bytes == 4 && (d[17] & 0xF) == 8;
    if (!w || !h || w > kMaxSize || h > kMaxSize) return fail("invalid TGA size");
    size_t pos = 18 + size_t(d[0]);
    const size_t count = size_t(w) * h;
    // a run-length packet covers at most 128 pixels, so a tiny file cannot ask for a huge image
    const size_t smallest = rle ? (count + 127) / 128 * (1 + bytes) : count * bytes;
    if (pos > size || size - pos < smallest) return fail("TGA pixel data is cut off");

    out.width = w;
    out.height = h;
    out.pixels.resize(count * 4);
    size_t run = 0;
    bool repeat = false;
    const uint8_t* texel = nullptr;
    for (size_t i = 0; i < count; ++i) {
        bool next = true;
        if (rle) {
            if (run == 0) {
                if (pos >= size) return fail("TGA pixel data is cut off");
                repeat = d[pos] & 0x80;
                run = size_t(d[pos++] & 0x7F) + 1;
            } else {
                next = !repeat;
            }
            --run;
        }
        if (next) {
            if (size - pos < bytes) return fail("TGA pixel data is cut off");
            texel = d + pos;
            pos += bytes;
        }
        const size_t x = i % w, y = i / w;
        uint8_t* o = &out.pixels[((topDown ? y : h - 1 - y) * w + (rightToLeft ? w - 1 - x : x)) * 4];
        o[0] = texel[bytes == 1 ? 0 : 2];
        o[1] = texel[bytes == 1 ? 0 : 1];
        o[2] = texel[0];
        o[3] = alpha ? texel[3] : 255;
    }
    return true;
}

// Windows decodes a PNG that is cut off without complaint and leaves the rest blank.
bool PngIsCutOff(const uint8_t* d, size_t size)
{
    if (size < 8 || std::memcmp(d, "\x89PNG\r\n\x1a\n", 8)) return false;
    for (size_t pos = 8; size - pos >= 12;) {
        const size_t length = size_t(d[pos]) << 24 | size_t(d[pos + 1]) << 16 | size_t(d[pos + 2]) << 8 | d[pos + 3];
        if (length > size - pos - 12) return true;
        if (!std::memcmp(d + pos + 4, "IEND", 4)) return false;
        pos += 12 + length;
    }
    return true;
}

bool DecodeWic(const void* data, size_t size, Image& out, std::string& error)
{
    const auto fail = [&](const char* why) { error = why; return false; };
    if (size > UINT32_MAX) return fail("image file is too large");
    if (PngIsCutOff(static_cast<const uint8_t*>(data), size)) return fail("PNG file is cut off");
    ComPtr<IWICImagingFactory> factory;
    if (FAILED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory)))) return fail("Windows Imaging Component is not available");
    ComPtr<IWICStream> stream;
    ComPtr<IWICBitmapDecoder> decoder;
    ComPtr<IWICBitmapFrameDecode> frame;
    if (FAILED(factory->CreateStream(&stream)) ||
        FAILED(stream->InitializeFromMemory(static_cast<BYTE*>(const_cast<void*>(data)), DWORD(size))) ||
        FAILED(factory->CreateDecoderFromStream(stream.Get(), nullptr, WICDecodeMetadataCacheOnDemand, &decoder)) ||
        FAILED(decoder->GetFrame(0, &frame)))
        return fail("unknown or damaged image format");
    UINT w = 0, h = 0;
    if (FAILED(frame->GetSize(&w, &h)) || !w || !h || w > kMaxSize || h > kMaxSize) return fail("invalid image size");
    ComPtr<IWICFormatConverter> rgba;
    if (FAILED(factory->CreateFormatConverter(&rgba)) ||
        FAILED(rgba->Initialize(frame.Get(), GUID_WICPixelFormat32bppRGBA, WICBitmapDitherTypeNone, nullptr, 0, WICBitmapPaletteTypeCustom)))
        return fail("unsupported image pixel format");
    out.width = w;
    out.height = h;
    out.pixels.resize(size_t(w) * h * 4);
    if (FAILED(rgba->CopyPixels(nullptr, w * 4, UINT(out.pixels.size()), out.pixels.data()))) return fail("damaged image data");
    return true;
}

uint64_t Read64(const uint8_t* p)
{
    uint64_t v;
    std::memcpy(&v, p, 8);
    return v;
}

// The next three count the texels of a 4x4 block whose alpha is below one half.
uint32_t Bc1Holes(const uint8_t* b)
{
    if ((b[0] | b[1] << 8) > (b[2] | b[3] << 8)) return 0; // four-colour block
    uint32_t n = 0;
    for (uint32_t bits = Read32(b + 4), i = 0; i < 16; ++i, bits >>= 2) n += (bits & 3) == 3;
    return n;
}

uint32_t Bc2Holes(const uint8_t* b)
{
    uint32_t n = 0;
    for (uint64_t bits = Read64(b), i = 0; i < 16; ++i, bits >>= 4) n += (bits & 15) < 8;
    return n;
}

uint32_t Bc3Holes(const uint8_t* b)
{
    const uint32_t a0 = b[0], a1 = b[1];
    uint32_t n = 0;
    for (uint64_t bits = Read64(b) >> 16, i = 0; i < 16; ++i, bits >>= 3) {
        const uint32_t k = uint32_t(bits & 7);
        uint32_t alpha = k == 0 ? a0 : a1;
        if (k > 1 && a0 > a1) alpha = ((8 - k) * a0 + (k - 1) * a1) / 7;
        else if (k > 1) alpha = k == 6 ? 0 : k == 7 ? 255 : ((6 - k) * a0 + (k - 1) * a1) / 5;
        n += alpha < 128;
    }
    return n;
}

// An estimate from the alpha end points alone, which is enough to tell a cut-out from compression noise:
// each end point below one half counts as its share of the block.
uint32_t Bc7Holes(const uint8_t* b)
{
    const uint64_t lo = Read64(b), hi = Read64(b + 8);
    const auto low = [&](uint32_t topBit) { return uint32_t(~(topBit >= 64 ? hi >> (topBit - 64) : lo >> topBit) & 1); };
    uint32_t mode = 0;
    while (mode < 8 && !(b[0] >> mode & 1)) ++mode;
    switch (mode) {
    case 4: { // 5-bit colours from bit 8, 6-bit alphas from bit 38; a rotation swaps alpha with one colour channel
        const uint32_t rotation = uint32_t(lo >> 5 & 3), at = 8 + (rotation - 1) * 10;
        return 8 * (rotation ? low(at + 4) + low(at + 9) : low(43) + low(49));
    }
    case 5: { // 7-bit colours from bit 8, 8-bit alphas from bit 50
        const uint32_t rotation = uint32_t(lo >> 6 & 3), at = 8 + (rotation - 1) * 14;
        return 8 * (rotation ? low(at + 6) + low(at + 13) : low(57) + low(65));
    }
    case 6: return 8 * (low(55) + low(62));                       // two 7-bit alphas from bit 49
    case 7: return 4 * (low(78) + low(83) + low(88) + low(93));   // four 5-bit alphas from bit 74
    case 8: return 16;                                            // invalid block, decoded as transparent black
    default: return 0;                                            // modes 0 to 3 have no alpha
    }
}

float Transparency(const Image& image)
{
    const DXGI_FORMAT f = image.format;
    const bool bc1 = f >= DXGI_FORMAT_BC1_TYPELESS && f <= DXGI_FORMAT_BC1_UNORM_SRGB, bc2 = f >= DXGI_FORMAT_BC2_TYPELESS && f <= DXGI_FORMAT_BC2_UNORM_SRGB;
    const bool bc3 = f >= DXGI_FORMAT_BC3_TYPELESS && f <= DXGI_FORMAT_BC3_UNORM_SRGB, bc7 = f >= DXGI_FORMAT_BC7_TYPELESS && f <= DXGI_FORMAT_BC7_UNORM_SRGB;
    const bool plain = Is32Bit(f) && f != DXGI_FORMAT_B8G8R8X8_UNORM && f != DXGI_FORMAT_B8G8R8X8_UNORM_SRGB;
    if (image.levels.empty() || !(bc1 || bc2 || bc3 || bc7 || plain)) return 0;
    const Image::Level& top = image.levels[0];
    const uint8_t* p = image.pixels.data() + top.offset;
    const uint8_t* const end = p + size_t(top.rowBytes) * top.rows;
    const size_t texels = size_t(end - p) / (plain ? 4 : bc1 ? 8 : 16) * (plain ? 1 : 16);
    size_t holes = 0;
    if (plain) {
        for (; p < end; p += 4) holes += p[3] < 128;
    } else {
        for (; p < end; p += bc1 ? 8 : 16) holes += bc1 ? Bc1Holes(p) : bc2 ? Bc2Holes(p) : bc3 ? Bc3Holes(p) : Bc7Holes(p);
    }
    return texels ? float(double(holes) / double(texels)) : 0;
}

struct SrgbTables {
    float toLinear[256];
    uint8_t toSrgb[4097];
    SrgbTables()
    {
        for (int i = 0; i < 256; ++i) {
            const double c = i / 255.0;
            toLinear[i] = float(c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4));
        }
        for (int i = 0; i <= 4096; ++i) {
            const double c = i / 4096.0;
            toSrgb[i] = uint8_t((c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1 / 2.4) - 0.055) * 255 + 0.5);
        }
    }
};

// Box filter in linear light; averaging the sRGB bytes directly would darken distant surfaces.
void BuildMips(Image& image)
{
    static const SrgbTables t;
    uint32_t w = image.width, h = image.height;
    size_t total = 0;
    for (uint32_t x = w, y = h;; x = std::max(1u, x / 2), y = std::max(1u, y / 2)) {
        image.levels.push_back({total, x * 4, y});
        total += size_t(x) * y * 4;
        if (x == 1 && y == 1) break;
    }
    image.pixels.resize(total);
    for (size_t level = 1; level < image.levels.size(); ++level) {
        const uint8_t* src = &image.pixels[image.levels[level - 1].offset];
        uint8_t* dst = &image.pixels[image.levels[level].offset];
        const uint32_t dw = std::max(1u, w / 2), dh = std::max(1u, h / 2);
        for (uint32_t y = 0; y < dh; ++y) {
            const uint8_t* r0 = src + size_t(y) * 2 * w * 4;
            const uint8_t* r1 = h > 1 ? r0 + size_t(w) * 4 : r0;
            for (uint32_t x = 0; x < dw; ++x, dst += 4) {
                const size_t a = size_t(x) * 8, b = w > 1 ? a + 4 : a;
                for (int c = 0; c < 3; ++c) {
                    const float sum = t.toLinear[r0[a + c]] + t.toLinear[r0[b + c]] + t.toLinear[r1[a + c]] + t.toLinear[r1[b + c]];
                    dst[c] = t.toSrgb[int(sum * 1024.0f + 0.5f)];
                }
                dst[3] = uint8_t((r0[a + 3] + r0[b + 3] + r1[a + 3] + r1[b + 3] + 2) / 4);
            }
        }
        w = dw;
        h = dh;
    }
}
}

bool DecodeImage(const void* data, size_t size, Image& out, std::string& error)
{
    out = {};
    const auto* bytes = static_cast<const uint8_t*>(data);
    Image image;
    if (size >= 4 && !std::memcmp(bytes, "DDS ", 4)) {
        if (!DecodeDds(bytes, size, image, error)) return false;
    } else {
        if (!(LooksLikeTga(bytes, size) ? DecodeTga(bytes, size, image, error) : DecodeWic(data, size, image, error))) return false;
        image.format = DXGI_FORMAT_R8G8B8A8_UNORM;
        BuildMips(image);
    }
    image.transparency = Transparency(image);
    out = std::move(image);
    return true;
}
}
