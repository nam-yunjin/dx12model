#include "dx12model/fbx.h"
#include "dx12model/model.h"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <cwchar>
#include <filesystem>
#include <fstream>
#include <string>

using namespace dxm::fbx;

namespace {
uint64_t Fnv1a(const void* data, size_t len)
{
    uint64_t h = 0xcbf29ce484222325ull;
    const auto* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < len; ++i) {
        h ^= p[i];
        h *= 0x100000001b3ull;
    }
    return h;
}

size_t ElemSize(PropType t)
{
    switch (t) {
    case PropType::DoubleArray: case PropType::Int64Array: return 8;
    case PropType::BoolArray: return 1;
    default: return 4;
    }
}

void PrintCanon(const Property& p)
{
    const char t = char(p.type);
    switch (p.type) {
    case PropType::Float: {
        const float f = float(p.scalar.d);
        uint32_t bits;
        std::memcpy(&bits, &f, 4);
        std::printf(" F%08" PRIx32, bits);
        break;
    }
    case PropType::Double: {
        uint64_t bits;
        std::memcpy(&bits, &p.scalar.d, 8);
        std::printf(" D%016" PRIx64, bits);
        break;
    }
    case PropType::String: case PropType::Raw:
        std::printf(" %c%u:%016" PRIx64, t, p.count, Fnv1a(p.data, p.count));
        break;
    default:
        if (p.IsArray()) std::printf(" %c%u:%016" PRIx64, t, p.count, Fnv1a(p.data, p.count * ElemSize(p.type)));
        else std::printf(" %c%" PRId64, t, p.scalar.i);
    }
}

void PrintString(std::string_view s)
{
    std::putchar('"');
    size_t n = 0;
    for (unsigned char c : s) {
        if (++n > 80) { std::fputs("...", stdout); break; }
        if (c >= 32 && c < 127 && c != '"' && c != '\\') std::putchar(c);
        else std::printf("\\x%02X", c);
    }
    std::putchar('"');
}

template <class T, class F>
void PrintArray(char t, Span<T> a, F printOne)
{
    std::printf("%c[%zu] {", t, a.size);
    for (size_t i = 0; i < a.size && i < 8; ++i) {
        if (i) std::fputs(", ", stdout);
        printOne(a[i]);
    }
    if (a.size > 8) std::fputs(", ...", stdout);
    std::putchar('}');
}

void PrintReadable(const Property& p)
{
    std::putchar(' ');
    switch (p.type) {
    case PropType::Float: case PropType::Double: std::printf("%.9g", p.scalar.d); break;
    case PropType::String: PrintString(p.AsString()); break;
    case PropType::Raw: std::printf("<raw %u bytes>", p.count); break;
    case PropType::FloatArray: PrintArray('f', p.AsFloats(), [](float v) { std::printf("%.6g", v); }); break;
    case PropType::DoubleArray: PrintArray('d', p.AsDoubles(), [](double v) { std::printf("%.9g", v); }); break;
    case PropType::Int32Array: PrintArray('i', p.AsInt32s(), [](int32_t v) { std::printf("%d", v); }); break;
    case PropType::Int64Array: PrintArray('l', p.AsInt64s(), [](int64_t v) { std::printf("%" PRId64, v); }); break;
    case PropType::BoolArray: PrintArray('b', p.AsBools(), [](uint8_t v) { std::printf("%u", v); }); break;
    default: std::printf("%" PRId64, p.scalar.i);
    }
}

void Dump(const Document& doc, const Node& n, int depth, bool canon)
{
    for (const Node* c = doc.FirstChild(n); c; c = doc.NextSibling(*c)) {
        std::printf("%*s%.*s:", depth * 2, "", int(c->name.size()), c->name.data());
        for (const Property& p : doc.Props(*c)) canon ? PrintCanon(p) : PrintReadable(p);
        std::putchar('\n');
        Dump(doc, *c, depth + 1, canon);
    }
}

void PrintMeshes(const dxm::Model& model, double loadMs)
{
    for (const dxm::Mesh& m : model.meshes) {
        std::printf("mesh \"%s\"\n", m.name.c_str());
        std::printf("  vertices   %zu (%.2f per triangle)\n", m.vertices.size(), double(m.vertices.size()) / double(m.indices.size() / 3));
        std::printf("  triangles  %zu in %zu draw calls\n", m.indices.size() / 3, m.subMeshes.size());
        std::printf("  bounds     (%.3f, %.3f, %.3f) .. (%.3f, %.3f, %.3f) m\n", m.boundsMin[0], m.boundsMin[1], m.boundsMin[2],
                    m.boundsMax[0], m.boundsMax[1], m.boundsMax[2]);
    }
    std::printf("materials    %zu\n", model.materials.size());
    for (const dxm::Material& m : model.materials) {
        std::printf("material     %s: colour (%.3f, %.3f, %.3f, %.3f), %s%s\n", m.name.c_str(), m.diffuse[0], m.diffuse[1], m.diffuse[2], m.diffuse[3],
                    m.diffuseTexture == dxm::kNoTexture ? "no texture" : ("texture " + model.textures[m.diffuseTexture].path).c_str(),
                    m.doubleSided ? ", double sided" : "");
        if (m.alphaMode == dxm::AlphaMode::Mask) std::printf("alpha        %s: mask, cutoff %g\n", m.name.c_str(), m.alphaCutoff);
        if (m.alphaMode == dxm::AlphaMode::Blend) std::printf("alpha        %s: blend, %g\n", m.name.c_str(), m.diffuse[3]);
    }
    for (const dxm::Texture& t : model.textures)
        std::printf("texture      %s: %ux%u, %zu mips, format %d, %s, %.1f%% transparent\n", t.path.c_str(), t.image.width, t.image.height, t.image.levels.size(),
                    int(t.image.format), t.image.empty() ? "not loaded" : t.file.empty() ? "embedded" : std::filesystem::path(t.file).filename().u8string().c_str(),
                    double(t.image.transparency) * 100);
    for (const dxm::Warning& w : model.warnings) std::printf("warning      %s: %s (%zu)\n", w.source.c_str(), w.message.c_str(), w.count);
    std::printf("load         %.3f ms\n", loadMs);
}

// With DXM_LOAD_MEMORY set the file goes through dxm::LoadMemory, so the tests can cover that path too.
dxm::Result LoadModel(const wchar_t* path, dxm::Model& model, const dxm::ModelOptions& options)
{
    size_t set = 0; // length of the value, 0 if there is none
    getenv_s(&set, nullptr, 0, "DXM_LOAD_MEMORY");
    if (set == 0) return dxm::Load(path, model, options);
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) return {false, "cannot open file", 0};
    std::vector<char> bytes(size_t(std::streamoff(file.tellg())));
    file.seekg(0);
    if (!file.read(bytes.data(), std::streamsize(bytes.size()))) return {false, "cannot read the file", 0};
    return dxm::LoadMemory(bytes.data(), bytes.size(), model, options);
}

void PrintObj(const dxm::Model& model)
{
    size_t base = 1;
    for (const dxm::Mesh& m : model.meshes) {
        std::printf("o %s\n", m.name.c_str());
        for (const dxm::Vertex& v : m.vertices)
            std::printf("v %.9g %.9g %.9g\nvn %.9g %.9g %.9g\nvt %.9g %.9g\n# tangent %.9g %.9g %.9g %g\n", v.position[0], v.position[1], v.position[2],
                        v.normal[0], v.normal[1], v.normal[2], v.uv[0], v.uv[1], v.tangent[0], v.tangent[1], v.tangent[2], v.tangent[3]);
        for (const dxm::SubMesh& s : m.subMeshes) {
            std::printf("usemtl %s\n", model.materials[s.material].name.c_str());
            for (size_t i = s.indexStart; i < size_t(s.indexStart) + s.indexCount; i += 3) {
                const size_t a = m.indices[i] + base, b = m.indices[i + 1] + base, c = m.indices[i + 2] + base;
                std::printf("f %zu/%zu/%zu %zu/%zu/%zu %zu/%zu/%zu\n", a, a, a, b, b, b, c, c, c);
            }
        }
        base += m.vertices.size();
    }
}
}

int wmain(int argc, wchar_t** argv)
{
    if (argc < 2) {
        std::fputs("usage: dxmdump <file.fbx|file.glb> [--canon | --stats | --mesh | --obj [--keep-degenerate]] [--textures DIR] [--threads N] [--no-verify] [--repeat N]\n", stderr);
        return 2;
    }
    bool canon = false, statsOnly = false, mesh = false, obj = false;
    dxm::ModelOptions modelOpt;
    int repeat = 1;
    LoadOptions opt;
    for (int i = 2; i < argc; ++i) {
        if (!std::wcscmp(argv[i], L"--canon")) canon = true;
        else if (!std::wcscmp(argv[i], L"--stats")) statsOnly = true;
        else if (!std::wcscmp(argv[i], L"--mesh")) mesh = true;
        else if (!std::wcscmp(argv[i], L"--obj")) obj = true;
        else if (!std::wcscmp(argv[i], L"--keep-degenerate")) modelOpt.dropDegenerate = false;
        else if (!std::wcscmp(argv[i], L"--textures") && i + 1 < argc) modelOpt.textureDirs.emplace_back(argv[++i]);
        else if (!std::wcscmp(argv[i], L"--no-verify")) opt.verifyChecksums = false;
        else if (!std::wcscmp(argv[i], L"--threads") && i + 1 < argc) opt.threads = unsigned(std::wcstoul(argv[++i], nullptr, 10));
        else if (!std::wcscmp(argv[i], L"--repeat") && i + 1 < argc) repeat = std::max(1, _wtoi(argv[++i]));
        else {
            std::fwprintf(stderr, L"unknown option: %ls\n", argv[i]);
            return 2;
        }
    }

    if (mesh || obj) {
        modelOpt.loadTextures = false;
        dxm::Model model;
        double loadMs = 1e30;
        for (int r = 0; r < repeat; ++r) {
            const auto t0 = std::chrono::steady_clock::now();
            if (const Result res = LoadModel(argv[1], model, modelOpt); !res) {
                std::fprintf(stderr, "error at byte %zu: %s\n", res.offset, res.error.c_str());
                return 1;
            }
            loadMs = std::min(loadMs, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        }
        if (obj) {
            PrintObj(model);
            return 0;
        }
        const auto t0 = std::chrono::steady_clock::now();
        dxm::LoadTextures(model, argv[1], modelOpt);
        const double textureMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        PrintMeshes(model, loadMs);
        if (!model.textures.empty()) std::printf("textures     %.3f ms\n", textureMs);
        return 0;
    }

    Document doc;
    double best = 1e30;
    LoadStats bestStats;
    for (int r = 0; r < repeat; ++r) {
        if (Result res = LoadFile(argv[1], doc, opt); !res) {
            std::fprintf(stderr, "error at byte %zu: %s\n", res.offset, res.error.c_str());
            return 1;
        }
        const LoadStats& s = doc.Stats();
        const double total = s.readMs + s.parseMs + s.inflateMs;
        if (total < best) { best = total; bestStats = s; }
    }

    if (statsOnly) {
        const LoadStats& s = bestStats;
        std::printf("version        %u\n", doc.Version());
        std::printf("file           %.2f MB\n", s.fileBytes / 1048576.0);
        std::printf("nodes          %zu\n", s.nodeCount);
        std::printf("properties     %zu\n", s.propCount);
        std::printf("arrays         %zu (%zu compressed, %.2f MB decoded)\n", s.arrayCount, s.compressedArrayCount, s.arrayBytes / 1048576.0);
        std::printf("threads        %u\n", s.threadsUsed);
        std::printf("read           %.3f ms\n", s.readMs);
        std::printf("parse          %.3f ms\n", s.parseMs);
        std::printf("inflate        %.3f ms\n", s.inflateMs);
        std::printf("total          %.3f ms%s\n", best, repeat > 1 ? " (best of repeats)" : "");
        return 0;
    }
    Dump(doc, doc.Root(), 0, canon);
    return 0;
}
