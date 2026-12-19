#include "mesh_builder.h"

#include <algorithm>
#include <cstring>

namespace dxm::detail {
namespace {
struct Key {
    uint32_t point;
    float n[3];
    float uv[2];
    uint32_t mirrored; // corners with mirrored UVs must not share a tangent
};
static_assert(sizeof(Key) == 28, "Key is compared as raw bytes and must have no padding");

class VertexTable {
public:
    explicit VertexTable(size_t corners)
    {
        size_t cap = 16;
        while (cap < corners * 2) cap *= 2;
        slots_.assign(cap, UINT32_MAX);
        keys_.reserve(corners / 2);
    }
    uint32_t Find(const Key& k, bool& isNew)
    {
        uint32_t words[7];
        std::memcpy(words, &k, sizeof k);
        uint64_t h = 0;
        for (uint32_t w : words) h = (h ^ w) * 0x9E3779B97F4A7C15ull, h ^= h >> 32;
        for (size_t i = size_t(h) & (slots_.size() - 1);; i = (i + 1) & (slots_.size() - 1)) {
            if (slots_[i] == UINT32_MAX) {
                slots_[i] = uint32_t(keys_.size());
                keys_.push_back(k);
                isNew = true;
                return slots_[i];
            }
            if (std::memcmp(&keys_[slots_[i]], &k, sizeof k) == 0) {
                isNew = false;
                return slots_[i];
            }
        }
    }

private:
    std::vector<uint32_t> slots_;
    std::vector<Key> keys_;
};
}

void TriangleList::Add(Corner a, Corner b, Corner c, uint32_t slot, bool swapWinding, bool dropDegenerate)
{
    if (swapWinding) std::swap(b, c);
    V3 fn = Cross(points[b.point] - points[a.point], points[c.point] - points[a.point]);
    if (!Normalize(fn)) {
        ++degenerate;
        if (dropDegenerate) return;
        fn = {0, 1, 0};
    }
    if (mirroredLater) fn = fn * -1.0;
    for (Corner* k : {&a, &b, &c})
        if (!Normalize(k->normal)) {
            k->normal = fn;
            ++badNormals;
        }
    corners.insert(corners.end(), {a, b, c});
    slots.push_back(slot);
}

void MeshAssembler::Add(const std::string& name, const TriangleList& list, const std::vector<uint32_t>& materials)
{
    if (list.slots.empty()) return;
    const std::vector<V3>& points = list.points;
    const std::vector<Corner>& corners = list.corners;
    const std::vector<uint32_t>& slots = list.slots;
    const uint32_t fallback = materials.empty() ? DefaultMaterial() : 0;
    out_.meshes.emplace_back();
    Mesh& mesh = out_.meshes.back();
    mesh.name = name;

    const size_t triCount = slots.size();
    std::vector<uint32_t> start(std::max<size_t>(materials.size(), 1) + 1, 0);
    for (uint32_t s : slots) start[s + 1]++;
    for (size_t i = 1; i < start.size(); ++i) start[i] += start[i - 1];
    for (size_t s = 0; s + 1 < start.size(); ++s)
        if (start[s + 1] > start[s])
            mesh.subMeshes.push_back({start[s] * 3, (start[s + 1] - start[s]) * 3, materials.empty() ? fallback : materials[s]});

    VertexTable table(corners.size());
    std::vector<V3> tangents;
    mesh.indices.resize(triCount * 3);
    for (size_t t = 0; t < triCount; ++t) {
        const Corner* c = &corners[t * 3];
        const V3 e1 = points[c[1].point] - points[c[0].point], e2 = points[c[2].point] - points[c[0].point];
        const double du1 = c[1].u - c[0].u, dv1 = c[1].v - c[0].v, du2 = c[2].u - c[0].u, dv2 = c[2].v - c[0].v;
        const double uvArea = du1 * dv2 - du2 * dv1;
        const V3 tangent = (e1 * dv2 - e2 * dv1) * (uvArea < 0 ? -1.0 : 1.0);
        const uint32_t dst = start[slots[t]]++ * 3;
        for (uint32_t k = 0; k < 3; ++k) {
            const V3& n = c[k].normal;
            // + 0.0f turns -0 into +0 so equal values also have equal bytes
            const Key key{c[k].point, {float(n.x) + 0.0f, float(n.y) + 0.0f, float(n.z) + 0.0f},
                          {float(c[k].u) + 0.0f, float(c[k].v) + 0.0f}, uvArea < 0 ? 1u : 0u};
            bool isNew;
            const uint32_t index = table.Find(key, isNew);
            if (isNew) {
                const V3& p = points[key.point];
                mesh.vertices.push_back({{float(p.x), float(p.y), float(p.z)}, {key.n[0], key.n[1], key.n[2]},
                                         {0, 0, 0, 0}, {key.uv[0], key.uv[1]}});
                tangents.push_back({});
            }
            if (uvArea != 0) {
                tangents[index] = tangents[index] + tangent;
                const V3 b = (e2 * du1 - e1 * du2) * (uvArea < 0 ? -1.0 : 1.0);
                if (mesh.vertices[index].tangent[3] == 0) mesh.vertices[index].tangent[3] = Dot(Cross(n, tangent), b) < 0 ? -1.0f : 1.0f;
            }
            mesh.indices[dst + k] = index;
        }
    }

    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        Vertex& v = mesh.vertices[i];
        const V3 n{v.normal[0], v.normal[1], v.normal[2]};
        V3 t = tangents[i] - n * Dot(n, tangents[i]);
        if (!Normalize(t)) {
            t = std::fabs(n.x) < 0.9 ? Cross({1, 0, 0}, n) : Cross({0, 1, 0}, n);
            Normalize(t);
        }
        v.tangent[0] = float(t.x); v.tangent[1] = float(t.y); v.tangent[2] = float(t.z);
        if (v.tangent[3] == 0) v.tangent[3] = 1;
        for (int a = 0; a < 3; ++a) {
            mesh.boundsMin[a] = i ? std::min(mesh.boundsMin[a], v.position[a]) : v.position[a];
            mesh.boundsMax[a] = i ? std::max(mesh.boundsMax[a], v.position[a]) : v.position[a];
        }
    }
}

uint32_t MeshAssembler::DefaultMaterial()
{
    if (defaultMaterial_ == UINT32_MAX) {
        defaultMaterial_ = uint32_t(out_.materials.size());
        out_.materials.emplace_back();
        out_.materials.back().name = "(default)";
    }
    return defaultMaterial_;
}
}
