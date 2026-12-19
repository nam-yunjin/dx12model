#include "mesh_builder.h"

#include <algorithm>
#include <cmath>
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

// Inverse of a transform without translation.
Affine InverseLinear(const Affine& a)
{
    const V3 c0 = a.Col(0), c1 = a.Col(1), c2 = a.Col(2);
    const double s = 1 / a.Det();
    const V3 r[3] = {Cross(c1, c2) * s, Cross(c2, c0) * s, Cross(c0, c1) * s};
    Affine out;
    for (int i = 0; i < 3; ++i) {
        out.m[i][0] = r[i].x; out.m[i][1] = r[i].y; out.m[i][2] = r[i].z;
    }
    return out;
}

void Decompose(const Affine& m, float* translation, float* rotation, float* scale)
{
    V3 c[3] = {m.Col(0), m.Col(1), m.Col(2)};
    double s[3];
    for (int i = 0; i < 3; ++i) {
        s[i] = std::sqrt(Dot(c[i], c[i]));
        if (!(s[i] > 1e-30) || !std::isfinite(s[i])) { // a flattened axis: any direction will do
            s[i] = 0;
            c[i] = {};
        } else {
            c[i] = c[i] * (1 / s[i]);
        }
    }
    if (m.Det() < 0) { // a mirror cannot be a rotation, so it goes into the scale
        s[0] = -s[0];
        c[0] = c[0] * -1.0;
    }
    for (int i = 0; i < 3; ++i)
        if (s[i] == 0) c[i] = Cross(c[(i + 1) % 3], c[(i + 2) % 3]);
    const double r[3][3] = {{c[0].x, c[1].x, c[2].x}, {c[0].y, c[1].y, c[2].y}, {c[0].z, c[1].z, c[2].z}};
    double q[4];
    const double trace = r[0][0] + r[1][1] + r[2][2];
    if (trace > 0) {
        const double k = std::sqrt(trace + 1) * 2;
        q[3] = k / 4; q[0] = (r[2][1] - r[1][2]) / k; q[1] = (r[0][2] - r[2][0]) / k; q[2] = (r[1][0] - r[0][1]) / k;
    } else {
        const int i = r[0][0] > r[1][1] ? (r[0][0] > r[2][2] ? 0 : 2) : (r[1][1] > r[2][2] ? 1 : 2), j = (i + 1) % 3, k3 = (i + 2) % 3;
        const double k = std::sqrt(std::max(0.0, 1 + r[i][i] - r[j][j] - r[k3][k3])) * 2;
        q[i] = k / 4; q[3] = (r[k3][j] - r[j][k3]) / k; q[j] = (r[j][i] + r[i][j]) / k; q[k3] = (r[k3][i] + r[i][k3]) / k;
    }
    const double length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; ++i) rotation[i] = length > 0 && std::isfinite(length) ? float(q[i] / length) : (i == 3 ? 1.0f : 0.0f);
    for (int i = 0; i < 3; ++i) {
        translation[i] = float(m.m[i][3]);
        scale[i] = float(s[i]);
    }
}

void TriangleList::Add(Corner a, Corner b, Corner c, uint32_t slot, bool swapWinding, bool dropDegenerate)
{
    if (swapWinding) std::swap(b, c);
    const V3 pa = points[a.point], e1 = points[b.point] - pa, e2 = points[c.point] - pa;
    V3 fn = Cross(e1, e2);
    // Zero area, as far as the numbers can tell: thinner than a billionth of its length. Asking for exactly
    // zero does not work, because far from the origin three points on a line stop being exactly on it. Measured
    // against the edges, the answer is the same wherever the mesh is and however large.
    const double limit = 1e-9 * std::sqrt(Dot(e1, e1) * Dot(e2, e2));
    if (!(std::sqrt(Dot(fn, fn)) > limit) || !Normalize(fn)) {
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
                if (key.point < list.influences.size()) mesh.influences.push_back(list.influences[key.point]);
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
