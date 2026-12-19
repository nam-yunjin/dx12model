#pragma once

#include "dx12model/model.h"

#include <algorithm>
#include <cmath>

namespace dxm::detail {
struct V3 { double x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

inline bool Normalize(V3& v)
{
    const double len = std::sqrt(Dot(v, v));
    if (!(len > 1e-30) || !std::isfinite(len)) return false;
    v = v * (1.0 / len);
    return true;
}

struct Affine {
    double m[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};

    V3 Point(V3 p) const { return Vector(p) + V3{m[0][3], m[1][3], m[2][3]}; }
    V3 Vector(V3 p) const
    {
        return {m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z,
                m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z,
                m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z};
    }
    V3 Col(int c) const { return {m[0][c], m[1][c], m[2][c]}; }
    double Det() const { return Dot(Col(0), Cross(Col(1), Col(2))); }
};

inline Affine operator*(const Affine& a, const Affine& b)
{
    Affine r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j) {
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
            if (j == 3) r.m[i][j] += a.m[i][3];
        }
    return r;
}

inline Affine Scale(V3 s)
{
    Affine r;
    r.m[0][0] = s.x; r.m[1][1] = s.y; r.m[2][2] = s.z;
    return r;
}

// Inverse transpose, so normals stay perpendicular under non-uniform scale. Results are not normalized.
struct NormalMatrix {
    V3 x, y, z;
    explicit NormalMatrix(const Affine& a)
    {
        const V3 c0 = a.Col(0), c1 = a.Col(1), c2 = a.Col(2);
        const double s = 1 / a.Det();
        x = Cross(c1, c2) * s;
        y = Cross(c2, c0) * s;
        z = Cross(c0, c1) * s;
    }
    V3 operator()(V3 n) const { return x * n.x + y * n.y + z * n.z; }
};

// Inverse of a transform without translation.
Affine InverseLinear(const Affine& a);
// Splits a transform into scale, then rotation (quaternion x, y, z, w), then translation. Exact for what a
// node holds: a rotation of an axis-aligned scale.
void Decompose(const Affine& m, float* translation, float* rotation, float* scale);

inline bool KeepNodes(const ModelOptions& o) { return o.keepNodes || o.keepSkin; }

// The row-vector layout the public API uses for matrices.
inline void ToFloat16(const Affine& a, float* out)
{
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col) out[row * 4 + col] = col == 3 ? (row == 3 ? 1.0f : 0.0f) : float(a.m[col][row]);
}

struct Corner {
    uint32_t point;
    V3 normal;
    double u, v;
};

// A corner as it is kept until the mesh is assembled: the normal already of unit length and as the vertex
// will hold it. A third smaller than Corner, and a large mesh has millions.
struct PackedCorner {
    uint32_t point;
    float normal[3];
    double u, v;
};

struct TriangleList {
    std::vector<V3> points;
    std::vector<PackedCorner> corners;
    std::vector<uint32_t> slots;
    std::vector<Influence> influences; // one per point, or empty for a mesh that does not bend
    size_t badNormals = 0, degenerate = 0;
    bool mirroredLater = false; // the mesh is drawn through a mirror, so a triangle faces the other way than its order says

    // Room for that many more triangles, so that the arrays are not copied again and again as they grow.
    // Called once per part of a mesh, so it at least doubles what is there.
    void Reserve(size_t triangles)
    {
        const size_t need = slots.size() + triangles;
        if (need <= slots.capacity()) return;
        const size_t room = std::max(need, slots.capacity() * 2);
        corners.reserve(room * 3);
        slots.reserve(room);
    }
    void Add(Corner a, Corner b, Corner c, uint32_t slot, bool swapWinding, bool dropDegenerate);
};

class MeshAssembler {
public:
    explicit MeshAssembler(Model& model) : out_(model) {}

    void Add(const std::string& name, const TriangleList& list, const std::vector<uint32_t>& materials);
    uint32_t DefaultMaterial();

private:
    Model& out_;
    uint32_t defaultMaterial_ = UINT32_MAX;
};
}
