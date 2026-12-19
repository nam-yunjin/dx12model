#include "dx12model/model.h"

#include <algorithm>
#include <cmath>

namespace dxm {
namespace {
// Row-vector matrix (XMFLOAT4X4) of scale, then rotation, then translation.
void Compose(const float* t, const float* q, const float* s, float* m)
{
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    // columns of the rotation matrix, which are the rows of the row-vector one
    const float r[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)},
                           {2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)},
                           {2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)}};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) m[i * 4 + j] = r[i][j] * s[i];
        m[i * 4 + 3] = 0;
        m[12 + i] = t[i];
    }
    m[15] = 1;
}

void Sample(const Track& track, float time, float* t, float* q, float* s)
{
    const size_t count = track.times.size();
    const size_t next = size_t(std::upper_bound(track.times.begin(), track.times.end(), time) - track.times.begin());
    const size_t b = std::min(next, count - 1), a = next ? std::min(next - 1, count - 1) : 0;
    const float span = track.times[b] - track.times[a];
    const float f = span > 0 ? std::min(std::max((time - track.times[a]) / span, 0.0f), 1.0f) : 0.0f;
    for (int i = 0; i < 3; ++i) {
        t[i] = track.translations[a * 3 + i] + (track.translations[b * 3 + i] - track.translations[a * 3 + i]) * f;
        s[i] = track.scales[a * 3 + i] + (track.scales[b * 3 + i] - track.scales[a * 3 + i]) * f;
    }
    // Keys are close together (the loader adds keys where a rotation turns far), so a straight blend
    // of the quaternions followed by normalising is as good as a slerp.
    const float* qa = &track.rotations[a * 4];
    const float* qb = &track.rotations[b * 4];
    const float sign = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3] < 0 ? -1.0f : 1.0f;
    float length = 0;
    for (int i = 0; i < 4; ++i) {
        q[i] = qa[i] + (qb[i] * sign - qa[i]) * f;
        length += q[i] * q[i];
    }
    length = std::sqrt(length);
    for (int i = 0; i < 4; ++i) q[i] = length > 0 ? q[i] / length : (i == 3 ? 1.0f : 0.0f);
}
}

void Pose(const Model& model, uint32_t animation, float seconds, bool loop, float* out)
{
    const size_t count = model.nodes.size();
    for (size_t i = 0; i < count; ++i) Compose(model.nodes[i].translation, model.nodes[i].rotation, model.nodes[i].scale, out + i * 16);

    if (animation < model.animations.size()) {
        const Animation& a = model.animations[animation];
        float time = std::isfinite(seconds) ? seconds : 0.0f;
        if (loop && a.duration > 0) {
            time = std::fmod(time, a.duration);
            if (time < 0) time += a.duration;
        }
        time = std::min(std::max(time, 0.0f), a.duration);
        for (const Track& track : a.tracks) {
            const size_t keys = track.times.size();
            if (track.node >= count || !keys || track.translations.size() < keys * 3 || track.rotations.size() < keys * 4 || track.scales.size() < keys * 3) continue;
            float t[3], q[4], s[3];
            Sample(track, time, t, q, s);
            Compose(t, q, s, out + size_t(track.node) * 16);
        }
    }

    // A parent always comes before its children, so one pass in order turns local into model space.
    for (size_t i = 0; i < count; ++i) {
        const uint32_t parent = model.nodes[i].parent;
        if (parent >= i) continue;
        const float* p = out + size_t(parent) * 16;
        float* m = out + i * 16;
        float r[16];
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col)
                r[row * 4 + col] = m[row * 4] * p[col] + m[row * 4 + 1] * p[4 + col] + m[row * 4 + 2] * p[8 + col] + m[row * 4 + 3] * p[12 + col];
        std::copy(r, r + 16, m);
    }
}

void SkinMatrices(const Model& model, uint32_t skin, const float* pose, float* out)
{
    if (skin >= model.skins.size()) return;
    const Skin& s = model.skins[skin];
    for (size_t j = 0; j < s.joints.size(); ++j) {
        float* m = out + j * 16;
        if (s.joints[j] >= model.nodes.size() || s.inverseBind.size() < (j + 1) * 16) {
            for (int i = 0; i < 16; ++i) m[i] = i % 5 == 0 ? 1.0f : 0.0f;
            continue;
        }
        const float* a = &s.inverseBind[j * 16];
        const float* p = pose + size_t(s.joints[j]) * 16;
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col)
                m[row * 4 + col] = a[row * 4] * p[col] + a[row * 4 + 1] * p[4 + col] + a[row * 4 + 2] * p[8 + col] + a[row * 4 + 3] * p[12 + col];
    }
}

void SkinVertices(const Mesh& mesh, const float* skinMatrices, Vertex* out)
{
    const bool skinned = mesh.influences.size() == mesh.vertices.size();
    for (size_t v = 0; v < mesh.vertices.size(); ++v) {
        const Vertex& in = mesh.vertices[v];
        out[v] = in;
        if (!skinned) continue;
        float m[16] = {};
        for (int k = 0; k < 4; ++k) {
            const float w = mesh.influences[v].weights[k];
            const float* joint = skinMatrices + size_t(mesh.influences[v].joints[k]) * 16;
            if (w != 0)
                for (int i = 0; i < 16; ++i) m[i] += joint[i] * w;
        }
        // normals need the inverse transpose, which for a 3x3 is the cofactor matrix over the determinant
        const float c[3][3] = {{m[5] * m[10] - m[6] * m[9], m[6] * m[8] - m[4] * m[10], m[4] * m[9] - m[5] * m[8]},
                               {m[2] * m[9] - m[1] * m[10], m[0] * m[10] - m[2] * m[8], m[1] * m[8] - m[0] * m[9]},
                               {m[1] * m[6] - m[2] * m[5], m[2] * m[4] - m[0] * m[6], m[0] * m[5] - m[1] * m[4]}};
        const float sign = m[0] * c[0][0] + m[1] * c[0][1] + m[2] * c[0][2] < 0 ? -1.0f : 1.0f;
        float n[3], t[3];
        for (int i = 0; i < 3; ++i) {
            out[v].position[i] = in.position[0] * m[i] + in.position[1] * m[4 + i] + in.position[2] * m[8 + i] + m[12 + i];
            n[i] = (in.normal[0] * c[0][i] + in.normal[1] * c[1][i] + in.normal[2] * c[2][i]) * sign;
            t[i] = in.tangent[0] * m[i] + in.tangent[1] * m[4 + i] + in.tangent[2] * m[8 + i];
        }
        const float nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]), tl = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
        for (int i = 0; i < 3; ++i) {
            if (nl > 0) out[v].normal[i] = n[i] / nl;
            if (tl > 0) out[v].tangent[i] = t[i] / tl;
        }
        out[v].tangent[3] = in.tangent[3] * sign;
    }
}
}
