// Built as C++14 with `using namespace std` after <windows.h>, like an older game project would.
// Checks that the public headers compile that way and that the helpers agree with Mesh::vertices.
#include <windows.h>
using namespace std;
#include "dx12model/dx12.h"

#include <cmath>
#include <cstdio>
#include <cstring>

static bool Same(const dxm::Model& a, const dxm::Model& b)
{
    if (a.meshes.size() != b.meshes.size()) return false;
    for (size_t i = 0; i < a.meshes.size(); ++i)
        if (a.meshes[i].vertices.size() != b.meshes[i].vertices.size() || a.meshes[i].indices != b.meshes[i].indices) return false;
    return true;
}

int wmain(int argc, wchar_t** argv)
{
    if (argc < 2) return 2;
    dxm::ModelOptions options;
    options.loadTextures = false;
    dxm::Model wide, narrow;
    const dxm::Result r = dxm::Load(argv[1], wide, options);
    if (!r) return printf("cannot load: %s\n", r.error.c_str()), 1;

    char utf8[4096];
    if (!WideCharToMultiByte(CP_UTF8, 0, argv[1], -1, utf8, sizeof utf8, nullptr, nullptr)) return 1;
    if (!dxm::Load(utf8, narrow, options) || !Same(wide, narrow)) return puts("the UTF-8 path gives a different model"), 1;
    if (dxm::Load("\xff\xfe.fbx", narrow, options)) return puts("an invalid path was accepted"), 1;

    for (const dxm::Mesh& mesh : wide.meshes) {
        const size_t n = mesh.vertices.size();
        vector<float> p(n * 3), nrm(n * 3), t(n * 4), uv(n * 2);
        dxm::CopyPositions(mesh, p.data());
        dxm::CopyNormals(mesh, nrm.data());
        dxm::CopyTangents(mesh, t.data());
        dxm::CopyUvs(mesh, uv.data());
        for (size_t i = 0; i < n; ++i) {
            const dxm::Vertex& v = mesh.vertices[i];
            if (memcmp(&p[i * 3], v.position, 12) || memcmp(&nrm[i * 3], v.normal, 12) || memcmp(&t[i * 4], v.tangent, 16) || memcmp(&uv[i * 2], v.uv, 8))
                return puts("a copied attribute differs from the vertex"), 1;
        }
    }
    // movable parts. That every vertex rests where the baked model has it is checked triangle by triangle in
    // tests/mesh_test.py; here it is the API: indices in range, parents first, looping, the rest pose.
    options.keepNodes = true;
    dxm::Model parts;
    if (!dxm::Load(argv[1], parts, options) || parts.meshes.size() != wide.meshes.size()) return puts("keepNodes gives different meshes"), 1;
    vector<float> pose(parts.nodes.size() * 16), again(pose.size());
    for (const dxm::Mesh& mesh : parts.meshes)
        if (mesh.node != dxm::kNoNode && mesh.node >= parts.nodes.size()) return puts("a mesh names a node that does not exist"), 1;
    for (const dxm::Animation& animation : parts.animations)
        for (const dxm::Track& track : animation.tracks) {
            const size_t keys = track.times.size();
            if (track.node >= parts.nodes.size() || !keys || track.translations.size() != keys * 3 || track.rotations.size() != keys * 4 || track.scales.size() != keys * 3)
                return puts("a track is not well formed"), 1;
            for (size_t k = 1; k < keys; ++k)
                if (track.times[k] < track.times[k - 1]) return puts("the keys of a track are out of order"), 1;
        }
    for (size_t i = 0; i < parts.nodes.size(); ++i)
        if (parts.nodes[i].parent != dxm::kNoNode && parts.nodes[i].parent >= i) return puts("a parent comes after its child"), 1;
    // looping: a whole number of rounds later the pose is the same one, and an index out of range is the rest pose
    for (uint32_t a = 0; a < parts.animations.size(); ++a) {
        const float d = parts.animations[a].duration;
        dxm::Pose(parts, a, d * 0.25f, true, pose.data());
        dxm::Pose(parts, a, d * 2.25f, true, again.data());
        for (size_t i = 0; i < pose.size(); ++i)
            if (fabsf(pose[i] - again[i]) > 1e-3f * max(1.0f, fabsf(pose[i]))) return puts("a looped animation does not repeat"), 1;
    }
    dxm::Pose(parts, dxm::kRestPose, 0, false, pose.data());
    dxm::Pose(parts, uint32_t(parts.animations.size()), 1, true, again.data());
    if (pose != again) return puts("an animation that does not exist is not the rest pose"), 1;
    puts("ok");
    return 0;
}
