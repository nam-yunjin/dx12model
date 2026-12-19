// Built as C++14 with `using namespace std` after <windows.h>, like an older game project would.
// Checks that the public headers compile that way and that the helpers agree with Mesh::vertices.
#include <windows.h>
using namespace std;
#include "dx12model/dx12.h"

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
    puts("ok");
    return 0;
}
