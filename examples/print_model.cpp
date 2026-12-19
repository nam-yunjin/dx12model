// The smallest use of the library: load a model and say what is in it. No Direct3D needed.
//
//   cl /EHsc /Iinclude examples\print_model.cpp /std:c++17 single\dx12model.cpp
//   print_model.exe model.fbx
#include "dx12model/model.h"

#include <cstdio>

int wmain(int argc, wchar_t** argv) // wmain, so that a path with non-ASCII letters arrives intact
{
    if (argc < 2) return std::puts("usage: print_model <file.fbx|file.glb>"), 2;

    dxm::ModelOptions options;
    options.loadTextures = false; // the images are not needed here, only their names

    dxm::Model model;
    const dxm::Result result = dxm::Load(argv[1], model, options); // a path can also be UTF-8 in a std::string
    if (!result) return std::printf("cannot load: %s\n", result.error.c_str()), 1;

    for (const dxm::Mesh& mesh : model.meshes) {
        std::printf("mesh %s: %zu vertices, %zu triangles\n", mesh.name.c_str(), mesh.vertices.size(), mesh.indices.size() / 3);
        for (const dxm::SubMesh& part : mesh.subMeshes) {
            const dxm::Material& material = model.materials[part.material];
            std::printf("  %u triangles drawn with %s", part.indexCount / 3, material.name.c_str());
            if (material.diffuseTexture != dxm::kNoTexture) std::printf(" (%s)", model.textures[material.diffuseTexture].path.c_str());
            std::putchar('\n');
        }
    }
    // Loading succeeds even when a part of the file had to be skipped or repaired; this is where it says so.
    for (const dxm::Warning& warning : model.warnings) std::printf("warning: %s: %s\n", warning.source.c_str(), warning.message.c_str());
    return 0;
}
