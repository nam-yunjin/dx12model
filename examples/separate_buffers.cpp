// For an engine that already has its own mesh class: one array per vertex attribute and one index
// array per material, which is how many older Direct3D code bases keep their meshes.
//
//   cl /EHsc /Iinclude examples\separate_buffers.cpp /std:c++17 single\dx12model.cpp
#include "dx12model/model.h"

#include <cstdio>
#include <vector>

// Stands in for the engine's own mesh type.
struct EngineMesh {
    std::vector<float> positions; // 3 per vertex
    std::vector<float> normals;   // 3 per vertex
    std::vector<float> uvs;       // 2 per vertex
    struct Part {
        std::vector<uint32_t> indices;
        float colour[4];
    };
    std::vector<Part> parts; // one draw call each
};

EngineMesh Convert(const dxm::Model& model, const dxm::Mesh& mesh)
{
    EngineMesh out;
    const size_t count = mesh.vertices.size();
    out.positions.resize(count * 3);
    out.normals.resize(count * 3);
    out.uvs.resize(count * 2);
    dxm::CopyPositions(mesh, out.positions.data());
    dxm::CopyNormals(mesh, out.normals.data());
    dxm::CopyUvs(mesh, out.uvs.data());

    for (const dxm::SubMesh& subMesh : mesh.subMeshes) {
        EngineMesh::Part part;
        part.indices.assign(mesh.indices.begin() + subMesh.indexStart, mesh.indices.begin() + subMesh.indexStart + subMesh.indexCount);
        for (int i = 0; i < 4; ++i) part.colour[i] = model.materials[subMesh.material].diffuse[i];
        out.parts.push_back(part);
    }
    return out;
}

int wmain(int argc, wchar_t** argv) // wmain, so that a path with non-ASCII letters arrives intact
{
    if (argc < 2) return std::puts("usage: separate_buffers <file.fbx|file.glb>"), 2;
    dxm::ModelOptions options;
    options.loadTextures = false;
    dxm::Model model;
    const dxm::Result result = dxm::Load(argv[1], model, options);
    if (!result) return std::printf("cannot load: %s\n", result.error.c_str()), 1;

    for (const dxm::Mesh& mesh : model.meshes) {
        const EngineMesh converted = Convert(model, mesh);
        std::printf("%s: %zu vertices in three arrays, %zu draw calls\n", mesh.name.c_str(), converted.positions.size() / 3, converted.parts.size());
    }
    return 0;
}
