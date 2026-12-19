// Meshes that bend: a flag, an arm, a tail. Each vertex follows up to four joints of a skeleton, and
// the animation of the joints comes from the file. No Direct3D needed.
//
//   cl /EHsc /Iinclude examples\bending_mesh.cpp /std:c++17 single\dx12model.cpp
//   bending_mesh.exe tests\data\flag.glb
#include "dx12model/model.h"

#include <cstdio>
#include <vector>

int wmain(int argc, wchar_t** argv)
{
    if (argc < 2) return std::puts("usage: bending_mesh <file.fbx|file.glb>"), 2;

    dxm::ModelOptions options;
    options.loadTextures = false;
    options.keepSkin = true; // without this a mesh with a skeleton is fixed in its rest pose

    dxm::Model model;
    const dxm::Result result = dxm::Load(argv[1], model, options);
    if (!result) return std::printf("cannot load: %s\n", result.error.c_str()), 1;

    std::vector<float> pose(model.nodes.size() * 16); // one matrix per node, as for moving parts
    std::vector<float> joints;                        // one matrix per joint of a skin
    std::vector<dxm::Vertex> bent;
    const uint32_t animation = model.animations.empty() ? dxm::kRestPose : 0;

    for (float seconds = 0; seconds <= 1.0f; seconds += 0.5f) {
        dxm::Pose(model, animation, seconds, true, pose.data());
        std::printf("at %.1f s\n", seconds);
        for (const dxm::Mesh& mesh : model.meshes) {
            if (mesh.skin == dxm::kNoSkin) continue; // does not bend: draw it with pose[mesh.node], see moving_parts.cpp

            // These matrices are what the vertex shader needs. In a game, copy them to a buffer every frame:
            //   memcpy(mappedBones, joints.data(), joints.size() * sizeof(float));
            joints.resize(model.skins[mesh.skin].joints.size() * 16);
            dxm::SkinMatrices(model, mesh.skin, pose.data(), joints.data());

            // The shader then does, for every vertex, what SkinVertices does here on the CPU:
            //   position = sum of weights[k] * mul(float4(position, 1), bones[joints[k]])
            bent.resize(mesh.vertices.size());
            dxm::SkinVertices(mesh, joints.data(), bent.data());

            size_t far = 0; // the vertex that has moved most
            float most = -1;
            for (size_t i = 0; i < bent.size(); ++i) {
                float d = 0;
                for (int k = 0; k < 3; ++k) d += (bent[i].position[k] - mesh.vertices[i].position[k]) * (bent[i].position[k] - mesh.vertices[i].position[k]);
                if (d > most) most = d, far = i;
            }
            std::printf("  %-8s %zu joints, vertex %zu went from (%6.3f, %6.3f, %6.3f) to (%6.3f, %6.3f, %6.3f)\n", mesh.name.c_str(),
                        model.skins[mesh.skin].joints.size(), far, mesh.vertices[far].position[0], mesh.vertices[far].position[1],
                        mesh.vertices[far].position[2], bent[far].position[0], bent[far].position[1], bent[far].position[2]);
        }
    }
    return 0;
}
