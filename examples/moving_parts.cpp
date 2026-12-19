// Parts that move on their own: a wheel, the sails of a windmill, a door. The animation comes from
// the file, so nothing about the motion is written in code. No Direct3D needed.
//
//   cl /EHsc /Iinclude examples\moving_parts.cpp /std:c++17 single\dx12model.cpp
//   moving_parts.exe tests\data\windmill.fbx
#include "dx12model/model.h"

#include <cstdio>
#include <vector>

int wmain(int argc, wchar_t** argv)
{
    if (argc < 2) return std::puts("usage: moving_parts <file.fbx|file.glb>"), 2;

    dxm::ModelOptions options;
    options.loadTextures = false;
    options.keepNodes = true; // without this every mesh is fixed in place and there is nothing to move

    dxm::Model model;
    const dxm::Result result = dxm::Load(argv[1], model, options);
    if (!result) return std::printf("cannot load: %s\n", result.error.c_str()), 1;

    for (const dxm::Animation& animation : model.animations)
        std::printf("animation %s: %.2f s, %zu moving parts\n", animation.name.c_str(), animation.duration, animation.tracks.size());

    // One matrix per node, in the layout of XMFLOAT4X4. Make the array once and fill it every frame.
    std::vector<float> pose(model.nodes.size() * 16);
    const uint32_t animation = model.animations.empty() ? dxm::kRestPose : 0;

    for (float seconds = 0; seconds <= 1.0f; seconds += 0.5f) { // in a game: the time since the object appeared
        dxm::Pose(model, animation, seconds, true, pose.data());
        std::printf("at %.1f s\n", seconds);
        for (const dxm::Mesh& mesh : model.meshes) {
            if (mesh.node == dxm::kNoNode) continue; // not a movable part: its vertices are already in place
            // This is the mesh's world matrix. In a game, multiply it by the object's own:
            //   XMMATRIX world = XMLoadFloat4x4((const XMFLOAT4X4*)matrix) * objectWorld;
            const float* matrix = &pose[mesh.node * 16];
            std::printf("  %-8s is at (%7.3f, %7.3f, %7.3f)\n", mesh.name.c_str(), matrix[12], matrix[13], matrix[14]);
        }
    }
    return 0;
}
