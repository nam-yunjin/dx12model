// Output convention (Direct3D): left-handed, Y up, clockwise front faces, UV origin at
// the top left, 1 unit = 1 metre. Node transforms are baked into the vertices.
#pragma once

#include "dx12model/fbx.h"
#include "dx12model/image.h"

namespace dxm {
struct Vertex {
    float position[3];
    float normal[3];
    float tangent[4]; // w = handedness: bitangent = cross(normal, tangent.xyz) * w
    float uv[2];
};
static_assert(sizeof(Vertex) == 48, "Vertex must match dxm::dx12::InputLayout()");

struct SubMesh {
    uint32_t indexStart = 0;
    uint32_t indexCount = 0;
    uint32_t material = 0;
};

struct Mesh {
    std::string name;
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<SubMesh> subMeshes;
    float boundsMin[3] = {}, boundsMax[3] = {};
};

constexpr uint32_t kNoTexture = 0xFFFFFFFFu;

struct Texture {
    std::string path;
    std::vector<uint8_t> embedded;
    std::filesystem::path file;
    Image image;
};

struct Material {
    std::string name;
    float diffuse[4] = {0.8f, 0.8f, 0.8f, 1.0f};
    uint32_t diffuseTexture = kNoTexture;
    float textureTint[4] = {1, 1, 1, 1};
    bool doubleSided = false;
};

struct Warning {
    std::string mesh;
    std::string message;
    size_t count = 0;
};

struct Model {
    std::vector<Mesh> meshes;
    std::vector<Material> materials;
    std::vector<Texture> textures;
    std::vector<Warning> warnings;
};

struct ModelOptions {
    double unitsPerMeter = 1.0;
    bool dropDegenerate = true;
    bool loadTextures = true;
    std::vector<std::filesystem::path> textureDirs;
};

fbx::Result BuildGlb(const void* data, size_t size, Model& out, const ModelOptions& options = {});
void BuildModel(const fbx::Document& doc, Model& out, const ModelOptions& options = {});

void LoadTextures(Model& model, const std::filesystem::path& modelFile, const ModelOptions& options = {});

fbx::Result Load(const std::filesystem::path& path, Model& out, const ModelOptions& options = {});
}
