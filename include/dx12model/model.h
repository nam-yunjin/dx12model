// Output convention (Direct3D): left-handed, Y up, clockwise front faces, UV origin at
// the top left, 1 unit = 1 metre. Node transforms are baked into the vertices.
//
// This header, result.h, image.h and dx12.h compile as C++14, so only the library itself needs C++17.
#pragma once

#include "dx12model/image.h"
#include "dx12model/result.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dxm {
namespace fbx {
class Document; // dx12model/fbx.h
}

struct Vertex {
    float position[3];
    float normal[3];
    float tangent[4]; // w = handedness: bitangent = cross(normal, tangent.xyz) * w
    float uv[2];
};
static_assert(sizeof(Vertex) == 48, "Vertex must match dxm::dx12::InputLayout()");

// One draw call: a range of Mesh::indices that uses one material.
struct SubMesh {
    uint32_t indexStart = 0;
    uint32_t indexCount = 0;
    uint32_t material = 0; // index into Model::materials, always valid
};

struct Mesh {
    std::string name;
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices; // triangle list
    std::vector<SubMesh> subMeshes;
    float boundsMin[3] = {}, boundsMax[3] = {};
};

constexpr uint32_t kNoTexture = 0xFFFFFFFFu;

struct Texture {
    std::string path;              // as stored in the model file, UTF-8
    std::vector<uint8_t> embedded; // image file stored inside the model; emptied by LoadTextures
    std::wstring file;             // file the image was read from; empty if embedded or not found
    Image image;                   // empty() if not loaded
};

// How the alpha of a material is used. Alpha is diffuse[3], or textureTint[3] * the texture's alpha.
enum class AlphaMode : uint8_t {
    Opaque, // ignore alpha
    Mask,   // leaves, fences: draw like Opaque, but discard pixels with alpha < Material::alphaCutoff
    Blend,  // glass: blend over what is behind, after everything else and without writing depth
};

struct Material {
    std::string name;
    float diffuse[4] = {0.8f, 0.8f, 0.8f, 1.0f}; // colour to use when there is no texture
    uint32_t diffuseTexture = kNoTexture;        // index into Model::textures
    float textureTint[4] = {1, 1, 1, 1};         // multiply the texture colour by this
    bool doubleSided = false;                    // draw without back-face culling
    AlphaMode alphaMode = AlphaMode::Opaque;
    float alphaCutoff = 0.5f;
    // FBX does not say how a texture's alpha is meant. While this is set, LoadTextures switches an
    // Opaque material to Mask if a visible part of its texture, but not all of it, is transparent.
    bool detectAlpha = false;
};

// A part of the file that was skipped or repaired. Loading still succeeds.
struct Warning {
    std::string source; // mesh or material name, or texture path; empty when it concerns the whole file
    std::string message;
    size_t count = 0; // how many times it happened
};

struct Model {
    std::vector<Mesh> meshes;
    std::vector<Material> materials;
    std::vector<Texture> textures;
    std::vector<Warning> warnings;
};

struct ModelOptions {
    double unitsPerMeter = 1.0; // size of the output: 100 gives centimetres
    bool dropDegenerate = true; // leave out zero-area triangles
    bool loadTextures = true;   // false: fill Model::textures but leave the images empty
    bool detectAlpha = true;    // FBX: cut holes where a colour texture is transparent, see Material::detectAlpha
    std::vector<std::wstring> textureDirs; // extra folders to look for texture files in
};

// Loads a binary FBX or a GLB file, textures included. On failure `out` is left empty.
Result Load(const std::wstring& path, Model& out, const ModelOptions& options = {});
Result Load(const std::string& utf8Path, Model& out, const ModelOptions& options = {});

// The same for a file that is already in memory. Texture files that are not embedded are looked up
// relative to the current directory, then in ModelOptions::textureDirs.
Result LoadMemory(const void* data, size_t size, Model& out, const ModelOptions& options = {});

// The steps Load is made of, for callers that need them one at a time. None of these load textures.
Result BuildGlb(const void* data, size_t size, Model& out, const ModelOptions& options = {});
void BuildModel(const fbx::Document& doc, Model& out, const ModelOptions& options = {});

// Decodes the image of every entry in Model::textures. `modelFile` is where relative paths start from.
void LoadTextures(Model& model, const std::wstring& modelFile, const ModelOptions& options = {});

// One attribute of every vertex as an array of its own, for engines that keep a vertex buffer per
// attribute. `out` must have room for Mesh::vertices.size() times 3, 3, 4 and 2 floats.
void CopyPositions(const Mesh& mesh, float* out);
void CopyNormals(const Mesh& mesh, float* out);
void CopyTangents(const Mesh& mesh, float* out);
void CopyUvs(const Mesh& mesh, float* out);
}
