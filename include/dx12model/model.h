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

// The joints one vertex of a mesh that bends follows, and how much each. The weights add up to 1;
// an unused slot has weight 0.
struct Influence {
    uint16_t joints[4]; // indices into Skin::joints
    float weights[4];
};
static_assert(sizeof(Influence) == 24, "Influence must match dxm::dx12::SkinInputLayout()");

struct Mesh {
    std::string name;
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices; // triangle list
    std::vector<SubMesh> subMeshes;
    float boundsMin[3] = {}, boundsMax[3] = {};
    uint32_t node = 0xFFFFFFFFu; // with ModelOptions::keepNodes: the node the vertices are relative to
    // With ModelOptions::keepSkin, for a mesh that bends: its skin, and one entry per vertex. The
    // vertices are then in the pose the mesh was bound in and `node` is not used.
    uint32_t skin = 0xFFFFFFFFu;
    std::vector<Influence> influences;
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

constexpr uint32_t kNoNode = 0xFFFFFFFFu;

// A part that can move on its own around its own origin, such as a wheel or the sails of a windmill.
// Nodes exist only with ModelOptions::keepNodes. The rest pose is relative to the parent: scale,
// then rotate, then move.
struct Node {
    std::string name;
    uint32_t parent = kNoNode; // index into Model::nodes, always smaller than the node's own index
    float translation[3] = {0, 0, 0};
    float rotation[4] = {0, 0, 0, 1}; // quaternion x, y, z, w
    float scale[3] = {1, 1, 1};
};

// How one node moves. Every key holds the node's whole placement relative to its parent, like Node does.
struct Track {
    uint32_t node = 0;
    std::vector<float> times;        // seconds from the start of the animation, ascending
    std::vector<float> translations; // 3 per key
    std::vector<float> rotations;    // 4 per key
    std::vector<float> scales;       // 3 per key
};

struct Animation {
    std::string name;
    float duration = 0; // seconds
    std::vector<Track> tracks;
};

constexpr uint32_t kNoSkin = 0xFFFFFFFFu;

// The skeleton a mesh bends with. Its joints are ordinary nodes, so an animation moves them like any other.
struct Skin {
    std::vector<uint32_t> joints;   // indices into Model::nodes
    std::vector<float> inverseBind; // 16 floats per joint, laid out like XMFLOAT4X4: from the mesh as bound to the joint
};

struct Model {
    std::vector<Mesh> meshes;
    std::vector<Material> materials;
    std::vector<Texture> textures;
    std::vector<Node> nodes;           // empty without ModelOptions::keepNodes
    std::vector<Animation> animations; // empty without ModelOptions::keepNodes
    std::vector<Skin> skins;           // empty without ModelOptions::keepSkin
    std::vector<Warning> warnings;
};

struct ModelOptions {
    double unitsPerMeter = 1.0; // size of the output: 100 gives centimetres
    bool dropDegenerate = true; // leave out zero-area triangles
    bool loadTextures = true;   // false: fill Model::textures but leave the images empty
    bool detectAlpha = true;    // FBX: cut holes where a colour texture is transparent, see Material::detectAlpha
    // false: every mesh is placed in the model once and for all. true: the parts stay movable. Vertices
    // are then relative to Mesh::node, and Pose says where each node is.
    bool keepNodes = false;
    // true: a mesh with a skeleton keeps it, see Mesh::skin, and bends when its joints move. Turns
    // keepNodes on as well. false: such a mesh is fixed in its rest pose.
    bool keepSkin = false;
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

constexpr uint32_t kRestPose = 0xFFFFFFFFu;

// Where every node is, `seconds` into Model::animations[animation] or at rest for kRestPose. Writes 16
// floats per node, laid out like XMFLOAT4X4 (the translation is in the last row), relative to the
// model: draw a mesh with out[mesh.node] * the model's own world matrix. With `loop`, time past the
// end starts over; without it the last key is held. Does not allocate.
void Pose(const Model& model, uint32_t animation, float seconds, bool loop, float* out);

// What a vertex shader needs to bend a mesh: one matrix per joint of Model::skins[skin], 16 floats
// each, for a pose that Pose wrote. A vertex goes to the sum over its four joints of
// weight * (position * out[joint]), relative to the model.
void SkinMatrices(const Model& model, uint32_t skin, const float* pose, float* out);

// The same bending without a shader: writes Mesh::vertices.size() vertices as SkinMatrices places them.
void SkinVertices(const Mesh& mesh, const float* skinMatrices, Vertex* out);

// One attribute of every vertex as an array of its own, for engines that keep a vertex buffer per
// attribute. `out` must have room for Mesh::vertices.size() times 3, 3, 4 and 2 floats.
void CopyPositions(const Mesh& mesh, float* out);
void CopyNormals(const Mesh& mesh, float* out);
void CopyTangents(const Mesh& mesh, float* out);
void CopyUvs(const Mesh& mesh, float* out);
}
