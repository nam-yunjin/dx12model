#include "json.h"
#include "mesh_builder.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dxm {
namespace {
using namespace detail;

uint32_t ReadU32(const uint8_t* p)
{
    uint32_t v;
    std::memcpy(&v, p, 4);
    return v;
}

enum ComponentType : size_t { Int8 = 5120, UInt8 = 5121, Int16 = 5122, UInt16 = 5123, UInt32 = 5125, Float32 = 5126 };

struct Accessor {
    const uint8_t* data = nullptr;
    size_t count = 0, stride = 0, components = 0, type = 0;
    bool normalized = false;

    explicit operator bool() const { return data != nullptr; }

    double Get(size_t element, size_t component) const
    {
        const uint8_t* p = data + element * stride;
        const auto read = [&](auto v) {
            std::memcpy(&v, p + component * sizeof v, sizeof v);
            return double(v);
        };
        switch (type) {
        case Int8: return normalized ? std::max(read(int8_t{}) / 127, -1.0) : read(int8_t{});
        case UInt8: return normalized ? read(uint8_t{}) / 255 : read(uint8_t{});
        case Int16: return normalized ? std::max(read(int16_t{}) / 32767, -1.0) : read(int16_t{});
        case UInt16: return normalized ? read(uint16_t{}) / 65535 : read(uint16_t{});
        case UInt32: return read(uint32_t{});
        default: return read(float{});
        }
    }
    V3 Vec3(size_t i) const { return {Get(i, 0), Get(i, 1), Get(i, 2)}; }
};

Affine NodeTransform(const Json& node)
{
    Affine m;
    if (const Json& a = node["matrix"]; a.Size() == 16) {
        for (size_t r = 0; r < 3; ++r)
            for (size_t c = 0; c < 4; ++c) m.m[r][c] = a[c * 4 + r].AsDouble();
        return m;
    }
    const Json &t = node["translation"], &q = node["rotation"], &s = node["scale"];
    const double x = q[size_t(0)].AsDouble(0), y = q[1].AsDouble(0), z = q[2].AsDouble(0), w = q[3].AsDouble(1);
    const double rot[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                              {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                              {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) m.m[r][c] = rot[r][c] * s[c].AsDouble(1);
        m.m[r][3] = t[r].AsDouble(0);
    }
    return m;
}

struct UvTransform {
    double offsetU = 0, offsetV = 0, scaleU = 1, scaleV = 1, cosine = 1, sine = 0;
    void Apply(double& u, double& v) const
    {
        const double x = u * scaleU, y = v * scaleV;
        u = cosine * x + sine * y + offsetU;
        v = -sine * x + cosine * y + offsetV;
    }
};

std::string PercentDecode(const std::string& s)
{
    const auto hex = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; };
    std::string out;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '%' && i + 2 < s.size() && hex(s[i + 1]) >= 0 && hex(s[i + 2]) >= 0) {
            out += char(hex(s[i + 1]) * 16 + hex(s[i + 2]));
            i += 2;
        } else {
            out += s[i];
        }
    }
    return out;
}

class Reader {
public:
    Reader(const Json& root, const uint8_t* bin, size_t binSize, Model& out, const ModelOptions& options)
        : root_(root), bin_(bin), binSize_(binSize), out_(out), options_(options), assembler_(out) {}

    void Run()
    {
        ReadMaterials();
        ReadNodes();
        for (size_t i : order_)
            if (const size_t mesh = root_["nodes"][i]["mesh"].AsIndex(); mesh < root_["meshes"].Size()) AddMesh(i, mesh);
    }

private:
    struct MaterialUv {
        size_t set = 0;
        UvTransform transform;
    };

    void Warn(const std::string& where, const char* message, size_t count = 1)
    {
        if (count) out_.warnings.push_back({where, message, count});
    }

    const uint8_t* View(size_t index, size_t& length, size_t& stride) const
    {
        const Json& view = root_["bufferViews"][index];
        const size_t offset = view["byteOffset"].AsIndex(0);
        length = view["byteLength"].AsIndex(0);
        stride = view["byteStride"].AsIndex(0);
        const bool external = root_["buffers"][size_t(0)]["uri"].Exists();
        if (view["buffer"].AsIndex() != 0 || external || offset > binSize_ || length > binSize_ - offset) return nullptr;
        return bin_ + offset;
    }

    Accessor Access(const Json& reference, size_t components) const
    {
        const Json& a = root_["accessors"][reference.AsIndex()];
        static const std::pair<const char*, size_t> kTypes[] = {{"SCALAR", 1}, {"VEC2", 2}, {"VEC3", 3}, {"VEC4", 4}, {"MAT4", 16}};
        Accessor r;
        for (const auto& [name, n] : kTypes)
            if (a["type"].string == name) r.components = n;
        r.type = a["componentType"].AsIndex(0);
        const size_t unit = r.type == Int8 || r.type == UInt8 ? 1 : r.type == Int16 || r.type == UInt16 ? 2 : r.type == UInt32 || r.type == Float32 ? 4 : 0;
        const size_t size = unit * r.components, offset = a["byteOffset"].AsIndex(0);
        size_t length = 0;
        const uint8_t* view = View(a["bufferView"].AsIndex(), length, r.stride);
        r.count = a["count"].AsIndex(0);
        r.normalized = a["normalized"].AsBool();
        if (r.stride == 0) r.stride = size;
        if (!view || !size || r.components != components || a["sparse"].Exists() || r.stride < size) return {};
        if (!r.count || r.count >= UINT32_MAX || offset > length || length - offset < size || (length - offset - size) / r.stride < r.count - 1) return {};
        r.data = view + offset;
        return r;
    }

    uint32_t TextureFor(size_t texture)
    {
        const size_t image = root_["textures"][texture]["source"].AsIndex();
        const Json& j = root_["images"][image];
        if (!j.Exists()) {
            Warn("texture " + std::to_string(texture), "texture has no PNG or JPEG image");
            return kNoTexture;
        }
        textureOfImage_.resize(root_["images"].Size(), kNoTexture);
        if (textureOfImage_[image] != kNoTexture) return textureOfImage_[image];
        Texture t;
        size_t length = 0, stride = 0;
        if (const uint8_t* view = View(j["bufferView"].AsIndex(), length, stride)) t.embedded.assign(view, view + length);
        const std::string& uri = j["uri"].string;
        const bool external = !uri.empty() && uri.compare(0, 5, "data:") != 0;
        t.path = external ? PercentDecode(uri) : j["name"].string;
        if (t.path.empty()) t.path = "image " + std::to_string(image);
        textureOfImage_[image] = uint32_t(out_.textures.size());
        out_.textures.push_back(std::move(t));
        return textureOfImage_[image];
    }

    void ReadMaterials()
    {
        for (const Json& j : root_["materials"].items) {
            const Json &pbr = j["pbrMetallicRoughness"], &old = j["extensions"]["KHR_materials_pbrSpecularGlossiness"];
            const Json& factor = old.Exists() ? old["diffuseFactor"] : pbr["baseColorFactor"];
            const Json& texture = old.Exists() ? old["diffuseTexture"] : pbr["baseColorTexture"];
            Material m;
            m.name = j["name"].string;
            for (size_t i = 0; i < 4; ++i) m.diffuse[i] = m.textureTint[i] = float(factor[i].AsDouble(1));
            m.doubleSided = j["doubleSided"].AsBool();
            if (const std::string& mode = j["alphaMode"].string; mode == "MASK" || mode == "BLEND") {
                m.alphaMode = mode == "MASK" ? AlphaMode::Mask : AlphaMode::Blend;
                const double cutoff = j["alphaCutoff"].AsDouble(0.5);
                if (cutoff >= 0 && cutoff <= 1) m.alphaCutoff = float(cutoff);
            }
            MaterialUv uv;
            if (texture.Exists()) {
                m.diffuseTexture = TextureFor(texture["index"].AsIndex());
                const Json& x = texture["extensions"]["KHR_texture_transform"];
                const Json &offset = x["offset"], &scale = x["scale"];
                const double angle = x["rotation"].AsDouble(0);
                uv.set = x["texCoord"].AsIndex(texture["texCoord"].AsIndex(0));
                uv.transform = {offset[size_t(0)].AsDouble(0), offset[1].AsDouble(0), scale[size_t(0)].AsDouble(1), scale[1].AsDouble(1), std::cos(angle), std::sin(angle)};
            }
            out_.materials.push_back(std::move(m));
            materialUvs_.push_back(uv);
        }
    }

    void ReadNodes()
    {
        const Json& nodes = root_["nodes"];
        world_.resize(nodes.Size());
        const double s = options_.unitsPerMeter;
        const Affine toOutput = Scale({s, s, -s});
        std::vector<bool> isChild(nodes.Size()), visited(nodes.Size());
        for (const Json& n : nodes.items)
            for (const Json& c : n["children"].items)
                if (const size_t i = c.AsIndex(); i < nodes.Size()) isChild[i] = true;

        const auto walk = [&](size_t from, bool draw) {
            if (from >= nodes.Size() || visited[from]) return;
            world_[from] = toOutput * NodeTransform(nodes[from]);
            visited[from] = true;
            std::vector<size_t> stack{from};
            while (!stack.empty()) {
                const size_t i = stack.back();
                stack.pop_back();
                if (draw) order_.push_back(i);
                const Json& children = nodes[i]["children"];
                for (size_t k = children.Size(); k-- > 0;) {
                    const size_t c = children[k].AsIndex();
                    if (c >= nodes.Size() || visited[c]) continue;
                    visited[c] = true;
                    world_[c] = world_[i] * NodeTransform(nodes[c]);
                    stack.push_back(c);
                }
            }
        };
        const Json& scene = root_["scenes"][root_["scene"].AsIndex(0)];
        for (const Json& n : scene["nodes"].items) walk(n.AsIndex(), true);
        for (size_t i = 0; i < nodes.Size(); ++i)
            if (!isChild[i]) walk(i, !scene.Exists()); // joints may live outside the scene
    }

    std::vector<Affine> SkinMatrices(const Json& skin) const
    {
        const Json& joints = skin["joints"];
        const Accessor inverse = Access(skin["inverseBindMatrices"], 16);
        std::vector<Affine> result(joints.Size());
        for (size_t i = 0; i < joints.Size(); ++i) {
            const size_t node = joints[i].AsIndex();
            if (node >= world_.size()) return {};
            Affine bind;
            if (inverse && i < inverse.count)
                for (size_t r = 0; r < 3; ++r)
                    for (size_t c = 0; c < 4; ++c) bind.m[r][c] = inverse.Get(i, c * 4 + r);
            result[i] = world_[node] * bind;
        }
        return result;
    }

    void AddMesh(size_t nodeIndex, size_t meshIndex)
    {
        const Json &node = root_["nodes"][nodeIndex], &mesh = root_["meshes"][meshIndex];
        std::string name = node["name"].string;
        if (name.empty()) name = mesh["name"].string;
        if (name.empty()) name = "mesh " + std::to_string(meshIndex);

        std::vector<Affine> skin;
        if (const size_t s = node["skin"].AsIndex(); s < root_["skins"].Size()) {
            skin = SkinMatrices(root_["skins"][s]);
            if (skin.empty()) Warn(name, "invalid skin ignored");
        }
        // As for FBX, the output space is mirrored, so a node that does not mirror needs its winding swapped.
        // A skinned mesh is placed by its joints alone; the transform of its own node does not count.
        const double det = (skin.empty() ? world_[nodeIndex] : skin[0]).Det();
        if (det == 0 || !std::isfinite(det)) return Warn(name, "node transform is singular, mesh skipped");

        TriangleList list;
        std::vector<uint32_t> materials;
        size_t noUv = 0;
        for (const Json& primitive : mesh["primitives"].items) AddPrimitive(primitive, name, world_[nodeIndex], skin, det < 0, list, materials, noUv);
        Warn(name, "zero-area triangles", list.degenerate);
        Warn(name, "corners without a normal got the face normal", list.badNormals);
        Warn(name, "parts without UVs", noUv);
        assembler_.Add(name, list, materials);
    }

    void AddPrimitive(const Json& primitive, const std::string& name, const Affine& world, const std::vector<Affine>& skin, bool swapWinding,
                      TriangleList& list, std::vector<uint32_t>& materials, size_t& noUv)
    {
        const size_t mode = primitive["mode"].AsIndex(4);
        if (mode < 4) return Warn(name, "points and lines skipped");
        if (primitive["extensions"]["KHR_draco_mesh_compression"].Exists()) return Warn(name, "Draco-compressed part skipped");
        const Json &attributes = primitive["attributes"], &indexRef = primitive["indices"];
        const Accessor positions = Access(attributes["POSITION"], 3), indices = Access(indexRef, 1);
        if (!positions || mode > 6 || (indexRef.Exists() && !indices)) return Warn(name, "part with unsupported or damaged vertex data skipped");

        const size_t m = primitive["material"].AsIndex();
        const bool hasMaterial = m < materialUvs_.size();
        const uint32_t material = hasMaterial ? uint32_t(m) : assembler_.DefaultMaterial();
        const uint32_t slot = uint32_t(std::find(materials.begin(), materials.end(), material) - materials.begin());
        if (slot == materials.size()) materials.push_back(material);

        const MaterialUv uv = hasMaterial ? materialUvs_[m] : MaterialUv{};
        const Accessor normals = Access(attributes["NORMAL"], 3), uvs = Access(attributes["TEXCOORD_" + std::to_string(uv.set)], 2);
        const Accessor joints = Access(attributes["JOINTS_0"], 4), weights = Access(attributes["WEIGHTS_0"], 4);
        const bool skinned = !skin.empty() && joints && weights;
        if (!uvs && hasMaterial && out_.materials[m].diffuseTexture != kNoTexture) ++noUv; // only worth telling for textured parts

        // Parts often share one big vertex buffer, so only vertices that are used get converted.
        const NormalMatrix toWorldNormal(world);
        if (remap_.size() < positions.count) remap_.resize(positions.count, UINT32_MAX);
        std::vector<Corner> vertices;
        std::vector<uint32_t> used;
        const auto vertex = [&](size_t i) -> Corner {
            if (remap_[i] != UINT32_MAX) return vertices[remap_[i]];
            remap_[i] = uint32_t(vertices.size());
            used.push_back(uint32_t(i));
            Corner c{uint32_t(list.points.size()), {}, 0, 0};
            const V3 p = positions.Vec3(i), n = normals && i < normals.count ? normals.Vec3(i) : V3{};
            if (skinned && i < joints.count && i < weights.count) {
                const Affine blend = Blend(skin, joints, weights, i);
                list.points.push_back(blend.Point(p));
                c.normal = NormalMatrix(blend)(n);
            } else {
                list.points.push_back(world.Point(p));
                c.normal = toWorldNormal(n);
            }
            if (uvs && i < uvs.count) {
                c.u = uvs.Get(i, 0);
                c.v = uvs.Get(i, 1);
                uv.transform.Apply(c.u, c.v);
            }
            vertices.push_back(c);
            return c;
        };

        const size_t count = indices ? indices.count : positions.count;
        const size_t triangles = mode == 4 ? count / 3 : count < 3 ? 0 : count - 2;
        size_t badIndex = 0;
        for (size_t t = 0; t < triangles; ++t) {
            size_t v[3] = {t * 3, t * 3 + 1, t * 3 + 2};
            if (mode == 5) {
                v[0] = t;
                v[1] = t + 1 + t % 2;
                v[2] = t + 2 - t % 2;
            } else if (mode == 6) {
                v[0] = 0;
                v[1] = t + 1;
                v[2] = t + 2;
            }
            if (indices)
                for (size_t& i : v) i = size_t(std::max(0.0, indices.Get(i, 0)));
            if (v[0] >= positions.count || v[1] >= positions.count || v[2] >= positions.count) {
                ++badIndex;
                continue;
            }
            const Corner a = vertex(v[0]), b = vertex(v[1]), c = vertex(v[2]);
            list.Add(a, b, c, slot, swapWinding, options_.dropDegenerate);
        }
        for (uint32_t i : used) remap_[i] = UINT32_MAX;
        Warn(name, "triangles with an invalid index dropped", badIndex);
    }

    static Affine Blend(const std::vector<Affine>& skin, const Accessor& joints, const Accessor& weights, size_t vertex)
    {
        Affine blend = Scale({0, 0, 0});
        double total = 0;
        for (size_t k = 0; k < 4; ++k) {
            const double w = weights.Get(vertex, k), joint = joints.Get(vertex, k);
            if (!(w > 0) || !(joint >= 0 && joint < double(skin.size()))) continue;
            total += w;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 4; ++c) blend.m[r][c] += skin[size_t(joint)].m[r][c] * w;
        }
        if (!(total > 0)) return skin[0];
        for (auto& row : blend.m)
            for (double& x : row) x /= total;
        return blend;
    }

    const Json& root_;
    const uint8_t* bin_;
    size_t binSize_;
    Model& out_;
    const ModelOptions& options_;
    MeshAssembler assembler_;
    std::vector<uint32_t> textureOfImage_;
    std::vector<MaterialUv> materialUvs_;
    std::vector<Affine> world_;
    std::vector<size_t> order_;
    std::vector<uint32_t> remap_;
};
}

Result BuildGlb(const void* data, size_t size, Model& out, const ModelOptions& options)
{
    out = {};
    const auto* bytes = static_cast<const uint8_t*>(data);
    const auto fail = [](std::string why, size_t offset) { return Result{false, std::move(why), offset}; };
    if (size < 20 || std::memcmp(bytes, "glTF", 4)) return fail("not a GLB file", 0);
    if (ReadU32(bytes + 4) != 2) return fail("only glTF 2.0 is supported", 4);
    if (ReadU32(bytes + 8) > size) return fail("file is cut off", size);
    size = ReadU32(bytes + 8);

    std::string_view text;
    const uint8_t* bin = bytes;
    size_t binSize = 0;
    for (size_t pos = 12; pos <= size && size - pos >= 8;) {
        const size_t length = ReadU32(bytes + pos);
        const uint32_t type = ReadU32(bytes + pos + 4);
        if (length > size - pos - 8) return fail("chunk is cut off", pos);
        if (type == 0x4E4F534A && text.empty()) text = {reinterpret_cast<const char*>(bytes + pos + 8), length}; // "JSON"
        if (type == 0x004E4942 && !binSize) { // "BIN\0"
            bin = bytes + pos + 8;
            binSize = length;
        }
        pos += 8 + (length + 3) / 4 * 4;
    }
    while (!text.empty() && text.back() == '\0') text.remove_suffix(1); // some exporters pad with zeros instead of spaces
    Json root;
    if (!Json::Parse(text, root) || root.type != Json::Object) return fail("the JSON part is damaged", 20);
    for (const Json& e : root["extensionsRequired"].items)
        if (e.string != "KHR_texture_transform" && e.string != "KHR_mesh_quantization" && e.string.compare(0, 14, "KHR_materials_") != 0)
            return fail("needs the unsupported extension " + e.string, 20);
    Reader(root, bin, binSize, out, options).Run();
    return {};
}
}
