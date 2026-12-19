#include "dx12model/model.h"

#include "dx12model/fbx.h"

#include "mesh_builder.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <unordered_map>

namespace dxm {
namespace {
using fbx::Document;
using fbx::Node;
using fbx::Property;
using fbx::Span;
using namespace detail;

Affine Translate(V3 t)
{
    Affine r;
    r.m[0][3] = t.x; r.m[1][3] = t.y; r.m[2][3] = t.z;
    return r;
}

Affine RotateAxis(int axis, double degrees)
{
    const double a = degrees * 3.14159265358979323846 / 180.0, c = std::cos(a), s = std::sin(a);
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    Affine r;
    r.m[u][u] = c; r.m[u][v] = -s;
    r.m[v][u] = s; r.m[v][v] = c;
    return r;
}

// FBX order "XYZ" means X is applied first, so the matrix is Rz * Ry * Rx.
Affine Rotate(V3 deg, int64_t order = 0)
{
    static const int kOrders[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 2, 0}, {1, 0, 2}, {2, 0, 1}, {2, 1, 0}};
    const int* o = kOrders[order >= 0 && order < 6 ? order : 0];
    const double d[3] = {deg.x, deg.y, deg.z};
    return RotateAxis(o[2], d[o[2]]) * RotateAxis(o[1], d[o[1]]) * RotateAxis(o[0], d[o[0]]);
}

Affine InverseRotation(const Affine& r)
{
    Affine t;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) t.m[i][j] = r.m[j][i];
    return t;
}

const Node* FindP(const Document& doc, const Node& object, std::string_view name)
{
    const Node* props = doc.FindChild(object, "Properties70");
    if (!props) return nullptr;
    for (const Node* p = doc.FirstChild(*props); p; p = doc.NextSibling(*p))
        if (const Property* n = doc.Prop(*p, 0); n && n->AsString() == name) return p;
    return nullptr;
}

double PDouble(const Document& doc, const Node& object, std::string_view name, double fallback)
{
    const Node* p = FindP(doc, object, name);
    const Property* v = p ? doc.Prop(*p, 4) : nullptr;
    return v ? v->AsDouble(fallback) : fallback;
}

V3 PVec(const Document& doc, const Node& object, std::string_view name, V3 fallback = {})
{
    const Node* p = FindP(doc, object, name);
    if (!p || p->propCount < 7) return fallback;
    return {doc.Prop(*p, 4)->AsDouble(), doc.Prop(*p, 5)->AsDouble(), doc.Prop(*p, 6)->AsDouble()};
}

std::string ObjectName(const Document& doc, const Node& n)
{
    const Property* p = doc.Prop(n, 1);
    std::string_view s = p ? p->AsString() : std::string_view{};
    return std::string(s.substr(0, s.find('\0')));
}

// Translation * RotationOffset * RotationPivot * Pre * R * Post^-1 * RotationPivot^-1
//             * ScalingOffset * ScalingPivot * S * ScalingPivot^-1
Affine LocalTransform(const Document& doc, const Node& model)
{
    const V3 rp = PVec(doc, model, "RotationPivot"), sp = PVec(doc, model, "ScalingPivot");
    return Translate(PVec(doc, model, "Lcl Translation") + PVec(doc, model, "RotationOffset") + rp) *
           Rotate(PVec(doc, model, "PreRotation")) *
           Rotate(PVec(doc, model, "Lcl Rotation"), int64_t(PDouble(doc, model, "RotationOrder", 0))) *
           InverseRotation(Rotate(PVec(doc, model, "PostRotation"))) *
           Translate(PVec(doc, model, "ScalingOffset") + sp - rp) *
           Scale(PVec(doc, model, "Lcl Scaling", {1, 1, 1})) * Translate(sp * -1.0);
}

// Offset that applies to the mesh attached to a node but not to the node's children.
Affine GeometricTransform(const Document& doc, const Node& model)
{
    return Translate(PVec(doc, model, "GeometricTranslation")) * Rotate(PVec(doc, model, "GeometricRotation")) *
           Scale(PVec(doc, model, "GeometricScaling", {1, 1, 1}));
}

Affine AxisConversion(const Document& doc, double unitsPerMeter)
{
    int64_t axis[3] = {0, 1, 2};
    double sign[3] = {1, 1, 1};
    double cmPerUnit = 1.0;
    if (const Node* gs = doc.FindChild(doc.Root(), "GlobalSettings")) {
        static const char* const kAxis[3] = {"CoordAxis", "UpAxis", "FrontAxis"};
        static const char* const kSign[3] = {"CoordAxisSign", "UpAxisSign", "FrontAxisSign"};
        int64_t a[3];
        unsigned seen = 0;
        for (int i = 0; i < 3; ++i) {
            a[i] = int64_t(PDouble(doc, *gs, kAxis[i], double(axis[i])));
            if (a[i] >= 0 && a[i] < 3) seen |= 1u << a[i];
        }
        if (seen == 7)
            for (int i = 0; i < 3; ++i) {
                axis[i] = a[i];
                sign[i] = PDouble(doc, *gs, kSign[i], 1) < 0 ? -1.0 : 1.0;
            }
        cmPerUnit = PDouble(doc, *gs, "UnitScaleFactor", 1.0);
        if (!(cmPerUnit > 0) || !std::isfinite(cmPerUnit)) cmPerUnit = 1.0;
    }
    const double s = cmPerUnit * 0.01 * unitsPerMeter;
    Affine r = Scale({0, 0, 0});
    r.m[0][axis[0]] = sign[0] * s;
    r.m[1][axis[1]] = sign[1] * s;
    r.m[2][axis[2]] = -sign[2] * s; // FBX "front" points at the viewer; mirroring it makes the space left-handed
    return r;
}

struct Layer {
    enum Mapping { None, PolygonVertex, ControlPoint, Polygon, AllSame } mapping = None;
    bool indexed = false;
    Span<double> values;
    Span<int32_t> indices;

    int64_t Index(size_t corner, size_t controlPoint, size_t polygon, size_t components) const
    {
        size_t i = 0;
        switch (mapping) {
        case None: return -1;
        case PolygonVertex: i = corner; break;
        case ControlPoint: i = controlPoint; break;
        case Polygon: i = polygon; break;
        case AllSame: break;
        }
        if (indexed) {
            if (i >= indices.size || indices[i] < 0) return -1;
            i = size_t(indices[i]);
        }
        return i < values.size / components ? int64_t(i) : -1;
    }
};

Layer::Mapping ParseMapping(const Document& doc, const Node& element)
{
    const Node* n = doc.FindChild(element, "MappingInformationType");
    const Property* p = n ? doc.Prop(*n, 0) : nullptr;
    const std::string_view s = p ? p->AsString() : std::string_view{};
    if (s == "ByPolygonVertex") return Layer::PolygonVertex;
    if (s == "ByVertice" || s == "ByVertex" || s == "ByControlPoint") return Layer::ControlPoint;
    if (s == "ByPolygon") return Layer::Polygon;
    if (s == "AllSame") return Layer::AllSame;
    return Layer::None;
}

const Property* ChildProp(const Document& doc, const Node& n, std::string_view name)
{
    const Node* c = doc.FindChild(n, name);
    return c ? doc.Prop(*c, 0) : nullptr;
}

Layer ReadLayer(const Document& doc, const Node& geometry, const char* element, const char* values, const char* indices)
{
    Layer l;
    const Node* e = doc.FindChild(geometry, element);
    if (!e) return l;
    const Property* v = ChildProp(doc, *e, values);
    if (!v || v->AsDoubles().empty()) return l;
    l.mapping = ParseMapping(doc, *e);
    l.values = v->AsDoubles();
    const Property* ref = ChildProp(doc, *e, "ReferenceInformationType");
    l.indexed = ref && ref->AsString() != "Direct";
    if (const Property* i = ChildProp(doc, *e, indices)) l.indices = i->AsInt32s();
    return l;
}

bool Triangulate(const std::vector<V3>& p, std::vector<uint32_t>& out)
{
    const uint32_t n = uint32_t(p.size());
    const auto fan = [&] {
        for (uint32_t i = 1; i + 1 < n; ++i) out.insert(out.end(), {0u, i, i + 1});
    };
    if (n == 3) {
        fan();
        return true;
    }
    V3 normal;
    for (uint32_t i = 1; i + 1 < n; ++i) normal = normal + Cross(p[i] - p[0], p[i + 1] - p[0]);
    if (!Normalize(normal)) {
        fan();
        return false;
    }
    const auto turn = [&](uint32_t a, uint32_t b, uint32_t c) { return Dot(Cross(p[b] - p[a], p[c] - p[a]), normal); };

    if (n == 4) {
        if (turn(0, 1, 2) > 0 && turn(0, 2, 3) > 0) out.insert(out.end(), {0u, 1u, 2u, 0u, 2u, 3u});
        else out.insert(out.end(), {1u, 2u, 3u, 1u, 3u, 0u});
        return true;
    }

    const size_t begin = out.size();
    std::vector<uint32_t> ring(n);
    for (uint32_t i = 0; i < n; ++i) ring[i] = i;
    while (ring.size() > 3 && n <= 4096) {
        const size_t m = ring.size();
        size_t ear = m;
        for (size_t i = 0; i < m && ear == m; ++i) {
            const uint32_t a = ring[(i + m - 1) % m], b = ring[i], c = ring[(i + 1) % m];
            if (turn(a, b, c) <= 0) continue;
            bool blocked = false;
            for (uint32_t q : ring) {
                if (q == a || q == b || q == c) continue;
                if (turn(a, b, q) >= 0 && turn(b, c, q) >= 0 && turn(c, a, q) >= 0) {
                    blocked = true;
                    break;
                }
            }
            if (!blocked) ear = i;
        }
        if (ear == m) break;
        out.insert(out.end(), {ring[(ear + m - 1) % m], ring[ear], ring[(ear + 1) % m]});
        ring.erase(ring.begin() + std::ptrdiff_t(ear));
    }
    if (ring.size() != 3) {
        out.resize(begin);
        fan();
        return false;
    }
    out.insert(out.end(), ring.begin(), ring.end());
    return true;
}

struct MeshBuilder {
    const Document& doc;
    const ModelOptions& opt;
    Model& out;
    MeshAssembler& assembler;

    void Build(const Node& geometry, const std::string& name, const Affine& world, const std::vector<uint32_t>& materials)
    {
        const Property* vp = ChildProp(doc, geometry, "Vertices");
        const Property* ip = ChildProp(doc, geometry, "PolygonVertexIndex");
        const Span<double> src = vp ? vp->AsDoubles() : Span<double>{};
        const Span<int32_t> poly = ip ? ip->AsInt32s() : Span<int32_t>{};
        const size_t pointCount = src.size / 3;
        const auto warn = [&](const char* msg, size_t count) { if (count) out.warnings.push_back({name, msg, count}); };
        if (!pointCount || poly.empty()) return warn("mesh has no polygons, skipped", 1);

        const double det = world.Det();
        if (det == 0 || !std::isfinite(det)) return warn("node transform is singular, mesh skipped", 1);
        // FBX front faces are counter-clockwise, Direct3D's are clockwise. Mirroring the space moves the
        // viewer along with the mesh, so the on-screen order stays counter-clockwise and has to be swapped.
        // A node with negative scale mirrors once more and cancels that out.
        const bool swapWinding = det < 0;
        const NormalMatrix toWorldNormal(world);

        TriangleList list;
        std::vector<V3>& points = list.points;
        points.resize(pointCount);
        for (size_t i = 0; i < pointCount; ++i) points[i] = world.Point({src[i * 3], src[i * 3 + 1], src[i * 3 + 2]});

        const Layer normals = ReadLayer(doc, geometry, "LayerElementNormal", "Normals", "NormalsIndex");
        const Layer uvs = ReadLayer(doc, geometry, "LayerElementUV", "UV", "UVIndex");
        Layer::Mapping matMapping = Layer::None;
        Span<int32_t> matIds;
        if (const Node* e = doc.FindChild(geometry, "LayerElementMaterial")) {
            matMapping = ParseMapping(doc, *e);
            if (const Property* p = ChildProp(doc, *e, "Materials")) matIds = p->AsInt32s();
        }

        list.corners.reserve(poly.size * 3 / 2);
        size_t badPoly = 0, badUv = 0, fanned = 0, badMat = 0;

        std::vector<Corner> face;
        std::vector<V3> facePoints;
        std::vector<uint32_t> tris;
        size_t polygon = 0;
        for (size_t first = 0; first < poly.size; ++polygon) {
            size_t last = first;
            while (last < poly.size && poly[last] >= 0) ++last; // a negative index (~i) closes the polygon
            const size_t n = last - first + 1;
            bool valid = last < poly.size && n >= 3;
            face.clear();
            facePoints.clear();
            for (size_t c = first; valid && c <= last; ++c) {
                const uint32_t point = uint32_t(poly[c] < 0 ? ~poly[c] : poly[c]);
                if (point >= pointCount) { valid = false; break; }
                Corner k{point, {}, 0, 0};
                if (const int64_t i = normals.Index(c, point, polygon, 3); i >= 0) {
                    const double* v = normals.values.data + i * 3;
                    k.normal = toWorldNormal({v[0], v[1], v[2]});
                }
                if (const int64_t i = uvs.Index(c, point, polygon, 2); i >= 0) {
                    k.u = uvs.values[size_t(i) * 2];
                    k.v = 1.0 - uvs.values[size_t(i) * 2 + 1];
                } else if (uvs.mapping != Layer::None) {
                    ++badUv;
                }
                face.push_back(k);
                facePoints.push_back(points[point]);
            }
            first = last + 1;
            if (!valid) { ++badPoly; continue; }

            uint32_t slot = 0;
            if (matMapping == Layer::Polygon || matMapping == Layer::AllSame) {
                const size_t i = matMapping == Layer::Polygon ? polygon : 0;
                if (i < matIds.size && matIds[i] >= 0 && size_t(matIds[i]) < materials.size()) slot = uint32_t(matIds[i]);
                else if (!materials.empty()) ++badMat;
            }

            tris.clear();
            if (!Triangulate(facePoints, tris)) ++fanned;
            for (size_t t = 0; t < tris.size(); t += 3)
                list.Add(face[tris[t]], face[tris[t + 1]], face[tris[t + 2]], slot, swapWinding, opt.dropDegenerate);
        }

        warn("invalid polygons dropped", badPoly);
        warn("zero-area triangles", list.degenerate);
        warn("degenerate or self-intersecting polygons, split as a fan", fanned);
        warn(normals.mapping == Layer::None ? "no normals in file, flat normals generated" : "zero-length or missing normals replaced by the face normal", list.badNormals);
        // only worth telling when something would be drawn with a texture
        bool textured = false;
        for (uint32_t m : materials) textured |= m < out.materials.size() && out.materials[m].diffuseTexture != kNoTexture;
        warn("no UVs in file", uvs.mapping == Layer::None && textured ? 1 : 0);
        warn("corners with an invalid UV index", badUv);
        warn("polygons with an invalid material index", badMat);
        assembler.Add(name, list, materials);
    }
};
}

void BuildModel(const Document& doc, Model& out, const ModelOptions& options)
{
    out = {};
    const Node* objects = doc.FindChild(doc.Root(), "Objects");
    const Node* connections = doc.FindChild(doc.Root(), "Connections");
    if (!objects || !connections) {
        out.warnings.push_back({"", "file has no Objects or Connections section", 1});
        return;
    }

    std::unordered_map<int64_t, const Node*> byId;
    std::unordered_map<int64_t, uint32_t> materialIndex;
    for (const Node* o = doc.FirstChild(*objects); o; o = doc.NextSibling(*o)) {
        const Property* id = doc.Prop(*o, 0);
        if (!id || !id->IsInteger()) continue;
        byId[id->AsInt()] = o;
        if (o->name == "Material") {
            materialIndex[id->AsInt()] = uint32_t(out.materials.size());
            Material m;
            m.name = ObjectName(doc, *o);
            const V3 d = PVec(doc, *o, "DiffuseColor", {0.8, 0.8, 0.8});
            m.diffuse[0] = float(d.x); m.diffuse[1] = float(d.y); m.diffuse[2] = float(d.z);
            // Exporters disagree here: some write Opacity, others only how much light passes through.
            const V3 through = PVec(doc, *o, "TransparentColor", {1, 1, 1});
            double opacity = 1 - PDouble(doc, *o, "TransparencyFactor", 0) * (through.x + through.y + through.z) / 3;
            if (FindP(doc, *o, "Opacity")) opacity = PDouble(doc, *o, "Opacity", 1);
            // a fully invisible material is an exporter's default, not what the artist saw
            if (opacity > 0 && opacity < 1) {
                m.diffuse[3] = m.textureTint[3] = float(opacity);
                m.alphaMode = AlphaMode::Blend;
            }
            out.materials.push_back(std::move(m));
        }
    }

    struct Links {
        int64_t parent = 0;
        std::vector<const Node*> geometry;
        std::vector<uint32_t> materials;
    };
    std::unordered_map<int64_t, Links> models;
    std::vector<std::pair<uint32_t, int64_t>> diffuseLinks, alphaLinks;
    std::unordered_map<int64_t, const Node*> videoOfTexture;
    for (const Node* c = doc.FirstChild(*connections); c; c = doc.NextSibling(*c)) {
        if (c->propCount < 3) continue;
        const std::string_view kind = doc.Prop(*c, 0)->AsString();
        const int64_t childId = doc.Prop(*c, 1)->AsInt(), parentId = doc.Prop(*c, 2)->AsInt();
        const auto child = byId.find(childId), parent = byId.find(parentId);
        if (child == byId.end() || parent == byId.end()) continue;
        if (kind == "OO" && parent->second->name == "Model") {
            if (child->second->name == "Model") models[childId].parent = parentId;
            else if (child->second->name == "Geometry") models[parentId].geometry.push_back(child->second);
            else if (child->second->name == "Material") models[parentId].materials.push_back(materialIndex[childId]);
        } else if (kind == "OP" && child->second->name == "Texture" && parent->second->name == "Material" && c->propCount > 3 &&
                   doc.Prop(*c, 3)->AsString() == "DiffuseColor") {
            diffuseLinks.push_back({materialIndex[parentId], childId});
        } else if (kind == "OP" && child->second->name == "Texture" && parent->second->name == "Material" && c->propCount > 3 &&
                   (doc.Prop(*c, 3)->AsString() == "TransparentColor" || doc.Prop(*c, 3)->AsString() == "TransparencyFactor")) {
            alphaLinks.push_back({materialIndex[parentId], childId});
        } else if (kind == "OO" && child->second->name == "Video" && parent->second->name == "Texture") {
            videoOfTexture[parentId] = child->second;
        }
    }

    std::unordered_map<std::string, uint32_t> textureIndex;
    // Index into out.textures of the image a Texture node shows, or kNoTexture; `add` appends it if it is new.
    const auto textureOf = [&](int64_t textureId, bool add) {
        const Node& node = *byId[textureId];
        const Property* file = ChildProp(doc, node, "RelativeFilename");
        if (!file || file->AsString().empty()) file = ChildProp(doc, node, "FileName");
        const auto video = videoOfTexture.find(textureId);
        const Property* content = video == videoOfTexture.end() ? nullptr : ChildProp(doc, *video->second, "Content");
        const std::string_view embedded = content ? content->AsString() : std::string_view{};
        Texture t;
        if (file) t.path = std::string(file->AsString());
        if (t.path.empty() && embedded.empty()) return kNoTexture;
        const std::string key = t.path + '\0' + (embedded.empty() ? "" : std::to_string(doc.IndexOf(*video->second)));
        const auto found = textureIndex.find(key);
        if (found != textureIndex.end()) return found->second;
        if (!add) return kNoTexture;
        t.embedded.assign(embedded.begin(), embedded.end());
        out.textures.push_back(std::move(t));
        return textureIndex[key] = uint32_t(out.textures.size() - 1);
    };
    for (const auto& [material, textureId] : diffuseLinks) out.materials[material].diffuseTexture = textureOf(textureId, true);
    for (const auto& [material, textureId] : alphaLinks) {
        Material& m = out.materials[material];
        if (m.diffuseTexture != kNoTexture && textureOf(textureId, false) == m.diffuseTexture) {
            if (m.alphaMode == AlphaMode::Opaque) m.alphaMode = AlphaMode::Mask;
        } else {
            out.warnings.push_back({m.name, "opacity texture that is not the colour texture's alpha is ignored", 1});
        }
    }
    for (Material& m : out.materials) m.detectAlpha = options.detectAlpha && m.diffuseTexture != kNoTexture && m.alphaMode == AlphaMode::Opaque;

    const Affine axes = AxisConversion(doc, options.unitsPerMeter);
    MeshAssembler assembler(out);
    MeshBuilder builder{doc, options, out, assembler};
    for (const Node* o = doc.FirstChild(*objects); o; o = doc.NextSibling(*o)) {
        const Property* idProp = doc.Prop(*o, 0);
        if (o->name != "Model" || !idProp) continue;
        const auto it = models.find(idProp->AsInt());
        if (it == models.end() || it->second.geometry.empty()) continue;

        const std::string name = ObjectName(doc, *o);
        Affine world = LocalTransform(doc, *o) * GeometricTransform(doc, *o);
        const Node* node = o;
        int64_t parent = it->second.parent;
        for (int depth = 0; parent != 0; ++depth) {
            if (depth == 256) {
                out.warnings.push_back({name, "node hierarchy is cyclic", 1});
                break;
            }
            const Node* p = byId[parent];
            const V3 s = PVec(doc, *p, "Lcl Scaling", {1, 1, 1});
            if (FindP(doc, *node, "InheritType") && PDouble(doc, *node, "InheritType", 1) != 1 && (s.x != s.y || s.y != s.z))
                out.warnings.push_back({name, "unsupported InheritType under a non-uniformly scaled parent", 1});
            world = LocalTransform(doc, *p) * world;
            node = p;
            const auto up = models.find(parent);
            parent = up == models.end() ? 0 : up->second.parent;
        }
        world = axes * world;
        for (const Node* g : it->second.geometry) builder.Build(*g, name, world, it->second.materials);
    }
}

namespace {
bool IsGlb(const void* data, size_t size) { return size >= 4 && std::string_view(static_cast<const char*>(data), 4) == "glTF"; }
}

Result LoadMemory(const void* data, size_t size, Model& out, const ModelOptions& options)
{
    out = {};
    Result r;
    if (IsGlb(data, size)) {
        r = BuildGlb(data, size, out, options);
    } else {
        Document doc;
        r = fbx::LoadMemory(data, size, doc);
        if (r) BuildModel(doc, out, options);
    }
    if (r && options.loadTextures) LoadTextures(out, {}, options);
    return r;
}

Result Load(const std::wstring& name, Model& out, const ModelOptions& options)
{
    out = {};
    const std::filesystem::path path(name);
    char magic[4] = {};
    std::ifstream file(path, std::ios::binary);
    file.read(magic, sizeof magic);
    const bool glb = file && IsGlb(magic, sizeof magic);
    Result r;
    if (glb) {
        file.seekg(0, std::ios::end);
        std::vector<char> bytes(size_t(std::streamoff(file.tellg())));
        file.seekg(0);
        if (!file.read(bytes.data(), std::streamsize(bytes.size()))) return {false, "cannot read the file", 0};
        r = BuildGlb(bytes.data(), bytes.size(), out, options);
    } else {
        file.close();
        Document doc;
        r = fbx::LoadFile(path, doc);
        if (r) BuildModel(doc, out, options);
    }
    if (r && options.loadTextures) LoadTextures(out, name, options);
    return r;
}

Result Load(const std::string& utf8Path, Model& out, const ModelOptions& options)
{
    try {
        return Load(std::filesystem::u8path(utf8Path).native(), out, options);
    } catch (const std::exception&) {
        out = {};
        return {false, "the path is not valid UTF-8", 0};
    }
}

void CopyPositions(const Mesh& mesh, float* out)
{
    for (const Vertex& v : mesh.vertices) out = std::copy(v.position, v.position + 3, out);
}

void CopyNormals(const Mesh& mesh, float* out)
{
    for (const Vertex& v : mesh.vertices) out = std::copy(v.normal, v.normal + 3, out);
}

void CopyTangents(const Mesh& mesh, float* out)
{
    for (const Vertex& v : mesh.vertices) out = std::copy(v.tangent, v.tangent + 4, out);
}

void CopyUvs(const Mesh& mesh, float* out)
{
    for (const Vertex& v : mesh.vertices) out = std::copy(v.uv, v.uv + 2, out);
}
}
