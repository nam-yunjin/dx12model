#include "dx12model/model.h"

#include "dx12model/fbx.h"

#include "mesh_builder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <unordered_map>

namespace dxm {
namespace {
using fbx::Document;
using FbxNode = fbx::Node;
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

const FbxNode* FindP(const Document& doc, const FbxNode& object, std::string_view name)
{
    const FbxNode* props = doc.FindChild(object, "Properties70");
    if (!props) return nullptr;
    for (const FbxNode* p = doc.FirstChild(*props); p; p = doc.NextSibling(*p))
        if (const Property* n = doc.Prop(*p, 0); n && n->AsString() == name) return p;
    return nullptr;
}

double PDouble(const Document& doc, const FbxNode& object, std::string_view name, double fallback)
{
    const FbxNode* p = FindP(doc, object, name);
    const Property* v = p ? doc.Prop(*p, 4) : nullptr;
    return v ? v->AsDouble(fallback) : fallback;
}

V3 PVec(const Document& doc, const FbxNode& object, std::string_view name, V3 fallback = {})
{
    const FbxNode* p = FindP(doc, object, name);
    if (!p || p->propCount < 7) return fallback;
    return {doc.Prop(*p, 4)->AsDouble(), doc.Prop(*p, 5)->AsDouble(), doc.Prop(*p, 6)->AsDouble()};
}

std::string ObjectName(const Document& doc, const FbxNode& n)
{
    const Property* p = doc.Prop(n, 1);
    std::string_view s = p ? p->AsString() : std::string_view{};
    return std::string(s.substr(0, s.find('\0')));
}

// Translation * RotationOffset * RotationPivot * Pre * R * Post^-1 * RotationPivot^-1
//             * ScalingOffset * ScalingPivot * S * ScalingPivot^-1
struct Lcl {
    V3 translation, rotation, scaling; // rotation in degrees
};

Lcl LclValues(const Document& doc, const FbxNode& model)
{
    return {PVec(doc, model, "Lcl Translation"), PVec(doc, model, "Lcl Rotation"), PVec(doc, model, "Lcl Scaling", {1, 1, 1})};
}

// The part of a node's transform that an animation does not change. Looking these up means searching the
// node's properties by name, far too slow to do again for every key.
struct Pivots {
    V3 rotationOffset, rotationPivot, scalingPivot;
    Affine preRotation, postRotationInverse, beforeScale;
    int64_t order = 0;

    Pivots(const Document& doc, const FbxNode& model)
        : rotationOffset(PVec(doc, model, "RotationOffset")), rotationPivot(PVec(doc, model, "RotationPivot")), scalingPivot(PVec(doc, model, "ScalingPivot")),
          preRotation(Rotate(PVec(doc, model, "PreRotation"))), postRotationInverse(InverseRotation(Rotate(PVec(doc, model, "PostRotation")))),
          beforeScale(Translate(PVec(doc, model, "ScalingOffset") + scalingPivot - rotationPivot)), order(int64_t(PDouble(doc, model, "RotationOrder", 0)))
    {
    }

    Affine Local(const Lcl& v) const
    {
        return Translate(v.translation + rotationOffset + rotationPivot) * preRotation * Rotate(v.rotation, order) * postRotationInverse * beforeScale *
               Scale(v.scaling) * Translate(scalingPivot * -1.0);
    }
};

Affine LocalTransform(const Document& doc, const FbxNode& model, const Lcl& v) { return Pivots(doc, model).Local(v); }

Affine LocalTransform(const Document& doc, const FbxNode& model) { return LocalTransform(doc, model, LclValues(doc, model)); }

// One curve of an animation: a value over time. FBX counts time in ticks.
constexpr double kTicksPerSecond = 46186158000.0;
struct Curve {
    Span<int64_t> times;
    Span<float> values;
    Span<double> wide; // some exporters write the values as doubles

    size_t Size() const { return std::min(times.size, std::max(values.size, wide.size)); }
    double Value(size_t i) const { return values.size ? double(values[i]) : wide[i]; }
    // Straight line between keys. Tangents are not read, which is exact for baked animation. `hint` is where
    // the last call found the time: asked for times in rising order, it is that key or the one after.
    double At(int64_t time, double fallback, size_t& hint) const
    {
        const size_t n = Size();
        if (!n) return fallback;
        const auto isNext = [&](size_t k) { return k <= n && (k == 0 || times[k - 1] <= time) && (k == n || times[k] > time); };
        const size_t next = isNext(hint) ? hint : isNext(hint + 1) ? hint + 1 : size_t(std::upper_bound(times.data, times.data + n, time) - times.data);
        hint = next;
        if (next == 0) return Value(0);
        if (next == n) return Value(n - 1);
        // as doubles: the times of a damaged file can be far enough apart to overflow an integer
        const double span = double(times[next]) - double(times[next - 1]);
        const double f = span > 0 ? (double(time) - double(times[next - 1])) / span : 0;
        return Value(next - 1) + (Value(next) - Value(next - 1)) * f;
    }
};

// Offset that applies to the mesh attached to a node but not to the node's children.
Affine GeometricTransform(const Document& doc, const FbxNode& model)
{
    return Translate(PVec(doc, model, "GeometricTranslation")) * Rotate(PVec(doc, model, "GeometricRotation")) *
           Scale(PVec(doc, model, "GeometricScaling", {1, 1, 1}));
}

Affine AxisConversion(const Document& doc, double unitsPerMeter)
{
    int64_t axis[3] = {0, 1, 2};
    double sign[3] = {1, 1, 1};
    double cmPerUnit = 1.0;
    if (const FbxNode* gs = doc.FindChild(doc.Root(), "GlobalSettings")) {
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

Layer::Mapping ParseMapping(const Document& doc, const FbxNode& element)
{
    const FbxNode* n = doc.FindChild(element, "MappingInformationType");
    const Property* p = n ? doc.Prop(*n, 0) : nullptr;
    const std::string_view s = p ? p->AsString() : std::string_view{};
    if (s == "ByPolygonVertex") return Layer::PolygonVertex;
    if (s == "ByVertice" || s == "ByVertex" || s == "ByControlPoint") return Layer::ControlPoint;
    if (s == "ByPolygon") return Layer::Polygon;
    if (s == "AllSame") return Layer::AllSame;
    return Layer::None;
}

const Property* ChildProp(const Document& doc, const FbxNode& n, std::string_view name)
{
    const FbxNode* c = doc.FindChild(n, name);
    return c ? doc.Prop(*c, 0) : nullptr;
}

Layer ReadLayer(const Document& doc, const FbxNode& geometry, const char* element, const char* values, const char* indices)
{
    Layer l;
    const FbxNode* e = doc.FindChild(geometry, element);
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

    // `flip`: the mesh will be drawn through a transform that mirrors, which `world` does not include.
    // `influences`: for a mesh that bends, the joints of every control point.
    void Build(const FbxNode& geometry, const std::string& name, const Affine& world, const std::vector<uint32_t>& materials, bool flip = false,
               const std::vector<Influence>* influences = nullptr)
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
        const bool swapWinding = (det < 0) != flip;
        const NormalMatrix toWorldNormal(world);

        TriangleList list;
        list.mirroredLater = flip;
        std::vector<V3>& points = list.points;
        points.resize(pointCount);
        for (size_t i = 0; i < pointCount; ++i) points[i] = world.Point({src[i * 3], src[i * 3 + 1], src[i * 3 + 2]});
        if (influences && influences->size() == pointCount) list.influences = *influences;

        const Layer normals = ReadLayer(doc, geometry, "LayerElementNormal", "Normals", "NormalsIndex");
        const Layer uvs = ReadLayer(doc, geometry, "LayerElementUV", "UV", "UVIndex");
        Layer::Mapping matMapping = Layer::None;
        Span<int32_t> matIds;
        if (const FbxNode* e = doc.FindChild(geometry, "LayerElementMaterial")) {
            matMapping = ParseMapping(doc, *e);
            if (const Property* p = ChildProp(doc, *e, "Materials")) matIds = p->AsInt32s();
        }

        size_t triangles = 0; // a polygon of n corners becomes n - 2 triangles
        for (size_t i = 0, n = 0; i < poly.size; ++i)
            if (++n, poly[i] < 0) triangles += n > 2 ? n - 2 : 0, n = 0;
        list.Reserve(triangles);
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
    const FbxNode* objects = doc.FindChild(doc.Root(), "Objects");
    const FbxNode* connections = doc.FindChild(doc.Root(), "Connections");
    if (!objects || !connections) {
        out.warnings.push_back({"", "file has no Objects or Connections section", 1});
        return;
    }

    std::unordered_map<int64_t, const FbxNode*> byId;
    std::unordered_map<int64_t, uint32_t> materialIndex;
    for (const FbxNode* o = doc.FirstChild(*objects); o; o = doc.NextSibling(*o)) {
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
        std::vector<const FbxNode*> geometry;
        std::vector<uint32_t> materials;
    };
    std::unordered_map<int64_t, Links> models;
    std::vector<std::pair<uint32_t, int64_t>> diffuseLinks, alphaLinks;
    std::unordered_map<int64_t, const FbxNode*> videoOfTexture;
    // animation: stack -> layers -> curve nodes -> (model, which of T/R/S) and three curves
    struct CurveNode {
        int64_t model = 0;
        int channel = -1;
        const FbxNode* curves[3] = {};
    };
    std::unordered_map<int64_t, std::vector<int64_t>> layersOfStack, curveNodesOfLayer;
    std::unordered_map<int64_t, CurveNode> curveNodes;
    // skin: geometry -> skin deformer -> clusters, each with the bone it follows
    std::unordered_map<int64_t, int64_t> skinOfGeometry, boneOfCluster;
    std::unordered_map<int64_t, std::vector<int64_t>> clustersOfSkin;
    for (const FbxNode* c = doc.FirstChild(*connections); c; c = doc.NextSibling(*c)) {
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
        } else if (!KeepNodes(options)) {
            continue;
        } else if (options.keepSkin && kind == "OO" && parent->second->name == "Deformer") {
            if (child->second->name == "Deformer") clustersOfSkin[parentId].push_back(childId);
            else if (child->second->name == "Model") boneOfCluster[parentId] = childId;
        } else if (options.keepSkin && kind == "OO" && child->second->name == "Deformer" && parent->second->name == "Geometry") {
            skinOfGeometry[parentId] = childId;
        } else if (kind == "OO" && child->second->name == "AnimationLayer" && parent->second->name == "AnimationStack") {
            layersOfStack[parentId].push_back(childId);
        } else if (kind == "OO" && child->second->name == "AnimationCurveNode" && parent->second->name == "AnimationLayer") {
            curveNodesOfLayer[parentId].push_back(childId);
        } else if (kind == "OP" && c->propCount > 3 && child->second->name == "AnimationCurveNode" && parent->second->name == "Model") {
            const std::string_view what = doc.Prop(*c, 3)->AsString();
            const int channel = what == "Lcl Translation" ? 0 : what == "Lcl Rotation" ? 1 : what == "Lcl Scaling" ? 2 : -1;
            if (channel >= 0) {
                curveNodes[childId].model = parentId;
                curveNodes[childId].channel = channel;
            }
        } else if (kind == "OP" && c->propCount > 3 && child->second->name == "AnimationCurve" && parent->second->name == "AnimationCurveNode") {
            const std::string_view what = doc.Prop(*c, 3)->AsString();
            const int axis = what == "d|X" ? 0 : what == "d|Y" ? 1 : what == "d|Z" ? 2 : -1;
            if (axis >= 0) curveNodes[parentId].curves[axis] = child->second;
        }
    }

    std::unordered_map<std::string, uint32_t> textureIndex;
    // Index into out.textures of the image a Texture node shows, or kNoTexture; `add` appends it if it is new.
    const auto textureOf = [&](int64_t textureId, bool add) {
        const FbxNode& node = *byId[textureId];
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
    // In the output space a node's placement relative to its parent is axes * local * axes^-1.
    const Affine axesInverse = InverseLinear(axes);
    std::unordered_map<int64_t, uint32_t> nodeIndex;
    if (KeepNodes(options)) {
        const auto parentOf = [&](int64_t id) {
            const auto it = models.find(id);
            return it != models.end() && byId.count(it->second.parent) && byId[it->second.parent]->name == "Model" ? it->second.parent : 0;
        };
        std::vector<int64_t> chain;
        for (const FbxNode* o = doc.FirstChild(*objects); o; o = doc.NextSibling(*o)) {
            const Property* idProp = doc.Prop(*o, 0);
            if (o->name != "Model" || !idProp || !idProp->IsInteger()) continue;
            // parents first, so that a parent always has the smaller index
            chain.clear();
            for (int64_t id = idProp->AsInt(); id != 0 && !nodeIndex.count(id); id = parentOf(id)) {
                if (chain.size() == 256) {
                    out.warnings.push_back({ObjectName(doc, *o), "node hierarchy is cyclic", 1});
                    chain.clear();
                    break;
                }
                chain.push_back(id);
            }
            for (size_t i = chain.size(); i-- > 0;) {
                const FbxNode& model = *byId[chain[i]];
                dxm::Node node;
                node.name = ObjectName(doc, model);
                const int64_t parent = parentOf(chain[i]);
                if (parent != 0) node.parent = nodeIndex[parent];
                Decompose(axes * LocalTransform(doc, model) * axesInverse, node.translation, node.rotation, node.scale);
                nodeIndex[chain[i]] = uint32_t(out.nodes.size());
                out.nodes.push_back(std::move(node));
            }
        }
    }

    // The skin of a geometry as a Model::skins entry and the joints of every control point; kNoSkin if it has none
    // that can be used. `self` is the node of the mesh, which points that follow no bone stay with.
    const auto skinOf = [&](const FbxNode& geometry, const FbxNode& model, uint32_t self, const std::string& name, std::vector<Influence>& influences) {
        const Property* geometryId = doc.Prop(geometry, 0);
        const Property* vertices = ChildProp(doc, geometry, "Vertices");
        const auto found = geometryId ? skinOfGeometry.find(geometryId->AsInt()) : skinOfGeometry.end();
        if (found == skinOfGeometry.end() || !vertices) return kNoSkin;
        const size_t pointCount = vertices->AsDoubles().size / 3;
        influences.assign(pointCount, Influence{{0, 0, 0, 0}, {0, 0, 0, 0}});
        Skin skin;
        size_t unusable = 0, crowded = 0;
        for (int64_t clusterId : clustersOfSkin[found->second]) {
            const FbxNode& cluster = *byId[clusterId];
            const Property* indexes = ChildProp(doc, cluster, "Indexes");
            const Property* weights = ChildProp(doc, cluster, "Weights");
            const Property* transform = ChildProp(doc, cluster, "Transform");
            const auto bone = boneOfCluster.find(clusterId);
            const auto node = bone == boneOfCluster.end() ? nodeIndex.end() : nodeIndex.find(bone->second);
            if (!indexes || !weights) continue; // a bone that no point follows
            if (node == nodeIndex.end() || !transform || transform->AsDoubles().size != 16 || skin.joints.size() >= 65535) {
                ++unusable;
                continue;
            }
            // "Transform" takes a point of the mesh as it was bound to the bone
            Affine bind;
            const Span<double> d = transform->AsDoubles();
            for (size_t r = 0; r < 3; ++r)
                for (size_t c = 0; c < 4; ++c) bind.m[r][c] = d[c * 4 + r];
            const uint16_t joint = uint16_t(skin.joints.size());
            skin.joints.push_back(node->second);
            skin.inverseBind.resize(skin.joints.size() * 16);
            ToFloat16(axes * bind * axesInverse, &skin.inverseBind[size_t(joint) * 16]);
            const Span<int32_t> at = indexes->AsInt32s();
            const Span<double> w = weights->AsDoubles();
            for (size_t i = 0; i < at.size && i < w.size; ++i) {
                if (at[i] < 0 || size_t(at[i]) >= pointCount || !(w[i] > 0) || !std::isfinite(w[i])) continue;
                Influence& in = influences[size_t(at[i])];
                size_t weakest = 0; // four joints at most: a fifth pushes out the weakest
                for (size_t k = 1; k < 4; ++k)
                    if (in.weights[k] < in.weights[weakest]) weakest = k;
                if (in.weights[weakest] > 0) ++crowded;
                if (float(w[i]) > in.weights[weakest]) {
                    in.joints[weakest] = joint;
                    in.weights[weakest] = float(w[i]);
                }
            }
        }
        if (unusable) out.warnings.push_back({name, "skin clusters without a usable bone ignored", unusable});
        if (crowded) out.warnings.push_back({name, "weights beyond four joints per vertex dropped", crowded});
        for (float f : skin.inverseBind)
            if (!std::isfinite(f)) return kNoSkin;
        if (skin.joints.empty()) return kNoSkin;
        bool loose = false;
        for (Influence& in : influences) {
            const float total = in.weights[0] + in.weights[1] + in.weights[2] + in.weights[3];
            if (total > 0) {
                for (float& weight : in.weights) weight /= total;
            } else {
                loose = true;
            }
        }
        if (loose && skin.joints.size() < 65535) { // points no bone holds move with the mesh itself, as one more joint
            const uint16_t joint = uint16_t(skin.joints.size());
            skin.joints.push_back(self);
            skin.inverseBind.resize(skin.joints.size() * 16);
            ToFloat16(axes * GeometricTransform(doc, model) * axesInverse, &skin.inverseBind[size_t(joint) * 16]);
            for (Influence& in : influences)
                if (!(in.weights[0] + in.weights[1] + in.weights[2] + in.weights[3] > 0)) in = {{joint, 0, 0, 0}, {1, 0, 0, 0}};
        }
        out.skins.push_back(std::move(skin));
        return uint32_t(out.skins.size() - 1);
    };

    MeshAssembler assembler(out);
    MeshBuilder builder{doc, options, out, assembler};
    for (const FbxNode* o = doc.FirstChild(*objects); o; o = doc.NextSibling(*o)) {
        const Property* idProp = doc.Prop(*o, 0);
        if (o->name != "Model" || !idProp) continue;
        const auto it = models.find(idProp->AsInt());
        if (it == models.end() || it->second.geometry.empty()) continue;

        const std::string name = ObjectName(doc, *o);
        if (const auto kept = nodeIndex.find(idProp->AsInt()); kept != nodeIndex.end()) {
            // the vertices stay relative to the node; Pose supplies the rest
            bool mirrored = false; // at rest; an animation that turns a part inside out is not followed
            for (uint32_t n = kept->second; n != kNoNode; n = out.nodes[n].parent)
                mirrored ^= out.nodes[n].scale[0] * out.nodes[n].scale[1] * out.nodes[n].scale[2] < 0;
            std::vector<Influence> influences;
            for (const FbxNode* g : it->second.geometry) {
                const size_t first = out.meshes.size();
                const uint32_t skin = options.keepSkin ? skinOf(*g, *o, kept->second, name, influences) : kNoSkin;
                if (skin != kNoSkin) { // placed by its joints alone, like a skinned GLB mesh
                    builder.Build(*g, name, axes, it->second.materials, false, &influences);
                    for (size_t i = first; i < out.meshes.size(); ++i) out.meshes[i].skin = skin;
                } else {
                    builder.Build(*g, name, axes * GeometricTransform(doc, *o), it->second.materials, mirrored);
                    for (size_t i = first; i < out.meshes.size(); ++i) out.meshes[i].node = kept->second;
                }
            }
            continue;
        }
        Affine world = LocalTransform(doc, *o) * GeometricTransform(doc, *o);
        const FbxNode* node = o;
        int64_t parent = it->second.parent;
        for (int depth = 0; parent != 0; ++depth) {
            if (depth == 256) {
                out.warnings.push_back({name, "node hierarchy is cyclic", 1});
                break;
            }
            const FbxNode* p = byId[parent];
            const V3 s = PVec(doc, *p, "Lcl Scaling", {1, 1, 1});
            if (FindP(doc, *node, "InheritType") && PDouble(doc, *node, "InheritType", 1) != 1 && (s.x != s.y || s.y != s.z))
                out.warnings.push_back({name, "unsupported InheritType under a non-uniformly scaled parent", 1});
            world = LocalTransform(doc, *p) * world;
            node = p;
            const auto up = models.find(parent);
            parent = up == models.end() ? 0 : up->second.parent;
        }
        world = axes * world;
        for (const FbxNode* g : it->second.geometry) builder.Build(*g, name, world, it->second.materials);
    }

    // Animations. Each animated node gets one track with a key wherever any of its curves has one.
    for (const FbxNode* o = doc.FirstChild(*objects); KeepNodes(options) && o; o = doc.NextSibling(*o)) {
        const Property* idProp = doc.Prop(*o, 0);
        if (o->name != "AnimationStack" || !idProp) continue;
        const auto layers = layersOfStack.find(idProp->AsInt());
        if (layers == layersOfStack.end()) continue;
        Animation animation;
        animation.name = ObjectName(doc, *o);
        if (layers->second.size() > 1) out.warnings.push_back({animation.name, "only the first animation layer is used", layers->second.size() - 1});

        struct Animated {
            const FbxNode* model = nullptr;
            uint32_t node = 0;
            double fallback[9];
            Curve curves[9];
        };
        std::vector<Animated> animated;
        std::unordered_map<int64_t, size_t> animatedOf;
        int64_t begin = INT64_MAX, end = INT64_MIN;
        for (int64_t curveNodeId : curveNodesOfLayer[layers->second[0]]) {
            const auto cn = curveNodes.find(curveNodeId);
            if (cn == curveNodes.end() || cn->second.channel < 0) continue;
            const auto node = nodeIndex.find(cn->second.model);
            if (node == nodeIndex.end()) continue;
            const auto slot = animatedOf.emplace(cn->second.model, animated.size());
            if (slot.second) {
                Animated a;
                a.model = byId[cn->second.model];
                a.node = node->second;
                const Lcl rest = LclValues(doc, *a.model);
                const V3 v[3] = {rest.translation, rest.rotation, rest.scaling};
                for (int i = 0; i < 3; ++i) {
                    a.fallback[i * 3] = v[i].x; a.fallback[i * 3 + 1] = v[i].y; a.fallback[i * 3 + 2] = v[i].z;
                }
                animated.push_back(a);
            }
            Animated& a = animated[slot.first->second];
            static const char* const kAxis[3] = {"d|X", "d|Y", "d|Z"};
            for (int axis = 0; axis < 3; ++axis) {
                const int i = cn->second.channel * 3 + axis;
                // the value an axis keeps when it has no curve of its own
                a.fallback[i] = PDouble(doc, *byId[curveNodeId], kAxis[axis], a.fallback[i]);
                const FbxNode* curve = cn->second.curves[axis];
                if (!curve) continue;
                const Property* times = ChildProp(doc, *curve, "KeyTime");
                const Property* values = ChildProp(doc, *curve, "KeyValueFloat");
                if (!times || !values) continue;
                a.curves[i] = {times->AsInt64s(), values->AsFloats(), values->AsDoubles()};
                for (size_t k = 0; k < a.curves[i].Size(); ++k) {
                    begin = std::min(begin, a.curves[i].times[k]);
                    end = std::max(end, a.curves[i].times[k]);
                }
            }
        }
        if (animated.empty()) continue;
        if (begin > end) begin = end = 0;
        animation.duration = float((double(end) - double(begin)) / kTicksPerSecond);

        std::vector<int64_t> times, samples;
        size_t budget = 1u << 20; // keys the whole animation may hold, so a damaged file cannot ask for the moon
        for (const Animated& a : animated) {
            // Baked animation gives every curve of a node the same times, already in order. Then the first
            // curve's times are the answer, and nine lists need not be sorted into one.
            times.clear();
            bool alike = true;
            const Curve* first = nullptr;
            for (const Curve& c : a.curves) {
                if (!c.Size()) continue;
                if (!first) first = &c;
                alike = alike && c.Size() == first->Size() && std::equal(c.times.data, c.times.data + c.Size(), first->times.data);
            }
            alike = alike && first && std::is_sorted(first->times.data, first->times.data + first->Size());
            if (alike) {
                times.assign(first->times.data, first->times.data + first->Size());
            } else {
                for (const Curve& c : a.curves) times.insert(times.end(), c.times.data, c.times.data + c.Size());
                std::sort(times.begin(), times.end());
            }
            times.erase(std::unique(times.begin(), times.end()), times.end());
            if (times.empty()) times.push_back(begin);

            size_t hints[9] = {};
            const auto valuesAt = [&](int64_t time) {
                double v[9];
                for (int i = 0; i < 9; ++i) v[i] = a.curves[i].At(time, a.fallback[i], hints[i]);
                return Lcl{{v[0], v[1], v[2]}, {v[3], v[4], v[5]}, {v[6], v[7], v[8]}};
            };
            // Angles are blended as angles in the file but as quaternions in a track. The two agree
            // only over a small turn, so a far turn between two keys gets keys in between.
            samples.clear();
            V3 to = valuesAt(times[0]).rotation;
            for (size_t k = 0; k < times.size() && samples.size() <= budget; ++k) {
                samples.push_back(times[k]);
                if (k + 1 == times.size()) break;
                const V3 from = to; // where the last step ended
                to = valuesAt(times[k + 1]).rotation;
                const double turn = std::max({std::abs(to.x - from.x), std::abs(to.y - from.y), std::abs(to.z - from.z)});
                const double span = double(times[k + 1]) - double(times[k]);
                const size_t steps = std::isfinite(turn) && span < 4e18 ? size_t(std::min(std::ceil(turn / 5.0), 4096.0)) : 1;
                for (size_t s = 1; s < steps; ++s) samples.push_back(times[k] + int64_t(span * double(s) / double(steps)));
            }
            if (samples.size() > budget) {
                out.warnings.push_back({animation.name, "animation has too many keys, the rest is left out", 1});
                break;
            }
            budget -= samples.size();

            const Pivots pivots(doc, *a.model);
            Track track;
            track.node = a.node;
            track.times.resize(samples.size());
            track.translations.resize(samples.size() * 3);
            track.rotations.resize(samples.size() * 4);
            track.scales.resize(samples.size() * 3);
            std::fill(hints, hints + 9, size_t(0)); // the times start over
            for (size_t k = 0; k < samples.size(); ++k) {
                track.times[k] = float((double(samples[k]) - double(begin)) / kTicksPerSecond);
                Decompose(axes * pivots.Local(valuesAt(samples[k])) * axesInverse, &track.translations[k * 3], &track.rotations[k * 4], &track.scales[k * 3]);
            }
            animation.tracks.push_back(std::move(track));
        }
        if (!animation.tracks.empty()) out.animations.push_back(std::move(animation));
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
