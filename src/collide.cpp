#include "dx12model/collide.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <unordered_map>

namespace dxm {
namespace {

constexpr float kHuge = 3.0e38f;
constexpr uint32_t kLeafSize = 4;
// The queries keep the nodes still to visit on a fixed stack; a tree no deeper than this cannot overflow it.
constexpr int kMaxDepth = 56;
constexpr int kStackSize = kMaxDepth + 8;

struct Box {
    float min[3] = {kHuge, kHuge, kHuge}, max[3] = {-kHuge, -kHuge, -kHuge};

    void Add(const float* p)
    {
        for (int a = 0; a < 3; ++a) {
            min[a] = std::min(min[a], p[a]);
            max[a] = std::max(max[a], p[a]);
        }
    }
    void Add(const Box& b)
    {
        Add(b.min);
        Add(b.max);
    }
    // Half the surface area: what the cost of a split is weighed by.
    float Area() const
    {
        const float x = max[0] - min[0], y = max[1] - min[1], z = max[2] - min[2];
        return x * y + y * z + z * x;
    }
    bool Touches(const Box& b) const
    {
        return max[0] >= b.min[0] && min[0] <= b.max[0] && max[1] >= b.min[1] && min[1] <= b.max[1] && max[2] >= b.min[2] && min[2] <= b.max[2];
    }
};

// A triangle while the tree is being built: where it is, and which one it is.
struct Item {
    Box box;
    float centre[3];
    uint32_t triangle;
    uint8_t ground;
};


void SetNode(CollisionMesh::Node& node, const Box& box, uint32_t first, uint32_t count)
{
    std::copy(box.min, box.min + 3, node.min);
    std::copy(box.max, box.max + 3, node.max);
    node.first = first;
    node.count = count;
}

// Splits nodes[at] where it costs a query the least: the triangles go into a few bins along each
// axis, and every boundary between bins is tried (the surface area heuristic).
void Split(std::vector<CollisionMesh::Node>& nodes, std::vector<Item>& items, uint32_t at, int depth)
{
    const uint32_t first = nodes[at].first, count = nodes[at].count;
    if (count <= kLeafSize || depth >= kMaxDepth) return;

    Box centres;
    for (uint32_t i = first; i < first + count; ++i) centres.Add(items[i].centre);

    constexpr int kBins = 12;
    float bestCost = kHuge, bestAt = 0;
    int bestAxis = -1;
    for (int axis = 0; axis < 3; ++axis) {
        const float extent = centres.max[axis] - centres.min[axis];
        if (!(extent > 0)) continue;
        Box bins[kBins];
        uint32_t counts[kBins] = {};
        const float scale = kBins / extent;
        for (uint32_t i = first; i < first + count; ++i) {
            const int bin = std::min(kBins - 1, int((items[i].centre[axis] - centres.min[axis]) * scale));
            bins[bin].Add(items[i].box);
            ++counts[bin];
        }
        float rightArea[kBins] = {};
        uint32_t rightCount[kBins] = {};
        Box grow;
        uint32_t n = 0;
        for (int i = kBins - 1; i > 0; --i) {
            if (counts[i]) grow.Add(bins[i]);
            n += counts[i];
            rightCount[i] = n;
            rightArea[i] = n ? grow.Area() : 0;
        }
        grow = Box();
        n = 0;
        for (int i = 0; i < kBins - 1; ++i) {
            if (counts[i]) grow.Add(bins[i]);
            n += counts[i];
            if (!n || !rightCount[i + 1]) continue;
            const float cost = grow.Area() * float(n) + rightArea[i + 1] * float(rightCount[i + 1]);
            if (cost < bestCost) {
                bestCost = cost;
                bestAxis = axis;
                bestAt = centres.min[axis] + float(i + 1) / scale;
            }
        }
    }
    if (bestAxis < 0) return; // every triangle has the same centre

    const auto begin = items.begin() + first;
    uint32_t left = uint32_t(std::partition(begin, begin + count, [&](const Item& item) { return item.centre[bestAxis] < bestAt; }) - begin);
    if (left == 0 || left == count) {
        // rounding put everything on one side: halve by count instead
        left = count / 2;
        std::nth_element(begin, begin + left, begin + count, [&](const Item& a, const Item& b) { return a.centre[bestAxis] < b.centre[bestAxis]; });
    }

    Box leftBox, rightBox;
    for (uint32_t i = first; i < first + left; ++i) leftBox.Add(items[i].box);
    for (uint32_t i = first + left; i < first + count; ++i) rightBox.Add(items[i].box);
    const uint32_t child = uint32_t(nodes.size());
    nodes.emplace_back();
    nodes.emplace_back();
    SetNode(nodes[child], leftBox, first, left);
    SetNode(nodes[child + 1], rightBox, first + left, count - left);
    nodes[at].first = child;
    nodes[at].count = 0;
    Split(nodes, items, child, depth + 1);
    Split(nodes, items, child + 1, depth + 1);
}

float Dot(const float* a, const float* b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// The point of a triangle nearest to p: the corner, edge or face whose region p is in.
// (Ericson, Real-Time Collision Detection, 5.1.5)
void ClosestPoint(const float* p, const float* t, float* out)
{
    const float* a = t;
    const float* b = t + 3;
    const float* c = t + 6;
    const float ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    const auto set = [&](float v, float w) {
        for (int i = 0; i < 3; ++i) out[i] = a[i] + ab[i] * v + ac[i] * w;
    };
    const float ap[3] = {p[0] - a[0], p[1] - a[1], p[2] - a[2]};
    const float d1 = Dot(ab, ap), d2 = Dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) return set(0, 0);
    const float bp[3] = {p[0] - b[0], p[1] - b[1], p[2] - b[2]};
    const float d3 = Dot(ab, bp), d4 = Dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) return set(1, 0);
    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return set(d1 / (d1 - d3), 0);
    const float cp[3] = {p[0] - c[0], p[1] - c[1], p[2] - c[2]};
    const float d5 = Dot(ab, cp), d6 = Dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) return set(0, 1);
    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return set(0, d2 / (d2 - d6));
    const float va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return set(1 - w, w);
    }
    const float sum = va + vb + vc;
    if (!(sum > 0)) return set(0, 0); // no area: the build leaves these out, but a caller may fill the arrays itself
    set(vb / sum, vc / sum);
}
}

namespace {

// The ground in squares, and for each square the road reaches, the heights worth keeping there.
struct RoadCells {
    struct Heights {
        float min, max;
    };
    std::unordered_map<uint64_t, Heights> cells;
    float size = 1;

    static uint64_t Key(int32_t x, int32_t z) { return uint64_t(uint32_t(x)) << 32 | uint32_t(z); }
    int32_t At(float v) const { return int32_t(std::floor(std::max(-1.0e9f, std::min(1.0e9f, v / size)))); }

    void Add(const Box& box)
    {
        const int32_t x0 = At(box.min[0]), x1 = At(box.max[0]), z0 = At(box.min[2]), z1 = At(box.max[2]);
        if (int64_t(x1 - x0 + 1) * int64_t(z1 - z0 + 1) > (1 << 20)) return; // not a piece of road: something the size of the horizon
        for (int32_t x = x0; x <= x1; ++x)
            for (int32_t z = z0; z <= z1; ++z) {
                const auto found = cells.emplace(Key(x, z), Heights{box.min[1], box.max[1]});
                if (found.second) continue;
                found.first->second.min = std::min(found.first->second.min, box.min[1]);
                found.first->second.max = std::max(found.first->second.max, box.max[1]);
            }
    }
    bool Touches(const Box& box) const
    {
        const int32_t x0 = At(box.min[0]), x1 = At(box.max[0]), z0 = At(box.min[2]), z1 = At(box.max[2]);
        const auto reaches = [&](const Heights& h) { return box.max[1] >= h.min && box.min[1] <= h.max; };
        if (uint64_t(int64_t(x1 - x0 + 1) * int64_t(z1 - z0 + 1)) > cells.size()) { // a triangle wider than the road is long
            for (const auto& cell : cells) {
                const int32_t x = int32_t(uint32_t(cell.first >> 32)), z = int32_t(uint32_t(cell.first));
                if (x >= x0 && x <= x1 && z >= z0 && z <= z1 && reaches(cell.second)) return true;
            }
            return false;
        }
        for (int32_t x = x0; x <= x1; ++x)
            for (int32_t z = z0; z <= z1; ++z) {
                const auto found = cells.find(Key(x, z));
                if (found != cells.end() && reaches(found->second)) return true;
            }
        return false;
    }
};
}

bool MatchesName(const std::string& meshName, const std::string& given)
{
    if (given.empty() || meshName.compare(0, given.size(), given) != 0) return false;
    if (meshName.size() == given.size()) return true;
    const unsigned char next = static_cast<unsigned char>(meshName[given.size()]);
    return !((next | 32) >= 'a' && (next | 32) <= 'z') && next < 128; // a byte of a letter outside ASCII is a letter too
}

namespace {
const char kOptionsHeader[] = "dx12model collision 1";

struct Number {
    const char* name;
    float CollisionOptions::* member;
};
const Number kNumbers[] = {
    {"groundSlope", &CollisionOptions::groundSlope}, {"roadMargin", &CollisionOptions::roadMargin}, {"roadAbove", &CollisionOptions::roadAbove},
    {"roadBelow", &CollisionOptions::roadBelow},     {"roadCell", &CollisionOptions::roadCell},     {"roadFence", &CollisionOptions::roadFence},
};

std::string Trimmed(const char* first, const char* last)
{
    const auto space = [](char c) { return c == ' ' || c == '\t' || c == '\r'; };
    while (first < last && space(*first)) ++first;
    while (last > first && space(last[-1])) --last;
    return std::string(first, last);
}
}

std::string WriteCollisionOptions(const CollisionOptions& options)
{
    std::string text = std::string(kOptionsHeader) + "\n";
    const auto line = [&](const char* name, const std::string& value) { text += std::string(name) + " " + value + "\n"; };
    for (const std::string& name : options.road) line("road", name);
    for (const std::string& name : options.skip) line("skip", name);
    line("bounds", options.bounds);
    for (const Number& number : kNumbers) {
        char digits[32];
        const auto end = std::to_chars(digits, digits + sizeof digits, options.*number.member); // the shortest that reads back the same, whatever the locale
        line(number.name, std::string(digits, end.ptr));
    }
    return text;
}

Result ReadCollisionOptions(const char* text, size_t size, CollisionOptions& out)
{
    out = CollisionOptions();
    CollisionOptions read;
    size_t lineNumber = 0;
    bool header = false;
    const auto fail = [&](const std::string& what, size_t offset) {
        return Result{false, "line " + std::to_string(lineNumber) + ": " + what, offset};
    };
    const char* const end = text + size;
    if (size >= 3 && static_cast<unsigned char>(text[0]) == 0xEF && static_cast<unsigned char>(text[1]) == 0xBB && static_cast<unsigned char>(text[2]) == 0xBF) text += 3; // what Notepad puts in front
    for (const char* p = text; p < end;) {
        const char* stop = std::find(p, end, '\n');
        const size_t offset = size_t(p - (end - size));
        const std::string line = Trimmed(p, stop);
        p = stop < end ? stop + 1 : end;
        ++lineNumber;
        if (line.empty() || line[0] == '#') continue;
        if (!header) {
            if (line != kOptionsHeader) return fail("not a dx12model collision file: it starts with something other than \"" + std::string(kOptionsHeader) + "\"", offset);
            header = true;
            continue;
        }
        const size_t gap = line.find_first_of(" \t");
        const std::string name = line.substr(0, gap), value = gap == std::string::npos ? std::string() : Trimmed(line.data() + gap, line.data() + line.size());
        if (name == "road" || name == "skip") {
            if (value.empty()) return fail("\"" + name + "\" without the name of a mesh", offset);
            (name == "road" ? read.road : read.skip).push_back(value);
            continue;
        }
        if (name == "bounds") {
            read.bounds = value; // nothing: no mesh marks a box
            continue;
        }
        const auto number = std::find_if(std::begin(kNumbers), std::end(kNumbers), [&](const Number& n) { return name == n.name; });
        if (number == std::end(kNumbers)) return fail("no setting is called \"" + name + "\"", offset);
        float parsed = 0;
        const auto got = std::from_chars(value.data(), value.data() + value.size(), parsed);
        if (got.ec != std::errc() || got.ptr != value.data() + value.size() || !std::isfinite(parsed)) return fail("\"" + value + "\" is not a number", offset);
        read.*number->member = parsed;
    }
    if (!header) return Result{false, "not a dx12model collision file: it is empty", 0};
    out = std::move(read);
    return {};
}

Result SaveCollisionOptions(const std::wstring& path, const CollisionOptions& options)
{
    FILE* f = nullptr;
    if (_wfopen_s(&f, path.c_str(), L"wb") != 0 || !f) return {false, "cannot write the file", 0};
    const std::string text = WriteCollisionOptions(options);
    const bool written = std::fwrite(text.data(), 1, text.size(), f) == text.size();
    return std::fclose(f) == 0 && written ? Result{} : Result{false, "cannot write the file", 0};
}

Result LoadCollisionOptions(const std::wstring& path, CollisionOptions& out)
{
    out = CollisionOptions();
    FILE* f = nullptr;
    if (_wfopen_s(&f, path.c_str(), L"rb") != 0 || !f) return {false, "cannot open the file", 0};
    std::string text;
    char block[4096];
    for (size_t n; (n = std::fread(block, 1, sizeof block, f)) > 0 && text.size() < (1u << 20);) text.append(block, n);
    std::fclose(f);
    return ReadCollisionOptions(text.data(), text.size(), out);
}

Result SaveCollisionOptions(const std::string& utf8Path, const CollisionOptions& options)
{
    try {
        return SaveCollisionOptions(std::filesystem::u8path(utf8Path).native(), options);
    } catch (const std::exception&) {
        return {false, "the path is not valid UTF-8", 0};
    }
}

Result LoadCollisionOptions(const std::string& utf8Path, CollisionOptions& out)
{
    try {
        return LoadCollisionOptions(std::filesystem::u8path(utf8Path).native(), out);
    } catch (const std::exception&) {
        out = CollisionOptions();
        return {false, "the path is not valid UTF-8", 0};
    }
}

bool IsCollisionBounds(const Mesh& mesh, const CollisionOptions& options)
{
    return MatchesName(mesh.name, options.bounds);
}

namespace {
size_t Build(const Model& model, CollisionMesh& out, const CollisionOptions& options, bool roadOnly)
{
    out = CollisionMesh();

    std::vector<Box> ranges;
    for (const Mesh& mesh : model.meshes) {
        if (roadOnly || !IsCollisionBounds(mesh, options) || mesh.vertices.empty()) continue;
        Box box;
        box.Add(mesh.boundsMin);
        box.Add(mesh.boundsMax);
        ranges.push_back(box);
    }
    const auto named = [](const Mesh& mesh, const std::vector<std::string>& prefixes) {
        return std::any_of(prefixes.begin(), prefixes.end(), [&](const std::string& prefix) { return MatchesName(mesh.name, prefix); });
    };
    const auto solid = [&](const Mesh& mesh) {
        return mesh.node == kNoNode && mesh.skin == kNoSkin && !IsCollisionBounds(mesh, options) && !named(mesh, options.skip) && (!roadOnly || named(mesh, options.road));
    };
    RoadCells road;
    road.size = options.roadCell > 0 ? std::max(options.roadCell, 0.1f) : 10.0f; // nothing sensible given: the default
    bool anyRoad = false;
    for (const Mesh& mesh : model.meshes) {
        if (roadOnly || !solid(mesh) || !named(mesh, options.road)) continue;
        anyRoad = true;
        for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
            if (mesh.indices[i] >= mesh.vertices.size() || mesh.indices[i + 1] >= mesh.vertices.size() || mesh.indices[i + 2] >= mesh.vertices.size()) continue;
            Box reach;
            for (int k = 0; k < 3; ++k) reach.Add(mesh.vertices[mesh.indices[i + k]].position);
            reach.min[0] -= options.roadMargin;
            reach.min[2] -= options.roadMargin;
            reach.max[0] += options.roadMargin;
            reach.max[2] += options.roadMargin;
            reach.min[1] -= options.roadBelow;
            reach.max[1] += options.roadAbove;
            road.Add(reach);
        }
    }
    const bool limited = !ranges.empty() || anyRoad;
    for (const Box& box : ranges) {
        out.ranges.insert(out.ranges.end(), box.min, box.min + 3);
        out.ranges.insert(out.ranges.end(), box.max, box.max + 3);
    }
    for (const auto& cell : road.cells) {
        const float x = float(int32_t(uint32_t(cell.first >> 32))) * road.size, z = float(int32_t(uint32_t(cell.first))) * road.size;
        const float box[6] = {x, cell.second.min, z, x + road.size, cell.second.max, z + road.size};
        out.ranges.insert(out.ranges.end(), box, box + 6);
    }

    size_t most = 0;
    for (const Mesh& mesh : model.meshes) most += mesh.indices.size() / 3;
    std::vector<Item> items;
    std::vector<float> corners; // 9 per item, in the order the meshes give them
    items.reserve(most);
    corners.reserve(most * 9);

    size_t turnedAway = 0;
    for (size_t m = 0; m < model.meshes.size(); ++m) {
        const Mesh& mesh = model.meshes[m];
        if (!solid(mesh)) continue;
        for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
            const uint32_t index[3] = {mesh.indices[i], mesh.indices[i + 1], mesh.indices[i + 2]};
            if (index[0] >= mesh.vertices.size() || index[1] >= mesh.vertices.size() || index[2] >= mesh.vertices.size()) continue;
            const float* a = mesh.vertices[index[0]].position;
            const float* b = mesh.vertices[index[1]].position;
            const float* c = mesh.vertices[index[2]].position;
            // a triangle without area has no side to push away from
            const float ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
            const float n[3] = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]};
            if (!(Dot(n, n) > 0)) continue;

            Item item;
            item.box.Add(a);
            item.box.Add(b);
            item.box.Add(c);
            if (limited && std::none_of(ranges.begin(), ranges.end(), [&](const Box& range) { return range.Touches(item.box); }) && !road.Touches(item.box)) {
                ++turnedAway;
                continue;
            }
            for (int k = 0; k < 3; ++k) item.centre[k] = (a[k] + b[k] + c[k]) * (1.0f / 3.0f);
            item.triangle = uint32_t(items.size());
            item.ground = n[1] >= options.groundSlope * std::sqrt(Dot(n, n));
            items.push_back(item);
            corners.insert(corners.end(), a, a + 3);
            corners.insert(corners.end(), b, b + 3);
            corners.insert(corners.end(), c, c + 3);
            out.sources.push_back(uint32_t(m));
        }
    }
    if (items.empty()) return turnedAway;

    Box all;
    for (const Item& item : items) all.Add(item.box);
    out.nodes.reserve(items.size());
    out.nodes.emplace_back();
    SetNode(out.nodes[0], all, 0, uint32_t(items.size()));
    Split(out.nodes, items, 0, 0);
    out.nodes.shrink_to_fit();

    // the tree refers to runs of triangles, so they go in the order the build left them in
    const std::vector<uint32_t> sources = std::move(out.sources);
    out.sources.resize(items.size());
    out.triangles.resize(items.size() * 9);
    out.ground.resize(items.size());
    for (size_t i = 0; i < items.size(); ++i) {
        std::copy_n(&corners[size_t(items[i].triangle) * 9], 9, &out.triangles[i * 9]);
        out.sources[i] = sources[items[i].triangle];
        out.ground[i] = items[i].ground;
    }
    return turnedAway;
}
}

size_t BuildCollision(const Model& model, CollisionMesh& out, const CollisionOptions& options)
{
    return Build(model, out, options, false);
}

void BuildRoad(const Model& model, CollisionMesh& out, const CollisionOptions& options)
{
    Build(model, out, options, true);
}

bool CollideSphere(const CollisionMesh& mesh, const float centre[3], float radius, Contact& deepest, bool wallsOnly)
{
    if (mesh.nodes.empty() || !(radius > 0)) return false;
    wallsOnly = wallsOnly && mesh.ground.size() == mesh.sources.size();
    const float radius2 = radius * radius;
    float best2 = radius2;
    bool found = false;

    uint32_t stack[kStackSize];
    int top = 0;
    stack[top++] = 0;
    while (top) {
        const CollisionMesh::Node& node = mesh.nodes[stack[--top]];
        float d2 = 0;
        for (int a = 0; a < 3; ++a) {
            const float d = centre[a] < node.min[a] ? node.min[a] - centre[a] : centre[a] > node.max[a] ? centre[a] - node.max[a] : 0.0f;
            d2 += d * d;
        }
        if (d2 >= best2) continue; // nothing in this box is nearer than what was found
        if (node.count == 0) {
            if (top + 2 > kStackSize) continue;
            stack[top++] = node.first;
            stack[top++] = node.first + 1;
            continue;
        }
        for (uint32_t i = node.first; i < node.first + node.count; ++i) {
            if (wallsOnly && mesh.ground[i]) continue;
            float point[3];
            ClosestPoint(centre, &mesh.triangles[size_t(i) * 9], point);
            const float to[3] = {centre[0] - point[0], centre[1] - point[1], centre[2] - point[2]};
            const float t2 = Dot(to, to);
            if (t2 >= best2) continue;
            best2 = t2;
            found = true;
            deepest.triangle = i;
            std::copy(point, point + 3, deepest.point);
        }
    }
    if (!found) return false;

    const float distance = std::sqrt(best2);
    deepest.depth = radius - distance;
    const float* t = &mesh.triangles[size_t(deepest.triangle) * 9];
    if (distance > radius * 1.0e-5f) {
        for (int a = 0; a < 3; ++a) deepest.normal[a] = (centre[a] - deepest.point[a]) / distance;
    } else {
        // the centre lies on the triangle: only the face says which way is out
        const float ab[3] = {t[3] - t[0], t[4] - t[1], t[5] - t[2]}, ac[3] = {t[6] - t[0], t[7] - t[1], t[8] - t[2]};
        const float n[3] = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]};
        const float length = std::sqrt(Dot(n, n));
        for (int a = 0; a < 3; ++a) deepest.normal[a] = length > 0 ? n[a] / length : (a == 1 ? 1.0f : 0.0f);
    }
    return true;
}

bool PushOutSphere(const CollisionMesh& mesh, float centre[3], float radius, float pushed[3], bool wallsOnly)
{
    float at[3] = {centre[0], centre[1], centre[2]};
    bool touched = false;
    for (int pass = 0; pass < 4; ++pass) {
        Contact contact;
        if (!CollideSphere(mesh, at, radius, contact, wallsOnly)) break;
        touched = true;
        for (int a = 0; a < 3; ++a) at[a] += contact.normal[a] * contact.depth;
        if (pass == 0) std::copy(contact.normal, contact.normal + 3, pushed); // kept if the passes cancel out
    }
    if (!touched) return false;
    const float moved[3] = {at[0] - centre[0], at[1] - centre[1], at[2] - centre[2]};
    const float length = std::sqrt(Dot(moved, moved));
    if (length > radius * 1.0e-5f)
        for (int a = 0; a < 3; ++a) pushed[a] = moved[a] / length;
    std::copy(at, at + 3, centre);
    return true;
}

bool KeepNearRoad(const CollisionMesh& road, float position[3], float distance, float towards[3], float beyond)
{
    if (!(distance >= 0) || !(beyond > 0)) return false;
    Contact nearest; // the deepest a sphere this large reaches into is the nearest there is
    if (!CollideSphere(road, position, distance + beyond, nearest)) return false;
    const float x = nearest.point[0] - position[0], z = nearest.point[2] - position[2];
    const float away = std::sqrt(x * x + z * z);
    if (!(away > distance)) return false;
    towards[0] = x / away;
    towards[1] = 0;
    towards[2] = z / away;
    position[0] += towards[0] * (away - distance);
    position[2] += towards[2] * (away - distance);
    return true;
}
}
