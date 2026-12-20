// Collision: shapes whose answer is known by hand, then every model given on the command line
// against a search that looks at every triangle. Built as C++14, like a game would use the header.
#include "dx12model/collide.h"

#include <algorithm>
#include <clocale>
#include <cmath>
#include <cstdio>
#include <string>

#define NOMINMAX
#include <windows.h>

static int g_failed = 0;

static void Check(bool ok, const char* what)
{
    if (ok) return;
    std::printf("FAILED: %s\n", what);
    ++g_failed;
}

static bool Near(float a, float b, float tolerance = 1.0e-4f)
{
    return std::fabs(a - b) <= tolerance;
}

static bool Near3(const float* a, float x, float y, float z, float tolerance = 1.0e-4f)
{
    return Near(a[0], x, tolerance) && Near(a[1], y, tolerance) && Near(a[2], z, tolerance);
}

static void AddQuad(dxm::Mesh& mesh, const float a[3], const float b[3], const float c[3], const float d[3])
{
    const uint32_t base = uint32_t(mesh.vertices.size());
    const float* corners[4] = {a, b, c, d};
    for (const float* corner : corners) {
        dxm::Vertex v = {};
        std::copy(corner, corner + 3, v.position);
        mesh.vertices.push_back(v);
        for (int k = 0; k < 3; ++k) {
            mesh.boundsMin[k] = mesh.vertices.size() == 1 ? corner[k] : std::min(mesh.boundsMin[k], corner[k]);
            mesh.boundsMax[k] = mesh.vertices.size() == 1 ? corner[k] : std::max(mesh.boundsMax[k], corner[k]);
        }
    }
    const uint32_t order[6] = {0, 1, 2, 0, 2, 3};
    for (uint32_t i : order) mesh.indices.push_back(base + i);
}

// A floor from (0,0,0) to (10,0,10) and a wall standing on its x = 0 edge, 4 high.
static dxm::Model Room()
{
    dxm::Model model;
    model.meshes.resize(2);
    model.meshes[0].name = "Floor";
    const float f[4][3] = {{0, 0, 0}, {0, 0, 10}, {10, 0, 10}, {10, 0, 0}};
    AddQuad(model.meshes[0], f[0], f[1], f[2], f[3]);
    model.meshes[1].name = "Wall";
    const float w[4][3] = {{0, 0, 0}, {0, 4, 0}, {0, 4, 10}, {0, 0, 10}};
    AddQuad(model.meshes[1], w[0], w[1], w[2], w[3]);
    return model;
}

static void ByHand()
{
    const dxm::Model model = Room();
    dxm::CollisionMesh mesh;
    Check(dxm::BuildCollision(model, mesh) == 0 && mesh.TriangleCount() == 4, "the room has four triangles");
    Check(mesh.triangles.size() == 36 && !mesh.nodes.empty(), "the room has corners and a tree");

    dxm::Contact c;
    const float above[3] = {5, 0.75f, 5};
    Check(dxm::CollideSphere(mesh, above, 1, c), "a sphere resting into the floor touches it");
    Check(Near3(c.normal, 0, 1, 0) && Near(c.depth, 0.25f) && Near3(c.point, 5, 0, 5), "the floor pushes straight up by what is inside it");
    Check(model.meshes[mesh.sources[c.triangle]].name == "Floor", "the contact knows it came from the floor");

    const float clear[3] = {5, 1.5f, 5};
    Check(!dxm::CollideSphere(mesh, clear, 1, c), "a sphere above the floor touches nothing");
    const float grazing[3] = {5, 1, 5};
    Check(!dxm::CollideSphere(mesh, grazing, 1, c), "a sphere that only just touches is not a contact");

    const float atWall[3] = {0.5f, 2, 5};
    Check(dxm::CollideSphere(mesh, atWall, 1, c) && Near3(c.normal, 1, 0, 0) && Near(c.depth, 0.5f), "the wall pushes away from itself");

    // past the far edge of the floor the nearest point is on the edge, and the push leans outwards
    const float overEdge[3] = {10.6f, 0.6f, 5};
    Check(dxm::CollideSphere(mesh, overEdge, 1, c) && Near3(c.point, 10, 0, 5), "past an edge the nearest point is on the edge");
    Check(Near(c.depth, 1 - std::sqrt(0.72f)) && Near(c.normal[0], c.normal[1]) && c.normal[0] > 0, "an edge pushes diagonally");

    const float overCorner[3] = {10.5f, 0.5f, 10.5f};
    Check(dxm::CollideSphere(mesh, overCorner, 1, c) && Near3(c.point, 10, 0, 10), "past a corner the nearest point is the corner");

    const float onFloor[3] = {5, 0, 5};
    Check(dxm::CollideSphere(mesh, onFloor, 1, c) && Near(c.depth, 1) && Near(std::fabs(c.normal[1]), 1), "a centre on the triangle is pushed along the face normal");

    // in the corner between floor and wall one push is not enough: the first leaves it inside the other
    float corner[3] = {0.5f, 0.5f, 5}, pushed[3];
    Check(dxm::PushOutSphere(mesh, corner, 1, pushed), "a sphere in the corner is pushed");
    Check(corner[0] >= 1 - 1.0e-4f && corner[1] >= 1 - 1.0e-4f && Near(corner[2], 5), "after the push it is clear of both the floor and the wall");
    Check(!dxm::CollideSphere(mesh, corner, 0.999f, c), "and touches neither any more");
    Check(pushed[0] > 0.5f && pushed[1] > 0.5f && Near(pushed[0] * pushed[0] + pushed[1] * pushed[1] + pushed[2] * pushed[2], 1), "the push points out of the corner");

    // a car is always a little into the road; asked for walls only, the road is not in the way
    Check(mesh.ground.size() == 4 && std::count(mesh.ground.begin(), mesh.ground.end(), uint8_t(1)) == 2, "the two floor triangles are ground, the two of the wall are not");
    Check(!dxm::CollideSphere(mesh, above, 1, c, true), "the floor is not a wall");
    float low[3] = {0.5f, 0.5f, 5};
    Check(dxm::PushOutSphere(mesh, low, 1, pushed, true) && Near3(low, 1, 0.5f, 5) && Near3(pushed, 1, 0, 0), "walls only: the wall pushes sideways and the floor leaves the height alone");
    dxm::CollisionOptions steep;
    steep.groundSlope = 2; // nothing is that flat
    dxm::CollisionMesh allWalls;
    dxm::BuildCollision(model, allWalls, steep);
    Check(dxm::CollideSphere(allWalls, above, 1, c, true), "what counts as ground is the caller's choice");

    float untouched[3] = {5, 3, 5};
    Check(!dxm::PushOutSphere(mesh, untouched, 1, pushed) && Near3(untouched, 5, 3, 5), "a sphere that touches nothing stays where it is");
}

static void Filters()
{
    dxm::Model model = Room();
    dxm::CollisionMesh mesh;
    dxm::CollisionOptions options;
    options.skip.push_back("Wall");
    Check(dxm::BuildCollision(model, mesh, options) == 0 && mesh.TriangleCount() == 2, "a skipped mesh is left out");
    dxm::Contact c;
    const float atWall[3] = {0.5f, 2, 5};
    Check(!dxm::CollideSphere(mesh, atWall, 1, c), "and no longer stops anything");

    Check(dxm::MatchesName("Road", "Road") && dxm::MatchesName("Road.001", "Road") && dxm::MatchesName("Road_2", "Road") && dxm::MatchesName("Road7", "Road"),
          "a name means the mesh called that, and its numbered copies");
    Check(!dxm::MatchesName("RoadSideSand", "Road") && !dxm::MatchesName("Roa", "Road") && !dxm::MatchesName("Road", ""), "but not a mesh whose name only begins the same");
    Check(!dxm::MatchesName("\xEB\x8F\x84\xEB\xA1\x9C\xEC\x98\x86", "\xEB\x8F\x84\xEB\xA1\x9C"), "nor one that goes on with a letter outside ASCII");

    // a box around the wall only: the floor triangles reach into it too, so they stay whole
    model.meshes.emplace_back();
    model.meshes[2].name = "COL_Bounds.001";
    const float nearWall[4][3] = {{-1, 1, 2}, {-1, 3, 2}, {1, 3, 8}, {1, 1, 8}};
    AddQuad(model.meshes[2], nearWall[0], nearWall[1], nearWall[2], nearWall[3]);
    Check(dxm::IsCollisionBounds(model.meshes[2]) && !dxm::IsCollisionBounds(model.meshes[0]), "a bounds mesh is known by its name");
    Check(dxm::BuildCollision(model, mesh) == 2 && mesh.TriangleCount() == 2, "a box above the floor turns the floor away and is not solid itself");
    Check(model.meshes[mesh.sources[0]].name == "Wall" && model.meshes[mesh.sources[1]].name == "Wall", "what is left is the wall");

    const float low[4][3] = {{-1, -1, 2}, {-1, 3, 2}, {1, 3, 8}, {1, -1, 8}};
    model.meshes[2] = dxm::Mesh();
    model.meshes[2].name = "COL_Bounds";
    AddQuad(model.meshes[2], low[0], low[1], low[2], low[3]);
    Check(dxm::BuildCollision(model, mesh) == 0 && mesh.TriangleCount() == 4, "a triangle that reaches into the box stays, whole");
    const float farOnFloor[3] = {9, 0.5f, 9};
    Check(dxm::CollideSphere(mesh, farOnFloor, 1, c), "even its far end still stops a sphere");

    // the road says where: a 10 x 10 floor, a wall on its edge, a rock 30 away and a sign 20 up
    model = Room();
    model.meshes.resize(4);
    model.meshes[2].name = "Rock";
    const float rock[4][3] = {{40, 0, 4}, {40, 2, 4}, {40, 2, 6}, {40, 0, 6}};
    AddQuad(model.meshes[2], rock[0], rock[1], rock[2], rock[3]);
    model.meshes[3].name = "Sign";
    const float sign[4][3] = {{4, 20, 4}, {4, 21, 4}, {6, 21, 6}, {6, 20, 6}};
    AddQuad(model.meshes[3], sign[0], sign[1], sign[2], sign[3]);
    dxm::CollisionOptions byRoad;
    byRoad.road.push_back("Floor");
    byRoad.roadMargin = 2;
    byRoad.roadCell = 4;
    Check(dxm::BuildCollision(model, mesh, byRoad) == 4 && mesh.TriangleCount() == 4, "by the road: the wall on its edge stays, the far rock and the high sign go");
    Check(!mesh.ranges.empty() && mesh.ranges.size() % 6 == 0, "and the squares it kept are there to be shown");
    byRoad.roadMargin = 35;
    Check(dxm::BuildCollision(model, mesh, byRoad) == 2 && mesh.TriangleCount() == 6, "a wider margin reaches the rock");
    byRoad.roadAbove = 25;
    Check(dxm::BuildCollision(model, mesh, byRoad) == 0 && mesh.TriangleCount() == 8, "more headroom reaches the sign");
    byRoad.roadMargin = 2;
    byRoad.roadAbove = 4;
    byRoad.roadCell = 0; // not a size
    Check(dxm::BuildCollision(model, mesh, byRoad) == 4, "a cell size of nothing falls back to the default");
    byRoad.roadCell = 4;
    byRoad.road[0] = "NoSuchMesh";
    Check(dxm::BuildCollision(model, mesh, byRoad) == 0 && mesh.TriangleCount() == 8 && mesh.ranges.empty(), "a road that is not in the file limits nothing");
    // a box and a road together: near either is enough
    byRoad.road[0] = "Floor";
    model.meshes.emplace_back();
    model.meshes[4].name = "COL_Bounds";
    const float atRock[4][3] = {{39, -1, 3}, {39, 3, 3}, {41, 3, 7}, {41, -1, 7}};
    AddQuad(model.meshes[4], atRock[0], atRock[1], atRock[2], atRock[3]);
    Check(dxm::BuildCollision(model, mesh, byRoad) == 2 && mesh.TriangleCount() == 6, "a box around the rock brings it back, next to what the road keeps");

    // not placed yet: such a mesh has no place in a map that does not move
    model = Room();
    model.meshes[1].node = 0;
    Check(dxm::BuildCollision(model, mesh) == 0 && mesh.TriangleCount() == 2, "a mesh that hangs on a node is left out");

    dxm::Model empty;
    Check(dxm::BuildCollision(empty, mesh) == 0 && mesh.nodes.empty() && !dxm::CollideSphere(mesh, atWall, 1, c), "an empty model collides with nothing");
}

// A fence along the road: the 10 x 10 floor is the road, with a rock beside it that is not.
static void Fence()
{
    dxm::Model model = Room();
    model.meshes[0].name = "Road";
    dxm::CollisionOptions options;
    options.road.push_back("Road");
    dxm::CollisionMesh road;
    dxm::BuildRoad(model, road, options);
    Check(road.TriangleCount() == 2 && road.ranges.empty() && model.meshes[road.sources[0]].name == "Road", "the road alone is the two triangles of the floor");

    float towards[3] = {9, 9, 9};
    float on[3] = {5, 0.5f, 5};
    Check(!dxm::KeepNearRoad(road, on, 3, towards) && Near3(on, 5, 0.5f, 5) && towards[0] == 9, "on the road nothing is moved or written");
    float beside[3] = {12, 0.5f, 5};
    Check(!dxm::KeepNearRoad(road, beside, 3, towards) && Near3(beside, 12, 0.5f, 5), "nor a little way off it");
    float off[3] = {15, 0.5f, 5};
    Check(dxm::KeepNearRoad(road, off, 3, towards) && Near3(off, 13, 0.5f, 5) && Near3(towards, -1, 0, 0), "too far off, it is brought back to the distance, towards the road");
    float pastCorner[3] = {14, 2, 13};
    Check(dxm::KeepNearRoad(road, pastCorner, 3, towards) && Near(std::hypot(pastCorner[0] - 10, pastCorner[2] - 10), 3) && Near(pastCorner[1], 2),
          "past a corner the distance is to the corner, and the height stays");
    Check(Near(towards[0], -0.8f) && Near(towards[1], 0) && Near(towards[2], -0.6f), "and the way back points at it, level");
    float edge[3] = {11, 0, 5};
    Check(dxm::KeepNearRoad(road, edge, 0, towards) && Near3(edge, 10, 0, 5), "a distance of nothing holds it on the road itself");
    float lost[3] = {30, 0, 5};
    Check(!dxm::KeepNearRoad(road, lost, 3, towards) && Near3(lost, 30, 0, 5), "with no road within reach it is left alone");
    Check(dxm::KeepNearRoad(road, lost, 3, towards, 20) && Near3(lost, 13, 0, 5), "unless told to look further");
    float inAir[3] = {15, 30, 5};
    Check(!dxm::KeepNearRoad(road, inAir, 3, towards), "high over a jump counts as out of reach");
    Check(!dxm::KeepNearRoad(road, off, -1, towards) && !dxm::KeepNearRoad(road, off, 3, towards, 0), "a distance below nothing or no reach does nothing");

    options.road[0] = "NoSuchMesh";
    dxm::BuildRoad(model, road, options);
    Check(road.nodes.empty() && !dxm::KeepNearRoad(road, off, 3, towards), "a map without the road has no fence");
    options.road.clear();
    dxm::BuildRoad(model, road, options);
    Check(road.nodes.empty(), "and neither has one where no road is named");
    // skipped wins: a road that is also to be driven through is not there
    options.road.push_back("Road");
    options.skip.push_back("Road");
    dxm::BuildRoad(model, road, options);
    Check(road.nodes.empty(), "a road that is skipped is not a road");
}

// The slow way: every triangle, the same rule for which is nearest.
static bool Same(const dxm::CollisionOptions& a, const dxm::CollisionOptions& b)
{
    return a.skip == b.skip && a.road == b.road && a.bounds == b.bounds && a.groundSlope == b.groundSlope && a.roadMargin == b.roadMargin &&
           a.roadAbove == b.roadAbove && a.roadBelow == b.roadBelow && a.roadCell == b.roadCell && a.roadFence == b.roadFence;
}

// The options as text: what is written is read back the same, and what cannot be understood is refused.
static void AsText(const wchar_t* folder)
{
    const auto read = [](const std::string& text, dxm::CollisionOptions& out) { return dxm::ReadCollisionOptions(text.data(), text.size(), out); };
    dxm::CollisionOptions chosen, back;
    chosen.road = {"Road", "Bridge deck"};                                          // a name with a space in it
    chosen.skip = {"Checkpoints", "\xED\x95\x98\xEB\x8A\x98", "Quad"};        // and one that is not ASCII
    chosen.bounds = "Range";
    chosen.groundSlope = 0.55f;
    chosen.roadMargin = 7.6f; // not exact in binary: the text has to bring back the very same float
    chosen.roadAbove = 12.25f;
    chosen.roadBelow = 0;
    chosen.roadCell = 48.5f;
    chosen.roadFence = 3.3f;
    const std::string text = dxm::WriteCollisionOptions(chosen);
    Check(bool(read(text, back)) && Same(chosen, back), "options written as text are read back the same");
    Check(bool(read(dxm::WriteCollisionOptions(dxm::CollisionOptions()), back)) && Same(back, dxm::CollisionOptions()), "so are the defaults");

    Check(bool(read("dx12model collision 1\n", back)) && Same(back, dxm::CollisionOptions()), "a file that says nothing gives the defaults");
    Check(bool(read("\xEF\xBB\xBF# by hand\r\n\r\ndx12model collision 1\r\n  road   Road  \r\n\troadMargin\t3\r\n# done", back)) && back.road.size() == 1 &&
              back.road[0] == "Road" && back.roadMargin == 3 && back.roadAbove == 4,
          "written by hand: a byte order mark, CRLF, comments, blank lines, spaces around, no last line break");
    Check(bool(read("dx12model collision 1\nbounds\n", back)) && back.bounds.empty(), "bounds with no name: no mesh marks a box");

    back.roadMargin = 99;
    dxm::Result r = read("dx12model collision 1\nroad Road\nraodMargin 3\n", back);
    Check(!r && r.error.find("line 3") != std::string::npos && Same(back, dxm::CollisionOptions()), "a setting that does not exist is refused, with its line, and nothing is kept");
    Check(!read("dx12model collision 1\nroadMargin wide\n", back) && !read("dx12model collision 1\nroadMargin 3m\n", back) &&
              !read("dx12model collision 1\nroadMargin\n", back) && !read("dx12model collision 1\nroadMargin inf\n", back),
          "so is a number that is not one");
    Check(!read("dx12model collision 1\nroad\n", back), "and a road without a name");
    Check(!read("", back) && !read("# nothing\n", back) && !read("road Road\n", back) && !read("dx12model collision 2\n", back), "a file of another kind, or a later version, is refused");
    const std::string zeros(64, '\0');
    Check(!read(zeros, back) && !read(text + std::string("\0\xFF\n", 3), back), "and so are bytes that are no text");

    const std::wstring path = std::wstring(folder) + L"\\collide_test_\uD55C\uAE00.collision"; // not an ASCII name
    Check(bool(dxm::SaveCollisionOptions(path, chosen)) && bool(dxm::LoadCollisionOptions(path, back)) && Same(chosen, back), "saved to a file and loaded again");
    _wremove(path.c_str());
    Check(!dxm::LoadCollisionOptions(path, back) && Same(back, dxm::CollisionOptions()), "a file that is not there: an error, and the defaults");
    Check(!dxm::SaveCollisionOptions(std::wstring(folder) + L"\\no such folder\\x.collision", chosen), "nowhere to write: an error");
}

static bool Slow(const dxm::CollisionMesh& mesh, const float* centre, float radius, float& depth, size_t& touching)
{
    // through a single-triangle mesh, so that the triangle test itself is the library's
    dxm::CollisionMesh one;
    one.sources.push_back(0);
    one.nodes.resize(1);
    one.nodes[0].first = 0;
    one.nodes[0].count = 1;
    for (int a = 0; a < 3; ++a) {
        one.nodes[0].min[a] = -3.0e38f;
        one.nodes[0].max[a] = 3.0e38f;
    }
    one.triangles.resize(9);
    depth = 0;
    touching = 0;
    for (size_t t = 0; t < mesh.TriangleCount(); ++t) {
        std::copy_n(&mesh.triangles[t * 9], 9, one.triangles.begin());
        dxm::Contact c;
        if (!dxm::CollideSphere(one, centre, radius, c)) continue;
        ++touching;
        depth = std::max(depth, c.depth);
    }
    return touching != 0;
}

static bool AgainstSlow(const wchar_t* file)
{
    dxm::Model model;
    dxm::ModelOptions options;
    options.loadTextures = false;
    const dxm::Result r = dxm::Load(file, model, options);
    if (!r) return std::printf("cannot load %ls: %s\n", file, r.error.c_str()), false;
    dxm::CollisionMesh mesh;
    dxm::BuildCollision(model, mesh);
    if (mesh.nodes.empty()) return std::printf("%ls: no triangles\n", file), true;

    // the tree must hold every triangle exactly once, inside the box of its leaf
    std::vector<uint8_t> seen(mesh.TriangleCount(), 0);
    bool sound = true;
    for (const dxm::CollisionMesh::Node& node : mesh.nodes) {
        if (node.count == 0) {
            sound = sound && node.first + 1 < mesh.nodes.size();
            continue;
        }
        for (uint32_t t = node.first; t < node.first + node.count && sound; ++t) {
            sound = t < seen.size() && !seen[t]++;
            for (int k = 0; k < 9 && sound; ++k) sound = mesh.triangles[size_t(t) * 9 + k] >= node.min[k % 3] && mesh.triangles[size_t(t) * 9 + k] <= node.max[k % 3];
        }
    }
    sound = sound && std::count(seen.begin(), seen.end(), uint8_t(1)) == std::ptrdiff_t(seen.size());
    if (!sound) return std::printf("%ls: the tree does not hold every triangle once\n", file), false;

    // spheres around points of the surface, so that most of them touch something
    const float* lo = mesh.nodes[0].min;
    const float* hi = mesh.nodes[0].max;
    const float size = std::max({hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]});
    uint32_t seed = 2026;
    const auto random = [&] {
        seed = seed * 1664525u + 1013904223u;
        return float(seed >> 8) * (1.0f / 16777216.0f);
    };
    const int kSpheres = 400;
    int touched = 0;
    for (int i = 0; i < kSpheres; ++i) {
        const float radius = size * (0.002f + 0.02f * random());
        const float* corner = &mesh.triangles[size_t(random() * float(mesh.TriangleCount() - 1)) * 9];
        float centre[3];
        for (int a = 0; a < 3; ++a) centre[a] = corner[a] + (random() - 0.5f) * 3 * radius;

        float slowDepth;
        size_t touching;
        const bool slow = Slow(mesh, centre, radius, slowDepth, touching);
        dxm::Contact c;
        const bool fast = dxm::CollideSphere(mesh, centre, radius, c);
        if (slow != fast || (fast && !Near(c.depth, slowDepth, radius * 1.0e-4f)))
            return std::printf("%ls: sphere %d: the tree says %s depth %g, every triangle says %s depth %g\n", file, i, fast ? "hit" : "miss", fast ? c.depth : 0.0f,
                               slow ? "hit" : "miss", slowDepth),
                   false;
        touched += fast;
    }
    std::printf("%ls: %zu triangles, %zu nodes, %d of %d spheres touch, all as the slow search says\n", file, mesh.TriangleCount(), mesh.nodes.size(), touched, kSpheres);
    return true;
}

int wmain(int argc, wchar_t** argv)
{
    std::setlocale(LC_ALL, ""); // or %ls prints nothing for a path that is not ASCII
    ByHand();
    Filters();
    Fence();
    {
        wchar_t temp[MAX_PATH] = L".";
        GetTempPathW(MAX_PATH, temp);
        std::wstring folder = temp;
        while (!folder.empty() && (folder.back() == L'\\' || folder.back() == L'/')) folder.pop_back();
        AsText(folder.c_str());
    }
    for (int i = 1; i < argc; ++i)
        if (!AgainstSlow(argv[i])) ++g_failed;
    if (g_failed) return std::printf("%d failed\n", g_failed), 1;
    std::puts("ok");
    return 0;
}
