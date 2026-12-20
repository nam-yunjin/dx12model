// Collision against a map that does not move: its triangles, sorted into a tree of boxes so that a
// query only looks at the few near it. Optional: nothing else in the library needs this header.
//
// The triangles are the ones the model is drawn with, so a map that changes needs no collision
// shapes placed by hand. Compiles as C++14.
#pragma once

#include "dx12model/model.h"

#include <string>
#include <vector>

namespace dxm {

// How the names below pick meshes: a mesh is meant when its name is the given one, or starts with it
// and goes on with something that is not a letter. "Road" means Road, Road.001 and Road_2, but not
// RoadSideSand.
bool MatchesName(const std::string& meshName, const std::string& given);

struct CollisionOptions {
    // Meshes whose name starts with one of these are left out: what a car drives through, such as
    // checkpoints, boost pads, decals on the road and the sky.
    std::vector<std::string> skip;
    // Meshes whose name starts with this are not solid either. Each one marks a box, its bounds, and
    // when a model has any, only triangles that reach into one of the boxes are kept. A triangle is
    // kept whole or not at all, and "reaches" goes by the triangle's own bounds. Draw the model
    // without these meshes: IsCollisionBounds tells which they are.
    std::string bounds = "COL_Bounds";
    // Or let the road say where, with no box to place: meshes whose name starts with one of these are
    // what is driven on, and only triangles near them are kept, roadMargin to each side and from
    // roadBelow under to roadAbove over. Too narrow, and a car that leaves the road that far finds
    // nothing there to stop it. The ground is worked out in squares of roadCell: smaller squares
    // follow the road more closely. All four are in the units of the model, metres unless
    // ModelOptions::unitsPerMeter says otherwise. With boxes as well, a triangle near either stays.
    std::vector<std::string> road;
    float roadMargin = 5, roadAbove = 4, roadBelow = 1, roadCell = 10;
    // How far from the road a car may go, for KeepNearRoad; 0 for as far as it likes. Not used by
    // BuildCollision: it is here so that it is kept in the same file as the rest. Keep it no wider
    // than roadMargin, or the car reaches ground where nothing was baked.
    float roadFence = 0;
    // A triangle counts as ground when it faces up at least this much: the y of its unit normal,
    // 1 for level and 0 for upright. 0.7 is a slope of about 45 degrees.
    float groundSlope = 0.7f;
};

// The options as a few lines of text, to keep in a file next to the model: what is chosen while looking
// at a map in dxmview is then what a game bakes. One setting to a line, the name of a member and its
// value, `road` and `skip` once for every name; a line that starts with # is a comment.
//
//     dx12model collision 1
//     road Road
//     skip Checkpoints
//     roadMargin 5
//
// Reading starts from the defaults, so a file only has to say what differs. A line that cannot be
// understood is an error that names the line, and `out` is then the defaults.
std::string WriteCollisionOptions(const CollisionOptions& options);
Result ReadCollisionOptions(const char* text, size_t size, CollisionOptions& out);
Result SaveCollisionOptions(const std::wstring& path, const CollisionOptions& options);
Result SaveCollisionOptions(const std::string& utf8Path, const CollisionOptions& options);
Result LoadCollisionOptions(const std::wstring& path, CollisionOptions& out);
Result LoadCollisionOptions(const std::string& utf8Path, CollisionOptions& out);

struct CollisionMesh {
    // A box around a run of triangles. With count == 0 it has two children, at first and first + 1.
    struct Node {
        float min[3];
        uint32_t first;
        float max[3];
        uint32_t count;
    };
    std::vector<float> triangles;  // 9 floats each: the three corners
    std::vector<uint32_t> sources; // one per triangle: the index into Model::meshes it came from
    std::vector<uint8_t> ground;   // one per triangle: 1 if it is flat enough to drive on, see CollisionOptions::groundSlope
    std::vector<Node> nodes;       // nodes[0] is the whole mesh; empty when there are no triangles
    // Where triangles were wanted, 6 floats each, min then max: the bounds boxes, then one for every
    // square of ground the road reaches. Empty when every triangle was. For showing, not for queries.
    std::vector<float> ranges;

    size_t TriangleCount() const { return sources.size(); }
};

bool IsCollisionBounds(const Mesh& mesh, const CollisionOptions& options = {});

// Collects the triangles of every solid mesh and builds the tree. Expects a model loaded without
// ModelOptions::keepNodes, where every vertex is already in its place; a mesh that still hangs on a
// node or a skin is left out. Returns how many triangles were turned away for being out of range.
size_t BuildCollision(const Model& model, CollisionMesh& out, const CollisionOptions& options = {});

// Only the road: every triangle of the meshes CollisionOptions::road names, with nothing turned away
// for being out of range. For KeepNearRoad. Empty when the model has no such mesh.
void BuildRoad(const Model& model, CollisionMesh& out, const CollisionOptions& options = {});

struct Contact {
    float point[3];        // on the triangle, nearest to the centre of the sphere
    float normal[3];       // unit length, from that point towards the centre
    float depth = 0;       // how far the sphere reaches past the point: move it by normal * depth to just touch
    uint32_t triangle = 0; // index into CollisionMesh::sources, times 9 into ::triangles
};

// The triangle a sphere reaches into the furthest. False if it touches none. Does not allocate.
// With `wallsOnly` the ground is not looked at: a car rests on the road all the time, and what it
// runs into is the rest.
bool CollideSphere(const CollisionMesh& mesh, const float centre[3], float radius, Contact& deepest, bool wallsOnly = false);

// Moves a sphere out of everything it touches: out of the deepest triangle, then out of whatever it
// touches after that, a few times over, which is what gets it out of a corner. Writes the new centre
// and the direction it was pushed in (unit length; bounce or slide a velocity off this). False, with
// `centre` untouched, if it touched nothing.
bool PushOutSphere(const CollisionMesh& mesh, float centre[3], float radius, float pushed[3], bool wallsOnly = false);

// A fence that follows the road, with nothing to place by hand: stops a car where the map has no wall
// to stop it, and keeps it within what BuildCollision baked. `road` is from BuildRoad. If `position`
// is further than `distance` from the road, measured level, it is moved back to that distance, its
// height left alone, and `towards` is the level direction to the road (unit length; bounce a
// velocity off it as off a wall). False, with nothing written, if it is near enough, or if there is
// no road within `distance + beyond` of it: a car in the air over a jump is left to land.
bool KeepNearRoad(const CollisionMesh& road, float position[3], float distance, float towards[3], float beyond = 10);
}
