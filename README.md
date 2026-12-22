# dx12model

[![CI](https://github.com/nam-yunjin/dx12model/actions/workflows/ci.yml/badge.svg)](https://github.com/nam-yunjin/dx12model/actions/workflows/ci.yml)

Load FBX and GLB models into DirectX 12 with a few lines of C++.

GPU-ready output, small source, no third-party dependency.

```cpp
#include "dx12model/dx12.h"

dxm::Model model;
if (auto r = dxm::Load(L"city.fbx", model); !r) // or city.glb
    puts(r.error.c_str());

dxm::dx12::GpuModel gpu;
dxm::dx12::Upload(device, commandList, model, gpu); // after its fence: gpu.ReleaseUploadBuffer()

psoDesc.InputLayout = dxm::dx12::InputLayout();
for (auto& mesh : gpu.meshes) {
    dxm::dx12::Bind(commandList, mesh);
    for (auto& s : mesh.subMeshes) dxm::dx12::Draw(commandList, s); // s.material -> model.materials
}
// model.materials[i].diffuseTexture -> gpu.textures; CreateShaderResourceView(texture, nullptr, handle)
```

Output is left-handed, Y up, clockwise front faces, top-left UV origin, in metres.

## Add it to your project

Windows, Visual Studio 2019 or later. There is nothing to install and nothing to build first.

1. Copy the `include` folder and `single\dx12model.cpp` into your project.
2. Add the `include` folder to *C/C++ > Additional Include Directories*.
3. Add `dx12model.cpp` to the project. In that one file's properties set *C++ Language Standard* to C++17 and
   *Precompiled Header* to *Not Using*.

Your own code can stay C++14 and keep its precompiled header: `model.h`, `dx12.h`, `image.h` and `result.h` compile
that way, only `fbx.h` needs C++17. The Windows libraries that decode PNG and JPEG are linked automatically.
Without D3D12, `dx12model/model.h` alone gives the meshes. `build.ps1` also makes `build\dx12model.lib`, if you
would rather link a library.

| Example | Shows |
|---|---|
| `examples/print_model.cpp` | loading a model and reading meshes, materials and warnings; no Direct3D |
| `examples/separate_buffers.cpp` | filling an engine's own mesh type: one array per attribute, one index array per material |
| `examples/moving_parts.cpp` | parts that move on their own, with the animation read from the file |
| `examples/bending_mesh.cpp` | meshes that bend: the matrices a skinning shader needs, and the same on the CPU |
| `tools/dxmview.cpp` | a complete D3D12 viewer: upload, textures, all three transparency modes, animated parts, skinning shader |
| `tools/miniui.h` | the viewer's panel: buttons, sliders and lists drawn with Direct2D, which is part of Windows |

## Status

| Step | Content | State |
|---|---|---|
| 1 | Binary FBX 7.x node reader + built-in zlib inflate | Done |
| 2 | FBX -> DX12 mesh: triangulation, attribute mapping, dedup, tangents, pivots, axes, units | Done |
| 3 | D3D12 upload and viewer | Done |
| 4 | Base colour textures: embedded or external; DDS, TGA, PNG, JPEG, BMP; sRGB mip chain | Done |
| 5 | GLB (binary glTF 2.0) through the same `dxm::Load` | Done |
| 6 | Transparency: cut-out (leaves, fences) and blended (glass) materials | Done |
| 7 | Used in a game: C++14 headers, single-file build, per-attribute buffers | Done |
| 8 | Moving parts: nodes and their animation from FBX and GLB (wheels, windmills, doors) | Done |
| 9 | `.dxmesh` cooked format and hot reload | |
| 10 | Meshlets and GPU culling | |
| 11 | Meshes that bend: skin from FBX and GLB, up to four joints per vertex (flags, arms, tails) | Done |
| 12 | Measured against ufbx and cgltf; why not Assimp or the FBX SDK is under [Speed](#speed) | Done |
| 13 | Collision against a map's own triangles, kept only near the road, and a fence along it | Done |

Not supported yet: normal and other texture maps, vertex colours, shape keys (morph targets). A part that cannot be
read is left out and reported in `Model::warnings`.

- FBX: binary 7.x only, no ASCII.
- GLB: no `.gltf` with separate files, no Draco, meshopt or KTX2 compression, no sparse accessors or morph targets.

`dxm::LoadMemory(data, size, model)` does the same for a file that is already in memory.

Paths are `std::wstring`, or UTF-8 in a `std::string`; `argv` of a plain `main` is not UTF-8 on Windows, so use
`wmain`. For an engine that keeps one vertex buffer per attribute,
`CopyPositions`, `CopyNormals`, `CopyTangents` and `CopyUvs` write one attribute of a mesh to an array of its own.
Textures are looked up at the stored path, next to the model, then in `ModelOptions::textureDirs`, also as a converted
`.dds`. A texture that cannot be loaded becomes a warning and the material colour is used.

## Transparency

`Material::alphaMode` says how to draw a material; alpha is `diffuse[3]`, or `textureTint[3]` times the texture's alpha.

| Mode | Draw it | Comes from |
|---|---|---|
| `Opaque` | as usual, ignoring alpha | |
| `Mask` | as usual, but `clip(alpha - material.alphaCutoff)` in the pixel shader | GLB `MASK`; FBX colour texture with transparent texels |
| `Blend` | after everything else, far to near, alpha blending on, depth write off | GLB `BLEND`; FBX material opacity below 1 |

FBX does not say how a texture's alpha is meant, so a material becomes `Mask` when between 0.5% and 98% of its colour
texture is transparent. Set `ModelOptions::detectAlpha = false` to turn that off, or change `alphaMode` after loading.
`tools/dxmview.cpp` draws all three modes.

## Moving parts

A wheel turns about its axle and the sails of a windmill about the hub: each part moves as a whole, around its own
origin. Animate that in Blender or Maya, export it, and the motion is played from the file.

```cpp
dxm::ModelOptions options;
options.keepNodes = true;                       // keep the parts movable instead of fixing every mesh in place
dxm::Load(L"windmill.fbx", model, options);      // or windmill.glb

std::vector<float> pose(model.nodes.size() * 16); // one XMFLOAT4X4 per node; make it once
dxm::Pose(model, 0, seconds, true, pose.data());  // animation 0, looping; dxm::kRestPose for the rest pose

for (size_t i = 0; i < gpu.meshes.size(); ++i) {
    const uint32_t node = model.meshes[i].node;   // dxm::kNoNode: the mesh is not a movable part
    XMMATRIX world = XMLoadFloat4x4((const XMFLOAT4X4*)&pose[node * 16]) * objectWorld;
    // set `world` for the shader, then Bind and Draw as before
}
```

With `keepNodes` a mesh's vertices are relative to `Mesh::node`, so a mesh has to be drawn with its node's matrix
even when nothing is animated. `Model::nodes` holds the hierarchy and the rest pose, `Model::animations` one track
per moving node; `dxm::Pose` blends the keys and walks the hierarchy without allocating.

- FBX and GLB both. A mesh with a skeleton is not a movable part: see *Meshes that bend* below.
- `dxm::Pose` reads `Model::nodes` and `Model::animations`, so the model has to stay alive while it plays. The
  vertices and indices are not needed after the upload: `mesh.vertices = {}` and `mesh.indices = {}` free them.
- Blender writes one GLB animation per object unless told otherwise: in the glTF export set *Animation > Mode* to
  *Scene* and turn *Split Animation by Object* off, and the whole scene is `animations[0]`. FBX needs no setting.
- A track joins its keys with straight lines, so keys are added on load where the file wants more: a turn of over
  5 degrees, a step, a glTF cubic spline (16 per segment). FBX curve tangents are not read; Blender and Maya write a
  key per frame when they export, so nothing is lost there.
- FBX: only the first animation layer of each animation is read.
- Normals have to go through the inverse transpose of `world` (or be normalised after `world`, if the scale is
  even): Blender puts a scale of 100 on the top nodes of a file, and the vertices are that much smaller.

## Meshes that bend

A flag, an arm or a tail does not move as a whole: each vertex follows up to four joints of a skeleton (an armature
in Blender), each with a weight. Without `keepSkin` such a mesh is loaded fixed in its rest pose, as before.

```cpp
dxm::ModelOptions options;
options.keepSkin = true;                          // turns keepNodes on as well
dxm::Load(L"flag.glb", model, options);            // or flag.fbx
dxm::dx12::Upload(device, commandList, model, gpu);

dxm::Pose(model, 0, seconds, true, pose.data());   // as for moving parts
for (size_t i = 0; i < gpu.meshes.size(); ++i) {
    const dxm::Mesh& mesh = model.meshes[i];
    if (mesh.skin == dxm::kNoSkin) continue;       // does not bend: draw it with its node's matrix
    // one XMFLOAT4X4 per joint, straight into a mapped buffer that the vertex shader reads
    dxm::SkinMatrices(model, mesh.skin, pose.data(), mappedBones);
    dxm::dx12::Bind(commandList, gpu.meshes[i]);   // also sets the joints and weights, in vertex buffer slot 1
}
```

```hlsl
struct Bone { row_major float4x4 m; };
StructuredBuffer<Bone> bones : register(t1);
// uint4 joints : BLENDINDICES, float4 weights : BLENDWEIGHT, from dxm::dx12::SkinInputLayout()
float4x4 m = bones[joints.x].m * weights.x + bones[joints.y].m * weights.y + bones[joints.z].m * weights.z + bones[joints.w].m * weights.w;
float4 position = mul(mul(float4(pos, 1), m), viewProj);  // m takes the place of `world`
```

- `Mesh::influences` has the four joints and weights of every vertex, `Model::skins` the joints of each skeleton.
  The weights of a vertex add up to 1. The vertices are as they were bound, which in an FBX file from Blender is
  a hundred times smaller and lying on its side: they are only in place after skinning.
- `dxm::SkinVertices` does the same on the CPU, for collision, picking or a bounding box. `Mesh::boundsMin/Max` are
  those of the bind pose and say nothing about where the joints take the mesh.
- A file with more than four joints on a vertex keeps the four strongest (FBX) or the first set (GLB) and says so
  in `Model::warnings`. A skin that cannot be used is reported and the mesh stays fixed in its rest pose.
- `tools/dxmview.cpp` has the whole shader, with normals. `dxmview file --cpu-skin` bends on the CPU instead; the
  two pictures are compared in the tests.
- Checked against Blender: every vertex of a bent mesh is where Blender puts it, to 0.005 mm from GLB and 0.03 mm
  from FBX (`tests/blender_skin_reference.py`). Only files exported by Blender have been tried.

## Collision

A map usually gets its walls as invisible boxes placed by hand, and they have to be placed again whenever the map
changes. Here a car runs into the map itself: the triangles that are drawn are the ones that stop it.

```cpp
#include "dx12model/collide.h"

dxm::Model map;
dxm::Load(L"map.fbx", map);                  // or map.glb; without keepNodes, so every mesh is in its place

dxm::CollisionOptions options;
options.skip = {"Sky", "Checkpoint"};        // meshes a car drives through
options.road = {"Road"};                     // what is driven on: only triangles near it are kept
dxm::CollisionMesh walls;
dxm::BuildCollision(map, walls, options);    // once, when the map is loaded

// every frame, for each car: a sphere around it
float centre[3] = {x, y, z}, pushed[3];
if (dxm::PushOutSphere(walls, centre, radius, pushed, true)) {
    // centre is now out of the wall; pushed is the direction it went, to bounce or slide the velocity off
}

// and a fence that follows the road, for the edges where the map has no wall
dxm::CollisionMesh road;
dxm::BuildRoad(map, road, options);          // once: the road alone
float position[3] = {x, y, z}, towards[3];
if (dxm::KeepNearRoad(road, position, 3.0f, towards)) {
    // position is back at 3 m from the road; towards is the way to it, to bounce the velocity off
}
```

- Nothing is simplified: the triangles are those of the file, in a tree (a BVH) that finds the few near a sphere.
  A query takes about half a microsecond and does not allocate.
- Most of a map is never reached by a car. With `road`, only triangles within `roadMargin` to the side of the named
  meshes are kept, from `roadBelow` under to `roadAbove` over them. A triangle that reaches into that range is kept
  whole. Too narrow a margin, and a car that leaves the road that far finds nothing to stop it.
- So keep the car inside what was kept. Walls alone do not: a road runs along open sand as often as along a cliff,
  and past the margin even a cliff that is drawn is not there. `KeepNearRoad` measures how far a point is from the
  road, level, and brings it back when that is more than the distance given: a fence with nothing to place, that
  follows the road when the map changes. Leave it out for a car in the air; it does that itself when no road is
  within reach. `roadFence` in the options is where to keep the distance, no wider than `roadMargin`.
- Or say where by hand: a mesh named `COL_Bounds` is not collided with, and triangles that touch its box are kept.
  A few generous cubes in Blender are enough, and both ways can be used together. `dxm::IsCollisionBounds(mesh)`
  tells a game which meshes these are, so that it does not draw them.
- A name means the mesh called that and its numbered copies: `Road` is `Road`, `Road.001` and `Road_2`, but not
  `RoadSideSand`.
- Each triangle is ground or wall, by how steep it is (`groundSlope`). The last argument of the queries leaves the
  ground out: a car rests on the road all the time, and what it runs into is the rest.
- `CollideSphere` gives the deepest contact alone: its point, normal and depth, and through
  `CollisionMesh::sources` the mesh it belongs to.
- The distances are in the units of the model, metres unless `ModelOptions::unitsPerMeter` says otherwise.
- `dxmview map.fbx`, then C, shows what is kept. Pick the road and what to drive through, move the sliders, and
  Ctrl+S writes the choice to `map.collision` beside the model: a few lines of text that
  `dxm::LoadCollisionOptions(L"map.collision", options)` reads in the game, so that it bakes what you looked at.

On a racing map of 47,500 triangles, asking at 200,000 points on the road with a sphere of 1 m, walls only:

| Range | Triangles | Memory | Build | One query |
|---|---|---|---|---|
| The whole map | 47,500 | 2.81 MB | 34 ms | 0.53 us |
| Near the road (5 m to the side) | 14,722 | 0.87 MB | 13 ms | 0.38 us |

Both find the same 2,075 points that touch a wall. The road alone, for the fence, is 3,306 triangles: 0.19 MB, built in
2 ms, and 0.6 us to ask how far a point is from it. Meshes that move or bend are left out: collision is for the part
of a map that stands still.

## Speed

Measured against two fast, widely used readers, [ufbx](https://github.com/ufbx/ufbx) for FBX and
[cgltf](https://github.com/jkuhlmann/cgltf) for GLB. Both only read a file, so each was given the least code that
turns its result into the same thing dx12model returns: world-space positions, normals and UVs with an index buffer.
dx12model does more in that time: tangents, zero-area triangles removed, materials and their transparency mode.

Time from a file in memory to vertices ready for the GPU, textures not decoded, median of 15 to 30 runs:

| File | | dx12model | ufbx / cgltf | Peak memory |
|---|---|---|---|---|
| City map, FBX | 4.1 MB, 200,000 triangles | 65 ms | 70 ms | 77 MB / 42 MB |
| Skinned character, FBX | 0.5 MB, 5,000 triangles | 4.2 ms | 3.7 ms | about the same |
| Item box, FBX | 0.06 MB, 1,500 triangles | 1.0 ms | 0.8 ms | about the same |
| Crowd, GLB | 16 MB, 57,000 triangles | 15 ms | 5.2 ms | not compared |
| Small prop, GLB | 0.1 MB, 2,400 triangles | 0.8 ms | 0.33 ms | not compared |

- A large FBX loads as fast as with ufbx, in about twice the memory. Small files are up to a quarter slower.
- GLB is two to three times slower than cgltf, which hardly copies anything: it points into the file. For the models
  of a game that is the difference between one millisecond and a third of one. The widest gap was a 2 MB file that
  is mostly one embedded image: 0.8 ms against 0.06 ms.
- Animation is the slow part of a large rigged file. The crowd's 800 bones take 130 ms from GLB (830,000 keys) and
  300 ms from the same scene as FBX (980,000 keys), because every turn of more than five degrees gets keys in between.
- dx12model is about 4,100 lines for FBX, GLB, textures and the D3D12 upload together. ufbx is 39,000 lines and cgltf
  7,000; both read more of their format than dx12model does (ASCII FBX, older versions, morph targets).

One desktop PC, Visual Studio `/O2`, files exported by Blender. The numbers say how the three compare, not how fast
your machine will be.

Assimp and the FBX SDK were not measured, and the numbers above say nothing about them:

- Assimp first builds a scene of its own that covers some forty formats, and the readers above skip that step. They
  were picked because they are hard to match; a comparison with Assimp would more likely flatter dx12model than test it.
  It also needs CMake to build, which the rest of this project does without.
- The FBX SDK is closed source and comes from Autodesk under its own licence, so a test that uses it could not be
  kept in this repository or run by someone who has not installed it.

## Build and verify

```powershell
build.ps1                              # build\dx12model.lib, the tools, the examples, single\dx12model.cpp
test.ps1 model.fbx model.glb           # every test below; models are optional
test.ps1 tests\data\windmill.json      # also compares an animated scene with Blender's own positions
build\dxmview.exe model.fbx            # viewer, also for .glb: drag to orbit, wheel to zoom
build\dxmview.exe model.fbx --textures DIR # also look for texture files in DIR
build\dxmview.exe model.fbx --shot a.bmp --time 0.5 # a picture of the animation half a second in
build\dxmdump.exe model.fbx --mesh     # converted meshes, warnings, timing; --nodes adds the parts and animations
build\dxmdump.exe model.fbx            # raw node tree
```

On every push and pull request, GitHub Actions runs `build.ps1` and `test.ps1 -NoGpu` on a Windows runner without a GPU,
so the texture test and the GLB rendering checks run only on a machine with one.

## Viewer

`dxmview` shows what a game will get from a file, and what the library had to say about it. Export from Blender,
drop the file on the window, look; export again and press F5. Started with a double click, it asks for a file.

| In the panel | |
|---|---|
| Numbers | meshes, draw calls, triangles, vertices, textures loaded, time to read the file, memory on the GPU |
| View | lit, normals, UV squares, without textures; wireframe; a grid on the ground; the axes; the skeleton |
| Collision | what a car would hit, in place of the model: ground green, walls orange, the range yellow, the fence blue; how many triangles are kept, memory, time to build; sliders for how far from the road, and for the fence |
| Animation | which one plays, a time bar to drag, pause, speed |
| Warnings | everything in `Model::warnings`: a texture that was not found, weights that were dropped |
| Meshes | click one to see it alone, with its materials, their transparency mode and textures, and to call it the road or something to drive through |

Keys: Space play and pause, 1 to 4 the view, W wireframe, G grid, A axes, B skeleton, C collision, Ctrl+S save its options, O open another file, F5 read the file again, Esc close.
The same switches exist on the command line (`--grid --axes --bones --wire --uv --no-texture --only N --collision --skip NAME --road NAME --road-fence M --save-collision`) together with
`--shot`, and `--panel-shot out.png` saves the panel, so both can be checked without a window. The panel is
`tools/miniui.h`, some 200 lines on Direct2D and DirectWrite: the viewer has no third-party dependency either.

`test.ps1` runs these, and the mesh and GLB tests once more through `dxm::LoadMemory`:

- Reader: `dxmdump --canon` must match `tests/fbx_ref_dump.py` (Python's zlib) byte for byte.
- Conversion: `python -I tests\mesh_test.py build\dxmdump.exe model.fbx` runs synthetic edge cases,
  then checks every triangle against an independent Python implementation.
- GLB: `python -I tests\glb_test.py build\dxmdump.exe model.glb` does the same for GLB and loads 800 damaged files.
- Textures: `python -I tests\texture_test.py build\dxmview.exe` renders known images in every format
  and compares pixels; it also covers file lookup, damaged files and transparency.
- Moving parts: `python -I tests\animation_test.py build\dxmdump.exe tests\data\windmill.json` places the parts
  of synthetic FBX and GLB files at chosen times and compares with positions worked out in Python, loads 150 damaged
  animations of each format, and compares a scene exported from Blender as FBX and as GLB with where Blender
  itself puts every vertex at ten frames (`tests\blender_reference.py` makes that scene). Each model given is also loaded as movable parts
  and has to come out the same.
- Collision: `tests\collide_test.cpp` checks contacts on a floor and a wall whose answers are plain (face, edge,
  corner, grazing), the ways of leaving triangles out, the fence along a road, options written as text and read back, and for each model given, 400 spheres against a search of
  every triangle.
- C++14: `tests\cpp14_test.cpp` is built as C++14 against the single-file build and loads each model given.
- Upload: `dxmview model.fbx --shot out.bmp --debug` fails on any D3D12 debug layer message.

## License

MIT, see [LICENSE](LICENSE).
