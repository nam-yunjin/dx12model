# dx12model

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

## Status

| Step | Content | State |
|---|---|---|
| 1 | Binary FBX 7.x node reader + built-in zlib inflate | Done |
| 2 | FBX -> DX12 mesh: triangulation, attribute mapping, dedup, tangents, pivots, axes, units | Done |
| 3 | D3D12 upload and viewer | Done |
| 4 | Base colour textures: embedded or external; DDS, TGA, PNG, JPEG, BMP; sRGB mip chain | Done |
| 5 | GLB (binary glTF 2.0) through the same `dxm::Load` | Done |
| 6 | Transparency: cut-out (leaves, fences) and blended (glass) materials | Done |
| 7 | Load models in the game; `.dxmesh` cooked format and hot reload | |
| 8 | Meshlets and GPU culling | |
| 9 | Skin, animation | |
| 10 | Benchmark against FBX SDK, Assimp and ufbx | |

Not supported yet: normal and other texture maps, vertex colours, animation. Skinned GLB meshes are loaded
in their rest pose. A part that cannot be read is left out and reported in `Model::warnings`.

- FBX: binary 7.x only, no ASCII.
- GLB: no `.gltf` with separate files, no Draco, meshopt or KTX2 compression, no sparse accessors or morph targets.

`dxm::LoadMemory(data, size, model)` does the same for a file that is already in memory.

To use it, add `include` to the include path and either add `single\dx12model.cpp` to your project, compiled as
C++17 without a precompiled header, or link `build\dx12model.lib`. Your own code can stay C++14: `model.h`, `dx12.h`,
`image.h` and `result.h` compile that way, only `fbx.h` needs C++17. The Windows libraries that decode PNG and JPEG
are linked automatically. Without D3D12, `dx12model/model.h` alone gives the meshes.

Paths are `std::wstring`, or UTF-8 in a `std::string`. For an engine that keeps one vertex buffer per attribute,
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

## Build and verify

```powershell
build.ps1                              # build\dx12model.lib and the tools
test.ps1 model.fbx model.glb           # every test below; models are optional
build\dxmview.exe model.fbx            # viewer, also for .glb: drag to orbit, wheel to zoom
build\dxmview.exe model.fbx --textures DIR # also look for texture files in DIR
build\dxmdump.exe model.fbx --mesh     # converted meshes, warnings, timing
build\dxmdump.exe model.fbx            # raw node tree
```

`test.ps1` runs these, and the mesh and GLB tests once more through `dxm::LoadMemory`:

- Reader: `dxmdump --canon` must match `tests/fbx_ref_dump.py` (Python's zlib) byte for byte.
- Conversion: `python -I tests\mesh_test.py build\dxmdump.exe model.fbx` runs synthetic edge cases,
  then checks every triangle against an independent Python implementation.
- GLB: `python -I tests\glb_test.py build\dxmdump.exe model.glb` does the same for GLB and loads 800 damaged files.
- Textures: `python -I tests\texture_test.py build\dxmview.exe` renders known images in every format
  and compares pixels; it also covers file lookup, damaged files and transparency.
- Upload: `dxmview model.fbx --shot out.bmp --debug` fails on any D3D12 debug layer message.
