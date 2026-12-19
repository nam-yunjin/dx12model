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
| 6 | Load models in the game; `.dxmesh` cooked format and hot reload | |
| 7 | Meshlets and GPU culling | |
| 8 | Skin, animation | |
| 9 | Benchmark against FBX SDK, Assimp and ufbx | |

Not supported yet: normal and other texture maps, transparency, vertex colours, animation. Skinned GLB meshes are loaded
in their rest pose. A part that cannot be read is left out and reported in `Model::warnings`.

- FBX: binary 7.x only, no ASCII.
- GLB: no `.gltf` with separate files, no Draco, meshopt or KTX2 compression, no sparse accessors or morph targets.

`dxm::LoadMemory(data, size, model)` does the same for a file that is already in memory.

Add `include` to the include path and link `build\dx12model.lib` with `d3d12.lib`, `ole32.lib` and `windowscodecs.lib`;
the last two are part of Windows and decode PNG and JPEG. Without D3D12, `dx12model/model.h` alone gives the meshes.
Textures are looked up at the stored path, next to the model, then in `ModelOptions::textureDirs`, also as a converted
`.dds`. A texture that cannot be loaded becomes a warning and the material colour is used.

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
  and compares pixels; it also covers file lookup and damaged files.
- Upload: `dxmview model.fbx --shot out.bmp --debug` fails on any D3D12 debug layer message.
