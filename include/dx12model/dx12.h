#pragma once

#include "dx12model/model.h"

#include <d3d12.h>
#include <wrl/client.h>

namespace dxm {
namespace dx12 {
struct GpuMesh {
    D3D12_VERTEX_BUFFER_VIEW vertexView{};
    D3D12_INDEX_BUFFER_VIEW indexView{};
    std::vector<SubMesh> subMeshes;
};

struct GpuModel {
    Microsoft::WRL::ComPtr<ID3D12Resource> buffer;
    Microsoft::WRL::ComPtr<ID3D12Resource> upload; // must stay alive until the copy has run on the GPU
    UINT64 bytes = 0;
    std::vector<GpuMesh> meshes;
    // Same order as Model::textures; null where the image is missing or the GPU cannot use it.
    // CreateShaderResourceView(texture, nullptr, handle) gives the right view: sRGB, all mips.
    std::vector<Microsoft::WRL::ComPtr<ID3D12Resource>> textures;

    void ReleaseUploadBuffer() { upload.Reset(); }
};

D3D12_INPUT_LAYOUT_DESC InputLayout();

// Afterwards textures are in PIXEL_SHADER_RESOURCE state.
HRESULT Upload(ID3D12Device* device, ID3D12GraphicsCommandList* commandList, const Model& model, GpuModel& out);

void Bind(ID3D12GraphicsCommandList* commandList, const GpuMesh& mesh);
void Draw(ID3D12GraphicsCommandList* commandList, const SubMesh& subMesh, UINT instances = 1);
}
}
