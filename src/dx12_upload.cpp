#include "dx12model/dx12.h"

#include <cstring>

namespace dxm::dx12 {
namespace {
HRESULT CreateBuffer(ID3D12Device* device, D3D12_HEAP_TYPE heapType, UINT64 bytes, D3D12_RESOURCE_STATES state,
                     Microsoft::WRL::ComPtr<ID3D12Resource>& out)
{
    D3D12_HEAP_PROPERTIES heap{};
    heap.Type = heapType;
    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Width = bytes;
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.SampleDesc.Count = 1;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    return device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, state, nullptr, IID_PPV_ARGS(&out));
}

DXGI_FORMAT ToSrgb(DXGI_FORMAT f) // colour textures hold sRGB values even when the file does not say so
{
    switch (f) {
    case DXGI_FORMAT_R8G8B8A8_UNORM: return DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
    case DXGI_FORMAT_B8G8R8A8_UNORM: return DXGI_FORMAT_B8G8R8A8_UNORM_SRGB;
    case DXGI_FORMAT_B8G8R8X8_UNORM: return DXGI_FORMAT_B8G8R8X8_UNORM_SRGB;
    case DXGI_FORMAT_BC1_UNORM: return DXGI_FORMAT_BC1_UNORM_SRGB;
    case DXGI_FORMAT_BC2_UNORM: return DXGI_FORMAT_BC2_UNORM_SRGB;
    case DXGI_FORMAT_BC3_UNORM: return DXGI_FORMAT_BC3_UNORM_SRGB;
    case DXGI_FORMAT_BC7_UNORM: return DXGI_FORMAT_BC7_UNORM_SRGB;
    default: return f;
    }
}

struct TextureCopy {
    size_t texture = 0;
    std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> levels;
};

HRESULT CreateTexture(ID3D12Device* device, const Image& image, UINT64& total, Microsoft::WRL::ComPtr<ID3D12Resource>& out, TextureCopy& copy)
{
    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    desc.Width = image.width;
    desc.Height = image.height;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = UINT16(image.levels.size());
    desc.Format = ToSrgb(image.format);
    desc.SampleDesc.Count = 1;
    D3D12_FEATURE_DATA_FORMAT_SUPPORT support{desc.Format, D3D12_FORMAT_SUPPORT1_NONE, D3D12_FORMAT_SUPPORT2_NONE};
    if (FAILED(device->CheckFeatureSupport(D3D12_FEATURE_FORMAT_SUPPORT, &support, sizeof support)) ||
        !(support.Support1 & D3D12_FORMAT_SUPPORT1_SHADER_SAMPLE)) return S_OK;

    D3D12_HEAP_PROPERTIES heap{};
    heap.Type = D3D12_HEAP_TYPE_DEFAULT;
    const HRESULT hr = device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_COPY_DEST, nullptr, IID_PPV_ARGS(&out));
    if (FAILED(hr)) return hr;

    const UINT64 align = D3D12_TEXTURE_DATA_PLACEMENT_ALIGNMENT, base = (total + align - 1) / align * align;
    UINT64 bytes = 0;
    copy.levels.resize(image.levels.size());
    device->GetCopyableFootprints(&desc, 0, UINT(image.levels.size()), base, copy.levels.data(), nullptr, nullptr, &bytes);
    total = base + bytes;
    return S_OK;
}

void CopyTexture(ID3D12GraphicsCommandList* commandList, const Image& image, const TextureCopy& copy, uint8_t* mapped, ID3D12Resource* upload, ID3D12Resource* texture)
{
    for (size_t i = 0; i < image.levels.size(); ++i) {
        const Image::Level& level = image.levels[i];
        for (uint32_t y = 0; y < level.rows; ++y)
            std::memcpy(mapped + copy.levels[i].Offset + UINT64(y) * copy.levels[i].Footprint.RowPitch,
                        image.pixels.data() + level.offset + size_t(y) * level.rowBytes, level.rowBytes);
        D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
        dst.pResource = texture;
        dst.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
        dst.SubresourceIndex = UINT(i);
        src.pResource = upload;
        src.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
        src.PlacedFootprint = copy.levels[i];
        commandList->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    }
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Transition = {texture, D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE};
    commandList->ResourceBarrier(1, &barrier);
}

bool Use16Bit(const Mesh& m) { return m.vertices.size() <= 0xFFFF; } // keeps 0xFFFF free as the strip-cut value
bool Skinned(const Mesh& m) { return m.skin != kNoSkin && !m.vertices.empty() && m.influences.size() == m.vertices.size(); }
}

D3D12_INPUT_LAYOUT_DESC InputLayout()
{
    static const D3D12_INPUT_ELEMENT_DESC kElements[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, offsetof(Vertex, position), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, offsetof(Vertex, normal), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"TANGENT", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, offsetof(Vertex, tangent), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, offsetof(Vertex, uv), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
    };
    return {kElements, UINT(sizeof kElements / sizeof kElements[0])};
}

D3D12_INPUT_LAYOUT_DESC SkinInputLayout()
{
    static const D3D12_INPUT_ELEMENT_DESC kElements[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, offsetof(Vertex, position), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, offsetof(Vertex, normal), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"TANGENT", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, offsetof(Vertex, tangent), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, offsetof(Vertex, uv), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"BLENDINDICES", 0, DXGI_FORMAT_R16G16B16A16_UINT, 1, offsetof(Influence, joints), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        {"BLENDWEIGHT", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, offsetof(Influence, weights), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
    };
    return {kElements, UINT(sizeof kElements / sizeof kElements[0])};
}

HRESULT Upload(ID3D12Device* device, ID3D12GraphicsCommandList* commandList, const Model& model, GpuModel& out)
{
    out = {};
    if (!device || !commandList) return E_INVALIDARG;
    UINT64 total = 0;
    for (const Mesh& m : model.meshes) {
        const UINT64 vb = UINT64(m.vertices.size()) * sizeof(Vertex);
        const UINT64 ib = UINT64(m.indices.size()) * (Use16Bit(m) ? 2 : 4);
        if (vb > UINT32_MAX || ib > UINT32_MAX) return E_INVALIDARG;
        total += vb + ((ib + 3) & ~UINT64(3)) + (Skinned(m) ? UINT64(m.influences.size()) * sizeof(Influence) : 0);
    }
    if (total == 0) return S_OK;

    GpuModel gpu;
    HRESULT hr = CreateBuffer(device, D3D12_HEAP_TYPE_DEFAULT, total, D3D12_RESOURCE_STATE_COMMON, gpu.buffer);
    if (FAILED(hr)) return hr;
    UINT64 uploadBytes = total;
    std::vector<TextureCopy> copies;
    gpu.textures.resize(model.textures.size());
    for (size_t i = 0; i < model.textures.size(); ++i) {
        if (model.textures[i].image.empty()) continue;
        TextureCopy copy;
        copy.texture = i;
        hr = CreateTexture(device, model.textures[i].image, uploadBytes, gpu.textures[i], copy);
        if (FAILED(hr)) return hr;
        if (gpu.textures[i]) copies.push_back(std::move(copy));
    }
    hr = CreateBuffer(device, D3D12_HEAP_TYPE_UPLOAD, uploadBytes, D3D12_RESOURCE_STATE_GENERIC_READ, gpu.upload);
    if (FAILED(hr)) return hr;

    uint8_t* mapped = nullptr;
    const D3D12_RANGE noRead{0, 0};
    hr = gpu.upload->Map(0, &noRead, reinterpret_cast<void**>(&mapped));
    if (FAILED(hr)) return hr;

    const D3D12_GPU_VIRTUAL_ADDRESS base = gpu.buffer->GetGPUVirtualAddress();
    UINT64 offset = 0;
    for (const Mesh& m : model.meshes) {
        GpuMesh g;
        g.subMeshes = m.subMeshes;
        g.vertexView = {base + offset, UINT(m.vertices.size() * sizeof(Vertex)), UINT(sizeof(Vertex))};
        std::memcpy(mapped + offset, m.vertices.data(), g.vertexView.SizeInBytes);
        offset += g.vertexView.SizeInBytes;

        const bool index16 = Use16Bit(m);
        g.indexView = {base + offset, UINT(m.indices.size() * (index16 ? 2 : 4)), index16 ? DXGI_FORMAT_R16_UINT : DXGI_FORMAT_R32_UINT};
        if (index16) {
            auto* dst = reinterpret_cast<uint16_t*>(mapped + offset);
            for (size_t i = 0; i < m.indices.size(); ++i) dst[i] = uint16_t(m.indices[i]);
        } else {
            std::memcpy(mapped + offset, m.indices.data(), g.indexView.SizeInBytes);
        }
        offset += (UINT64(g.indexView.SizeInBytes) + 3) & ~UINT64(3);
        if (Skinned(m)) {
            g.skinView = {base + offset, UINT(m.influences.size() * sizeof(Influence)), UINT(sizeof(Influence))};
            std::memcpy(mapped + offset, m.influences.data(), g.skinView.SizeInBytes);
            offset += g.skinView.SizeInBytes;
        }
        gpu.meshes.push_back(std::move(g));
    }
    for (const TextureCopy& c : copies)
        CopyTexture(commandList, model.textures[c.texture].image, c, mapped, gpu.upload.Get(), gpu.textures[c.texture].Get());
    gpu.upload->Unmap(0, nullptr);
    gpu.bytes = uploadBytes;

    // COMMON buffers are promoted to COPY_DEST implicitly
    commandList->CopyBufferRegion(gpu.buffer.Get(), 0, gpu.upload.Get(), 0, total);
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Transition = {gpu.buffer.Get(), D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, D3D12_RESOURCE_STATE_COPY_DEST,
                          D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER | D3D12_RESOURCE_STATE_INDEX_BUFFER};
    commandList->ResourceBarrier(1, &barrier);

    out = std::move(gpu);
    return S_OK;
}

void Bind(ID3D12GraphicsCommandList* commandList, const GpuMesh& mesh)
{
    commandList->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    const D3D12_VERTEX_BUFFER_VIEW views[2] = {mesh.vertexView, mesh.skinView};
    commandList->IASetVertexBuffers(0, mesh.skinView.SizeInBytes ? 2 : 1, views);
    commandList->IASetIndexBuffer(&mesh.indexView);
}

void Draw(ID3D12GraphicsCommandList* commandList, const SubMesh& subMesh, UINT instances)
{
    commandList->DrawIndexedInstanced(subMesh.indexCount, instances, subMesh.indexStart, 0, 0);
}
}
