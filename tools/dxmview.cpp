#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include "dx12model/dx12.h"

#include <DirectXMath.h>
#include <d3dcompiler.h>
#include <dxgi1_4.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cwchar>

using Microsoft::WRL::ComPtr;
using namespace DirectX;

namespace {
constexpr UINT kWidth = 1280, kHeight = 720, kFrames = 2;
constexpr DXGI_FORMAT kColor = DXGI_FORMAT_R8G8B8A8_UNORM, kDepth = DXGI_FORMAT_D32_FLOAT;

const char kShader[] = R"(
// color: diffuse, or the tint of the texture. alpha.x: 1 = textured, alpha.y: cutoff or -1, alpha.z: 1 = blended
// world: where the mesh's part is right now. normalWorld: its inverse transpose, which keeps normals upright under uneven scale
cbuffer Constants : register(b0) { row_major float4x4 viewProj; row_major float4x4 world; row_major float4x4 normalWorld; float4 color; float4 lightMode; float4 alpha; };
Texture2D diffuseMap : register(t0);
SamplerState wrap : register(s0);
struct VSIn { float3 pos : POSITION; float3 normal : NORMAL; float4 tangent : TANGENT; float2 uv : TEXCOORD; };
struct VSOut { float4 pos : SV_POSITION; float3 normal : NORMAL; float2 uv : TEXCOORD; };
VSOut VS(VSIn i) { VSOut o; o.pos = mul(mul(float4(i.pos, 1), world), viewProj); o.normal = mul(i.normal, (float3x3)normalWorld); o.uv = i.uv; return o; }
// A mesh that bends: every vertex is pulled by up to four joints. bones holds what dxm::SkinMatrices wrote.
struct Bone { row_major float4x4 m; };
StructuredBuffer<Bone> bones : register(t1);
struct SkinIn { float3 pos : POSITION; float3 normal : NORMAL; float4 tangent : TANGENT; float2 uv : TEXCOORD; uint4 joints : BLENDINDICES; float4 weights : BLENDWEIGHT; };
VSOut VSSkin(SkinIn i) {
    float4x4 m = bones[i.joints.x].m * i.weights.x + bones[i.joints.y].m * i.weights.y + bones[i.joints.z].m * i.weights.z + bones[i.joints.w].m * i.weights.w;
    VSOut o;
    o.pos = mul(mul(float4(i.pos, 1), m), viewProj);
    // The cofactors keep a normal upright when a joint is scaled unevenly, as dxm::SkinVertices does.
    float3 x = m[0].xyz, y = m[1].xyz, z = m[2].xyz;
    o.normal = normalize(mul(i.normal, float3x3(cross(y, z), cross(z, x), cross(x, y))));
    o.uv = i.uv;
    return o;
}
float4 PS(VSOut i, bool front : SV_IsFrontFace) : SV_TARGET {
    float4 base = color * lerp(1, diffuseMap.Sample(wrap, i.uv), alpha.x);
    if (alpha.y >= 0) clip(base.a - alpha.y);
    float3 n = normalize(front ? i.normal : -i.normal);
    if (lightMode.w > 0) return float4(n * 0.5 + 0.5, 1);
    float3 light = lerp(float3(0.22, 0.22, 0.26), float3(0.42, 0.45, 0.52), n.y * 0.5 + 0.5) + 0.65 * saturate(dot(n, lightMode.xyz));
    return float4(pow(saturate(base.rgb * light), 1 / 2.2), lerp(1, base.a, alpha.z));
})";

struct Constants {
    XMFLOAT4X4 viewProj;
    XMFLOAT4X4 world;
    XMFLOAT4X4 normalWorld;
    XMFLOAT4 color;
    XMFLOAT4 lightMode;
    XMFLOAT4 alpha;
};

void Check(HRESULT hr, const char* what)
{
    if (SUCCEEDED(hr)) return;
    std::fprintf(stderr, "%s failed: 0x%08lX\n", what, static_cast<unsigned long>(hr));
    std::exit(1);
}

struct Camera {
    float yaw = 35, pitch = 30, zoom = 1;
    bool dragging = false;
    POINT last{};
} g_camera;

LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp)
{
    const POINT p{short(LOWORD(lp)), short(HIWORD(lp))};
    switch (msg) {
    case WM_LBUTTONDOWN: g_camera.dragging = true; g_camera.last = p; SetCapture(hwnd); return 0;
    case WM_LBUTTONUP: g_camera.dragging = false; ReleaseCapture(); return 0;
    case WM_MOUSEMOVE:
        if (g_camera.dragging) {
            g_camera.yaw += float(p.x - g_camera.last.x) * 0.4f;
            g_camera.pitch = std::clamp(g_camera.pitch + float(p.y - g_camera.last.y) * 0.4f, -89.0f, 89.0f);
            g_camera.last = p;
        }
        return 0;
    case WM_MOUSEWHEEL: g_camera.zoom = std::clamp(g_camera.zoom * (GET_WHEEL_DELTA_WPARAM(wp) > 0 ? 1.15f : 1 / 1.15f), 0.05f, 100.0f); return 0;
    case WM_KEYDOWN: if (wp == VK_ESCAPE) DestroyWindow(hwnd); return 0;
    case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

struct Box {
    XMVECTOR lo = XMVectorReplicate(FLT_MAX), hi = XMVectorReplicate(-FLT_MAX);
};

// What the viewer plays: the first animation if there is one, the rest pose otherwise.
struct Playback {
    const dxm::Model& model;
    uint32_t animation;
    std::vector<float> pose;

    std::vector<float> joints;       // scratch for one skin
    std::vector<dxm::Vertex> bent;   // scratch for one mesh

    explicit Playback(const dxm::Model& m) : model(m), animation(m.animations.empty() ? dxm::kRestPose : 0), pose(m.nodes.size() * 16) {}

    // The vertices of a mesh that bends, where the pose `p` puts them.
    const std::vector<dxm::Vertex>& Bent(const dxm::Mesh& m, const float* p)
    {
        joints.resize(model.skins[m.skin].joints.size() * 16);
        bent.resize(m.vertices.size());
        dxm::SkinMatrices(model, m.skin, p, joints.data());
        dxm::SkinVertices(m, joints.data(), bent.data());
        return bent;
    }

    const float* At(float seconds)
    {
        dxm::Pose(model, animation, seconds, true, pose.data());
        return pose.data();
    }

    float Duration() const { return animation == dxm::kRestPose ? 0.0f : model.animations[animation].duration; }

    // Everything the model reaches while it plays, so the camera does not follow a part around.
    Box Reach()
    {
        Box box;
        const int steps = Duration() > 0 ? 32 : 0;
        for (int s = 0; s <= steps; ++s) {
            const float* p = At(steps ? Duration() * float(s) / float(steps + 1) : 0.0f);
            for (const dxm::Mesh& m : model.meshes) {
                if (m.skin != dxm::kNoSkin) { // its box says nothing about where the joints take it
                    for (const dxm::Vertex& vertex : Bent(m, p)) {
                        const XMVECTOR v = XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(vertex.position));
                        box.lo = XMVectorMin(box.lo, v);
                        box.hi = XMVectorMax(box.hi, v);
                    }
                    continue;
                }
                const XMMATRIX world = m.node == dxm::kNoNode ? XMMatrixIdentity() : XMLoadFloat4x4(reinterpret_cast<const XMFLOAT4X4*>(p + size_t(m.node) * 16));
                for (int corner = 0; corner < 8; ++corner) {
                    const XMVECTOR v = XMVector3TransformCoord(XMVectorSet((corner & 1 ? m.boundsMax : m.boundsMin)[0], (corner & 2 ? m.boundsMax : m.boundsMin)[1],
                                                                           (corner & 4 ? m.boundsMax : m.boundsMin)[2], 1), world);
                    box.lo = XMVectorMin(box.lo, v);
                    box.hi = XMVectorMax(box.hi, v);
                }
            }
        }
        return box;
    }
};

struct Renderer {
    ComPtr<IDXGIFactory4> factory;
    ComPtr<ID3D12Device> device;
    ComPtr<ID3D12CommandQueue> queue;
    ComPtr<ID3D12CommandAllocator> allocator;
    ComPtr<ID3D12GraphicsCommandList> list;
    ComPtr<ID3D12Fence> fence;
    UINT64 fenceValue = 0;
    HANDLE event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    ComPtr<ID3D12DescriptorHeap> rtvHeap, dsvHeap, srvHeap;
    ComPtr<ID3D12Resource> color, depth;
    ComPtr<ID3D12RootSignature> root;
    ComPtr<ID3D12PipelineState> pso[2][2][2]; // [skinned][blended][double-sided]
    ComPtr<ID3D12Resource> bones;             // the joint matrices of every skinned mesh, rewritten each frame
    float* bonesMapped = nullptr;
    std::vector<UINT64> bonesOffset;          // per mesh, in bytes

    void Init(bool debug)
    {
        if (debug) {
            ComPtr<ID3D12Debug> d;
            Check(D3D12GetDebugInterface(IID_PPV_ARGS(&d)), "D3D12 debug layer");
            d->EnableDebugLayer();
        }
        Check(CreateDXGIFactory2(0, IID_PPV_ARGS(&factory)), "CreateDXGIFactory2");
        Check(D3D12CreateDevice(nullptr, D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(&device)), "D3D12CreateDevice");
        D3D12_COMMAND_QUEUE_DESC q{};
        Check(device->CreateCommandQueue(&q, IID_PPV_ARGS(&queue)), "CreateCommandQueue");
        Check(device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&allocator)), "CreateCommandAllocator");
        Check(device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, allocator.Get(), nullptr, IID_PPV_ARGS(&list)), "CreateCommandList");
        Check(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&fence)), "CreateFence");
        CreateTargets();
        CreatePipeline();
    }

    ComPtr<ID3D12Resource> CreateTarget(DXGI_FORMAT format, D3D12_RESOURCE_FLAGS flags, D3D12_RESOURCE_STATES state, const D3D12_CLEAR_VALUE& clear)
    {
        D3D12_HEAP_PROPERTIES heap{};
        heap.Type = D3D12_HEAP_TYPE_DEFAULT;
        D3D12_RESOURCE_DESC d{};
        d.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        d.Width = kWidth;
        d.Height = kHeight;
        d.DepthOrArraySize = 1;
        d.MipLevels = 1;
        d.Format = format;
        d.SampleDesc.Count = 1;
        d.Flags = flags;
        ComPtr<ID3D12Resource> r;
        Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &d, state, &clear, IID_PPV_ARGS(&r)), "CreateCommittedResource");
        return r;
    }

    static constexpr float kClear[4] = {0.53f, 0.66f, 0.80f, 1};

    void CreateTargets()
    {
        D3D12_DESCRIPTOR_HEAP_DESC h{};
        h.NumDescriptors = 1;
        h.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
        Check(device->CreateDescriptorHeap(&h, IID_PPV_ARGS(&rtvHeap)), "RTV heap");
        h.Type = D3D12_DESCRIPTOR_HEAP_TYPE_DSV;
        Check(device->CreateDescriptorHeap(&h, IID_PPV_ARGS(&dsvHeap)), "DSV heap");
        D3D12_CLEAR_VALUE cc{};
        cc.Format = kColor;
        std::copy(kClear, kClear + 4, cc.Color);
        color = CreateTarget(kColor, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, D3D12_RESOURCE_STATE_COPY_SOURCE, cc);
        D3D12_CLEAR_VALUE dc{};
        dc.Format = kDepth;
        dc.DepthStencil.Depth = 1;
        depth = CreateTarget(kDepth, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL, D3D12_RESOURCE_STATE_DEPTH_WRITE, dc);
        device->CreateRenderTargetView(color.Get(), nullptr, rtvHeap->GetCPUDescriptorHandleForHeapStart());
        device->CreateDepthStencilView(depth.Get(), nullptr, dsvHeap->GetCPUDescriptorHandleForHeapStart());
    }

    ComPtr<ID3DBlob> Compile(const char* entry, const char* target)
    {
        ComPtr<ID3DBlob> code, errors;
        const HRESULT hr = D3DCompile(kShader, sizeof kShader - 1, "dxmview", nullptr, nullptr, entry, target, 0, 0, &code, &errors);
        if (errors) std::fprintf(stderr, "%s\n", static_cast<const char*>(errors->GetBufferPointer()));
        Check(hr, "D3DCompile");
        return code;
    }

    void CreatePipeline()
    {
        const D3D12_DESCRIPTOR_RANGE range{D3D12_DESCRIPTOR_RANGE_TYPE_SRV, 1, 0, 0, 0};
        D3D12_ROOT_PARAMETER params[3]{};
        params[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; // bones, t1
        params[2].Descriptor.ShaderRegister = 1;
        params[2].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;
        params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        params[0].Constants.Num32BitValues = sizeof(Constants) / 4;
        params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        params[1].DescriptorTable = {1, &range};
        params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
        D3D12_STATIC_SAMPLER_DESC sampler{};
        sampler.Filter = D3D12_FILTER_ANISOTROPIC;
        sampler.AddressU = sampler.AddressV = sampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
        sampler.MaxAnisotropy = 8;
        sampler.ComparisonFunc = D3D12_COMPARISON_FUNC_NEVER;
        sampler.MaxLOD = D3D12_FLOAT32_MAX;
        sampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
        D3D12_ROOT_SIGNATURE_DESC rs{3, params, 1, &sampler, D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT};
        ComPtr<ID3DBlob> blob, errors;
        Check(D3D12SerializeRootSignature(&rs, D3D_ROOT_SIGNATURE_VERSION_1, &blob, &errors), "D3D12SerializeRootSignature");
        Check(device->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(), IID_PPV_ARGS(&root)), "CreateRootSignature");

        const auto vs = Compile("VS", "vs_5_0"), vsSkin = Compile("VSSkin", "vs_5_0"), ps = Compile("PS", "ps_5_0");
        D3D12_GRAPHICS_PIPELINE_STATE_DESC d{};
        d.pRootSignature = root.Get();
        d.VS = {vs->GetBufferPointer(), vs->GetBufferSize()};
        d.PS = {ps->GetBufferPointer(), ps->GetBufferSize()};
        d.InputLayout = dxm::dx12::InputLayout();
        d.BlendState.RenderTarget[0].RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
        d.SampleMask = UINT_MAX;
        d.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
        d.RasterizerState.CullMode = D3D12_CULL_MODE_BACK;
        d.RasterizerState.DepthClipEnable = TRUE;
        d.DepthStencilState.DepthEnable = TRUE;
        d.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
        d.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_LESS;
        d.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
        d.NumRenderTargets = 1;
        d.RTVFormats[0] = kColor;
        d.DSVFormat = kDepth;
        d.SampleDesc.Count = 1;
        for (int blended = 0; blended < 2; ++blended) {
            if (blended) {
                D3D12_RENDER_TARGET_BLEND_DESC& b = d.BlendState.RenderTarget[0];
                b.BlendEnable = TRUE;
                b.SrcBlend = D3D12_BLEND_SRC_ALPHA;
                b.DestBlend = b.DestBlendAlpha = D3D12_BLEND_INV_SRC_ALPHA;
                b.SrcBlendAlpha = D3D12_BLEND_ONE;
                b.BlendOp = b.BlendOpAlpha = D3D12_BLEND_OP_ADD;
                d.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ZERO; // or a pane would hide the one behind it
            }
            for (int doubleSided = 0; doubleSided < 2; ++doubleSided) {
                d.RasterizerState.CullMode = doubleSided ? D3D12_CULL_MODE_NONE : D3D12_CULL_MODE_BACK;
                for (int skinned = 0; skinned < 2; ++skinned) {
                    d.VS = skinned ? D3D12_SHADER_BYTECODE{vsSkin->GetBufferPointer(), vsSkin->GetBufferSize()} : D3D12_SHADER_BYTECODE{vs->GetBufferPointer(), vs->GetBufferSize()};
                    d.InputLayout = skinned ? dxm::dx12::SkinInputLayout() : dxm::dx12::InputLayout();
                    Check(device->CreateGraphicsPipelineState(&d, IID_PPV_ARGS(&pso[skinned][blended][doubleSided])), "CreateGraphicsPipelineState");
                }
            }
        }
    }

    void CreateTextureViews(const dxm::dx12::GpuModel& gpu)
    {
        D3D12_DESCRIPTOR_HEAP_DESC h{};
        h.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
        h.NumDescriptors = UINT(gpu.textures.size()) + 1;
        h.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
        Check(device->CreateDescriptorHeap(&h, IID_PPV_ARGS(&srvHeap)), "SRV heap");
        D3D12_SHADER_RESOURCE_VIEW_DESC none{};
        none.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        none.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        none.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        none.Texture2D.MipLevels = 1;
        D3D12_CPU_DESCRIPTOR_HANDLE handle = srvHeap->GetCPUDescriptorHandleForHeapStart();
        device->CreateShaderResourceView(nullptr, &none, handle);
        for (const auto& texture : gpu.textures) {
            handle.ptr += device->GetDescriptorHandleIncrementSize(h.Type);
            device->CreateShaderResourceView(texture.Get(), texture ? nullptr : &none, handle);
        }
    }

    // Room for the joint matrices of every mesh that bends. The buffer stays mapped: each frame is drawn and
    // waited for before the next one writes to it.
    void CreateBones(const dxm::Model& model)
    {
        UINT64 bytes = 0;
        bonesOffset.assign(model.meshes.size(), 0);
        for (size_t i = 0; i < model.meshes.size(); ++i) {
            if (model.meshes[i].skin == dxm::kNoSkin) continue;
            bonesOffset[i] = bytes;
            bytes += UINT64(model.skins[model.meshes[i].skin].joints.size()) * 64;
        }
        if (!bytes) return;
        D3D12_HEAP_PROPERTIES heap{};
        heap.Type = D3D12_HEAP_TYPE_UPLOAD;
        D3D12_RESOURCE_DESC d{};
        d.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
        d.Width = bytes;
        d.Height = d.DepthOrArraySize = d.MipLevels = 1;
        d.SampleDesc.Count = 1;
        d.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
        Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &d, D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&bones)), "bone buffer");
        const D3D12_RANGE noRead{0, 0};
        Check(bones->Map(0, &noRead, reinterpret_cast<void**>(&bonesMapped)), "bone buffer map");
    }

    void Barrier(ID3D12Resource* r, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
    {
        D3D12_RESOURCE_BARRIER b{};
        b.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
        b.Transition = {r, D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, before, after};
        list->ResourceBarrier(1, &b);
    }

    void ExecuteAndWait()
    {
        Check(list->Close(), "command list");
        ID3D12CommandList* lists[] = {list.Get()};
        queue->ExecuteCommandLists(1, lists);
        WaitForGpu();
    }

    void WaitForGpu()
    {
        Check(queue->Signal(fence.Get(), ++fenceValue), "Signal");
        if (fence->GetCompletedValue() < fenceValue) {
            Check(fence->SetEventOnCompletion(fenceValue, event), "SetEventOnCompletion");
            WaitForSingleObject(event, INFINITE);
        }
        Check(device->GetDeviceRemovedReason(), "device");
    }

    void Reset()
    {
        Check(allocator->Reset(), "allocator reset");
        Check(list->Reset(allocator.Get(), nullptr), "list reset");
    }

    // `pose`: 16 floats per node from dxm::Pose. `scene`: the box the camera frames.
    void DrawScene(const dxm::Model& model, const dxm::dx12::GpuModel& gpu, const Camera& cam, bool normals, const float* pose, const Box& scene)
    {
        const XMVECTOR lo = scene.lo, hi = scene.hi;
        const auto worldOf = [&](const dxm::Mesh& m) {
            return m.node == dxm::kNoNode ? XMMatrixIdentity() : XMLoadFloat4x4(reinterpret_cast<const XMFLOAT4X4*>(pose + size_t(m.node) * 16));
        };
        const XMVECTOR center = (lo + hi) * 0.5f;
        const float radius = std::max(1e-4f, XMVectorGetX(XMVector3Length(hi - lo)) * 0.5f);
        const float distance = radius / std::sin(XMConvertToRadians(20)) / cam.zoom;
        const XMVECTOR dir = XMVector3TransformNormal(XMVectorSet(0, 0, -1, 0), XMMatrixRotationRollPitchYaw(XMConvertToRadians(cam.pitch), XMConvertToRadians(cam.yaw), 0));
        const float nearZ = std::max(distance - radius * 1.1f, distance * 0.01f);
        const XMVECTOR eye = center + dir * distance;
        const XMMATRIX vp = XMMatrixLookAtLH(eye, center, XMVectorSet(0, 1, 0, 0)) *
                            XMMatrixPerspectiveFovLH(XMConvertToRadians(40), float(kWidth) / kHeight, nearZ, distance + radius * 1.1f);

        const auto rtv = rtvHeap->GetCPUDescriptorHandleForHeapStart(), dsv = dsvHeap->GetCPUDescriptorHandleForHeapStart();
        Barrier(color.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
        list->ClearRenderTargetView(rtv, kClear, 0, nullptr);
        list->ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 1, 0, 0, nullptr);
        list->OMSetRenderTargets(1, &rtv, FALSE, &dsv);
        const D3D12_VIEWPORT viewport{0, 0, float(kWidth), float(kHeight), 0, 1};
        const D3D12_RECT scissor{0, 0, LONG(kWidth), LONG(kHeight)};
        list->RSSetViewports(1, &viewport);
        list->RSSetScissorRects(1, &scissor);
        list->SetGraphicsRootSignature(root.Get());
        ID3D12DescriptorHeap* heaps[] = {srvHeap.Get()};
        list->SetDescriptorHeaps(1, heaps);
        const UINT srvStep = device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);

        Constants c;
        bool skinned = false; // the mesh being drawn bends
        for (size_t i = 0; i < model.meshes.size(); ++i)
            if (gpu.meshes[i].skinView.SizeInBytes) dxm::SkinMatrices(model, model.meshes[i].skin, pose, bonesMapped + bonesOffset[i] / 4);
        XMStoreFloat4x4(&c.viewProj, vp);
        XMStoreFloat4(&c.lightMode, XMVectorSetW(XMVector3Normalize(XMVectorSet(-0.4f, 0.8f, -0.5f, 0)), normals ? 1.0f : 0.0f));
        const auto draw = [&](const dxm::SubMesh& s) {
            const dxm::Material& material = model.materials[s.material];
            const bool textured = material.diffuseTexture != dxm::kNoTexture && gpu.textures[material.diffuseTexture];
            const bool blended = material.alphaMode == dxm::AlphaMode::Blend;
            c.color = XMFLOAT4(textured ? material.textureTint : material.diffuse);
            c.alpha = {textured ? 1.0f : 0.0f, material.alphaMode == dxm::AlphaMode::Mask ? material.alphaCutoff : -1.0f, blended ? 1.0f : 0.0f, 0};
            D3D12_GPU_DESCRIPTOR_HANDLE srv = srvHeap->GetGPUDescriptorHandleForHeapStart();
            if (textured) srv.ptr += UINT64(material.diffuseTexture + 1) * srvStep;
            list->SetGraphicsRootDescriptorTable(1, srv);
            list->SetPipelineState(pso[skinned][blended][material.doubleSided].Get());
            list->SetGraphicsRoot32BitConstants(0, sizeof c / 4, &c, 0);
            dxm::dx12::Draw(list.Get(), s);
        };
        // Opaque and Mask first, in any order. Blend goes last and from far to near; sorting whole meshes is
        // as fine as this viewer gets.
        std::vector<std::pair<float, size_t>> blended;
        const auto place = [&](size_t i) {
            const XMMATRIX world = worldOf(model.meshes[i]);
            XMStoreFloat4x4(&c.world, world);
            XMStoreFloat4x4(&c.normalWorld, XMMatrixTranspose(XMMatrixInverse(nullptr, world)));
            dxm::dx12::Bind(list.Get(), gpu.meshes[i]);
            skinned = gpu.meshes[i].skinView.SizeInBytes != 0;
            if (skinned) list->SetGraphicsRootShaderResourceView(2, bones->GetGPUVirtualAddress() + bonesOffset[i]);
        };
        for (size_t i = 0; i < gpu.meshes.size(); ++i) {
            place(i);
            bool later = false;
            for (const dxm::SubMesh& s : gpu.meshes[i].subMeshes) {
                if (model.materials[s.material].alphaMode == dxm::AlphaMode::Blend) later = true;
                else draw(s);
            }
            const dxm::Mesh& m = model.meshes[i];
            const XMVECTOR middle = (XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(m.boundsMin)) + XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(m.boundsMax))) * 0.5f;
            if (later) blended.push_back({XMVectorGetX(XMVector3LengthSq(XMVector3TransformCoord(middle, worldOf(m)) - eye)), i});
        }
        std::sort(blended.begin(), blended.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        for (const auto& [distanceSq, i] : blended) {
            place(i);
            for (const dxm::SubMesh& s : gpu.meshes[i].subMeshes)
                if (model.materials[s.material].alphaMode == dxm::AlphaMode::Blend) draw(s);
        }
        Barrier(color.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_COPY_SOURCE);
    }

    UINT64 ReportDebugMessages()
    {
        ComPtr<ID3D12InfoQueue> info;
        if (FAILED(device.As(&info))) return 0;
        const UINT64 n = info->GetNumStoredMessages();
        UINT64 bad = 0;
        for (UINT64 i = 0; i < n; ++i) {
            SIZE_T len = 0;
            info->GetMessage(i, nullptr, &len);
            std::vector<char> buf(len);
            auto* m = reinterpret_cast<D3D12_MESSAGE*>(buf.data());
            if (FAILED(info->GetMessage(i, m, &len)) || m->Severity > D3D12_MESSAGE_SEVERITY_WARNING) continue;
            std::fprintf(stderr, "D3D12: %s\n", m->pDescription);
            ++bad;
        }
        return bad;
    }
};

void SaveShot(Renderer& r, const wchar_t* path)
{
    const UINT pitch = (kWidth * 4 + D3D12_TEXTURE_DATA_PITCH_ALIGNMENT - 1) & ~(D3D12_TEXTURE_DATA_PITCH_ALIGNMENT - 1u);
    D3D12_HEAP_PROPERTIES heap{};
    heap.Type = D3D12_HEAP_TYPE_READBACK;
    D3D12_RESOURCE_DESC d{};
    d.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    d.Width = UINT64(pitch) * kHeight;
    d.Height = d.DepthOrArraySize = d.MipLevels = 1;
    d.SampleDesc.Count = 1;
    d.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    ComPtr<ID3D12Resource> readback;
    Check(r.device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &d, D3D12_RESOURCE_STATE_COPY_DEST, nullptr, IID_PPV_ARGS(&readback)), "readback buffer");
    D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
    dst.pResource = readback.Get();
    dst.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    dst.PlacedFootprint.Footprint = {kColor, kWidth, kHeight, 1, pitch};
    src.pResource = r.color.Get();
    src.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    r.list->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    r.ExecuteAndWait();

    uint8_t* data = nullptr;
    Check(readback->Map(0, nullptr, reinterpret_cast<void**>(&data)), "readback map");
    std::vector<uint8_t> pixels(size_t(kWidth) * kHeight * 4);
    for (UINT y = 0; y < kHeight; ++y)
        for (UINT x = 0; x < kWidth; ++x) {
            const uint8_t* s = data + size_t(y) * pitch + x * 4;
            uint8_t* o = &pixels[(size_t(y) * kWidth + x) * 4];
            o[0] = s[2]; o[1] = s[1]; o[2] = s[0]; o[3] = 255;
        }
    const D3D12_RANGE none{0, 0};
    readback->Unmap(0, &none);

    BITMAPFILEHEADER fh{};
    fh.bfType = 0x4D42;
    fh.bfOffBits = sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER);
    fh.bfSize = fh.bfOffBits + DWORD(pixels.size());
    BITMAPINFOHEADER ih{};
    ih.biSize = sizeof ih;
    ih.biWidth = kWidth;
    ih.biHeight = -LONG(kHeight);
    ih.biPlanes = 1;
    ih.biBitCount = 32;
    std::FILE* f = nullptr;
    if (_wfopen_s(&f, path, L"wb") != 0 || !f) {
        std::fprintf(stderr, "cannot write the screenshot\n");
        std::exit(1);
    }
    std::fwrite(&fh, sizeof fh, 1, f);
    std::fwrite(&ih, sizeof ih, 1, f);
    std::fwrite(pixels.data(), 1, pixels.size(), f);
    std::fclose(f);
}

void RunWindow(Renderer& r, const dxm::Model& model, const dxm::dx12::GpuModel& gpu, const wchar_t* path, bool normals, Playback& play, const Box& scene)
{
    const auto started = std::chrono::steady_clock::now();
    WNDCLASSW wc{};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursorW(nullptr, MAKEINTRESOURCEW(32512));
    wc.lpszClassName = L"dxmview";
    RegisterClassW(&wc);
    RECT rc{0, 0, LONG(kWidth), LONG(kHeight)};
    const DWORD style = WS_OVERLAPPEDWINDOW & ~(WS_THICKFRAME | WS_MAXIMIZEBOX);
    AdjustWindowRect(&rc, style, FALSE);
    const std::wstring title = std::wstring(L"dxmview - ") + path;
    HWND hwnd = CreateWindowW(wc.lpszClassName, title.c_str(), style | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT,
                              rc.right - rc.left, rc.bottom - rc.top, nullptr, nullptr, wc.hInstance, nullptr);

    DXGI_SWAP_CHAIN_DESC1 sd{};
    sd.Width = kWidth;
    sd.Height = kHeight;
    sd.Format = kColor;
    sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.BufferCount = kFrames;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    ComPtr<IDXGISwapChain1> sc1;
    ComPtr<IDXGISwapChain3> swap;
    Check(r.factory->CreateSwapChainForHwnd(r.queue.Get(), hwnd, &sd, nullptr, nullptr, &sc1), "CreateSwapChainForHwnd");
    Check(sc1.As(&swap), "IDXGISwapChain3");

    for (MSG msg{};;) {
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                r.WaitForGpu(); // the last Present may still be using the swap chain
                return;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        r.Reset();
        r.DrawScene(model, gpu, g_camera, normals, play.At(std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count()), scene);
        ComPtr<ID3D12Resource> back;
        Check(swap->GetBuffer(swap->GetCurrentBackBufferIndex(), IID_PPV_ARGS(&back)), "GetBuffer");
        r.Barrier(back.Get(), D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST);
        r.list->CopyResource(back.Get(), r.color.Get());
        r.Barrier(back.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT);
        r.ExecuteAndWait();
        Check(swap->Present(1, 0), "Present");
    }
}
}

int wmain(int argc, wchar_t** argv)
{
    const wchar_t* shot = nullptr;
    dxm::ModelOptions options;
    bool normals = false, debug = false, cpuSkin = false, usage = argc < 2;
    float time = 0;
    options.keepNodes = true; // so that animated parts can move; a still model looks the same either way
    options.keepSkin = true;  // and meshes with a skeleton can bend
    for (int i = 2; i < argc; ++i) {
        const auto is = [&](const wchar_t* name) { return !std::wcscmp(argv[i], name); };
        if (is(L"--normals")) normals = true;
        else if (is(L"--debug")) debug = true;
        else if (is(L"--cpu-skin")) cpuSkin = true;
        else if (is(L"--shot") && i + 1 < argc) shot = argv[++i];
        else if (is(L"--textures") && i + 1 < argc) options.textureDirs.emplace_back(argv[++i]);
        else if (is(L"--yaw") && i + 1 < argc) g_camera.yaw = float(_wtof(argv[++i]));
        else if (is(L"--pitch") && i + 1 < argc) g_camera.pitch = std::clamp(float(_wtof(argv[++i])), -89.0f, 89.0f);
        else if (is(L"--time") && i + 1 < argc) time = float(_wtof(argv[++i]));
        else if (is(L"--zoom") && i + 1 < argc) g_camera.zoom = std::clamp(float(_wtof(argv[++i])), 0.05f, 100.0f);
        else usage = true;
    }
    if (usage) {
        std::fputs("usage: dxmview <file.fbx|file.glb> [--shot out.bmp] [--time SECONDS] [--textures DIR] [--yaw DEG] [--pitch DEG] [--zoom F] [--normals] [--debug] [--cpu-skin]\n", stderr);
        return 2;
    }

    dxm::Model model;
    const auto t0 = std::chrono::steady_clock::now();
    if (const auto res = dxm::Load(argv[1], model, options); !res) {
        std::fprintf(stderr, "error at byte %zu: %s\n", res.offset, res.error.c_str());
        return 1;
    }
    std::printf("loaded in %.1f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    for (const dxm::Warning& w : model.warnings) std::printf("warning: %s: %s (%zu)\n", w.source.c_str(), w.message.c_str(), w.count);
    if (model.meshes.empty()) {
        std::fputs("the file contains no meshes\n", stderr);
        return 1;
    }

    Playback play(model);
    const Box scene = play.Reach();
    if (cpuSkin) {
        // For checking the shader: bend on the CPU at the one moment that is drawn, and draw the result as a
        // mesh that does not bend. The picture must be the one the shader makes.
        const float* p = play.At(time);
        for (dxm::Mesh& m : model.meshes) {
            if (m.skin == dxm::kNoSkin) continue;
            m.vertices = play.Bent(m, p);
            m.skin = dxm::kNoSkin;
            m.influences.clear();
        }
    }

    Renderer r;
    r.Init(debug);
    dxm::dx12::GpuModel gpu;
    Check(dxm::dx12::Upload(r.device.Get(), r.list.Get(), model, gpu), "Upload");
    r.ExecuteAndWait();
    gpu.ReleaseUploadBuffer();
    r.CreateTextureViews(gpu);
    r.CreateBones(model);
    const auto loaded = std::count_if(gpu.textures.begin(), gpu.textures.end(), [](const auto& t) { return t != nullptr; });
    std::printf("uploaded %.2f MB to the GPU, %zu of %zu textures\n", double(gpu.bytes) / 1048576.0, size_t(loaded), gpu.textures.size());

    for (const dxm::Animation& a : model.animations) std::printf("animation \"%s\": %.2f s, %zu moving parts\n", a.name.c_str(), a.duration, a.tracks.size());
    if (shot) {
        r.Reset();
        r.DrawScene(model, gpu, g_camera, normals, play.At(time), scene);
        SaveShot(r, shot);
    } else {
        RunWindow(r, model, gpu, argv[1], normals, play, scene);
    }
    if (debug) {
        const UINT64 bad = r.ReportDebugMessages();
        std::printf("debug layer: %llu errors/warnings\n", static_cast<unsigned long long>(bad));
        if (bad) return 1;
    }
    return 0;
}
