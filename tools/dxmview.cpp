#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include "dx12model/collide.h"
#include "dx12model/dx12.h"
#include "miniui.h"

#include <DirectXMath.h>
#include <d3dcompiler.h>
#include <dxgi1_4.h>
#include <commdlg.h>
#include <shellapi.h>
#include <wincodec.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cwchar>
#include <memory>
#include <string>
#include <map>
#include <unordered_set>
#include <vector>

#pragma comment(lib, "shell32.lib")
#pragma comment(lib, "comdlg32.lib")
#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "windowscodecs.lib")

using Microsoft::WRL::ComPtr;
using namespace DirectX;

namespace {
constexpr UINT kWidth = 1280, kHeight = 720, kFrames = 2, kPanel = 340;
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
    if (lightMode.w > 1.5) { // how the texture is laid out: eight squares to one turn of the UVs, tinted by where they are
        float2 square = floor(i.uv * 8);
        return float4(lerp(float3(0.16, 0.16, 0.18), float3(frac(i.uv), 0.9), fmod(abs(square.x + square.y), 2)), 1);
    }
    if (lightMode.w > 0.5) return float4(n * 0.5 + 0.5, 1);
    float3 light = lerp(float3(0.22, 0.22, 0.26), float3(0.42, 0.45, 0.52), n.y * 0.5 + 0.5) + 0.65 * saturate(dot(n, lightMode.xyz));
    return float4(pow(saturate(base.rgb * light), 1 / 2.2), lerp(1, base.a, alpha.z));
}
// The grid, the axes and the skeleton: coloured lines, already in model space.
struct LineOut { float4 pos : SV_POSITION; float4 color : COLOR; };
LineOut VSLine(float3 pos : POSITION, float4 color : COLOR) { LineOut o; o.pos = mul(float4(pos, 1), viewProj); o.color = color; return o; }
float4 PSLine(LineOut i) : SV_TARGET { return i.color; }
)";

struct LineVertex {
    XMFLOAT3 position;
    XMFLOAT4 color;
};
constexpr UINT kMaxLineVertices = 1 << 16;

// What the panel and the keys change about the picture.
struct View {
    int mode = 0; // 0 lit, 1 normals, 2 UV squares, 3 without textures
    bool wire = false, grid = false, axes = false, bones = false, playing = true;
    bool collision = false; // show what stops a car instead of what is drawn
    float speed = 1;
    int only = -1; // the one mesh to draw, or -1 for all
    bool reload = false, pick = false; // asked for: read the file again, choose another
    bool save = false;                 // asked for: write the collision options next to the model
    int saved = 0;                     // those options: 0 as the file has them (or never touched), 1 changed since, 2 could not be written, 3 could not be read
    bool rebuild = false;              // asked for: work the collision out again, its options changed
};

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

dxm::CollisionOptions g_collide; // --skip, --road, what the panel changes, what the file next to the model says

// map.fbx keeps its collision options in map.collision, beside it
std::wstring CollisionFile(const std::wstring& model)
{
    const size_t slash = model.find_last_of(L"\\/"), dot = model.find_last_of(L'.');
    return (dot != std::wstring::npos && (slash == std::wstring::npos || dot > slash) ? model.substr(0, dot) : model) + L".collision";
}

struct Box {
    XMVECTOR lo = XMVectorReplicate(FLT_MAX), hi = XMVectorReplicate(-FLT_MAX);
};

// What a car runs into, ready to draw: the triangles dxm::BuildCollision kept, coloured by whether they
// are ground or wall, and the boxes that limited them.
struct Solid {
    ComPtr<ID3D12Resource> buffer; // LineVertex, three per triangle
    UINT vertices = 0;
    std::vector<Box> ranges;
    std::vector<uint8_t> open; // per range, a bit for each side (-z, +x, +z, -x) that has no square next to it
    std::vector<XMFLOAT3> fence; // two per piece: the edges of the road, moved out by CollisionOptions::roadFence
    Box box;             // around the road, or every mesh not named to drive through
    bool framed = false; // the camera looks at that, not at the whole file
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
    ComPtr<ID3D12PipelineState> pso[2][2][2][2]; // [wireframe][skinned][blended][double-sided]
    ComPtr<ID3D12PipelineState> linePso[2];      // [drawn over everything]
    ComPtr<ID3D12PipelineState> thickPso;        // lines some pixels wide, as triangles, over everything
    ComPtr<ID3D12PipelineState> solidPso[2];     // the collision triangles: coloured, opaque [wireframe]
    std::vector<LineVertex> thick;
    ComPtr<ID3D12Resource> lines;                // rewritten each frame
    LineVertex* linesMapped = nullptr;
    float gridStep = 1;                          // metres between grid lines in the last frame drawn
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
        Check(list->Close(), "command list"); // closed between uses; Reset() opens it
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
                    for (int wire = 0; wire < 2; ++wire) {
                        d.RasterizerState.FillMode = wire ? D3D12_FILL_MODE_WIREFRAME : D3D12_FILL_MODE_SOLID;
                        Check(device->CreateGraphicsPipelineState(&d, IID_PPV_ARGS(&pso[wire][skinned][blended][doubleSided])), "CreateGraphicsPipelineState");
                    }
                }
            }
        }

        // Lines are blended and leave the depth buffer alone, like the glass they are drawn after.
        static const D3D12_INPUT_ELEMENT_DESC kLine[] = {
            {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, offsetof(LineVertex, position), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, offsetof(LineVertex, color), D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        };
        const auto vsLine = Compile("VSLine", "vs_5_0"), psLine = Compile("PSLine", "ps_5_0");
        d.VS = {vsLine->GetBufferPointer(), vsLine->GetBufferSize()};
        d.PS = {psLine->GetBufferPointer(), psLine->GetBufferSize()};
        d.InputLayout = {kLine, 2};
        d.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_LINE;
        d.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
        for (int over = 0; over < 2; ++over) {
            d.DepthStencilState.DepthEnable = !over;
            Check(device->CreateGraphicsPipelineState(&d, IID_PPV_ARGS(&linePso[over])), "CreateGraphicsPipelineState");
        }
        d.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
        d.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
        Check(device->CreateGraphicsPipelineState(&d, IID_PPV_ARGS(&thickPso)), "CreateGraphicsPipelineState");
        linesMapped = static_cast<LineVertex*>(CreateMapped(sizeof(LineVertex) * kMaxLineVertices, lines));
        d.BlendState.RenderTarget[0].BlendEnable = FALSE;
        d.DepthStencilState.DepthEnable = TRUE;
        d.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
        for (int wire = 0; wire < 2; ++wire) {
            d.RasterizerState.FillMode = wire ? D3D12_FILL_MODE_WIREFRAME : D3D12_FILL_MODE_SOLID;
            Check(device->CreateGraphicsPipelineState(&d, IID_PPV_ARGS(&solidPso[wire])), "CreateGraphicsPipelineState");
        }
    }

    // Ground green, walls orange, each lit by its own face so that the shape reads without textures.
    void CreateSolid(const dxm::CollisionMesh& mesh, Solid& out)
    {
        out.buffer.Reset();
        out.vertices = UINT(mesh.TriangleCount() * 3);
        if (!out.vertices) return;
        auto* v = static_cast<LineVertex*>(CreateMapped(sizeof(LineVertex) * out.vertices, out.buffer));
        const XMVECTOR light = XMVector3Normalize(XMVectorSet(-0.4f, 0.8f, -0.5f, 0));
        for (size_t t = 0; t < mesh.TriangleCount(); ++t) {
            const auto corner = [&](int k) { return XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(&mesh.triangles[t * 9 + k * 3])); };
            const XMVECTOR n = XMVector3Normalize(XMVector3Cross(corner(1) - corner(0), corner(2) - corner(0)));
            const float lit = 0.45f + 0.55f * std::fabs(XMVectorGetX(XMVector3Dot(n, light)));
            const XMFLOAT4 tint = mesh.ground[t] ? XMFLOAT4{0.30f * lit, 0.72f * lit, 0.38f * lit, 1} : XMFLOAT4{0.98f * lit, 0.55f * lit, 0.22f * lit, 1};
            for (int k = 0; k < 3; ++k) {
                XMStoreFloat3(&v[t * 3 + k].position, corner(k));
                v[t * 3 + k].color = tint;
            }
        }
    }

    // A buffer the CPU writes every frame. It stays mapped: each frame is drawn and waited for before the next.
    void* CreateMapped(UINT64 bytes, ComPtr<ID3D12Resource>& out)
    {
        D3D12_HEAP_PROPERTIES heap{};
        heap.Type = D3D12_HEAP_TYPE_UPLOAD;
        D3D12_RESOURCE_DESC d{};
        d.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
        d.Width = bytes;
        d.Height = d.DepthOrArraySize = d.MipLevels = 1;
        d.SampleDesc.Count = 1;
        d.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
        Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &d, D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&out)), "mapped buffer");
        void* mapped = nullptr;
        const D3D12_RANGE noRead{0, 0};
        Check(out->Map(0, &noRead, &mapped), "mapped buffer map");
        return mapped;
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

    // Room for the joint matrices of every mesh that bends, for the model that is shown now.
    void CreateBones(const dxm::Model& model)
    {
        UINT64 bytes = 0;
        bonesOffset.assign(model.meshes.size(), 0);
        for (size_t i = 0; i < model.meshes.size(); ++i) {
            if (model.meshes[i].skin == dxm::kNoSkin) continue;
            bonesOffset[i] = bytes;
            bytes += UINT64(model.skins[model.meshes[i].skin].joints.size()) * 64;
        }
        bones.Reset();
        bonesMapped = bytes ? static_cast<float*>(CreateMapped(bytes, bones)) : nullptr;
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
    void DrawScene(const dxm::Model& model, const dxm::dx12::GpuModel& gpu, const Camera& cam, const View& view, const float* pose, const Box& scene, const Solid& solid)
    {
        const bool collision = view.collision && solid.vertices;
        // A map often has a sky far around it. Once that is named as something to drive through, the camera looks at
        // what is left, and in both views alike: switching between them must not change how large things are.
        const XMVECTOR lo = solid.framed ? solid.box.lo : scene.lo, hi = solid.framed ? solid.box.hi : scene.hi;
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
        XMStoreFloat4(&c.lightMode, XMVectorSetW(XMVector3Normalize(XMVectorSet(-0.4f, 0.8f, -0.5f, 0)), view.mode == 1 ? 1.0f : view.mode == 2 ? 2.0f : 0.0f));
        const auto draw = [&](const dxm::SubMesh& s) {
            const dxm::Material& material = model.materials[s.material];
            const bool textured = view.mode != 3 && material.diffuseTexture != dxm::kNoTexture && gpu.textures[material.diffuseTexture];
            const bool blended = material.alphaMode == dxm::AlphaMode::Blend;
            c.color = XMFLOAT4(textured ? material.textureTint : material.diffuse);
            c.alpha = {textured ? 1.0f : 0.0f, material.alphaMode == dxm::AlphaMode::Mask ? material.alphaCutoff : -1.0f, blended ? 1.0f : 0.0f, 0};
            D3D12_GPU_DESCRIPTOR_HANDLE srv = srvHeap->GetGPUDescriptorHandleForHeapStart();
            if (textured) srv.ptr += UINT64(material.diffuseTexture + 1) * srvStep;
            list->SetGraphicsRootDescriptorTable(1, srv);
            list->SetPipelineState(pso[view.wire][skinned][blended][material.doubleSided].Get());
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
        // a box that only says where collision is wanted is not part of the picture
        const auto shown = [&](size_t i) { return !collision && (view.only < 0 || size_t(view.only) == i) && !dxm::IsCollisionBounds(model.meshes[i], g_collide); };
        if (collision) {
            const D3D12_VERTEX_BUFFER_VIEW vbv{solid.buffer->GetGPUVirtualAddress(), UINT(solid.vertices * sizeof(LineVertex)), UINT(sizeof(LineVertex))};
            list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            list->IASetVertexBuffers(0, 1, &vbv);
            list->SetGraphicsRoot32BitConstants(0, sizeof c / 4, &c, 0);
            list->SetPipelineState(solidPso[view.wire].Get());
            list->DrawInstanced(solid.vertices, 1, 0, 0);
        }
        for (size_t i = 0; i < gpu.meshes.size(); ++i) {
            if (!shown(i)) continue;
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

        UINT count = 0;
        const auto line = [&](XMVECTOR a, XMVECTOR b, const XMFLOAT4& tint) {
            if (count + 2 > kMaxLineVertices) return;
            XMStoreFloat3(&linesMapped[count].position, a);
            linesMapped[count++].color = tint;
            XMStoreFloat3(&linesMapped[count].position, b);
            linesMapped[count++].color = tint;
        };
        if (view.grid) {
            // On the ground (y = 0) under the model. A line every metre for something the size of a car; every 10 cm
            // or 1 cm for a small thing, every 10 or 100 m for a large scene, so that there are always some to see.
            float step = 1;
            while (radius * 1.2f / step > 30) step *= 10;
            while (radius * 1.2f / step < 3 && step > 0.0005f) step /= 10;
            gridStep = step;
            const float half = std::ceil(radius * 1.2f / step) * step;
            const float cx = std::round(XMVectorGetX(center) / step) * step, cz = std::round(XMVectorGetZ(center) / step) * step;
            for (float o = -half; o <= half + step * 0.5f; o += step) {
                const XMFLOAT4 faint{1, 1, 1, std::fabs(std::remainder((o + cx) / step, 10.0f)) < 0.5f ? 0.34f : 0.14f};
                line(XMVectorSet(cx + o, 0, cz - half, 0), XMVectorSet(cx + o, 0, cz + half, 0), faint);
                line(XMVectorSet(cx - half, 0, cz + o, 0), XMVectorSet(cx + half, 0, cz + o, 0), faint);
            }
        }
        // The range collision is kept in. A few boxes placed by hand are drawn whole, further down. The squares
        // along a road are many: their lids, and a wall from lid to floor wherever no square is next to one, so
        // that the whole reads as one slab with a thickness. Hidden behind what is in front, like the grid is.
        const bool fewRanges = solid.ranges.size() <= 64;
        if (collision && !fewRanges) {
            for (size_t i = 0; i < solid.ranges.size(); ++i) {
                const Box& range = solid.ranges[i];
                const float x0 = XMVectorGetX(range.lo), x1 = XMVectorGetX(range.hi), z0 = XMVectorGetZ(range.lo), z1 = XMVectorGetZ(range.hi);
                const float top = XMVectorGetY(range.hi), floor = XMVectorGetY(range.lo);
                const float corner[4][2] = {{x0, z0}, {x1, z0}, {x1, z1}, {x0, z1}};
                const XMFLOAT4 lid{1.0f, 0.9f, 0.2f, 0.35f}, wall{1.0f, 0.9f, 0.2f, 1.0f};
                for (int side = 0; side < 4; ++side) {
                    const float* a = corner[side];
                    const float* b = corner[(side + 1) & 3];
                    const bool open = i < solid.open.size() && (solid.open[i] >> side & 1);
                    line(XMVectorSet(a[0], top, a[1], 0), XMVectorSet(b[0], top, b[1], 0), open ? wall : lid);
                    if (!open) continue;
                    line(XMVectorSet(a[0], floor, a[1], 0), XMVectorSet(b[0], floor, b[1], 0), wall);
                    line(XMVectorSet(a[0], top, a[1], 0), XMVectorSet(a[0], floor, a[1], 0), wall);
                    line(XMVectorSet(b[0], top, b[1], 0), XMVectorSet(b[0], floor, b[1], 0), wall);
                }
            }
        }
        const UINT gridCount = count;
        // A line `pixels` wide: a strip of two triangles turned towards the camera. D3D12 draws lines one pixel wide.
        thick.clear();
        const float pixel = 2 * std::tan(XMConvertToRadians(20)) / float(kHeight); // the size of a pixel, one unit from the eye
        const auto wide = [&](XMVECTOR a, XMVECTOR b, const XMFLOAT4& tint, float pixels) {
            const auto side = [&](XMVECTOR p) {
                return XMVector3Normalize(XMVector3Cross(b - a, eye - p)) * (XMVectorGetX(XMVector3Length(eye - p)) * pixel * pixels * 0.5f);
            };
            const XMVECTOR sa = side(a), sb = side(b), corners[6] = {a - sa, a + sa, b + sb, a - sa, b + sb, b - sb};
            for (XMVECTOR corner : corners) {
                LineVertex v;
                XMStoreFloat3(&v.position, corner);
                v.color = tint;
                thick.push_back(v);
            }
        };
        if (collision) { // the fence, a little over the road so that the ground does not swallow it
            const XMVECTOR up = XMVectorSet(0, std::max(0.3f, radius * 0.002f), 0, 0);
            for (size_t i = 0; i + 1 < solid.fence.size(); i += 2) wide(XMLoadFloat3(&solid.fence[i]) + up, XMLoadFloat3(&solid.fence[i + 1]) + up, {0.35f, 0.85f, 1.0f, 1}, 2.5f);
        }
        if (view.axes) { // from the origin of the file: X red, Y green (up), Z blue
            const float arm = radius * 0.3f;
            wide(XMVectorZero(), XMVectorSet(arm, 0, 0, 0), {0.95f, 0.25f, 0.25f, 1}, 4);
            wide(XMVectorZero(), XMVectorSet(0, arm, 0, 0), {0.30f, 0.85f, 0.30f, 1}, 4);
            wide(XMVectorZero(), XMVectorSet(0, 0, arm, 0), {0.30f, 0.50f, 1.00f, 1}, 4);
        }
        if (collision) { // the boxes that say where collision is wanted, as their twelve edges
            for (const Box& range : solid.ranges) {
                if (!fewRanges) break;
                const auto at = [&](int i) { return XMVectorSelect(range.lo, range.hi, XMVectorSelectControl(i & 1, (i >> 1) & 1, (i >> 2) & 1, 0)); };
                for (int i = 0; i < 8; ++i)
                    for (int axis = 0; axis < 3; ++axis)
                        if (!(i & (1 << axis))) wide(at(i), at(i | (1 << axis)), {1.0f, 0.9f, 0.2f, 1}, 2.5f);
            }
        }
        if (view.bones) {
            // Every joint joined to the one it hangs from. Without a skeleton, the moving parts are shown the same way.
            std::vector<char> joint(model.nodes.size(), model.skins.empty());
            for (const dxm::Skin& skin : model.skins)
                for (uint32_t node : skin.joints) joint[node] = 1;
            const auto at = [&](size_t node) { return XMVectorSet(pose[node * 16 + 12], pose[node * 16 + 13], pose[node * 16 + 14], 0); };
            const float mark = radius * 0.012f;
            const XMFLOAT4 yellow{1.0f, 0.85f, 0.2f, 1};
            for (size_t i = 0; i < model.nodes.size(); ++i) {
                if (!joint[i]) continue;
                const uint32_t parent = model.nodes[i].parent;
                if (parent != dxm::kNoNode && joint[parent]) wide(at(parent), at(i), yellow, 2.5f);
                for (int axis = 0; axis < 3; ++axis) {
                    const XMVECTOR d = XMVectorSet(axis == 0 ? mark : 0, axis == 1 ? mark : 0, axis == 2 ? mark : 0, 0);
                    line(at(i) - d, at(i) + d, yellow);
                }
            }
        }
        const UINT wideCount = UINT(std::min(thick.size(), size_t(kMaxLineVertices - count)));
        std::copy(thick.begin(), thick.begin() + wideCount, linesMapped + count);
        if (count + wideCount) {
            const D3D12_VERTEX_BUFFER_VIEW vbv{lines->GetGPUVirtualAddress(), UINT((count + wideCount) * sizeof(LineVertex)), UINT(sizeof(LineVertex))};
            list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_LINELIST);
            list->IASetVertexBuffers(0, 1, &vbv);
            list->SetGraphicsRoot32BitConstants(0, sizeof c / 4, &c, 0);
            if (gridCount) {
                list->SetPipelineState(linePso[0].Get());
                list->DrawInstanced(gridCount, 1, 0, 0);
            }
            if (count > gridCount) {
                list->SetPipelineState(linePso[1].Get());
                list->DrawInstanced(count - gridCount, 1, gridCount, 0);
            }
            if (wideCount) {
                list->SetPipelineState(thickPso.Get());
                list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                list->DrawInstanced(wideCount, 1, count, 0);
            }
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

// One file, loaded and on the GPU. Kept on the heap: the playback points into the model.
struct Scene {
    std::wstring path;
    dxm::Model model;
    dxm::dx12::GpuModel gpu;
    std::unique_ptr<Playback> play;
    Box box;
    double loadMs = 0;
    size_t vertices = 0, triangles = 0, draws = 0, texturesLoaded = 0, joints = 0;
    // collision, as dxm::BuildCollision makes it for this file
    dxm::Model still; // the file once more, with every mesh in its place
    dxm::CollisionMesh collision;
    Solid solid;
    double collisionMs = 0;
    bool hasOptions = false; // a .collision file is beside the model
    size_t turnedAway = 0, ground = 0, skipped = 0, roads = 0, boxes = 0; // triangles out of range; ground triangles; meshes left out by name, driven on, marking a box
};


bool Named(const dxm::Mesh& m, const std::vector<std::string>& prefixes)
{
    return std::any_of(prefixes.begin(), prefixes.end(), [&](const std::string& prefix) { return dxm::MatchesName(m.name, prefix); });
}

// Works out the collision of s.still as g_collide says, and what the panel says about it.
void BuildSolid(Renderer& r, Scene& s)
{
    const auto c0 = std::chrono::steady_clock::now();
    s.turnedAway = dxm::BuildCollision(s.still, s.collision, g_collide);
    s.collisionMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
    s.ground = size_t(std::count(s.collision.ground.begin(), s.collision.ground.end(), uint8_t(1)));
    s.skipped = s.roads = s.boxes = 0;
    s.hasOptions = GetFileAttributesW(CollisionFile(s.path).c_str()) != INVALID_FILE_ATTRIBUTES;
    for (const dxm::Mesh& m : s.still.meshes) {
        if (dxm::IsCollisionBounds(m, g_collide)) ++s.boxes;
        else if (Named(m, g_collide.skip)) ++s.skipped;
        else if (Named(m, g_collide.road)) ++s.roads;
    }
    s.solid.ranges.clear();
    for (size_t i = 0; i + 5 < s.collision.ranges.size(); i += 6) {
        Box range;
        range.lo = XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(&s.collision.ranges[i]));
        range.hi = XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(&s.collision.ranges[i + 3]));
        s.solid.ranges.push_back(range);
    }
    // which sides of each square are the outside of the range: the squares all have one size and lie on one grid
    s.solid.open.assign(s.solid.ranges.size(), 0);
    if (s.solid.ranges.size() > 64) {
        const float size = XMVectorGetX(s.solid.ranges[0].hi) - XMVectorGetX(s.solid.ranges[0].lo);
        const auto key = [&](const Box& b, int dx, int dz) {
            const int64_t x = int64_t(std::llround(XMVectorGetX(b.lo) / size)) + dx, z = int64_t(std::llround(XMVectorGetZ(b.lo) / size)) + dz;
            return uint64_t(x) << 32 | uint32_t(z);
        };
        std::unordered_set<uint64_t> there;
        for (const Box& b : s.solid.ranges) there.insert(key(b, 0, 0));
        const int next[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
        for (size_t i = 0; i < s.solid.ranges.size(); ++i)
            for (int side = 0; side < 4; ++side)
                if (!there.count(key(s.solid.ranges[i], next[side][0], next[side][1]))) s.solid.open[i] |= uint8_t(1 << side);
    }
    // The fence: every edge of the road that only one triangle has is its rim, and is moved away from that
    // triangle by the distance. Corners are left as they fall, which shows well enough where it runs.
    s.solid.fence.clear();
    if (g_collide.roadFence > 0 && s.roads) {
        dxm::CollisionMesh road;
        dxm::BuildRoad(s.still, road, g_collide);
        struct Edge {
            const float* a;
            const float* b;
            const float* other;
            int count = 0;
        };
        const auto point = [](const float* p) { // corners that are in the same place are the same corner, whatever vertex they came from
            return uint64_t(uint32_t(std::lround(p[0] * 200)) & 0x1FFFFF) << 42 | uint64_t(uint32_t(std::lround(p[1] * 200)) & 0x1FFFFF) << 21 | uint64_t(uint32_t(std::lround(p[2] * 200)) & 0x1FFFFF);
        };
        std::map<std::pair<uint64_t, uint64_t>, Edge> edges;
        for (size_t t = 0; t < road.TriangleCount(); ++t)
            for (int k = 0; k < 3; ++k) {
                const float* a = &road.triangles[t * 9 + size_t(k) * 3];
                const float* b = &road.triangles[t * 9 + size_t((k + 1) % 3) * 3];
                const uint64_t ka = point(a), kb = point(b);
                Edge& e = edges[{std::min(ka, kb), std::max(ka, kb)}];
                e.a = a, e.b = b, e.other = &road.triangles[t * 9 + size_t((k + 2) % 3) * 3];
                ++e.count;
            }
        for (const auto& entry : edges) {
            const Edge& e = entry.second;
            if (e.count != 1) continue;
            float nx = e.b[2] - e.a[2], nz = e.a[0] - e.b[0];
            const float length = std::sqrt(nx * nx + nz * nz);
            if (!(length > 0)) continue;
            nx /= length, nz /= length;
            if (nx * (e.other[0] - e.a[0]) + nz * (e.other[2] - e.a[2]) > 0) nx = -nx, nz = -nz;
            const float d = g_collide.roadFence;
            s.solid.fence.push_back({e.a[0] + nx * d, e.a[1], e.a[2] + nz * d});
            s.solid.fence.push_back({e.b[0] + nx * d, e.b[1], e.b[2] + nz * d});
        }
    }
    r.CreateSolid(s.collision, s.solid);
    // What the camera looks at: the road when one is named, or else every mesh not named to drive through.
    // Not the triangles kept, so that it stays put while the range is changed.
    s.solid.framed = false;
    if (s.skipped || s.roads) {
        Box all;
        all.lo = XMVectorReplicate(FLT_MAX);
        all.hi = XMVectorReplicate(-FLT_MAX);
        for (const dxm::Mesh& m : s.still.meshes) {
            if (m.vertices.empty() || dxm::IsCollisionBounds(m, g_collide) || Named(m, g_collide.skip)) continue;
            if (s.roads && !Named(m, g_collide.road)) continue;
            all.lo = XMVectorMin(all.lo, XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(m.boundsMin)));
            all.hi = XMVectorMax(all.hi, XMLoadFloat3(reinterpret_cast<const XMFLOAT3*>(m.boundsMax)));
            s.solid.framed = true;
        }
        if (s.roads) { // a road is flat: some height, for what stands beside it
            const XMVECTOR size = XMVectorSubtract(all.hi, all.lo);
            all.hi = XMVectorSetY(all.hi, XMVectorGetY(all.hi) + 0.15f * std::max(XMVectorGetX(size), XMVectorGetZ(size)));
        }
        s.solid.box = all;
    }
    std::printf("collision: %zu triangles (%zu ground), %zu nodes, built in %.1f ms\n", s.collision.TriangleCount(), s.ground, s.collision.nodes.size(), s.collisionMs);
}

// Null and a reason in `error` if the file cannot be shown; what was shown before is then left as it was.
// `cpuSkin`: bend on the CPU at `time` and show the result as a mesh that does not bend, for checking the shader.
std::unique_ptr<Scene> Open(Renderer& r, const wchar_t* path, const dxm::ModelOptions& options, bool cpuSkin, float time, std::string& error)
{
    auto s = std::make_unique<Scene>();
    s->path = path;
    const auto t0 = std::chrono::steady_clock::now();
    if (const auto res = dxm::Load(path, s->model, options); !res) {
        error = "error at byte " + std::to_string(res.offset) + ": " + res.error;
        return nullptr;
    }
    s->loadMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("loaded in %.1f ms\n", s->loadMs);
    for (const dxm::Warning& w : s->model.warnings) std::printf("warning: %s: %s (%zu)\n", w.source.c_str(), w.message.c_str(), w.count);
    if (s->model.meshes.empty()) {
        error = "the file contains no meshes";
        return nullptr;
    }
    s->play = std::make_unique<Playback>(s->model);
    s->box = s->play->Reach();
    if (cpuSkin) {
        const float* p = s->play->At(time);
        for (dxm::Mesh& m : s->model.meshes) {
            if (m.skin == dxm::kNoSkin) continue;
            m.vertices = s->play->Bent(m, p);
            m.skin = dxm::kNoSkin;
            m.influences.clear();
        }
    }

    r.Reset();
    Check(dxm::dx12::Upload(r.device.Get(), r.list.Get(), s->model, s->gpu), "Upload");
    r.ExecuteAndWait();
    s->gpu.ReleaseUploadBuffer();
    r.CreateTextureViews(s->gpu);
    r.CreateBones(s->model);
    for (const dxm::Mesh& m : s->model.meshes) {
        s->vertices += m.vertices.size();
        s->triangles += m.indices.size() / 3;
        s->draws += m.subMeshes.size();
    }
    for (const dxm::Skin& skin : s->model.skins) s->joints += skin.joints.size();

    // Collision is for a map that stands still, so it is built from the file read once more with every mesh in its place.
    {
        dxm::ModelOptions plain = options;
        plain.keepNodes = plain.keepSkin = plain.loadTextures = false;
        if (dxm::Load(path, s->still, plain)) BuildSolid(r, *s);
    }
    s->texturesLoaded = size_t(std::count_if(s->gpu.textures.begin(), s->gpu.textures.end(), [](const auto& t) { return t != nullptr; }));
    std::printf("uploaded %.2f MB to the GPU, %zu of %zu textures\n", double(s->gpu.bytes) / 1048576.0, s->texturesLoaded, s->gpu.textures.size());
    for (const dxm::Animation& a : s->model.animations) std::printf("animation \"%s\": %.2f s, %zu moving parts\n", a.name.c_str(), a.duration, a.tracks.size());
    return s;
}

std::wstring Wide(const std::string& utf8)
{
    std::wstring out(size_t(MultiByteToWideChar(CP_UTF8, 0, utf8.data(), int(utf8.size()), nullptr, 0)), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8.data(), int(utf8.size()), &out[0], int(out.size()));
    return out;
}

std::string Narrow(const std::wstring& wide)
{
    std::string out(size_t(WideCharToMultiByte(CP_UTF8, 0, wide.data(), int(wide.size()), nullptr, 0, nullptr, nullptr)), '\0');
    WideCharToMultiByte(CP_UTF8, 0, wide.data(), int(wide.size()), &out[0], int(out.size()), nullptr, nullptr);
    return out;
}

std::wstring Count(size_t n) // 1,234,567
{
    std::wstring s = std::to_wstring(n);
    for (int i = int(s.size()) - 3; i > 0; i -= 3) s.insert(size_t(i), L",");
    return s;
}

std::wstring Fixed(double v, int digits)
{
    wchar_t buf[48];
    std::swprintf(buf, 48, L"%.*f", digits, v);
    return buf;
}

std::wstring FileName(const std::wstring& path)
{
    const size_t slash = path.find_last_of(L"\\/");
    return slash == std::wstring::npos ? path : path.substr(slash + 1);
}

// The file dialog of Windows. Empty if it is closed without a choice.
std::wstring PickFile(HWND owner)
{
    wchar_t path[1024] = L"";
    OPENFILENAMEW o{};
    o.lStructSize = sizeof o;
    o.hwndOwner = owner;
    o.lpstrFilter = L"Models (*.fbx, *.glb)\0*.fbx;*.glb\0All files\0*.*\0";
    o.lpstrFile = path;
    o.nMaxFile = 1024;
    o.lpstrTitle = L"dxmview - open a model";
    o.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    return GetOpenFileNameW(&o) ? path : L"";
}

// Everything in the panel. `seconds` is the clock of the animation; `error` is why the last file could not be shown.
HRESULT DrawPanel(MiniUI& ui, ID2D1RenderTarget* target, float height, Scene& s, View& view, float& seconds, const std::string& error, float frameMs, float gridStep, bool& pick)
{
    const dxm::Model& model = s.model;
    ui.Begin(target, float(kPanel), height);
    ui.Heading(FileName(s.path));
    ui.Columns(2);
    if (ui.Button(L"Open...  (O)")) pick = true;
    if (ui.Button(L"Read again  (F5)")) pick = false, view.reload = true;
    ui.Label(L"or drop a file on the window", MiniUI::kDim);
    if (!error.empty()) ui.Paragraph(Wide(error), MiniUI::kBad);

    ui.Heading(L"Numbers");
    ui.Label(L"Meshes", MiniUI::kText, Count(model.meshes.size()) + L" in " + Count(s.draws) + L" draw calls");
    ui.Label(L"Triangles", MiniUI::kText, Count(s.triangles));
    ui.Label(L"Vertices", MiniUI::kText, Count(s.vertices));
    ui.Label(L"Materials", MiniUI::kText, Count(model.materials.size()));
    ui.Label(L"Textures", MiniUI::kText, Count(s.texturesLoaded) + L" of " + Count(model.textures.size()) + L" loaded");
    if (!model.nodes.empty()) ui.Label(L"Nodes", MiniUI::kText, Count(model.nodes.size()));
    if (!model.skins.empty()) ui.Label(L"Skeletons", MiniUI::kText, Count(model.skins.size()) + L" with " + Count(s.joints) + L" joints");
    ui.Label(L"Read in", MiniUI::kText, Fixed(s.loadMs, 1) + L" ms");
    ui.Label(L"On the GPU", MiniUI::kText, Fixed(double(s.gpu.bytes) / 1048576.0, 2) + L" MB");
    ui.Label(L"Frame", MiniUI::kText, Fixed(frameMs, 1) + L" ms");

    ui.Heading(L"View");
    static const wchar_t* const kModes[] = {L"Lit", L"Normals", L"UV", L"No texture"};
    ui.Columns(4);
    for (int i = 0; i < 4; ++i)
        if (ui.Button(kModes[i], view.mode == i)) view.mode = i;
    ui.Columns(4);
    if (ui.Button(L"Wireframe", view.wire)) view.wire = !view.wire;
    if (ui.Button(L"Grid", view.grid)) view.grid = !view.grid;
    if (ui.Button(L"Axes", view.axes)) view.axes = !view.axes;
    if (ui.Button(L"Skeleton", view.bones)) view.bones = !view.bones;
    if (view.grid) ui.Label(L"Grid lines are " + (gridStep < 0.999f ? Fixed(gridStep * 100, gridStep < 0.00999f ? 1 : 0) + L" cm" : Fixed(gridStep, 0) + L" m") + L" apart", MiniUI::kDim);
    if (view.axes) ui.Label(L"Axes: X red, Y green (up), Z blue", MiniUI::kDim);

    ui.Heading(L"Collision");
    const dxm::CollisionMesh& hit = s.collision;
    ui.Columns(1);
    if (ui.Button(L"Collision view  (C)", view.collision)) view.collision = !view.collision;
    if (hit.nodes.empty()) {
        ui.Label(L"Nothing solid in this file", MiniUI::kDim);
    } else {
        ui.Label(L"Triangles", MiniUI::kText, Count(hit.TriangleCount()) + L" of " + Count(s.triangles));
        ui.Label(L"Ground / walls", MiniUI::kText, Count(s.ground) + L" / " + Count(hit.TriangleCount() - s.ground));
        if (s.boxes || s.roads) ui.Label(L"Out of range", MiniUI::kText, Count(s.turnedAway) + L" left out");
        if (s.boxes) ui.Label(L"Boxes in the file", MiniUI::kText, Count(s.boxes));
        if (s.skipped) ui.Label(L"Left out by name", MiniUI::kText, Count(s.skipped) + L" meshes");
        ui.Label(L"Built in", MiniUI::kText, Fixed(s.collisionMs, 1) + L" ms");
        ui.Label(L"Memory", MiniUI::kText,
                 Fixed(double(hit.triangles.size() * 4 + hit.sources.size() * 5 + hit.nodes.size() * sizeof(dxm::CollisionMesh::Node)) / 1048576.0, 2) + L" MB");
        if (view.collision) ui.Label(g_collide.roadFence > 0 && s.roads ? L"Green ground, orange wall, yellow range, blue fence" : L"Green is ground, orange is wall, yellow is the range", MiniUI::kDim);
    }
    if (s.roads) { // how far from the road collision is kept
        ui.Label(L"Kept near the road", MiniUI::kText, Count(s.roads) + (s.roads == 1 ? L" mesh" : L" meshes"));
        if (ui.Slider(L"To the side  " + Fixed(g_collide.roadMargin, 1) + L" m", g_collide.roadMargin, 0, 40)) view.rebuild = true;
        if (ui.Slider(L"Above  " + Fixed(g_collide.roadAbove, 1) + L" m", g_collide.roadAbove, 0, 30)) view.rebuild = true;
        if (ui.Slider(L"Below  " + Fixed(g_collide.roadBelow, 1) + L" m", g_collide.roadBelow, 0, 10)) view.rebuild = true;
        if (ui.Slider(L"Squares of  " + Fixed(g_collide.roadCell, 1) + L" m", g_collide.roadCell, 1, 50)) view.rebuild = true;
        // the fence a game keeps a car inside with dxm::KeepNearRoad: not baked, only kept in the file
        if (ui.Slider(g_collide.roadFence > 0 ? L"Fence at  " + Fixed(g_collide.roadFence, 1) + L" m" : std::wstring(L"Fence  none"), g_collide.roadFence, 0, 40)) view.rebuild = true;
        if (g_collide.roadFence > g_collide.roadMargin) ui.Label(L"The fence is past what is kept: nothing stops a car out there", MiniUI::kDim);
    } else {
        ui.Label(L"Pick a mesh below to call it the road", MiniUI::kDim);
    }
    ui.Columns(1);
    if (ui.Button(L"Save these  (Ctrl+S)", false)) view.save = true;
    const std::wstring file = FileName(CollisionFile(s.path));
    ui.Label(view.saved == 3 ? L"Could not read " + file + L": the defaults" : view.saved == 2 ? L"Could not write " + file : view.saved == 1 ? L"Changed since " + file + L" was written" : s.hasOptions ? L"As " + file + L" says" : L"Goes to " + file + L", beside the model",
             view.saved ? MiniUI::kText : MiniUI::kDim);

    ui.Heading(L"Animation");
    Playback& play = *s.play;
    if (model.animations.empty()) ui.Label(L"The file has none", MiniUI::kDim);
    for (size_t i = 0; i < model.animations.size(); ++i) {
        const dxm::Animation& a = model.animations[i];
        if (ui.Row(a.name.empty() ? L"animation " + std::to_wstring(i) : Wide(a.name), play.animation == i,
                   Fixed(a.duration, 2) + L" s, " + Count(a.tracks.size()) + L" tracks"))
            play.animation = uint32_t(i), seconds = 0;
    }
    if (!model.animations.empty()) {
        if (ui.Row(L"rest pose", play.animation == dxm::kRestPose)) play.animation = dxm::kRestPose;
        ui.Space(4);
        const float duration = play.Duration();
        float now = duration > 0 ? std::fmod(seconds, duration) : 0;
        if (ui.Slider(L"Time  " + Fixed(now, 2) + L" / " + Fixed(duration, 2) + L" s", now, 0, duration)) seconds = now;
        ui.Columns(2);
        if (ui.Button(view.playing ? L"Pause  (Space)" : L"Play  (Space)", !view.playing)) view.playing = !view.playing;
        ui.Slider(L"Speed  x" + Fixed(view.speed, 2), view.speed, 0, 2);
    }

    ui.Heading(L"Warnings  " + Count(model.warnings.size()));
    if (model.warnings.empty()) ui.Label(L"None", MiniUI::kDim);
    for (const dxm::Warning& w : model.warnings)
        ui.Paragraph(Wide((w.source.empty() ? std::string() : w.source + ": ") + w.message + " (" + std::to_string(w.count) + ")"), MiniUI::kWarn);

    ui.Heading(L"Meshes  " + Count(model.meshes.size()));
    if (ui.Row(L"all of them", view.only < 0)) view.only = -1;
    for (size_t i = 0; i < model.meshes.size(); ++i) {
        const dxm::Mesh& m = model.meshes[i];
        const std::wstring kind = m.skin != dxm::kNoSkin ? L"  bends" : m.node != dxm::kNoNode && !model.animations.empty() ? L"  part" : L"";
        if (ui.Row(m.name.empty() ? L"(no name)" : Wide(m.name), view.only == int(i), Count(m.indices.size() / 3) + L" tris" + kind)) view.only = view.only == int(i) ? -1 : int(i);
        if (view.only != int(i)) continue;
        if (!m.name.empty()) { // what the chosen mesh is to a car
            const auto toggle = [&](std::vector<std::string>& names, std::vector<std::string>& other) {
                const auto found = std::find(names.begin(), names.end(), m.name);
                if (found != names.end()) names.erase(found);
                else names.push_back(m.name), other.erase(std::remove(other.begin(), other.end(), m.name), other.end());
                view.rebuild = true;
            };
            ui.Columns(2);
            if (ui.Button(L"Road: drive on", Named(m, g_collide.road))) toggle(g_collide.road, g_collide.skip);
            if (ui.Button(L"Skip: drive through", Named(m, g_collide.skip))) toggle(g_collide.skip, g_collide.road);
        }
        for (const dxm::SubMesh& sub : m.subMeshes) { // what the chosen mesh is made of
            const dxm::Material& material = model.materials[sub.material];
            const wchar_t* mode = material.alphaMode == dxm::AlphaMode::Blend ? L"blend" : material.alphaMode == dxm::AlphaMode::Mask ? L"mask" : L"opaque";
            ui.Label(L"    " + (material.name.empty() ? std::wstring(L"(default)") : Wide(material.name)), MiniUI::kText,
                     std::wstring(mode) + (material.doubleSided ? L", two sides" : L""));
            if (material.diffuseTexture == dxm::kNoTexture) continue;
            const dxm::Texture& texture = model.textures[material.diffuseTexture];
            const bool loaded = s.gpu.textures[material.diffuseTexture] != nullptr;
            ui.Label(L"        " + FileName(texture.file.empty() ? Wide(texture.path) : texture.file) + (loaded ? L"" : L"  (not loaded)"), loaded ? MiniUI::kDim : MiniUI::kWarn);
        }
    }
    return ui.End();
}

// The panel as a picture, for looking at it without a window.
void SavePanel(MiniUI& ui, Scene& s, View& view, float seconds, float gridStep, const wchar_t* path)
{
    Check(CoInitializeEx(nullptr, COINIT_MULTITHREADED), "CoInitializeEx");
    {
        ComPtr<IWICImagingFactory> wic;
        Check(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&wic)), "WIC");
        ComPtr<IWICBitmap> bitmap;
        Check(wic->CreateBitmap(kPanel, kHeight, GUID_WICPixelFormat32bppPBGRA, WICBitmapCacheOnLoad, &bitmap), "WIC bitmap");
        ComPtr<ID2D1RenderTarget> target;
        const D2D1_RENDER_TARGET_PROPERTIES props = D2D1::RenderTargetProperties(D2D1_RENDER_TARGET_TYPE_DEFAULT, D2D1::PixelFormat(DXGI_FORMAT_B8G8R8A8_UNORM, D2D1_ALPHA_MODE_PREMULTIPLIED), 96, 96);
        Check(ui.factory->CreateWicBitmapRenderTarget(bitmap.Get(), props, &target), "panel target");
        Check(DrawPanel(ui, target.Get(), float(kHeight), s, view, seconds, {}, 0, gridStep, view.pick), "panel");
        ComPtr<IWICStream> stream;
        ComPtr<IWICBitmapEncoder> encoder;
        ComPtr<IWICBitmapFrameEncode> frame;
        WICPixelFormatGUID format = GUID_WICPixelFormat32bppBGRA;
        Check(wic->CreateStream(&stream), "WIC stream");
        Check(stream->InitializeFromFilename(path, GENERIC_WRITE), "panel file");
        Check(wic->CreateEncoder(GUID_ContainerFormatPng, nullptr, &encoder), "PNG encoder");
        Check(encoder->Initialize(stream.Get(), WICBitmapEncoderNoCache), "PNG encoder");
        Check(encoder->CreateNewFrame(&frame, nullptr), "PNG frame");
        Check(frame->Initialize(nullptr), "PNG frame");
        Check(frame->SetSize(kPanel, kHeight), "PNG frame");
        Check(frame->SetPixelFormat(&format), "PNG frame");
        Check(frame->WriteSource(bitmap.Get(), nullptr), "PNG frame");
        Check(frame->Commit(), "PNG frame");
        Check(encoder->Commit(), "PNG encoder");
    }
    CoUninitialize();
}

// What the windows pass on to the loop.
struct Shell {
    HWND main = nullptr, panel = nullptr;
    MiniUI ui;
    View view;
    std::wstring dropped; // a file to show instead
} g_shell;

LRESULT CALLBACK MainProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp)
{
    View& view = g_shell.view;
    switch (msg) {
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) DestroyWindow(g_shell.main);
        else if (wp == VK_SPACE) view.playing = !view.playing;
        else if (wp == VK_F5) view.reload = true;
        else if (wp == 'O') view.pick = true;
        else if (wp == 'G') view.grid = !view.grid;
        else if (wp == 'A') view.axes = !view.axes;
        else if (wp == 'B') view.bones = !view.bones;
        else if (wp == 'W') view.wire = !view.wire;
        else if (wp == 'S' && GetKeyState(VK_CONTROL) < 0) view.save = true;
        else if (wp == 'C') view.collision = !view.collision;
        else if (wp >= '1' && wp <= '4') view.mode = int(wp - '1');
        return 0;
    case WM_MOUSEWHEEL: { // goes to the window with the keyboard, wherever the mouse is
        POINT p{short(LOWORD(lp)), short(HIWORD(lp))};
        ScreenToClient(g_shell.panel, &p);
        const float turns = float(GET_WHEEL_DELTA_WPARAM(wp)) / WHEEL_DELTA;
        if (p.x >= 0) g_shell.ui.input.wheel += turns;
        else g_camera.zoom = std::clamp(g_camera.zoom * std::pow(1.15f, turns), 0.05f, 100.0f);
        return 0;
    }
    case WM_DROPFILES: {
        wchar_t path[1024];
        if (DragQueryFileW(reinterpret_cast<HDROP>(wp), 0, path, 1024)) g_shell.dropped = path;
        DragFinish(reinterpret_cast<HDROP>(wp));
        return 0;
    }
    case WM_DESTROY:
        if (hwnd == g_shell.main) PostQuitMessage(0);
        return 0;
    }
    return hwnd == g_shell.main ? DefWindowProcW(hwnd, msg, wp, lp) : WndProc(hwnd, msg, wp, lp); // the 3D view: the camera
}

LRESULT CALLBACK PanelProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp)
{
    MiniUI::Input& in = g_shell.ui.input;
    switch (msg) {
    case WM_MOUSEMOVE: in.x = float(short(LOWORD(lp))), in.y = float(short(HIWORD(lp))); return 0;
    case WM_LBUTTONDOWN: in.x = float(short(LOWORD(lp))), in.y = float(short(HIWORD(lp))), in.down = true; SetCapture(hwnd); return 0;
    case WM_LBUTTONUP: in.down = false; ReleaseCapture(); return 0;
    case WM_ERASEBKGND: return 1;
    case WM_DROPFILES: return SendMessageW(g_shell.main, msg, wp, lp);
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

void RunWindow(Renderer& r, std::unique_ptr<Scene> scene, const dxm::ModelOptions& options, float seconds)
{
    const HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSW wc{};
    wc.hInstance = instance;
    wc.hCursor = LoadCursorW(nullptr, MAKEINTRESOURCEW(32512));
    wc.lpfnWndProc = MainProc;
    wc.lpszClassName = L"dxmview";
    RegisterClassW(&wc);
    wc.lpszClassName = L"dxmview.view";
    RegisterClassW(&wc);
    wc.lpfnWndProc = PanelProc;
    wc.lpszClassName = L"dxmview.panel";
    RegisterClassW(&wc);

    // The picture is drawn at 1280 x 720. On a screen that has no room for it and the panel, it is shown smaller.
    const DWORD style = WS_OVERLAPPEDWINDOW & ~(WS_THICKFRAME | WS_MAXIMIZEBOX);
    RECT frame{0, 0, 0, 0}, desk{0, 0, LONG(kWidth + kPanel), LONG(kHeight)};
    AdjustWindowRect(&frame, style, FALSE);
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &desk, 0);
    const LONG roomW = (desk.right - desk.left) - (frame.right - frame.left) - LONG(kPanel), roomH = (desk.bottom - desk.top) - (frame.bottom - frame.top);
    const UINT viewW = UINT(std::clamp(std::min(roomW, roomH * 16 / 9), LONG(320), LONG(kWidth))), viewH = viewW * 9 / 16;
    RECT rc{0, 0, LONG(viewW + kPanel), LONG(viewH)};
    AdjustWindowRect(&rc, style, FALSE);
    const auto title = [&] { return L"dxmview - " + scene->path; };
    g_shell.main = CreateWindowW(L"dxmview", title().c_str(), style | WS_CLIPCHILDREN, CW_USEDEFAULT, CW_USEDEFAULT, rc.right - rc.left, rc.bottom - rc.top,
                                 nullptr, nullptr, instance, nullptr);
    const HWND view = CreateWindowW(L"dxmview.view", nullptr, WS_CHILD | WS_VISIBLE, 0, 0, viewW, viewH, g_shell.main, nullptr, instance, nullptr);
    g_shell.panel = CreateWindowW(L"dxmview.panel", nullptr, WS_CHILD | WS_VISIBLE, viewW, 0, kPanel, viewH, g_shell.main, nullptr, instance, nullptr);
    for (HWND window : {g_shell.main, view, g_shell.panel}) DragAcceptFiles(window, TRUE);
    ShowWindow(g_shell.main, SW_SHOW);

    DXGI_SWAP_CHAIN_DESC1 sd{};
    sd.Width = kWidth;
    sd.Height = kHeight;
    sd.Format = kColor;
    sd.SampleDesc.Count = 1;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.BufferCount = kFrames;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    sd.Scaling = DXGI_SCALING_STRETCH; // to the size of the view, when that is smaller
    ComPtr<IDXGISwapChain1> sc1;
    ComPtr<IDXGISwapChain3> swap;
    Check(r.factory->CreateSwapChainForHwnd(r.queue.Get(), view, &sd, nullptr, nullptr, &sc1), "CreateSwapChainForHwnd");
    Check(sc1.As(&swap), "IDXGISwapChain3");

    ComPtr<ID2D1HwndRenderTarget> panel;
    const auto createPanel = [&] { // not waiting for the screen: the 3D view already does
        Check(g_shell.ui.factory->CreateHwndRenderTarget(D2D1::RenderTargetProperties(D2D1_RENDER_TARGET_TYPE_DEFAULT, D2D1::PixelFormat(), 96, 96),
                                                         D2D1::HwndRenderTargetProperties(g_shell.panel, D2D1::SizeU(kPanel, viewH), D2D1_PRESENT_OPTIONS_IMMEDIATELY), &panel),
              "panel target");
    };
    createPanel();

    std::string error;
    float frameMs = 0;
    auto last = std::chrono::steady_clock::now();
    for (MSG msg{};;) {
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                r.WaitForGpu(); // the last Present may still be using the swap chain
                return;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (g_shell.view.pick) {
            g_shell.view.pick = false;
            g_shell.ui.input.down = false; // the dialog takes the mouse; the button is not held any more
            g_shell.dropped = PickFile(g_shell.main);
            last = std::chrono::steady_clock::now(); // the animation did not run meanwhile
        }
        if (!g_shell.dropped.empty() || g_shell.view.reload) {
            const std::wstring path = g_shell.dropped.empty() ? scene->path : g_shell.dropped;
            g_shell.dropped.clear();
            g_shell.view.reload = false;
            error.clear();
            const dxm::CollisionOptions before = g_collide;
            const bool other = path != scene->path;
            // another map: its own options, or the defaults
            const bool unread = other && !dxm::LoadCollisionOptions(CollisionFile(path), g_collide) && GetFileAttributesW(CollisionFile(path).c_str()) != INVALID_FILE_ATTRIBUTES;
            if (auto next = Open(r, path.c_str(), options, false, 0, error)) {
                if (other) g_shell.view.saved = unread ? 3 : 0;
                scene = std::move(next);
                seconds = 0;
                g_shell.view.only = -1;
                SetWindowTextW(g_shell.main, title().c_str());
            } else {
                g_collide = before;
                error = "Cannot show " + Narrow(FileName(path)) + ": " + error;
            }
        }
        if (g_shell.view.rebuild) {
            g_shell.view.rebuild = false;
            g_shell.view.saved = 1;
            BuildSolid(r, *scene); // the frame before this one is done with the old buffer: each is waited for
        }
        if (g_shell.view.save) {
            g_shell.view.save = false;
            g_shell.view.saved = dxm::SaveCollisionOptions(CollisionFile(scene->path), g_collide) ? 0 : 2;
        }
        const auto now = std::chrono::steady_clock::now();
        const float dt = std::chrono::duration<float>(now - last).count();
        last = now;
        frameMs += (dt * 1000 - frameMs) * 0.05f;
        if (g_shell.view.playing) seconds += dt * g_shell.view.speed;

        r.Reset();
        r.DrawScene(scene->model, scene->gpu, g_camera, g_shell.view, scene->play->At(seconds), scene->box, scene->solid);
        ComPtr<ID3D12Resource> back;
        Check(swap->GetBuffer(swap->GetCurrentBackBufferIndex(), IID_PPV_ARGS(&back)), "GetBuffer");
        r.Barrier(back.Get(), D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST);
        r.list->CopyResource(back.Get(), r.color.Get());
        r.Barrier(back.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT);
        r.ExecuteAndWait();
        Check(swap->Present(1, 0), "Present");

        if (DrawPanel(g_shell.ui, panel.Get(), float(viewH), *scene, g_shell.view, seconds, error, frameMs, r.gridStep, g_shell.view.pick) == D2DERR_RECREATE_TARGET) createPanel();
    }
}
}

int wmain(int argc, wchar_t** argv)
{
    const wchar_t *shot = nullptr, *panelShot = nullptr;
    dxm::ModelOptions options;
    View& view = g_shell.view;
    bool debug = false, cpuSkin = false, usage = false;
    bool asked = false, saveOptions = false; // collision options given here win over the file beside the model; write that file
    float time = 0;
    options.keepNodes = true; // so that animated parts can move; a still model looks the same either way
    options.keepSkin = true;  // and meshes with a skeleton can bend
    for (int i = 2; i < argc; ++i) {
        const auto is = [&](const wchar_t* name) { return !std::wcscmp(argv[i], name); };
        if (is(L"--normals")) view.mode = 1;
        else if (is(L"--uv")) view.mode = 2;
        else if (is(L"--no-texture")) view.mode = 3;
        else if (is(L"--wire")) view.wire = true;
        else if (is(L"--grid")) view.grid = true;
        else if (is(L"--axes")) view.axes = true;
        else if (is(L"--bones")) view.bones = true;
        else if (is(L"--collision")) view.collision = true;
        else if (is(L"--save-collision")) saveOptions = true;
        else if (is(L"--skip") && i + 1 < argc) g_collide.skip.push_back(Narrow(argv[++i])), asked = true;
        else if (is(L"--road") && i + 1 < argc) g_collide.road.push_back(Narrow(argv[++i])), asked = true;
        else if (is(L"--road-margin") && i + 1 < argc) g_collide.roadMargin = float(_wtof(argv[++i])), asked = true;
        else if (is(L"--road-above") && i + 1 < argc) g_collide.roadAbove = float(_wtof(argv[++i])), asked = true;
        else if (is(L"--road-cell") && i + 1 < argc) g_collide.roadCell = float(_wtof(argv[++i])), asked = true;
        else if (is(L"--road-fence") && i + 1 < argc) g_collide.roadFence = float(_wtof(argv[++i])), asked = true;
        else if (is(L"--debug")) debug = true;
        else if (is(L"--cpu-skin")) cpuSkin = true;
        else if (is(L"--shot") && i + 1 < argc) shot = argv[++i];
        else if (is(L"--panel-shot") && i + 1 < argc) panelShot = argv[++i];
        else if (is(L"--only") && i + 1 < argc) view.only = _wtoi(argv[++i]);
        else if (is(L"--textures") && i + 1 < argc) options.textureDirs.emplace_back(argv[++i]);
        else if (is(L"--yaw") && i + 1 < argc) g_camera.yaw = float(_wtof(argv[++i]));
        else if (is(L"--pitch") && i + 1 < argc) g_camera.pitch = std::clamp(float(_wtof(argv[++i])), -89.0f, 89.0f);
        else if (is(L"--time") && i + 1 < argc) time = float(_wtof(argv[++i]));
        else if (is(L"--zoom") && i + 1 < argc) g_camera.zoom = std::clamp(float(_wtof(argv[++i])), 0.05f, 100.0f);
        else usage = true;
    }
    if (usage) {
        std::fputs("usage: dxmview [file.fbx|file.glb] [--textures DIR] [--time SECONDS] [--yaw DEG] [--pitch DEG] [--zoom F]\n"
                   "               [--normals | --uv | --no-texture] [--wire] [--grid] [--axes] [--bones] [--only MESH]\n"
                   "               [--collision] [--skip NAME]... [--road NAME]... [--road-margin M] [--road-above M] [--road-cell M] [--road-fence M]\n"
                   "               [--save-collision]\n"
                   "               [--shot out.bmp] [--panel-shot out.png] [--cpu-skin] [--debug]\n"
                   "without a file, a dialog asks for one\n"
                   "in the window: drag to turn, wheel to zoom, drop a file or press O to show another, F5 to read it again,\n"
                   "               Space play/pause, 1-4 view, W wireframe, G grid, A axes, B skeleton, C collision, Esc to close\n", stderr);
        return 2;
    }

    // Started with a double click: ask which file.
    const std::wstring first = argc < 2 ? PickFile(nullptr) : argv[1];
    if (first.empty()) return 0;

    // What was chosen for this map last time. Options given on the command line take its place.
    if (!asked) {
        dxm::CollisionOptions fromFile;
        const dxm::Result read = dxm::LoadCollisionOptions(CollisionFile(first), fromFile);
        if (read) g_collide = fromFile;
        else if (GetFileAttributesW(CollisionFile(first).c_str()) != INVALID_FILE_ATTRIBUTES) {
            std::fprintf(stderr, "%ls: %s\n", FileName(CollisionFile(first)).c_str(), read.error.c_str());
            view.saved = 3; // said in the panel as well: a window started with a double click has no console
        }
    }
    if (saveOptions) {
        const dxm::Result written = dxm::SaveCollisionOptions(CollisionFile(first), g_collide);
        if (!written) {
            std::fprintf(stderr, "%ls: %s\n", CollisionFile(first).c_str(), written.error.c_str());
            return 1;
        }
    }

    Renderer r;
    r.Init(debug);
    std::string error;
    std::unique_ptr<Scene> scene = Open(r, first.c_str(), options, cpuSkin, time, error);
    if (!scene) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    if (view.only >= int(scene->model.meshes.size())) view.only = -1;
    if (!g_shell.ui.Init()) {
        std::fputs("Direct2D is not available\n", stderr);
        return 1;
    }

    if (shot || panelShot) {
        if (shot) {
            r.Reset();
            r.DrawScene(scene->model, scene->gpu, g_camera, view, scene->play->At(time), scene->box, scene->solid);
            SaveShot(r, shot);
        }
        if (panelShot) SavePanel(g_shell.ui, *scene, view, time, r.gridStep, panelShot);
    } else {
        view.grid = view.axes = true; // in the window the ground and the axes are shown until G and A turn them off
        RunWindow(r, std::move(scene), options, time);
    }
    if (debug) {
        const UINT64 bad = r.ReportDebugMessages();
        std::printf("debug layer: %llu errors/warnings\n", static_cast<unsigned long long>(bad));
        if (bad) return 1;
    }
    return 0;
}
