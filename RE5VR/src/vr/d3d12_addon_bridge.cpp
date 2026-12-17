#include "d3d12_addon_bridge.h"
#include "../util/log.h"

#include <d3d11_1.h> // ID3D11Device1::OpenSharedResource1 - needed for the D3D12 NT shared handle
#include <d3dcommon.h>
#include <dxgi.h> // IDXGIDevice/IDXGIAdapter - adapter LUID diagnostic

#include <atomic>
#include <cmath>

namespace {

// Matches addon/src/addon_main.cpp's exported signatures exactly (plain
// C types on both sides - both DLLs are built with the same MSVC
// toolset/platform, so the ABI lines up without sharing headers).
using PFN_GetFrameInfo = bool(__cdecl*)(unsigned int* outWidth, unsigned int* outHeight, int* outDxgiFormat,
    void** outHandleSlot0, void** outHandleSlot1);
using PFN_GetFrontSlot = int(__cdecl*)();
using PFN_ReadSlot = void(__cdecl*)(int slot);
using PFN_IsSlotReady = bool(__cdecl*)(int slot);
using PFN_GetSharedGeneration = unsigned(__cdecl*)();
using PFN_SetNextFramePoseId = void(__cdecl*)(uint64_t);
using PFN_GetSlotPoseId = uint64_t(__cdecl*)(int);
using PFN_GetFrontSlotAndPose = int(__cdecl*)(uint64_t*);

HMODULE g_addonModule = nullptr;
PFN_GetFrameInfo g_pGetFrameInfo = nullptr;
PFN_GetFrontSlot g_pGetFrontSlot = nullptr;
PFN_ReadSlot g_pBeginReadSlot = nullptr;
PFN_ReadSlot g_pEndReadSlot = nullptr;
PFN_IsSlotReady g_pIsSlotReady = nullptr;
PFN_GetSharedGeneration g_pGetSharedGeneration = nullptr; // optional: older addons lack it
PFN_SetNextFramePoseId g_pSetNextFramePoseId = nullptr;
PFN_GetSlotPoseId g_pGetSlotPoseId = nullptr;
PFN_GetFrontSlotAndPose g_pGetFrontSlotAndPose = nullptr;
unsigned g_openedGeneration = 0;

ID3D11Texture2D* g_fullFrameTex[2] = { nullptr, nullptr };
ID3D11ShaderResourceView* g_fullFrameSrv[2] = { nullptr, nullptr };
DXGI_FORMAT g_fullFrameSrcFmt[2] = { DXGI_FORMAT_UNKNOWN, DXGI_FORMAT_UNKNOWN };
std::atomic<float> g_gammaExponent{ 1.0f };
std::atomic<float> g_exposureEv{ 0.0f };
std::atomic<float> g_contrast{ 1.0f };

ID3D11VertexShader* g_gammaVS = nullptr;
ID3D11PixelShader* g_gammaPS = nullptr;
ID3D11Buffer* g_gammaCB = nullptr;
ID3D11SamplerState* g_gammaSampler = nullptr;
ID3D11RasterizerState* g_gammaRaster = nullptr;
ID3D11DepthStencilState* g_gammaDepth = nullptr;
ID3D11BlendState* g_gammaBlend = nullptr;
bool g_gammaInitFailed = false;

bool g_active = false;
UINT g_frameWidth = 0;
UINT g_frameHeight = 0;

// Tracks our own in-flight read of one addon slot across frames, so the
// slot can be released once the GPU has finished with it WITHOUT ever
// blocking to find out. g_pendingSlot is the slot still marked as being
// read; g_syncQuery is how we ask whether that read has landed.
ID3D11Query* g_syncQuery = nullptr;
int g_pendingSlot = -1;
bool g_readPending = false;

DXGI_FORMAT ResolveViewFormat(DXGI_FORMAT texFmt, bool* outIsSrgb)
{
    if (outIsSrgb)
        *outIsSrgb = false;
    switch (texFmt) {
    case DXGI_FORMAT_R8G8B8A8_TYPELESS:
        return DXGI_FORMAT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_B8G8R8A8_TYPELESS:
        return DXGI_FORMAT_B8G8R8A8_UNORM;
    case DXGI_FORMAT_B8G8R8X8_TYPELESS:
        return DXGI_FORMAT_B8G8R8X8_UNORM;
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
        if (outIsSrgb)
            *outIsSrgb = true;
        return texFmt;
    default:
        return texFmt;
    }
}

void ReleaseTextures()
{
    for (int i = 0; i < 2; ++i) {
        if (g_fullFrameSrv[i]) {
            g_fullFrameSrv[i]->Release();
            g_fullFrameSrv[i] = nullptr;
        }
        g_fullFrameSrcFmt[i] = DXGI_FORMAT_UNKNOWN;
    }
    for (auto& tex : g_fullFrameTex) {
        if (tex) {
            tex->Release();
            tex = nullptr;
        }
    }
}

void ReleaseGammaPipeline()
{
    auto releasePtr = [](auto*& p) {
        if (p) {
            p->Release();
            p = nullptr;
        }
    };
    releasePtr(g_gammaVS);
    releasePtr(g_gammaPS);
    releasePtr(g_gammaCB);
    releasePtr(g_gammaSampler);
    releasePtr(g_gammaRaster);
    releasePtr(g_gammaDepth);
    releasePtr(g_gammaBlend);
    g_gammaInitFailed = false;
}

bool EnsureGammaPipeline(ID3D11Device* dev)
{
    if (g_gammaVS && g_gammaPS && g_gammaCB && g_gammaSampler && g_gammaRaster && g_gammaDepth && g_gammaBlend)
        return true;
    if (g_gammaInitFailed || !dev)
        return false;

    using PFN_D3DCompile = HRESULT(WINAPI*)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO*, ID3DInclude*,
        LPCSTR, LPCSTR, UINT, UINT, ID3DBlob**, ID3DBlob**);
    HMODULE mod = GetModuleHandleA("d3dcompiler_47.dll");
    if (!mod)
        mod = LoadLibraryA("d3dcompiler_47.dll");
    const auto compile = mod ? reinterpret_cast<PFN_D3DCompile>(GetProcAddress(mod, "D3DCompile")) : nullptr;
    if (!compile) {
        Log_Printf("D3D12AddonBridge: d3dcompiler_47.dll / D3DCompile unavailable - VR brightness disabled");
        g_gammaInitFailed = true;
        return false;
    }

    static constexpr char kVsSrc[] = R"(
struct VOut { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; };
VOut main(uint id : SV_VertexID) {
    VOut o;
    float2 t = float2((id << 1) & 2, id & 2);
    o.pos = float4(t * float2(2.0, -2.0) + float2(-1.0, 1.0), 0.0, 1.0);
    o.uv = t;
    return o;
}
)";
    static constexpr char kPsSrc[] = R"(
Texture2D<float4> srcTex : register(t0);
SamplerState samp : register(s0);
cbuffer GammaCB : register(b0) { float4 params; float4 colorAdj; };
struct VOut { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; };
float4 main(VOut i) : SV_TARGET0 {
    float2 uv = float2(params.x + i.uv.x * params.y, i.uv.y);
    float3 c = saturate(srcTex.SampleLevel(samp, uv, 0).rgb);
    float3 g = pow(max(c, 1e-6), params.z) * step(1e-6, c);
    if (abs(colorAdj.x - 1.0) > 1e-4) {
        float3 lin = pow(max(g, 0.0), 2.2) * colorAdj.x;
        if (colorAdj.x > 1.0) {
            lin = lin / (1.0 + lin * (1.0 - 1.0 / colorAdj.x) * 0.35);
        }
        g = pow(saturate(lin), 1.0 / 2.2);
    }
    if (abs(colorAdj.y - 1.0) > 1e-4) {
        g = saturate((g - 0.5) * colorAdj.y + 0.5);
    }
    if (params.w > 0.5) {
        float3 lo = g / 12.92;
        float3 hi = pow((g + 0.055) / 1.055, 2.4);
        g = lerp(hi, lo, step(g, 0.04045));
    }
    return float4(g, 1.0);
}
)";

    ID3DBlob* vsBlob = nullptr;
    ID3DBlob* psBlob = nullptr;
    ID3DBlob* errBlob = nullptr;
    HRESULT hr = compile(kVsSrc, sizeof(kVsSrc) - 1, "RE5VRGammaVS", nullptr, nullptr, "main", "vs_4_0", 0, 0, &vsBlob, &errBlob);
    if (errBlob) {
        if (FAILED(hr))
            Log_Printf("D3D12AddonBridge: gamma VS compile failed -> %s", static_cast<const char*>(errBlob->GetBufferPointer()));
        errBlob->Release();
        errBlob = nullptr;
    }
    if (FAILED(hr) || !vsBlob) {
        if (vsBlob)
            vsBlob->Release();
        g_gammaInitFailed = true;
        return false;
    }

    hr = compile(kPsSrc, sizeof(kPsSrc) - 1, "RE5VRGammaPS", nullptr, nullptr, "main", "ps_4_0", 0, 0, &psBlob, &errBlob);
    if (errBlob) {
        if (FAILED(hr))
            Log_Printf("D3D12AddonBridge: gamma PS compile failed -> %s", static_cast<const char*>(errBlob->GetBufferPointer()));
        errBlob->Release();
        errBlob = nullptr;
    }
    if (FAILED(hr) || !psBlob) {
        vsBlob->Release();
        if (psBlob)
            psBlob->Release();
        g_gammaInitFailed = true;
        return false;
    }

    bool ok = SUCCEEDED(dev->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &g_gammaVS))
        && SUCCEEDED(dev->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &g_gammaPS));
    vsBlob->Release();
    psBlob->Release();

    D3D11_BUFFER_DESC cbDesc = {};
    cbDesc.ByteWidth = 32;
    cbDesc.Usage = D3D11_USAGE_DEFAULT;
    cbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    ok = ok && SUCCEEDED(dev->CreateBuffer(&cbDesc, nullptr, &g_gammaCB));

    D3D11_SAMPLER_DESC sampDesc = {};
    sampDesc.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sampDesc.AddressU = sampDesc.AddressV = sampDesc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    sampDesc.ComparisonFunc = D3D11_COMPARISON_NEVER;
    sampDesc.MaxLOD = D3D11_FLOAT32_MAX;
    ok = ok && SUCCEEDED(dev->CreateSamplerState(&sampDesc, &g_gammaSampler));

    D3D11_RASTERIZER_DESC rastDesc = {};
    rastDesc.FillMode = D3D11_FILL_SOLID;
    rastDesc.CullMode = D3D11_CULL_NONE;
    rastDesc.DepthClipEnable = FALSE;
    ok = ok && SUCCEEDED(dev->CreateRasterizerState(&rastDesc, &g_gammaRaster));

    D3D11_DEPTH_STENCIL_DESC dsDesc = {};
    dsDesc.DepthEnable = FALSE;
    dsDesc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    ok = ok && SUCCEEDED(dev->CreateDepthStencilState(&dsDesc, &g_gammaDepth));

    D3D11_BLEND_DESC blendDesc = {};
    blendDesc.RenderTarget[0].BlendEnable = FALSE;
    blendDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    ok = ok && SUCCEEDED(dev->CreateBlendState(&blendDesc, &g_gammaBlend));

    if (!ok) {
        ReleaseGammaPipeline();
        g_gammaInitFailed = true;
        Log_Printf("D3D12AddonBridge: gamma D3D11 pipeline state creation failed");
        return false;
    }
    return true;
}

bool BlitEyeWithGamma(ID3D11DeviceContext* ctx, ID3D11Device* dev, ID3D11ShaderResourceView* srcSrv,
    DXGI_FORMAT srcFmt, ID3D11Texture2D* dstTex, float uOffset, float uScale, UINT eyeW, UINT eyeH,
    float invGamma, float exposureEv, float contrast)
{
    if (!ctx || !dev || !srcSrv || !dstTex || !EnsureGammaPipeline(dev))
        return false;

    D3D11_TEXTURE2D_DESC dstDesc = {};
    dstTex->GetDesc(&dstDesc);
    bool dstIsSrgb = false;
    const DXGI_FORMAT rtvFmt = ResolveViewFormat(dstDesc.Format, &dstIsSrgb);
    D3D11_RENDER_TARGET_VIEW_DESC rtvDesc = {};
    rtvDesc.Format = rtvFmt;
    rtvDesc.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
    rtvDesc.Texture2D.MipSlice = 0;

    ID3D11RenderTargetView* rtv = nullptr;
    const HRESULT rtvHr = dev->CreateRenderTargetView(dstTex, &rtvDesc, &rtv);
    if (FAILED(rtvHr) || !rtv) {
        static bool s_loggedRtvFail = false;
        if (!s_loggedRtvFail) {
            s_loggedRtvFail = true;
            Log_Printf("D3D12AddonBridge: CreateRenderTargetView failed (hr=0x%08lX, dstFmt=%d -> rtvFmt=%d)",
                rtvHr, static_cast<int>(dstDesc.Format), static_cast<int>(rtvFmt));
        }
        return false;
    }

    const float exposureGain = std::exp2(exposureEv);
    const float cbData[8] = {
        uOffset, uScale, invGamma, dstIsSrgb ? 1.0f : 0.0f,
        exposureGain, contrast, 0.0f, 0.0f
    };
    ctx->UpdateSubresource(g_gammaCB, 0, nullptr, cbData, 0, 0);

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, static_cast<FLOAT>(eyeW), static_cast<FLOAT>(eyeH), 0.0f, 1.0f };
    ctx->RSSetViewports(1, &vp);
    ctx->RSSetState(g_gammaRaster);
    ctx->OMSetDepthStencilState(g_gammaDepth, 0);
    ctx->OMSetBlendState(g_gammaBlend, nullptr, 0xFFFFFFFFu);
    ctx->OMSetRenderTargets(1, &rtv, nullptr);
    ctx->IASetInputLayout(nullptr);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(g_gammaVS, nullptr, 0);
    ctx->PSSetShader(g_gammaPS, nullptr, 0);
    ctx->PSSetConstantBuffers(0, 1, &g_gammaCB);
    ctx->PSSetShaderResources(0, 1, &srcSrv);
    ctx->PSSetSamplers(0, 1, &g_gammaSampler);
    ctx->Draw(3, 0);

    ID3D11ShaderResourceView* nullSrv = nullptr;
    ID3D11RenderTargetView* nullRtv = nullptr;
    ctx->PSSetShaderResources(0, 1, &nullSrv);
    ctx->OMSetRenderTargets(1, &nullRtv, nullptr);
    rtv->Release();

    static bool s_loggedOk = false;
    if (!s_loggedOk) {
        s_loggedOk = true;
        Log_Printf("D3D12AddonBridge: VR color/gamma blit active (invGamma=%.3f, expEv=%+.2f, contrast=%.2f, srcFmt=%d, dstFmt=%d->%d)",
            invGamma, exposureEv, contrast, static_cast<int>(srcFmt), static_cast<int>(dstDesc.Format), static_cast<int>(rtvFmt));
    }
    return true;
}

bool OpenBothSlots(ID3D11Device* d3d11Device, void* handle0, void* handle1)
{
    ID3D11Device1* d3d11Device1 = nullptr;
    HRESULT hr = d3d11Device->QueryInterface(__uuidof(ID3D11Device1), reinterpret_cast<void**>(&d3d11Device1));
    if (FAILED(hr)) {
        Log_Printf("D3D12AddonBridge: QueryInterface(ID3D11Device1) failed (hr=0x%08lX) - needed to open the D3D12 NT shared handle", hr);
        return false;
    }
    HANDLE handles[2] = { static_cast<HANDLE>(handle0), static_cast<HANDLE>(handle1) };
    for (int i = 0; i < 2; ++i) {
        hr = d3d11Device1->OpenSharedResource1(handles[i], __uuidof(ID3D11Texture2D),
            reinterpret_cast<void**>(&g_fullFrameTex[i]));
        if (FAILED(hr)) {
            Log_Printf("D3D12AddonBridge: OpenSharedResource1 (slot=%d, handle=%p) failed (hr=0x%08lX)", i, handles[i], hr);
            d3d11Device1->Release();
            ReleaseTextures();
            return false;
        }
    }
    d3d11Device1->Release();
    return true;
}

// ---- The game frame changing size mid-session (2026-09-14) -----------------
// Full resolution per eye (render/render_size.cpp) switches RE5's frame size
// when VR starts and stops, and the addon then recreates its shared textures
// with new handles. The textures opened here would otherwise keep showing the
// last frame of the old set forever. The addon counts its recreations; when
// the count moves, reopen.
bool RefreshSharedTextures(ID3D11DeviceContext* d3d11Context)
{
    if (!g_pGetSharedGeneration)
        return true;
    const unsigned gen = g_pGetSharedGeneration();
    if (gen == g_openedGeneration)
        return true;

    unsigned width = 0, height = 0;
    int dxgiFormat = 0;
    void* handle0 = nullptr;
    void* handle1 = nullptr;
    // Not ready, or recreated again while we asked: try on a later frame.
    if (!g_pGetFrameInfo(&width, &height, &dxgiFormat, &handle0, &handle1) || g_pGetSharedGeneration() != gen)
        return false;

    // Hand back our read of the old set; the copy holds its own references,
    // so it finishes safely either way.
    if (g_readPending && g_pEndReadSlot && g_pendingSlot >= 0)
        g_pEndReadSlot(g_pendingSlot);
    g_pendingSlot = -1;
    g_readPending = false;
    ReleaseTextures();

    ID3D11Device* device = nullptr;
    d3d11Context->GetDevice(&device);
    const bool ok = device && OpenBothSlots(device, handle0, handle1);
    if (device)
        device->Release();
    if (!ok) {
        static ULONGLONG s_lastFailMs = 0;
        const ULONGLONG now = GetTickCount64();
        if (now - s_lastFailMs > 2000) {
            s_lastFailMs = now;
            Log_Printf("D3D12AddonBridge: reopening the addon's recreated textures (generation %u, %ux%u) failed", gen,
                width, height);
        }
        return false;
    }
    g_frameWidth = width;
    g_frameHeight = height;
    g_openedGeneration = gen;
    Log_Printf("D3D12AddonBridge: addon textures recreated - reopened at %ux%u (generation %u)", width, height, gen);
    return true;
}

} // namespace

bool D3D12AddonBridge_TryInit(ID3D11Device* d3d11Device, D3D12AddonBridgeInfo* outInfo)
{
    g_active = false;
    ReleaseTextures();

    // Don't LoadLibrary it ourselves - if dgVoodoo never loaded it (e.g.
    // OutputAPI isn't a D3D12 variant this run, or the addon simply
    // isn't present), there's nothing to bridge to and no reason to poll.
    g_addonModule = GetModuleHandleA("SampleAddon.dll");
    if (!g_addonModule) {
        Log_Printf("D3D12AddonBridge: SampleAddon.dll not loaded in this process - D3D9 CPU-readback path will be used instead");
        return false;
    }

    g_pGetFrameInfo = reinterpret_cast<PFN_GetFrameInfo>(GetProcAddress(g_addonModule, "RE5VRAddon_GetFrameInfo"));
    g_pGetFrontSlot = reinterpret_cast<PFN_GetFrontSlot>(GetProcAddress(g_addonModule, "RE5VRAddon_GetFrontSlot"));
    g_pBeginReadSlot = reinterpret_cast<PFN_ReadSlot>(GetProcAddress(g_addonModule, "RE5VRAddon_BeginReadSlot"));
    g_pEndReadSlot = reinterpret_cast<PFN_ReadSlot>(GetProcAddress(g_addonModule, "RE5VRAddon_EndReadSlot"));
    g_pIsSlotReady = reinterpret_cast<PFN_IsSlotReady>(GetProcAddress(g_addonModule, "RE5VRAddon_IsSlotReady"));
    g_pGetSharedGeneration =
        reinterpret_cast<PFN_GetSharedGeneration>(GetProcAddress(g_addonModule, "RE5VRAddon_GetSharedGeneration"));
    g_pSetNextFramePoseId =
        reinterpret_cast<PFN_SetNextFramePoseId>(GetProcAddress(g_addonModule, "RE5VRAddon_SetNextFramePoseId"));
    g_pGetSlotPoseId =
        reinterpret_cast<PFN_GetSlotPoseId>(GetProcAddress(g_addonModule, "RE5VRAddon_GetSlotPoseId"));
    g_pGetFrontSlotAndPose =
        reinterpret_cast<PFN_GetFrontSlotAndPose>(GetProcAddress(g_addonModule, "RE5VRAddon_GetFrontSlotAndPose"));
    if (!g_pGetFrameInfo || !g_pGetFrontSlot || !g_pBeginReadSlot || !g_pEndReadSlot || !g_pIsSlotReady) {
        Log_Printf("D3D12AddonBridge: SampleAddon.dll is loaded but missing expected exports (GetFrameInfo=%p, GetFrontSlot=%p, BeginReadSlot=%p, EndReadSlot=%p, IsSlotReady=%p)",
            g_pGetFrameInfo, g_pGetFrontSlot, g_pBeginReadSlot, g_pEndReadSlot, g_pIsSlotReady);
        return false;
    }

    // The addon only has real frame info once it's copied at least one
    // frame - poll briefly rather than failing on the very first check,
    // since this runs right as XR mode is being enabled and the addon
    // may only just now be receiving its first PresentBegin calls.
    unsigned int width = 0, height = 0;
    int dxgiFormat = 0;
    void* handle0 = nullptr;
    void* handle1 = nullptr;
    bool ready = false;
    unsigned generationBefore = 0; // read before the info, so a race only costs a reopen
    for (int attempt = 0; attempt < 30 && !ready; ++attempt) {
        generationBefore = g_pGetSharedGeneration ? g_pGetSharedGeneration() : 0;
        ready = g_pGetFrameInfo(&width, &height, &dxgiFormat, &handle0, &handle1);
        if (!ready)
            Sleep(100);
    }
    if (!ready) {
        Log_Printf("D3D12AddonBridge: SampleAddon.dll loaded but never reported a ready frame after ~3s - falling back to D3D9 path");
        return false;
    }

    // Diagnostic: a shared-handle open across two different physical
    // adapters fails with exactly the E_INVALIDARG symptom seen here -
    // log this D3D11 device's own adapter LUID (compare against the
    // addon's D3D12BeginUsingAdapter log line) to confirm or rule this
    // out rather than guessing further.
    IDXGIDevice* dxgiDevice = nullptr;
    if (SUCCEEDED(d3d11Device->QueryInterface(__uuidof(IDXGIDevice), reinterpret_cast<void**>(&dxgiDevice)))) {
        IDXGIAdapter* dxgiAdapter = nullptr;
        if (SUCCEEDED(dxgiDevice->GetAdapter(&dxgiAdapter))) {
            DXGI_ADAPTER_DESC adapterDesc = {};
            dxgiAdapter->GetDesc(&adapterDesc);
            Log_Printf("D3D12AddonBridge: this D3D11 device's adapter LUID = %08lX:%08lX (%ls)",
                adapterDesc.AdapterLuid.HighPart, adapterDesc.AdapterLuid.LowPart, adapterDesc.Description);
            dxgiAdapter->Release();
        }
        dxgiDevice->Release();
    }

    if (!OpenBothSlots(d3d11Device, handle0, handle1))
        return false;
    // If the addon recreated its textures while these were being opened, the
    // generation check in CopyToEyeSlots reopens them on the next frame.
    g_openedGeneration = generationBefore;

    g_frameWidth = width;
    g_frameHeight = height;
    g_active = true;

    if (outInfo) {
        outInfo->width = width;
        outInfo->height = height;
        outInfo->format = static_cast<DXGI_FORMAT>(dxgiFormat);
    }

    Log_Printf("D3D12AddonBridge: active - %ux%u format=%d, opened both shared textures", width, height, dxgiFormat);
    return true;
}

bool D3D12AddonBridge_IsActive()
{
    return g_active;
}

int D3D12AddonBridge_GetFrontSlot()
{
    // Copied first: the session teardown on the submit thread can clear the
    // pointer between the check and the call (the addon itself stays loaded).
    const PFN_GetFrontSlot getFrontSlot = g_pGetFrontSlot;
    if (!g_active || !getFrontSlot)
        return -1;
    const int slot = getFrontSlot();
    return (slot < 0 || slot > 1) ? -1 : slot;
}

namespace {

// Wall-clock milliseconds, high resolution.
double AddonNowMs()
{
    static LARGE_INTEGER freq = {};
    if (!freq.QuadPart)
        QueryPerformanceFrequency(&freq);
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    return static_cast<double>(now.QuadPart) * 1000.0 / static_cast<double>(freq.QuadPart);
}

// Spin on a predicate until it comes true or the budget runs out. Yields the
// rest of the timeslice between polls rather than burning the core, and
// always returns - the deadline is the whole point.
template <typename Predicate>
bool SpinUntil(Predicate ready, double maxWaitMs)
{
    if (ready())
        return true;
    if (maxWaitMs <= 0.0)
        return false;
    const double deadline = AddonNowMs() + maxWaitMs;
    while (AddonNowMs() < deadline) {
        SwitchToThread();
        if (ready())
            return true;
    }
    return false;
}

} // namespace

bool D3D12AddonBridge_CopyToEyeSlots(ID3D11DeviceContext* d3d11Context,
    ID3D11Texture2D* leftDst, ID3D11Texture2D* rightDst, UINT eyeWidth, UINT eyeHeight,
    int* outSlot, double maxWaitMs, bool* outCopied, uint64_t* outPoseId)
{
    if (outCopied)
        *outCopied = false;
    if (outPoseId)
        *outPoseId = 0;
    if (!g_active || !g_pGetFrontSlot)
        return false;
    if (!RefreshSharedTextures(d3d11Context))
        return false;
    // The headset images keep their size for the whole session; a frame of
    // any other size (VR just switched off, or RE5 mid-switch) must not be
    // cut into eye boxes that don't fit it.
    if (eyeWidth * 2 > g_frameWidth || eyeHeight > g_frameHeight) {
        static ULONGLONG s_lastLogMs = 0;
        const ULONGLONG now = GetTickCount64();
        if (now - s_lastLogMs > 5000) {
            s_lastLogMs = now;
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots: frame is %ux%u, too small for two %ux%u eyes - skipping",
                g_frameWidth, g_frameHeight, eyeWidth, eyeHeight);
        }
        return false;
    }

    static UINT s_copyCount = 0;
    ++s_copyCount;
    const bool verboseLog = (s_copyCount <= 10 || (s_copyCount % 300) == 0);

    if (!g_syncQuery) {
        ID3D11Device* device = nullptr;
        d3d11Context->GetDevice(&device);
        if (device) {
            D3D11_QUERY_DESC qd = {};
            qd.Query = D3D11_QUERY_EVENT;
            const HRESULT qhr = device->CreateQuery(&qd, &g_syncQuery);
            if (FAILED(qhr))
                Log_Printf("D3D12AddonBridge: CreateQuery(EVENT) failed (hr=0x%08lX) - slots will be released immediately instead", qhr);
            device->Release();
        }
    }

    // --- Step 1: retire the PREVIOUS frame's read BEFORE locking a new slot.
    if (g_readPending) {
        BOOL done = FALSE;
        // Deliberately NOT D3D11_ASYNC_GETDATA_DONOTFLUSH: passing 0 lets GetData
        // flush queued copies so the GPU event can complete promptly.
        HRESULT hr = S_OK;
        if (g_syncQuery) {
            SpinUntil(
                [&]() {
                    hr = d3d11Context->GetData(g_syncQuery, &done, sizeof(done), 0);
                    return hr == S_OK && done;
                },
                maxWaitMs);
        }

        if (hr == S_OK && done) {
            if (g_pEndReadSlot && g_pendingSlot >= 0)
                g_pEndReadSlot(g_pendingSlot);
            g_pendingSlot = -1;
            g_readPending = false;
        } else {
            static UINT s_notDoneCount = 0;
            ++s_notDoneCount;
            if (s_notDoneCount <= 10 || (s_notDoneCount % 300) == 0)
                Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: previous read of slot=%d not finished on GPU yet, reusing last frame (skip #%u)",
                    s_copyCount, g_pendingSlot, s_notDoneCount);
            return true;
        }
    }

    // Acquire the reader lock BEFORE polling IsSlotReady so the producer cannot
    // overwrite this slot mid-poll or before our copy begins.
    uint64_t slotPose = 0;
    int frontSlot = -1;
    bool lockedFront = false;
    for (int attempt = 0; attempt < 4; ++attempt) {
        if (g_pGetFrontSlotAndPose) {
            frontSlot = g_pGetFrontSlotAndPose(&slotPose);
        } else {
            frontSlot = g_pGetFrontSlot();
            if (frontSlot >= 0 && g_pGetSlotPoseId)
                slotPose = g_pGetSlotPoseId(frontSlot);
        }
        if (frontSlot < 0 || frontSlot > 1)
            return false; // addon hasn't published a frame yet

        if (g_pBeginReadSlot)
            g_pBeginReadSlot(frontSlot);

        const int nowFront = g_pGetFrontSlot ? g_pGetFrontSlot() : frontSlot;
        if (nowFront == frontSlot) {
            lockedFront = true;
            break;
        }
        if (g_pEndReadSlot)
            g_pEndReadSlot(frontSlot);
    }
    if (!lockedFront) {
        static UINT s_unlockCount = 0;
        ++s_unlockCount;
        if (s_unlockCount <= 10 || (s_unlockCount % 300) == 0)
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: front slot swapped twice in flight, skipping copy (#%u)",
                s_copyCount, s_unlockCount);
        return true; // front slot swapped twice in flight; keep previous frame safely
    }

    ID3D11Texture2D* src = g_fullFrameTex[frontSlot];
    if (!src) {
        if (g_pEndReadSlot)
            g_pEndReadSlot(frontSlot);
        return false;
    }
    if (outSlot)
        *outSlot = frontSlot;
    if (outPoseId)
        *outPoseId = slotPose;

    // --- Step 2: has the addon's own copy INTO this locked slot finished?
    // Never fall back to reading 1 - frontSlot: that is the producer's back
    // buffer and the addon may already be writing into it via D3D12.
    if (g_pIsSlotReady && !SpinUntil([&]() { return g_pIsSlotReady(frontSlot) != 0; }, maxWaitMs)) {
        if (g_pEndReadSlot)
            g_pEndReadSlot(frontSlot);
        static UINT s_notReadyCount = 0;
        ++s_notReadyCount;
        if (s_notReadyCount <= 10 || (s_notReadyCount % 100) == 0)
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: slot=%d published but its GPU copy hasn't completed yet, reusing last frame (skip #%u)",
                s_copyCount, frontSlot, s_notReadyCount);
        return true;
    }

    // --- Step 3: the slot is locked and GPU-ready. Copy both eyes (applying VR gamma when != 1.0).

    bool blittedGamma = false;
    const float invGamma = g_gammaExponent.load(std::memory_order_relaxed);
    const float exposureEv = g_exposureEv.load(std::memory_order_relaxed);
    const float contrast = g_contrast.load(std::memory_order_relaxed);
    const bool needColorBlit = (std::fabs(invGamma - 1.0f) >= 0.005f)
        || (std::fabs(exposureEv) >= 0.005f)
        || (std::fabs(contrast - 1.0f) >= 0.005f);
    if (needColorBlit && g_frameWidth > 0) {
        ID3D11Device* dev = nullptr;
        d3d11Context->GetDevice(&dev);
        if (dev) {
            if (!g_fullFrameSrv[frontSlot]) {
                D3D11_TEXTURE2D_DESC srcDesc = {};
                src->GetDesc(&srcDesc);
                bool srcIsSrgb = false;
                const DXGI_FORMAT srvFmt = ResolveViewFormat(srcDesc.Format, &srcIsSrgb);
                g_fullFrameSrcFmt[frontSlot] = srvFmt;
                D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc = {};
                srvDesc.Format = srvFmt;
                srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
                srvDesc.Texture2D.MostDetailedMip = 0;
                srvDesc.Texture2D.MipLevels = 1;
                const HRESULT srvHr = dev->CreateShaderResourceView(src, &srvDesc, &g_fullFrameSrv[frontSlot]);
                if (FAILED(srvHr) || !g_fullFrameSrv[frontSlot]) {
                    static bool s_loggedSrvFail = false;
                    if (!s_loggedSrvFail) {
                        s_loggedSrvFail = true;
                        Log_Printf("D3D12AddonBridge: CreateShaderResourceView failed (hr=0x%08lX, srcFmt=%d -> srvFmt=%d)",
                            srvHr, static_cast<int>(srcDesc.Format), static_cast<int>(srvFmt));
                    }
                }
            }
            if (g_fullFrameSrv[frontSlot]) {
                const float uScale = static_cast<float>(eyeWidth) / static_cast<float>(g_frameWidth);
                const bool okL = BlitEyeWithGamma(
                    d3d11Context, dev, g_fullFrameSrv[frontSlot], g_fullFrameSrcFmt[frontSlot],
                    leftDst, 0.0f, uScale, eyeWidth, eyeHeight, invGamma, exposureEv, contrast);
                const bool okR = okL && BlitEyeWithGamma(
                    d3d11Context, dev, g_fullFrameSrv[frontSlot], g_fullFrameSrcFmt[frontSlot],
                    rightDst, uScale, uScale, eyeWidth, eyeHeight, invGamma, exposureEv, contrast);
                blittedGamma = okR;
            }
            dev->Release();
        }
    }

    if (!blittedGamma) {
        D3D11_BOX leftBox{ 0, 0, 0, eyeWidth, eyeHeight, 1 };
        D3D11_BOX rightBox{ eyeWidth, 0, 0, eyeWidth * 2, eyeHeight, 1 };

        if (verboseLog) {
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: about to copy left (frontSlot=%d, src=%p, leftDst=%p, box=%u,%u,%u..%u,%u,%u)",
                s_copyCount, frontSlot, src, leftDst, leftBox.left, leftBox.top, leftBox.front, leftBox.right, leftBox.bottom, leftBox.back);
        }
        d3d11Context->CopySubresourceRegion(leftDst, 0, 0, 0, 0, src, 0, &leftBox);
        if (verboseLog)
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: left copy returned OK", s_copyCount);

        if (verboseLog) {
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: about to copy right (frontSlot=%d, src=%p, rightDst=%p, box=%u,%u,%u..%u,%u,%u)",
                s_copyCount, frontSlot, src, rightDst, rightBox.left, rightBox.top, rightBox.front, rightBox.right, rightBox.bottom, rightBox.back);
        }
        d3d11Context->CopySubresourceRegion(rightDst, 0, 0, 0, 0, src, 0, &rightBox);
        if (verboseLog)
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: right copy returned OK", s_copyCount);
    }
    if (outCopied)
        *outCopied = true; // real pixels went into both destinations

    // Mark where the GPU is in our copies so step 1 can retire this read
    // next frame without blocking. If the query couldn't be created we
    // still hand the slot straight back rather than holding it forever -
    // the addon would otherwise skip every future frame's copy.
    if (g_syncQuery) {
        d3d11Context->End(g_syncQuery);
        d3d11Context->Flush();
        g_pendingSlot = frontSlot;
        g_readPending = true;
    } else {
        if (verboseLog)
            Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: no sync query available - releasing slot=%d immediately (small overwrite race, but never a stall)",
                s_copyCount, frontSlot);
        if (g_pEndReadSlot)
            g_pEndReadSlot(frontSlot);
    }

    // A GPU fault is silent from D3D11's per-call return values - copies
    // keep "succeeding" while nothing actually completes. Ask the device
    // directly; this is the consumer-side half of the same check the
    // addon does, and between them they cover both APIs.
    if (verboseLog) {
        ID3D11Device* device = nullptr;
        d3d11Context->GetDevice(&device);
        if (device) {
            const HRESULT removed = device->GetDeviceRemovedReason();
            if (removed != S_OK)
                Log_Printf("D3D12AddonBridge_CopyToEyeSlots #%u: *** D3D11 DEVICE REMOVED *** reason=0x%08lX (0x887A0006=HUNG, 0x887A0005=REMOVED, 0x887A0007=RESET)",
                    s_copyCount, removed);
            device->Release();
        }
    }

    return true;
}

void D3D12AddonBridge_Shutdown()
{
    // Hand back any slot we still hold, or the addon would skip copying
    // into it forever if the bridge is ever brought back up.
    if (g_readPending && g_pEndReadSlot && g_pendingSlot >= 0)
        g_pEndReadSlot(g_pendingSlot);
    g_pendingSlot = -1;
    g_readPending = false;

    if (g_syncQuery) {
        g_syncQuery->Release();
        g_syncQuery = nullptr;
    }

    ReleaseTextures();
    ReleaseGammaPipeline();
    g_active = false;
    g_pGetFrameInfo = nullptr;
    g_pGetFrontSlot = nullptr;
    g_pBeginReadSlot = nullptr;
    g_pEndReadSlot = nullptr;
    g_pIsSlotReady = nullptr;
    g_pGetSharedGeneration = nullptr;
    g_pSetNextFramePoseId = nullptr;
    g_pGetSlotPoseId = nullptr;
    g_pGetFrontSlotAndPose = nullptr;
    g_openedGeneration = 0;
    g_addonModule = nullptr;
}

// ---- Desktop view (2026-09-13) --------------------------------------------
// See RE5VRAddon_SetDesktopView in addon_main.cpp. Looked up on its own,
// not in TryInit: the desktop view matters from the moment stereo is on,
// and TryInit only runs once the VR session starts.
void D3D12AddonBridge_SetDesktopView(bool enabled, int x, int y, int w, int h)
{
    using PFN_SetDesktopView = void(__cdecl*)(bool, int, int, int, int);
    static PFN_SetDesktopView s_fn = nullptr;
    static ULONGLONG s_lastLookupMs = 0;
    static bool s_reportedMissing = false;
    if (!s_fn) {
        const ULONGLONG now = GetTickCount64();
        if (now - s_lastLookupMs < 2000)
            return;
        s_lastLookupMs = now;
        if (HMODULE addon = GetModuleHandleA("SampleAddon.dll"))
            s_fn = reinterpret_cast<PFN_SetDesktopView>(GetProcAddress(addon, "RE5VRAddon_SetDesktopView"));
        if (!s_fn) {
            if (!s_reportedMissing && enabled) {
                s_reportedMissing = true;
                Log_Printf("D3D12AddonBridge: SampleAddon.dll has no RE5VRAddon_SetDesktopView (missing or an older "
                           "addon) - the desktop keeps showing the side-by-side image");
            }
            return;
        }
        Log_Printf("D3D12AddonBridge: desktop view control found in SampleAddon.dll");
    }
    s_fn(enabled, x, y, w, h);
}

bool D3D12AddonBridge_WarmUp()
{
    HMODULE addon = GetModuleHandleA("SampleAddon.dll");
    const auto getFrameInfo =
        addon ? reinterpret_cast<PFN_GetFrameInfo>(GetProcAddress(addon, "RE5VRAddon_GetFrameInfo")) : nullptr;
    if (!getFrameInfo)
        return true;

    static ULONGLONG s_startMs = 0, s_lastCallMs = 0;
    const ULONGLONG now = GetTickCount64();
    if (!s_startMs || now - s_lastCallMs > 1000)
        s_startMs = now; // a new attempt, not the tail of an old one
    s_lastCallMs = now;

    // Any consumer call wakes the copy. Textures from an earlier session can
    // already be there, so give the copy a moment to put a fresh frame in them.
    const bool ready = getFrameInfo(nullptr, nullptr, nullptr, nullptr, nullptr);
    const ULONGLONG waited = now - s_startMs;
    if ((ready && waited >= 250) || waited >= 3000) {
        Log_Printf("D3D12AddonBridge: addon warmed up for VR in %llu ms (%s)", waited,
            ready ? "frame ready" : "no frame yet, going ahead");
        s_startMs = 0;
        return true;
    }
    return false;
}

void D3D12AddonBridge_NotifyReset(bool resetting)
{
    using PFN_SetResetting = void(__cdecl*)(bool);
    static PFN_SetResetting s_fn = nullptr;
    if (!s_fn) {
        if (HMODULE addon = GetModuleHandleA("SampleAddon.dll"))
            s_fn = reinterpret_cast<PFN_SetResetting>(GetProcAddress(addon, "RE5VRAddon_SetResetting"));
        if (!s_fn)
            return;
    }
    s_fn(resetting);
}

void D3D12AddonBridge_SetGammaExponent(float invGamma)
{
    if (!std::isfinite(invGamma))
        invGamma = 1.0f;
    if (invGamma < 0.25f)
        invGamma = 0.25f;
    if (invGamma > 4.0f)
        invGamma = 4.0f;
    g_gammaExponent.store(invGamma, std::memory_order_relaxed);
}

void D3D12AddonBridge_SetColorAdjust(float exposureEv, float contrast)
{
    if (!std::isfinite(exposureEv))
        exposureEv = 0.0f;
    if (exposureEv < -1.0f)
        exposureEv = -1.0f;
    if (exposureEv > 1.5f)
        exposureEv = 1.5f;

    if (!std::isfinite(contrast))
        contrast = 1.0f;
    if (contrast < 0.75f)
        contrast = 0.75f;
    if (contrast > 1.40f)
        contrast = 1.40f;

    g_exposureEv.store(exposureEv, std::memory_order_relaxed);
    g_contrast.store(contrast, std::memory_order_relaxed);
}

void D3D12AddonBridge_GetColorAdjust(float* outExposureEv, float* outContrast)
{
    if (outExposureEv)
        *outExposureEv = g_exposureEv.load(std::memory_order_relaxed);
    if (outContrast)
        *outContrast = g_contrast.load(std::memory_order_relaxed);
}

void D3D12AddonBridge_SetNextFramePoseId(uint64_t poseId)
{
    if (!g_pSetNextFramePoseId) {
        if (HMODULE addon = GetModuleHandleA("SampleAddon.dll"))
            g_pSetNextFramePoseId = reinterpret_cast<PFN_SetNextFramePoseId>(GetProcAddress(addon, "RE5VRAddon_SetNextFramePoseId"));
    }
    if (g_pSetNextFramePoseId)
        g_pSetNextFramePoseId(poseId);
}

uint64_t D3D12AddonBridge_GetSlotPoseId(int slot)
{
    if (!g_pGetSlotPoseId) {
        if (HMODULE addon = GetModuleHandleA("SampleAddon.dll"))
            g_pGetSlotPoseId = reinterpret_cast<PFN_GetSlotPoseId>(GetProcAddress(addon, "RE5VRAddon_GetSlotPoseId"));
    }
    if (g_pGetSlotPoseId)
        return g_pGetSlotPoseId(slot);
    return 0;
}
