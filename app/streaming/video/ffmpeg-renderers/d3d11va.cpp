// For D3D11_DECODER_PROFILE values
#include <initguid.h>

#include "d3d11va.h"
#include "d3d11bindpolicy.h"
#include "d3d11fencewait.h"
#include "dxutil.h"
#include "path.h"
#include "utils.h"
#include "windowsvblankvirtualization.h"

#include "streaming/streamutils.h"
#include "streaming/session.h"

#include <SDL_syswm.h>
#include <Limelight.h>

#include <dwmapi.h>

#include <cwchar>
#include <limits>

using Microsoft::WRL::ComPtr;

// Standard DXVA GUIDs for HEVC RExt profiles (redefined for compatibility with pre-24H2 SDKs)
DEFINE_GUID(k_D3D11_DECODER_PROFILE_HEVC_VLD_MAIN_444,   0x4008018f, 0xf537, 0x4b36, 0x98, 0xcf, 0x61, 0xaf, 0x8a, 0x2c, 0x1a, 0x33);
DEFINE_GUID(k_D3D11_DECODER_PROFILE_HEVC_VLD_MAIN10_444, 0x0dabeffa, 0x4458, 0x4602, 0xbc, 0x03, 0x07, 0x95, 0x65, 0x9d, 0x61, 0x7c);

typedef struct _VERTEX
{
    float x, y;
    float tu, tv;
} VERTEX, *PVERTEX;

#define CSC_MATRIX_RAW_ELEMENT_COUNT 9
#define CSC_MATRIX_PACKED_ELEMENT_COUNT 12
#define OFFSETS_ELEMENT_COUNT 3

typedef struct _CSC_CONST_BUF
{
    // CscMatrix value from above but packed and scaled
    float cscMatrix[CSC_MATRIX_PACKED_ELEMENT_COUNT];

    // YUV offset values
    float offsets[OFFSETS_ELEMENT_COUNT];

    // Padding float to end 16-byte boundary
    float padding;

    // Chroma offset values
    float chromaOffset[2];

    // Max UV coordinates to avoid sampling alignment padding
    float chromaUVMax[2];
} CSC_CONST_BUF, *PCSC_CONST_BUF;
static_assert(sizeof(CSC_CONST_BUF) % 16 == 0, "Constant buffer sizes must be a multiple of 16");

static const std::array<const char*, D3D11VARenderer::PixelShaders::_COUNT> k_VideoShaderNames =
{
    "d3d11_yuv420_pixel.fxc",
    "d3d11_ayuv_pixel.fxc",
    "d3d11_y410_pixel.fxc",
    "d3d11_yuv_planar_pixel.fxc",
};

namespace {

bool isBorderlessFullscreenWindow(SDL_Window* window)
{
    if (window == nullptr) {
        return false;
    }

    return (SDL_GetWindowFlags(window) & SDL_WINDOW_FULLSCREEN_DESKTOP) ==
        SDL_WINDOW_FULLSCREEN_DESKTOP;
}

uint64_t packLuid(const LUID& luid)
{
    return static_cast<uint64_t>(luid.LowPart) |
        (static_cast<uint64_t>(
             static_cast<uint32_t>(luid.HighPart)) << 32);
}

struct VrrQpcClockCorrelation {
    LONGLONG referenceQpc = 0;
    LONGLONG qpcFrequency = 0;
    uint64_t referenceTimeUs = 0;
    uint64_t bracketSpanTicks = 0;
    bool valid = false;
};

const VrrQpcClockCorrelation& vrrQpcClockCorrelation()
{
    static const VrrQpcClockCorrelation correlation = []() {
        VrrQpcClockCorrelation value;
        // Ensure the Limelight clock origin is established before bracketing
        // the QPC sample used for the stable cross-clock correlation.
        (void)LiGetMicroseconds();
        LARGE_INTEGER frequency;
        LARGE_INTEGER before;
        LARGE_INTEGER after;
        if (!QueryPerformanceFrequency(&frequency) ||
                frequency.QuadPart <= 0) {
            return value;
        }
        // Retain the native frequency even if the cross-clock correlation
        // cannot be completed. A successful DXGI statistics query can then
        // still emit independently auditable raw SyncQPCTime evidence.
        value.qpcFrequency = frequency.QuadPart;
        if (!QueryPerformanceCounter(&before)) {
            return value;
        }
        value.referenceTimeUs = LiGetMicroseconds();
        if (!QueryPerformanceCounter(&after) ||
                after.QuadPart < before.QuadPart) {
            return value;
        }
        value.bracketSpanTicks = static_cast<uint64_t>(
            after.QuadPart - before.QuadPart);
        value.referenceQpc = before.QuadPart +
            (after.QuadPart - before.QuadPart) / 2;
        value.valid = true;
        return value;
    }();
    return correlation;
}

bool translateVrrSyncQpcTime(LARGE_INTEGER syncQpcTime,
                             uint64_t& translatedTimeUs,
                             uint64_t& qpcFrequency)
{
    translatedTimeUs = 0;
    qpcFrequency = 0;
    const VrrQpcClockCorrelation& correlation =
        vrrQpcClockCorrelation();
    if (correlation.qpcFrequency > 0) {
        qpcFrequency = static_cast<uint64_t>(correlation.qpcFrequency);
    }
    if (!correlation.valid) {
        return false;
    }
    if (syncQpcTime.QuadPart <= 0) {
        return false;
    }

    const uint64_t deltaTicks = syncQpcTime.QuadPart >=
            correlation.referenceQpc ?
        static_cast<uint64_t>(
            syncQpcTime.QuadPart - correlation.referenceQpc) :
        static_cast<uint64_t>(
            correlation.referenceQpc - syncQpcTime.QuadPart);
    const uint64_t frequency = static_cast<uint64_t>(
        correlation.qpcFrequency);
    const uint64_t wholeSeconds = deltaTicks / frequency;
    const uint64_t remainderTicks = deltaTicks % frequency;
    const uint64_t maximum = std::numeric_limits<uint64_t>::max();
    if (wholeSeconds > maximum / 1000000ULL ||
            remainderTicks > maximum / 1000000ULL) {
        return false;
    }
    const uint64_t wholeUs = wholeSeconds * 1000000ULL;
    const uint64_t remainderUs =
        remainderTicks * 1000000ULL / frequency;
    if (remainderUs > maximum - wholeUs) {
        return false;
    }
    const uint64_t deltaUs = wholeUs + remainderUs;
    if (syncQpcTime.QuadPart < correlation.referenceQpc) {
        if (deltaUs > correlation.referenceTimeUs) {
            return false;
        }
        translatedTimeUs = correlation.referenceTimeUs - deltaUs;
    }
    else {
        if (deltaUs > maximum - correlation.referenceTimeUs) {
            return false;
        }
        translatedTimeUs = correlation.referenceTimeUs + deltaUs;
    }
    return true;
}

}

D3D11VARenderer::D3D11VARenderer(int decoderSelectionPass)
    : IFFmpegRenderer(RendererType::D3D11VA),
      m_DecoderSelectionPass(decoderSelectionPass),
      m_DevicesWithFL11Support(0),
      m_DevicesWithCodecSupport(0),
      m_AdapterIndex(-1),
      m_RenderAdapterIndex(-1),
      m_VrrRenderAdapterLuidValid(false),
      m_VrrRenderAdapterLuid(0),
      m_LastColorTrc(AVCOL_TRC_UNSPECIFIED),
      m_AllowTearing(false),
      m_VrrTearingSupported(false),
      m_VrrBorderlessFlipModel(false),
      m_VrrSameGpuOutput(false),
      m_VrrSwapChainAllowsTearing(false),
      m_VrrTearingFeatureQueryResultValid(false),
      m_VrrTearingFeatureQueryResult(0),
      m_VrrTearingFeatureAllowsTearing(false),
      m_VrrSwapChainDescQueryResultValid(false),
      m_VrrSwapChainDescQueryResult(0),
      m_VrrSwapChainFlags(0),
      m_VrrSwapChainSwapEffect(0),
      m_VrrFullscreenStateQueryResultValid(false),
      m_VrrFullscreenStateQueryResult(0),
      m_VrrFullscreenExclusive(false),
      m_VrrWindowFlags(0),
      m_VrrDesktopMonitorCount(0),
      m_VrrWindowHandle(nullptr),
      m_VrrDisplayTiming(),
      m_VrrRasterSamplingRequested(false),
      m_VrrRasterOpenResultValid(false),
      m_VrrRasterOpenResult(0),
      m_VrrRasterSourceValid(false),
      m_VrrRasterAdapter(0),
      m_VrrRasterVidPnSourceId(0),
      m_VrrSuspended(false),
      m_VrrFallbackReason(VrrFallbackReason::InitializationFailed),
      m_VrrFramePrepared(false),
      m_VrrPreparedDecodeBoundary(0),
      m_VrrPresentationLocked(false),
      m_VrrPresentReadyFenceValue(0),
      m_VrrPresentReadyFenceEvent(nullptr),
      m_VrrDecodeReadyEvent(nullptr),
      m_VrrPresentReadyAvailable(false),
      m_VrrGpuReadyAttempted(false),
      m_VrrGpuReadySignalResultValid(false),
      m_VrrGpuReadySignalResult(0),
      m_VrrGpuReadySetEventResultValid(false),
      m_VrrGpuReadySetEventResult(0),
      m_VrrGpuReadyWaitResultValid(false),
      m_VrrGpuReadyWaitResult(0),
      m_VrrGpuReadyTimingValid(false),
      m_VrrGpuReadySignalStartUs(0),
      m_VrrGpuReadySignalEndUs(0),
      m_VrrGpuReadyFlushStartUs(0),
      m_VrrGpuReadyFlushEndUs(0),
      m_VrrGpuReadySetEventStartUs(0),
      m_VrrGpuReadySetEventEndUs(0),
      m_VrrGpuReadyPollStartUs(0),
      m_VrrGpuReadyPollEndUs(0),
      m_VrrGpuReadyFenceValue(0),
      m_VrrGpuReadyPollCompletedValue(0),
      m_VrrGpuReadyCompletedBeforeWait(false),
      m_VrrGpuReadyWaitStartUs(0),
      m_VrrGpuReadyTimeUs(0),
      m_VrrPriorPresentCountValid(false),
      m_VrrPriorPresentCount(0),
      m_VrrPriorFrameStatsValid(false),
      m_VrrPriorFrameStatsPresentCount(0),
      m_VrrPriorFrameStatsTimeUs(0),
      m_VrrPriorFrameStatsPresentRefreshSequence(0),
      m_VrrPriorFrameStatsRefreshSequence(0),
      m_OverlayLock(0),
      m_HwDeviceContext(nullptr)
{
    m_ContextLock = SDL_CreateMutex();
    m_PresentationLock = SDL_CreateMutex();
    DwmEnableMMCSS(TRUE);
}

D3D11VARenderer::~D3D11VARenderer()
{
    DwmEnableMMCSS(FALSE);

    if (m_CompositionGapRefresh)
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Composition gap refresh: %llu accepted, %llu observed",
                    static_cast<unsigned long long>(m_AcceptedGapRefreshes),
                    static_cast<unsigned long long>(m_CompositionPresenter.displayedGapRefreshes()));
    if (m_CompositionOverlapRenderSetup) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Composition decode overlap: %llu setup stages while decode was pending (%llu us total)",
                    static_cast<unsigned long long>(m_OverlappedRenderSetups),
                    static_cast<unsigned long long>(m_OverlappedRenderSetupUs));
    }

    // The VRR worker may be cancelled after preparation but before Present.
    // Release the retained presentation lock before destroying it or any
    // back-buffer objects.
    cancelFrame();
    closeVrrRasterSource();
    SDL_DestroyMutex(m_PresentationLock);
    SDL_DestroyMutex(m_ContextLock);

    m_VideoVertexBuffer.Reset();
    for (auto& shader : m_VideoPixelShaders) {
        shader.Reset();
    }

    for (auto& textureSrvs : m_VideoTextureResourceViews) {
        for (auto& srv : textureSrvs) {
            srv.Reset();
        }
    }

    m_VideoTexture.Reset();

    for (auto& buffer : m_OverlayVertexBuffers) {
        buffer.Reset();
    }

    for (auto& srv : m_OverlayTextureResourceViews) {
        srv.Reset();
    }

    for (auto& texture : m_OverlayTextures) {
        texture.Reset();
    }

    if (m_RepairMarginUs)
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "FSR Frame Smoothing: %u reconstructed pictures", m_RepairPasses);
    m_Repair = {};
    m_OverlayPixelShader.Reset();

    m_OverlayBlendState.Reset();
    m_VideoBlendState.Reset();

    // The watcher holds its own reference to the decode fence.
    stopDecodeCompletionWatch();

    m_DecodeD2RFence.Reset();
    m_DecodeR2DFence.Reset();
    m_RenderD2RFence.Reset();
    m_RenderR2DFence.Reset();

    m_PyroWaveSurfaces.reset();

    m_VrrPresentReadyFence.Reset();
    if (m_VrrPresentReadyFenceEvent != nullptr) {
        CloseHandle(m_VrrPresentReadyFenceEvent);
        m_VrrPresentReadyFenceEvent = nullptr;
    }
    if (m_VrrDecodeReadyEvent != nullptr) {
        CloseHandle(m_VrrDecodeReadyEvent);
        m_VrrDecodeReadyEvent = nullptr;
    }

    m_RenderTargetView.Reset();
    m_CompositionPresenter.reset();
    m_SwapChain.Reset();

    m_RenderSharedTextureArray.Reset();

    av_buffer_unref(&m_HwDeviceContext);
    m_DecodeDevice.Reset();
    m_DecodeDeviceContext.Reset();

    // Force destruction of the swapchain immediately
    if (m_RenderDeviceContext != nullptr) {
        m_RenderDeviceContext->ClearState();
        m_RenderDeviceContext->Flush();
    }

    m_RenderDevice.Reset();
    m_RenderDeviceContext.Reset();
    m_Factory.Reset();
}

bool D3D11VARenderer::createSharedFencePair(UINT64 initialValue, ID3D11Device5* dev1, ID3D11Device5* dev2, ComPtr<ID3D11Fence>& dev1Fence, ComPtr<ID3D11Fence>& dev2Fence)
{
    HRESULT hr;
    D3D11_FENCE_FLAG flags;

    flags = D3D11_FENCE_FLAG_SHARED;
    if (m_FenceType == SupportedFenceType::NonMonitored) {
        flags |= D3D11_FENCE_FLAG_NON_MONITORED;
    }

    hr = dev1->CreateFence(initialValue, flags, IID_PPV_ARGS(&dev1Fence));
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device5::CreateFence() failed: %x",
                     hr);
        return false;
    }

    HANDLE fenceHandle;
    hr = dev1Fence->CreateSharedHandle(nullptr, GENERIC_ALL, nullptr, &fenceHandle);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Fence::CreateSharedHandle() failed: %x",
                     hr);
        dev1Fence.Reset();
        return false;
    }

    hr = dev2->OpenSharedFence(fenceHandle, IID_PPV_ARGS(&dev2Fence));
    CloseHandle(fenceHandle);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device5::OpenSharedFence() failed: %x",
                     hr);
        dev1Fence.Reset();
        return false;
    }

    return true;
}

bool D3D11VARenderer::setupSharedDevice(IDXGIAdapter1* adapter)
{
    const D3D_FEATURE_LEVEL supportedFeatureLevels[] = { D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0 };
    D3D_FEATURE_LEVEL featureLevel;
    HRESULT hr;
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> deviceContext;
    bool success = false;

    // We don't support cross-device sharing without fences
    if (m_FenceType == SupportedFenceType::None) {
        return false;
    }

    // If we're going to use separate devices for decoding and rendering, create the decoding device
    hr = D3D11CreateDevice(adapter,
                           D3D_DRIVER_TYPE_UNKNOWN,
                           nullptr,
                           D3D11_CREATE_DEVICE_VIDEO_SUPPORT
                               | (m_DebugLayer ? D3D11_CREATE_DEVICE_DEBUG : 0),
                           supportedFeatureLevels,
                           ARRAYSIZE(supportedFeatureLevels),
                           D3D11_SDK_VERSION,
                           &device,
                           &featureLevel,
                           &deviceContext);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11CreateDevice() failed: %x",
                     hr);
        return false;
    }

    hr = device.As(&m_DecodeDevice);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::QueryInterface(ID3D11Device1) failed: %x",
                     hr);
        goto Exit;
    }

    hr = deviceContext.As(&m_DecodeDeviceContext);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11DeviceContext::QueryInterface(ID3D11DeviceContext1) failed: %x",
                     hr);
        goto Exit;
    }

    // Create our decode->render fence
    m_D2RFenceValue = 1;
    if (!createSharedFencePair(0, m_DecodeDevice.Get(), m_RenderDevice.Get(), m_DecodeD2RFence, m_RenderD2RFence)) {
        goto Exit;
    }

    // Create our render->decode fence
    m_R2DFenceValue = 1;
    if (!createSharedFencePair(0, m_DecodeDevice.Get(), m_RenderDevice.Get(), m_DecodeR2DFence, m_RenderR2DFence)) {
        goto Exit;
    }

    success = true;
Exit:
    if (!success) {
        m_DecodeD2RFence.Reset();
        m_RenderD2RFence.Reset();
        m_DecodeR2DFence.Reset();
        m_RenderR2DFence.Reset();
        m_DecodeDevice.Reset();
    }

    return success;
}

bool D3D11VARenderer::createDeviceByAdapterIndex(int adapterIndex, bool* adapterNotFound)
{
    const D3D_FEATURE_LEVEL supportedFeatureLevels[] = { D3D_FEATURE_LEVEL_11_1, D3D_FEATURE_LEVEL_11_0 };
    const bool tryComposition = m_CompositionRequested;
    bool success = false;
    ComPtr<IDXGIAdapter1> adapter;
    DXGI_ADAPTER_DESC1 adapterDesc;
    D3D_FEATURE_LEVEL featureLevel;
    HRESULT hr;
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> deviceContext;

    SDL_assert(!m_RenderDevice);
    SDL_assert(!m_RenderDeviceContext);
    SDL_assert(!m_DecodeDevice);
    SDL_assert(!m_DecodeDeviceContext);

    hr = m_Factory->EnumAdapters1(adapterIndex, &adapter);
    if (hr == DXGI_ERROR_NOT_FOUND) {
        // Expected at the end of enumeration
        goto Exit;
    }
    else if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "IDXGIFactory::EnumAdapters1() failed: %x",
                     hr);
        goto Exit;
    }

    hr = adapter->GetDesc1(&adapterDesc);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "IDXGIAdapter::GetDesc() failed: %x",
                     hr);
        goto Exit;
    }

    if (adapterDesc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) {
        // Skip the WARP device. We know it will fail.
        goto Exit;
    }

    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Detected GPU %d: %S (%x:%x)",
                adapterIndex,
                adapterDesc.Description,
                adapterDesc.VendorId,
                adapterDesc.DeviceId);

    hr = D3D11CreateDevice(adapter.Get(),
                           D3D_DRIVER_TYPE_UNKNOWN,
                           nullptr,
                           D3D11_CREATE_DEVICE_VIDEO_SUPPORT
                               | (tryComposition ? D3D11CompositionPresenter::DeviceFlags : 0)
                               | (m_DebugLayer ? D3D11_CREATE_DEVICE_DEBUG : 0),
                           supportedFeatureLevels,
                           ARRAYSIZE(supportedFeatureLevels),
                           D3D11_SDK_VERSION,
                           &device,
                           &featureLevel,
                           &deviceContext);
    if (tryComposition && (FAILED(hr) || !D3D11CompositionPresenter::deviceSupported(device.Get()))) {
        // A Windows 11 version alone does not establish driver support. The
        // legacy device should retain its normal driver threading policy.
        deviceContext.Reset();
        device.Reset();
        hr = D3D11CreateDevice(adapter.Get(), D3D_DRIVER_TYPE_UNKNOWN, nullptr,
                              D3D11_CREATE_DEVICE_VIDEO_SUPPORT | (m_DebugLayer ? D3D11_CREATE_DEVICE_DEBUG : 0),
                              supportedFeatureLevels, ARRAYSIZE(supportedFeatureLevels), D3D11_SDK_VERSION,
                              &device, &featureLevel, &deviceContext);
    }
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11CreateDevice() failed: %x",
                     hr);
        goto Exit;
    }
    else if (adapterDesc.VendorId == 0x8086 && featureLevel <= D3D_FEATURE_LEVEL_11_0 && !qEnvironmentVariableIntValue("D3D11VA_ENABLED")) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Avoiding D3D11VA on old pre-FL11.1 Intel GPU. Set D3D11VA_ENABLED=1 to override.");
        goto Exit;
    }
    else if (featureLevel >= D3D_FEATURE_LEVEL_11_0) {
        // Remember that we found a non-software D3D11 devices with support for
        // feature level 11.0 or later (Fermi, Terascale 2, or Ivy Bridge and later)
        m_DevicesWithFL11Support++;
    }

    hr = device.As(&m_RenderDevice);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::QueryInterface(ID3D11Device1) failed: %x",
                     hr);
        goto Exit;
    }

    hr = deviceContext.As(&m_RenderDeviceContext);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11DeviceContext::QueryInterface(ID3D11DeviceContext1) failed: %x",
                     hr);
        goto Exit;
    }

    // Check which fence types are supported by this GPU
    {
        m_FenceType = SupportedFenceType::None;

        ComPtr<IDXGIAdapter4> adapter4;
        if (SUCCEEDED(adapter.As(&adapter4))) {
            DXGI_ADAPTER_DESC3 desc3;
            if (SUCCEEDED(adapter4->GetDesc3(&desc3))) {
                if (desc3.Flags & DXGI_ADAPTER_FLAG3_SUPPORT_MONITORED_FENCES) {
                    // Monitored fences must be used when they are supported
                    m_FenceType = SupportedFenceType::Monitored;
                }
                else if (desc3.Flags & DXGI_ADAPTER_FLAG3_SUPPORT_NON_MONITORED_FENCES) {
                    // Non-monitored fences must only be used when monitored fences are unsupported
                    m_FenceType = SupportedFenceType::NonMonitored;
                }
            }
        }
    }

    if (isPyroWave()) {
        // PyroWave decodes in Vulkan into textures owned by this device, and
        // the two APIs synchronize through shared monitored fences.
        if (m_FenceType != SupportedFenceType::Monitored || featureLevel < D3D_FEATURE_LEVEL_11_0) {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "PyroWave needs monitored D3D11 fences on this GPU");
            goto Exit;
        }

        m_DecodeDevice = m_RenderDevice;
        m_DecodeDeviceContext = m_RenderDeviceContext;
        m_BindDecoderOutputTextures = false;
        m_DevicesWithCodecSupport++;
        m_RenderAdapterIndex = adapterIndex;
        m_RenderAdapterLuid = adapterDesc.AdapterLuid;
        m_VrrRenderAdapterLuidValid = true;
        m_VrrRenderAdapterLuid = packLuid(adapterDesc.AdapterLuid);
        success = true;
        goto Exit;
    }

    bool separateDevices;
    if (Utils::getEnvironmentVariableOverride("D3D11VA_FORCE_SEPARATE_DEVICES", &separateDevices)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Using D3D11VA_FORCE_SEPARATE_DEVICES to override default logic");
    }
    else {
        D3D11_FEATURE_DATA_D3D11_OPTIONS d3d11Options;

        // Check if cross-device sharing works for YUV textures and fences are supported
        hr = m_RenderDevice->CheckFeatureSupport(D3D11_FEATURE_D3D11_OPTIONS, &d3d11Options, sizeof(d3d11Options));
        separateDevices = SUCCEEDED(hr) && d3d11Options.ExtendedResourceSharing && m_FenceType != SupportedFenceType::None;

        if (separateDevices) {
            // The Radon HD 5570 GPU drivers deadlock when decoding into shared texture arrays, so let's
            // limit usage of separate devices to FL 11.1+ GPUs to try to exclude old GPU drivers. We'll
            // exempt Intel GPUs because those have been confirmed to work properly (and the extra fence
            // that this device separation uses acts as a workaround for a bug in their old drivers where
            // they don't properly synchronize between decoder output usage and SRV usage).
            if (featureLevel < D3D_FEATURE_LEVEL_11_1 && adapterDesc.VendorId != 0x8086) {
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Avoiding texture sharing for old pre-FL11.1 GPU");
                separateDevices = false;
            }
            else if (adapterDesc.VendorId == 0x1ED5 || // Moore Threads (texture is all zero/green)
                     adapterDesc.VendorId == 0x4D4F4351) { // Qualcomm (decoding is unstable/slow on QC710)
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                            "Avoiding texture sharing on known broken GPU vendor");
                separateDevices = false;
            }
        }
    }

    // If we're going to use separate devices for decoding and rendering, create the decoding device
    if (!separateDevices || !setupSharedDevice(adapter.Get())) {
        m_DecodeDevice = m_RenderDevice;
        m_DecodeDeviceContext = m_RenderDeviceContext;
        separateDevices = false;
    }

    if (Utils::getEnvironmentVariableOverride("D3D11VA_FORCE_BIND", &m_BindDecoderOutputTextures)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Using D3D11VA_FORCE_BIND to override default bind/copy logic");
    }
    else {
        // Preserve existing Intel/separate-device binding; avoid the extra
        // full-frame copy on eligible single-device streams only at 4K+.
        m_BindDecoderOutputTextures = d3d11ShouldBindDecoderOutputTextures(
            adapterDesc.VendorId == 0x8086, separateDevices,
            m_FenceType != SupportedFenceType::None ||
                featureLevel >= D3D_FEATURE_LEVEL_11_1,
            m_DecoderParams.width, m_DecoderParams.height);
    }

    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Decoder texture access: %s (fence: %s)",
                m_BindDecoderOutputTextures ? "bind" : "copy",
                m_FenceType == SupportedFenceType::Monitored ? "monitored" :
                    (m_FenceType == SupportedFenceType::NonMonitored ? "non-monitored" : "unsupported"));

    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Using %s device for decoding and rendering",
                separateDevices ? "separate" : "shared");

    if (!checkDecoderSupport(adapter.Get())) {
        goto Exit;
    }
    else {
        // Remember that we found a device with support for decoding this codec
        m_DevicesWithCodecSupport++;
    }

    m_RenderAdapterIndex = adapterIndex;
    m_VrrRenderAdapterLuidValid = true;
    m_VrrRenderAdapterLuid = packLuid(adapterDesc.AdapterLuid);
    success = true;

Exit:
    if (adapterNotFound != nullptr) {
        *adapterNotFound = !adapter;
    }
    if (!success) {
        m_RenderDeviceContext.Reset();
        m_RenderDevice.Reset();
        m_DecodeDeviceContext.Reset();
        m_DecodeDevice.Reset();
    }
    return success;
}

bool D3D11VARenderer::initialize(PDECODER_PARAMETERS params)
{
    int outputIndex;
    HRESULT hr;

    m_DecoderParams = *params;

    if (qgetenv("D3D11VA_ENABLED") == "0") {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11VA is disabled by environment variable");
        return false;
    }

    if (Utils::getEnvironmentVariableOverride("D3D11VA_DEBUG_LAYER", &m_DebugLayer)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Using D3D11VA_DEBUG_LAYER to override default debug layer behavior");
    }
    else {
#ifdef QT_DEBUG
        m_DebugLayer = true;
#else
        m_DebugLayer = false;
#endif
    }

    // Check if Graphics Tools are installed
    if (m_DebugLayer) {
        HMODULE dxgiDebug = LoadLibraryExW(L"DXGIDebug.dll", 0, LOAD_LIBRARY_SEARCH_SYSTEM32);
        if (dxgiDebug) {
            FreeLibrary(dxgiDebug);
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "DXGI/D3D11 debug layer unavailable. Enable 'Graphics Tools' optional feature!");
            m_DebugLayer = false;
        }
    }

    if (!SDL_DXGIGetOutputInfo(SDL_GetWindowDisplayIndex(params->window),
                               &m_AdapterIndex, &outputIndex)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "SDL_DXGIGetOutputInfo() failed: %s",
                     SDL_GetError());
        return false;
    }
    hr = CreateDXGIFactory2(
        m_DebugLayer ? DXGI_CREATE_FACTORY_DEBUG : 0,
        __uuidof(IDXGIFactory5),
        (void**)&m_Factory);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "CreateDXGIFactory() failed: %x",
                     hr);
        return false;
    }

    BOOL supportsTearing = FALSE;
    const bool preferTearing = !params->enableVsync && SUCCEEDED(m_Factory->CheckFeatureSupport(
        DXGI_FEATURE_PRESENT_ALLOW_TEARING, &supportsTearing, sizeof(supportsTearing))) && supportsTearing;
    const QByteArray compositionOverride = qgetenv("MOONLIGHT_VRR_COMPOSITION");
    m_CompositionRequested = (params->enableVrr && params->vrrDisplay && params->enableVsync ?
        DxgiWaitable::vrrCompositionRequested(params->frameRate, params->vrrDisplayRefreshHz,
                                              compositionOverride.constData()) :
        DxgiWaitable::compositionRequested(params->enableVrr, params->ultraLowLatencyVrr,
                                           preferTearing, compositionOverride.constData())) &&
        D3D11CompositionPresenter::runtimeSupported();

    // First try the adapter corresponding to the display where our window resides.
    // This will let us avoid a copy if the display GPU has the required decoder.
    if (!createDeviceByAdapterIndex(m_AdapterIndex)) {
        // If that didn't work, we'll try all GPUs in order until we find one
        // or run out of GPUs (DXGI_ERROR_NOT_FOUND from EnumAdapters())
        bool adapterNotFound = false;
        for (int i = 0; !adapterNotFound; i++) {
            if (i == m_AdapterIndex) {
                // Don't try the same GPU again
                continue;
            }

            if (createDeviceByAdapterIndex(i, &adapterNotFound)) {
                // This GPU worked! Continue initialization.
                break;
            }
        }

        if (adapterNotFound) {
            SDL_assert(!m_RenderDevice);
            SDL_assert(!m_RenderDeviceContext);
            return false;
        }
    }

    DXGI_SWAP_CHAIN_DESC1 swapChainDesc = {};
    swapChainDesc.Stereo = FALSE;
    swapChainDesc.SampleDesc.Count = 1;
    swapChainDesc.SampleDesc.Quality = 0;
    swapChainDesc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    swapChainDesc.Scaling = DXGI_SCALING_STRETCH;
    swapChainDesc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    swapChainDesc.AlphaMode = DXGI_ALPHA_MODE_UNSPECIFIED;
    swapChainDesc.Flags = 0;

    // 3 front buffers (default GetMaximumFrameLatency() count)
    // + 1 back buffer
    // + 1 extra for DWM to hold on to for DirectFlip
    //
    // Even though we allocate 3 front buffers for pre-rendered frames,
    // they won't actually increase presentation latency because we
    // always use SyncInterval 0 which replaces the last one.
    //
    // IDXGIDevice1 has a SetMaximumFrameLatency() function, but counter-
    // intuitively we must avoid it to reduce latency. If we set our max
    // frame latency to 1 on thedevice, our SyncInterval 0 Present() calls
    // will block on DWM (acting like SyncInterval 1) rather than doing
    // the non-blocking present we expect.
    //
    // NB: 3 total buffers seems sufficient on NVIDIA hardware but
    // causes performance issues (buffer starvation) on AMD GPUs.
    swapChainDesc.BufferCount = 3 + 1 + 1;

    // Use the current window size as the swapchain size
    SDL_GetWindowSize(params->window, (int*)&swapChainDesc.Width, (int*)&swapChainDesc.Height);

    m_DisplayWidth = swapChainDesc.Width;
    m_DisplayHeight = swapChainDesc.Height;

    if (params->videoFormat & VIDEO_FORMAT_MASK_10BIT) {
        swapChainDesc.Format = DXGI_FORMAT_R10G10B10A2_UNORM;
    }
    else {
        swapChainDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    }

    initializeVrrPresentationState(params->window, &swapChainDesc);

    // DXVA2 may let us take over for FSE V-sync off cases. However, if we don't have DXGI_FEATURE_PRESENT_ALLOW_TEARING
    // then we should not attempt to do this unless there's no other option (HDR, DXVA2 failed in pass 1, etc).
    if (!isPyroWave() && !m_AllowTearing && !params->enableVsync && m_DecoderSelectionPass == 0 && !(params->videoFormat & VIDEO_FORMAT_MASK_10BIT) &&
            (SDL_GetWindowFlags(params->window) & SDL_WINDOW_FULLSCREEN_DESKTOP) == SDL_WINDOW_FULLSCREEN) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Defaulting to DXVA2 for FSE without DXGI_FEATURE_PRESENT_ALLOW_TEARING support");
        return false;
    }

    SDL_SysWMinfo info;
    SDL_VERSION(&info.version);
    SDL_GetWindowWMInfo(params->window, &info);
    SDL_assert(info.subsystem == SDL_SYSWM_WINDOWS);

    // Always use windowed or borderless windowed mode.. SDL does mode-setting for us in
    // full-screen exclusive mode (SDL_WINDOW_FULLSCREEN), so this actually works out okay.
    // Composition qualification needs the created HWND chain's actual output.
    // Provision its DXGI fallback here, then choose admission after setup.
    bool createWaitable = DxgiWaitable::eligible(params->enableVrr, params->enableVsync, params->testOnly) &&
                          m_VrrFallbackReason == VrrFallbackReason::NoFallback;
    for (;;) {
        if (createWaitable)
            swapChainDesc.Flags |= DXGI_SWAP_CHAIN_FLAG_FRAME_LATENCY_WAITABLE_OBJECT;
        else
            swapChainDesc.Flags &= ~DXGI_SWAP_CHAIN_FLAG_FRAME_LATENCY_WAITABLE_OBJECT;
        ComPtr<IDXGISwapChain1> swapChain;
        hr = m_Factory->CreateSwapChainForHwnd(m_RenderDevice.Get(),
            info.info.win.window, &swapChainDesc, nullptr, nullptr, &swapChain);
        if (SUCCEEDED(hr)) hr = swapChain.As(&m_SwapChain);
        if (SUCCEEDED(hr) && createWaitable) {
            hr = m_SwapChain->SetMaximumFrameLatency(DxgiWaitable::MaximumFrameLatency);
            if (SUCCEEDED(hr)) {
                m_DxgiFrameLatencyHandle.Attach(m_SwapChain->GetFrameLatencyWaitableObject());
                if (!m_DxgiFrameLatencyHandle.IsValid()) hr = E_FAIL;
            }
        }
        if (SUCCEEDED(hr)) break;
        if (!createWaitable) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION, "DXGI swapchain initialization failed: %x", hr);
            return false;
        }
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
            "DXGI waitable pacing unavailable (%x); using normal DXGI pacing", hr);
        createWaitable = false;
        m_DxgiFrameLatencyHandle.Close();
        m_SwapChain.Reset();
        swapChain.Reset();
        // No swapchain-dependent resources exist yet. Flush deferred D3D11
        // destruction before creating another flip chain for the same HWND.
        m_RenderDeviceContext->Flush();
    }

    // Disable Alt+Enter, PrintScreen, and window message snooping. This makes
    // it safe to run the renderer on a separate rendering thread rather than
    // requiring the main (message loop) thread.
    hr = m_Factory->MakeWindowAssociation(info.info.win.window, DXGI_MWA_NO_WINDOW_CHANGES);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "IDXGIFactory::MakeWindowAssociation() failed: %x",
                     hr);
        return false;
    }

    // Query the created swapchain rather than trusting the requested
    // descriptor. Driver/runtime normalization and fullscreen state are part
    // of the capability evidence and must be settled before VRR starts.
    refreshVrrDisplayState();
    if (createWaitable && m_VrrFallbackReason != VrrFallbackReason::NoFallback) {
        // The actual descriptor/output can reject VRR after creation. Preserve
        // fixed-path queue behavior even though the creation flag is immutable.
        if (FAILED(m_SwapChain->SetMaximumFrameLatency(3))) return false;
        createWaitable = false;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "DXGI waitable pacing disabled: output did not qualify for VRR");
    }

    if (m_CompositionRequested &&
            m_VrrFallbackReason == VrrFallbackReason::NoFallback && m_VrrDisplayTiming.pathValid) {
        LUID adapter = {};
        adapter.LowPart = static_cast<DWORD>(m_VrrDisplayTiming.sourceAdapterLuid);
        adapter.HighPart = static_cast<LONG>(m_VrrDisplayTiming.sourceAdapterLuid >> 32);
        const HRESULT compositionResult = m_CompositionPresenter.initialize(
            m_RenderDevice.Get(), info.info.win.window, swapChainDesc.Width, swapChainDesc.Height,
            swapChainDesc.Format, adapter, m_VrrDisplayTiming.sourceId);
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Windows presentation timing: %s (result: %x)",
                    SUCCEEDED(compositionResult) ? "composition manager active" : "DXGI estimate fallback",
                    compositionResult);
    }

    if (m_CompositionPresenter.active() &&
            qgetenv("MOONLIGHT_VRR_COMPOSITION_EARLY_ENQUEUE") == "1") {
        // The post-enqueue drain holds the presentation lock. Keep it off
        // shared-device FFmpeg decode, which also takes this lock. PyroWave
        // decodes on an independent Vulkan queue. Its D3D11 device alias
        // does not share FFmpeg's immediate-context lock with the decoder.
        m_CompositionQueueBeforeReady = isPyroWave() || m_DecodeDevice != m_RenderDevice;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Composition early enqueue: %s",
                    m_CompositionQueueBeforeReady ? "enabled" : "disabled for shared-device D3D11VA");
    }
    if (qgetenv("MOONLIGHT_VRR_COMPOSITION_OVERLAP_SETUP") == "1") {
        m_CompositionOverlapRenderSetup = m_CompositionQueueBeforeReady && isPyroWave() &&
            params->frameRate == 120 && params->vrrDisplayRefreshHz == 120;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Composition decode overlap: %s",
                    m_CompositionOverlapRenderSetup ? "enabled" :
                        "requires early enqueue with PyroWave at 120 FPS on a 120 Hz display");
    }

    m_DxgiWaitableActive = DxgiWaitable::useAdmission(createWaitable, m_CompositionPresenter.active());
    m_CompositionGapRefresh = m_CompositionOverlapRenderSetup &&
                              qgetenv("MOONLIGHT_VRR_COMPOSITION_GAP_REFRESH") == "1";
    if (m_CompositionGapRefresh)
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Composition gap refresh enabled");
    if (m_DecoderParams.enableVrr && m_VrrFallbackReason == VrrFallbackReason::NoFallback) {
        if (!m_CompositionPresenter.active()) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "DXGI selected: waitable=%d, maximum frame latency=%u",
                        m_DxgiWaitableActive, m_DxgiWaitableActive ? DxgiWaitable::MaximumFrameLatency : 0);
        }
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR backend enabled: refresh=%d Hz, presentation=%s",
                    m_DecoderParams.vrrDisplayRefreshHz,
                    m_CompositionPresenter.active() ? "composition (synchronized, native display events)" :
                        "DXGI (per-frame tearing/synchronized, estimated timing)");
    }

    if (isPyroWave()) {
        // The PyroWave decoder writes into these surfaces; FFmpeg is not involved.
        m_PyroWaveSurfaces = std::make_unique<D3D11PyroWaveSurfaces>();
        if (!m_PyroWaveSurfaces->initialize(m_RenderDevice.Get(), m_RenderAdapterLuid,
                                            params->width, params->height,
                                            (params->videoFormat & VIDEO_FORMAT_MASK_YUV444) != 0,
                                            (params->videoFormat & VIDEO_FORMAT_MASK_10BIT) != 0)) {
            m_PyroWaveSurfaces.reset();
            return false;
        }
    }
    else {
        m_HwDeviceContext = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_D3D11VA);
        if (!m_HwDeviceContext) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                        "Failed to allocate D3D11VA device context");
            return false;
        }

        AVHWDeviceContext* deviceContext = (AVHWDeviceContext*)m_HwDeviceContext->data;
        AVD3D11VADeviceContext* d3d11vaDeviceContext = (AVD3D11VADeviceContext*)deviceContext->hwctx;

        // FFmpeg will take ownership of these pointers, so we use CopyTo() to bump the ref count
        m_DecodeDevice.CopyTo(&d3d11vaDeviceContext->device);
        m_DecodeDeviceContext.CopyTo(&d3d11vaDeviceContext->device_context);

        // Set lock functions that we will use to synchronize with FFmpeg's usage of our device context
        d3d11vaDeviceContext->lock = lockContext;
        d3d11vaDeviceContext->unlock = unlockContext;
        d3d11vaDeviceContext->lock_ctx = this;

        int err = av_hwdevice_ctx_init(m_HwDeviceContext);
        if (err < 0) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "Failed to initialize D3D11VA device context: %d",
                         err);
            return false;
        }
    }

    if (!setupRenderingResources()) {
        return false;
    }

    if (params->fsrJudderRepair && !params->testOnly) {
        if (params->vrrDisplay && params->enableVsync && m_CompositionPresenter.active() &&
                m_Repair.initialize(m_RenderDevice.Get())) {
            m_RepairMarginUs = m_DisplayWidth > 1920 || m_DisplayHeight > 1080 ? 4000 : 2000;
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "FSR Frame Smoothing active on scheduled VRR");
        }
        else SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                         "FSR Frame Smoothing unavailable, using ordinary frame pacing");
    }

    return true;
}

bool D3D11VARenderer::prepareDecoderContext(AVCodecContext* context, AVDictionary**)
{
    context->hw_device_ctx = av_buffer_ref(m_HwDeviceContext);

    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Using D3D11VA accelerated renderer");

    return true;
}

bool D3D11VARenderer::prepareDecoderContextInGetFormat(AVCodecContext *context, AVPixelFormat pixelFormat)
{
    // Create a new hardware frames context suitable for decoding our specified format
    av_buffer_unref(&context->hw_frames_ctx);
    int err = avcodec_get_hw_frames_parameters(context, m_HwDeviceContext, pixelFormat, &context->hw_frames_ctx);
    if (err < 0) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "Failed to get hwframes context parameters: %d",
                     err);
        return false;
    }

    auto framesContext = (AVHWFramesContext*)context->hw_frames_ctx->data;
    auto d3d11vaFramesContext = (AVD3D11VAFramesContext*)framesContext->hwctx;

    // If we're binding output textures directly, we need to add the SRV bind flag
    if (m_BindDecoderOutputTextures) {
        d3d11vaFramesContext->BindFlags |= D3D11_BIND_SHADER_RESOURCE;
    }

    // If we're using separate decode and render devices, we need to create shared textures
    if (m_DecodeDevice != m_RenderDevice) {
        d3d11vaFramesContext->MiscFlags |= D3D11_RESOURCE_MISC_SHARED | D3D11_RESOURCE_MISC_SHARED_NTHANDLE;
    }

    // Mimic the logic in ff_decode_get_hw_frames_ctx() which adds an extra 3 frames
    if (framesContext->initial_pool_size) {
        framesContext->initial_pool_size += 3;
    }

    err = av_hwframe_ctx_init(context->hw_frames_ctx);
    if (err < 0) {
        av_buffer_unref(&context->hw_frames_ctx);
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "Failed initialize hwframes context: %d",
                     err);
        return false;
    }

    if (!setupFrameRenderingResources(framesContext)) {
        av_buffer_unref(&context->hw_frames_ctx);
        return false;
    }

    return true;
}

void D3D11VARenderer::renderFrame(AVFrame* frame)
{
    renderFrameWithCaptureTiming(frame, {});
}

void D3D11VARenderer::renderFrameWithCaptureTiming(AVFrame* frame, const CapturePresentObserver& observer)
{
    // Serialize with swapchain resizing. On a shared device this also
    // excludes FFmpeg's decoder from the common immediate context.
    lockPresentation();

    // Keep the existing fixed/unpaced behavior intact while sharing the same
    // preparation and final Present helpers used by the opt-in VRR backend.
    bool prepared = prepareFrameForPresent(frame);
    VrrPresentFeedback capture;
    HRESULT hr = prepared ?
        presentPreparedFrame({m_DecoderParams.enableVsync ? 1U : 0U, legacyPresentFlags()}, observer ? &capture : nullptr) : E_FAIL;

    unlockPresentation();

    if (observer) observer(capture);

    if (FAILED(hr)) {
        if (prepared) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "IDXGISwapChain::Present() failed: %x",
                         hr);
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "D3D11 frame preparation failed");
        }

        // The card may have been removed or crashed. Reset the decoder.
        queueRenderDeviceReset();
        return;
    }
}

void D3D11VARenderer::renderOverlay(Overlay::OverlayType type)
{
    if (!Session::get()->getOverlayManager().isOverlayEnabled(type)) {
        return;
    }

    // Reference these objects so they don't immediately go away if the
    // overlay update thread tries to release them. Updates only hold this
    // lock while swapping references, so contention must not hide the overlay.
    SDL_AtomicLock(&m_OverlayLock);
    ComPtr<ID3D11Texture2D> overlayTexture = m_OverlayTextures[type];
    ComPtr<ID3D11Buffer> overlayVertexBuffer = m_OverlayVertexBuffers[type];
    ComPtr<ID3D11ShaderResourceView> overlayTextureResourceView = m_OverlayTextureResourceViews[type];
    SDL_AtomicUnlock(&m_OverlayLock);

    if (!overlayTexture) {
        return;
    }

    // If there was a texture, there must also be a vertex buffer and SRV
    SDL_assert(overlayVertexBuffer);
    SDL_assert(overlayTextureResourceView);

    // Bind vertex buffer
    UINT stride = sizeof(VERTEX);
    UINT offset = 0;
    m_RenderDeviceContext->IASetVertexBuffers(0, 1, overlayVertexBuffer.GetAddressOf(), &stride, &offset);

    // Bind pixel shader and resources
    m_RenderDeviceContext->PSSetShader(m_OverlayPixelShader.Get(), nullptr, 0);
    m_RenderDeviceContext->PSSetShaderResources(0, 1, overlayTextureResourceView.GetAddressOf());

    // Draw the overlay with alpha blending
    m_RenderDeviceContext->OMSetBlendState(m_OverlayBlendState.Get(), nullptr, 0xffffffff);
    m_RenderDeviceContext->DrawIndexed(6, 0, 0);
    m_RenderDeviceContext->OMSetBlendState(m_VideoBlendState.Get(), nullptr, 0xffffffff);
}

void D3D11VARenderer::bindVideoVertexBuffer(bool frameChanged, AVFrame* frame)
{
    if (frameChanged || !m_VideoVertexBuffer) {
        // Scale video to the window size while preserving aspect ratio
        SDL_Rect src, dst;
        src.x = src.y = 0;
        src.w = frame->width;
        src.h = frame->height;
        dst.x = dst.y = 0;
        dst.w = m_DisplayWidth;
        dst.h = m_DisplayHeight;
        StreamUtils::scaleSourceToDestinationSurface(&src, &dst);

        // Convert screen space to normalized device coordinates
        SDL_FRect renderRect;
        StreamUtils::screenSpaceToNormalizedDeviceCoords(&dst, &renderRect, m_DisplayWidth, m_DisplayHeight);

        // Don't sample from the alignment padding area. PyroWave planes have
        // no padding and no FFmpeg frames context.
        float uMax = 1.0f;
        float vMax = 1.0f;
        if (frame->hw_frames_ctx != nullptr) {
            auto framesContext = (AVHWFramesContext*)frame->hw_frames_ctx->data;
            uMax = (float)frame->width / framesContext->width;
            vMax = (float)frame->height / framesContext->height;
        }

        VERTEX verts[] =
        {
            {renderRect.x, renderRect.y, 0, vMax},
            {renderRect.x, renderRect.y+renderRect.h, 0, 0},
            {renderRect.x+renderRect.w, renderRect.y, uMax, vMax},
            {renderRect.x+renderRect.w, renderRect.y+renderRect.h, uMax, 0},
        };

        D3D11_BUFFER_DESC vbDesc = {};
        vbDesc.ByteWidth = sizeof(verts);
        vbDesc.Usage = D3D11_USAGE_IMMUTABLE;
        vbDesc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        vbDesc.CPUAccessFlags = 0;
        vbDesc.MiscFlags = 0;
        vbDesc.StructureByteStride = sizeof(VERTEX);

        D3D11_SUBRESOURCE_DATA vbData = {};
        vbData.pSysMem = verts;

        HRESULT hr = m_RenderDevice->CreateBuffer(&vbDesc, &vbData, &m_VideoVertexBuffer);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateBuffer() failed: %x",
                         hr);
            return;
        }
    }

    // Bind video rendering vertex buffer
    UINT stride = sizeof(VERTEX);
    UINT offset = 0;
    m_RenderDeviceContext->IASetVertexBuffers(0, 1, m_VideoVertexBuffer.GetAddressOf(), &stride, &offset);
}

void D3D11VARenderer::bindColorConversion(bool frameChanged, AVFrame* frame)
{
    bool yuv444 = (m_DecoderParams.videoFormat & VIDEO_FORMAT_MASK_YUV444);

    // PyroWave planes are exactly the frame size; D3D11VA surfaces may be padded
    int textureWidth = frame->width;
    int textureHeight = frame->height;
    if (frame->hw_frames_ctx != nullptr) {
        auto framesContext = (AVHWFramesContext*)frame->hw_frames_ctx->data;
        textureWidth = framesContext->width;
        textureHeight = framesContext->height;
    }

    if (isPyroWave()) {
        // Separate Y, Cb and Cr planes at 4:2:0 or 4:4:4
        m_RenderDeviceContext->PSSetShader(m_VideoPixelShaders[PixelShaders::GENERIC_YUV_PLANAR].Get(), nullptr, 0);
    }
    else if (yuv444) {
        // We'll need to use one of the 4:4:4 shaders for this pixel format
        switch (m_TextureFormat)
        {
        case DXGI_FORMAT_AYUV:
            m_RenderDeviceContext->PSSetShader(m_VideoPixelShaders[PixelShaders::GENERIC_AYUV].Get(), nullptr, 0);
            break;
        case DXGI_FORMAT_Y410:
            m_RenderDeviceContext->PSSetShader(m_VideoPixelShaders[PixelShaders::GENERIC_Y410].Get(), nullptr, 0);
            break;
        default:
            SDL_assert(false);
        }
    }
    else {
        // We'll need to use the generic 4:2:0 shader for this colorspace and color range combo
        m_RenderDeviceContext->PSSetShader(m_VideoPixelShaders[PixelShaders::GENERIC_YUV_420].Get(), nullptr, 0);
    }

    // If nothing has changed since last frame, we're done
    if (!frameChanged) {
        return;
    }

    D3D11_BUFFER_DESC constDesc = {};
    constDesc.ByteWidth = sizeof(CSC_CONST_BUF);
    constDesc.Usage = D3D11_USAGE_IMMUTABLE;
    constDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    constDesc.CPUAccessFlags = 0;
    constDesc.MiscFlags = 0;

    CSC_CONST_BUF constBuf = {};
    std::array<float, 9> cscMatrix;
    std::array<float, 3> yuvOffsets;
    getFramePremultipliedCscConstants(frame, cscMatrix, yuvOffsets);

    std::copy(yuvOffsets.cbegin(), yuvOffsets.cend(), constBuf.offsets);

    // We need to adjust our CSC matrix to be column-major and with float3 vectors
    // padded with a float in between each of them to adhere to HLSL requirements.
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            constBuf.cscMatrix[i * 4 + j] = cscMatrix[j * 3 + i];
        }
    }

    std::array<float, 2> chromaOffset;
    getFrameChromaCositingOffsets(frame, chromaOffset);
    constBuf.chromaOffset[0] = chromaOffset[0] / textureWidth;
    constBuf.chromaOffset[1] = chromaOffset[1] / textureHeight;

    // Limit chroma texcoords to avoid sampling from alignment texels
    constBuf.chromaUVMax[0] = frame->width != textureWidth ?
                                  ((float)(frame->width - 1) / textureWidth) : 1.0f;
    constBuf.chromaUVMax[1] = frame->height != textureHeight ?
                                  ((float)(frame->height - 1) / textureHeight) : 1.0f;

    D3D11_SUBRESOURCE_DATA constData = {};
    constData.pSysMem = &constBuf;

    ComPtr<ID3D11Buffer> constantBuffer;
    HRESULT hr = m_RenderDevice->CreateBuffer(&constDesc, &constData, &constantBuffer);
    if (SUCCEEDED(hr)) {
        m_RenderDeviceContext->PSSetConstantBuffers(0, 1, constantBuffer.GetAddressOf());
    }
    else {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::CreateBuffer() failed: %x",
                     hr);
        return;
    }
}

uint64_t D3D11VARenderer::captureDecodeBoundary()
{
    if (m_DecodeDevice == m_RenderDevice ||
            m_DecodeDeviceContext == nullptr ||
            m_DecodeD2RFence == nullptr) {
        return 0;
    }

    // This runs at decoder output, before a successor can enqueue more decode
    // commands. Preserve that exact GPU boundary so rendering this frame does
    // not accidentally wait for every newer decode already in flight.
    lockContext(this);
    const UINT64 fenceValue = m_D2RFenceValue++;
    const HRESULT hr = m_DecodeDeviceContext->Signal(
        m_DecodeD2RFence.Get(), fenceValue);
    if (SUCCEEDED(hr)) {
        // Signal belongs to the decoder's immediate context. Flushing the
        // render context cannot dispatch it. Submit the boundary now so the
        // GPU-side render wait can progress without another compressed frame
        // arriving to flush decoder commands. Flush submits; it does not wait
        // for decode completion on the CPU.
        m_DecodeDeviceContext->Flush();
    }
    unlockContext(this);

    if (FAILED(hr)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR decode-boundary Signal() failed: %x", hr);
        return 0;
    }

    return fenceValue;
}

uint64_t D3D11VARenderer::waitForDecode(AVFrame* frame, uint64_t decodeBoundary)
{
    return observeDecodeReadiness(frame, decodeBoundary).waitUs;
}

VrrDecodeReadiness D3D11VARenderer::observeDecodeReadiness(AVFrame* frame, uint64_t decodeBoundary)
{
    if (auto* pyroWaveRef = PyroWaveFrameRef::fromFrame(frame)) {
        return waitForPyroWaveDecode(pyroWaveRef);
    }

    if (decodeBoundary == 0 || m_DecodeD2RFence == nullptr) {
        return {0, false, true};
    }

    const uint64_t startUs = LiGetMicroseconds();
    const auto completed = m_DecodeD2RFence->GetCompletedValue();
    if (completed == (std::numeric_limits<UINT64>::max)()) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "D3D11 VRR decode-ready fence reported device removal (target=%llu device=%x)",
            static_cast<unsigned long long>(decodeBoundary),
            m_DecodeDevice->GetDeviceRemovedReason());
        m_VrrPresentReadyAvailable = false;
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
        return {0, false, true};
    }
    if (completed >= decodeBoundary) {
        // Already finished: only the watcher knows when.
        return {0, true, true, D3D11DecodeCompletion::resolve(
            m_DecodeCompletionLog.completedUs(decodeBoundary), false, LiGetMicroseconds())};
    }

    // renderVideo() still queues an ID3D11DeviceContext4::Wait for this
    // boundary, which is the correctness mechanism. This CPU wait supplies
    // the decode-completion observation that production source mapping is
    // anchored to, as vaSyncSurface() does on Linux. Without it the mapping
    // falls back to decoder output, which precedes the hardware decode, and
    // the whole decode duration must fit inside the capped playout buffer.
    // Only a monitored fence reports GPU progress to the CPU.
    if (m_FenceType != SupportedFenceType::Monitored ||
            m_VrrDecodeReadyEvent == nullptr) {
        return {0, false, true};
    }

    // The decoder thread already signalled and flushed this value. Fence
    // completion needs neither immediate context, so take no context lock:
    // FFmpeg keeps submitting the next frame while this worker waits.
    const HRESULT eventResult = m_DecodeD2RFence->SetEventOnCompletion(
        decodeBoundary, m_VrrDecodeReadyEvent);
    DWORD lastEventResult = WAIT_TIMEOUT;
    const auto result = D3D11FenceWait::wait(decodeBoundary, LiGetMicroseconds,
        [&] { return m_DecodeD2RFence->GetCompletedValue(); },
        [&](unsigned timeoutMs) {
            if (FAILED(eventResult)) {
                Sleep(timeoutMs);
                return true;
            }
            lastEventResult = WaitForSingleObject(m_VrrDecodeReadyEvent, timeoutMs);
            return lastEventResult == WAIT_OBJECT_0 || lastEventResult == WAIT_TIMEOUT;
        });
    if (result.status != D3D11FenceWait::Status::Complete) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "D3D11 VRR decode-ready fence wait failed (target=%llu completed=%llu device=%x)",
            static_cast<unsigned long long>(decodeBoundary),
            static_cast<unsigned long long>(result.completedValue),
            m_DecodeDevice->GetDeviceRemovedReason());
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "D3D11 VRR decode-ready wait detail: stop=%s elapsed_us=%llu wait_calls=%u event_setup=%x event=%lu render_device=%x",
            D3D11FenceWait::stopReasonName(result.stopReason),
            static_cast<unsigned long long>(result.elapsedUs), result.waitCalls,
            eventResult, static_cast<unsigned long>(lastEventResult),
            m_RenderDevice->GetDeviceRemovedReason());
        m_VrrPresentReadyAvailable = false;
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
        return {0, false, true}; // Failure must never advertise GPU readiness.
    }
    // The decode finished during this wait. A wake on the fence's event is
    // the completion; the 1 ms polling fallback is not.
    const uint64_t nowUs = LiGetMicroseconds();
    return {nowUs - startUs, true, true, D3D11DecodeCompletion::resolve(
        m_DecodeCompletionLog.completedUs(decodeBoundary),
        SUCCEEDED(eventResult) && lastEventResult == WAIT_OBJECT_0, nowUs)};
}

void D3D11VARenderer::startDecodeCompletionWatch()
{
    if (m_DecodeCompletionThread.joinable() || m_DecodeD2RFence == nullptr ||
            m_FenceType != SupportedFenceType::Monitored) {
        return;
    }

    m_DecodeCompletionEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    m_DecodeCompletionStopEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (m_DecodeCompletionEvent == nullptr || m_DecodeCompletionStopEvent == nullptr) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR could not create the decode-completion watch events: %lu",
                    GetLastError());
        stopDecodeCompletionWatch();
        return;
    }

    // The thread owns a fence reference and copies of the handles, so it
    // touches no renderer state other than the log.
    m_DecodeCompletionThread = std::thread(
        [fence = m_DecodeD2RFence, completion = m_DecodeCompletionEvent,
         stop = m_DecodeCompletionStopEvent, log = &m_DecodeCompletionLog] {
            // It runs for microseconds per frame, and its wake latency is the
            // error of every timestamp it takes.
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
            const HANDLE handles[] = { stop, completion };
            D3D11DecodeCompletion::watch(*log, LiGetMicroseconds,
                [&] { return static_cast<uint64_t>(fence->GetCompletedValue()); },
                [&](uint64_t value) { return SUCCEEDED(fence->SetEventOnCompletion(value, completion)); },
                [&] { return WaitForMultipleObjects(2, handles, FALSE, INFINITE) == WAIT_OBJECT_0 + 1; });
        });
}

void D3D11VARenderer::stopDecodeCompletionWatch()
{
    if (m_DecodeCompletionThread.joinable()) {
        SetEvent(m_DecodeCompletionStopEvent);
        m_DecodeCompletionThread.join();
    }
    if (m_DecodeCompletionEvent != nullptr) {
        CloseHandle(m_DecodeCompletionEvent);
        m_DecodeCompletionEvent = nullptr;
    }
    if (m_DecodeCompletionStopEvent != nullptr) {
        CloseHandle(m_DecodeCompletionStopEvent);
        m_DecodeCompletionStopEvent = nullptr;
    }
    m_DecodeCompletionLog.clear();
}

void D3D11VARenderer::bindPyroWaveRenderState(AVFrame* frame)
{
    const bool frameChanged = hasFrameFormatChanged(frame);
    bindVideoVertexBuffer(frameChanged, frame);
    bindColorConversion(frameChanged, frame);
}

void D3D11VARenderer::prepareBeforeDecodeReady(AVFrame* frame)
{
    if (!m_CompositionOverlapRenderSetup) return;
    const auto* ref = PyroWaveFrameRef::fromFrame(frame);
    if (!ref || !ref->decodeFenceValue) return;

    lockPresentation();
    m_PyroWaveSetupFence = 0;
    auto* fence = m_PyroWaveSurfaces ? m_PyroWaveSurfaces->decodeFence() : nullptr;
    if (!m_VrrSuspended && m_CompositionPresenter.active() && fence &&
            fence->GetCompletedValue() < ref->decodeFenceValue) {
        const uint64_t startUs = LiGetMicroseconds();
        // Bind geometry, shader and color constants only. The draw and its
        // imported decode-fence wait stay with the usual frame preparation.
        bindPyroWaveRenderState(frame);
        m_PyroWaveSetupFence = ref->decodeFenceValue;
        ++m_OverlappedRenderSetups;
        m_OverlappedRenderSetupUs += LiGetMicroseconds() - startUs;
    }
    unlockPresentation();
}

bool D3D11VARenderer::renderPyroWaveVideo(AVFrame* frame, PyroWaveFrameRef* ref)
{
    const bool renderStateBound = m_PyroWaveSetupFence != 0 &&
        m_PyroWaveSetupFence == ref->decodeFenceValue && m_VideoVertexBuffer;
    m_PyroWaveSetupFence = 0;
    const auto* views = m_PyroWaveSurfaces ? m_PyroWaveSurfaces->planeViews(ref->surface) : nullptr;
    if (views == nullptr) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "PyroWave frame references unknown surface %d", ref->surface);
        return false;
    }

    // The GPU-side wait is the correctness mechanism; the CPU wait in
    // waitForDecode() only provides the VRR readiness observation.
    if (!m_PyroWaveSurfaces->waitForDecode(m_RenderDeviceContext.Get(), ref)) {
        if (m_DecoderParams.enableVrr) {
            m_VrrPresentReadyAvailable = false;
            m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        }
        queueRenderDeviceReset();
        return false;
    }

    if (!renderStateBound) bindPyroWaveRenderState(frame);

    ID3D11ShaderResourceView* frameSrvs[] = { (*views)[0].Get(), (*views)[1].Get(), (*views)[2].Get() };
    m_RenderDeviceContext->PSSetShaderResources(0, 3, frameSrvs);
    m_RenderDeviceContext->DrawIndexed(6, 0, 0);

    ID3D11ShaderResourceView* nullSrvs[3] = {};
    m_RenderDeviceContext->PSSetShaderResources(0, 3, nullSrvs);

    // Hand the surface back once this read retires on the GPU
    if (!m_PyroWaveSurfaces->signalRelease(m_RenderDeviceContext.Get(), ref)) {
        queueRenderDeviceReset();
        return false;
    }

    return true;
}

VrrDecodeReadiness D3D11VARenderer::waitForPyroWaveDecode(const PyroWaveFrameRef* ref)
{
    ID3D11Fence* fence = m_PyroWaveSurfaces ? m_PyroWaveSurfaces->decodeFence() : nullptr;
    if (fence == nullptr || m_VrrDecodeReadyEvent == nullptr) {
        return {0, false, true};
    }

    const uint64_t target = ref->decodeFenceValue;
    const uint64_t startUs = LiGetMicroseconds();
    const auto completed = fence->GetCompletedValue();
    if (completed == (std::numeric_limits<UINT64>::max)()) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "PyroWave decode fence reported device removal (target=%llu)",
                     static_cast<unsigned long long>(target));
        m_VrrPresentReadyAvailable = false;
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
        return {0, false, true};
    }
    if (completed >= target) {
        return {0, true, true};
    }

    // Vulkan signals this fence when the decode finishes; no D3D11 context
    // lock is involved.
    const HRESULT eventResult = fence->SetEventOnCompletion(target, m_VrrDecodeReadyEvent);
    const auto result = D3D11FenceWait::wait(target, LiGetMicroseconds,
        [&] { return fence->GetCompletedValue(); },
        [&](unsigned timeoutMs) {
            if (FAILED(eventResult)) {
                Sleep(timeoutMs);
                return true;
            }
            const DWORD waitResult = WaitForSingleObject(m_VrrDecodeReadyEvent, timeoutMs);
            return waitResult == WAIT_OBJECT_0 || waitResult == WAIT_TIMEOUT;
        });
    if (result.status != D3D11FenceWait::Status::Complete) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "PyroWave decode fence wait failed (target=%llu completed=%llu stop=%s elapsed_us=%llu)",
                     static_cast<unsigned long long>(target),
                     static_cast<unsigned long long>(result.completedValue),
                     D3D11FenceWait::stopReasonName(result.stopReason),
                     static_cast<unsigned long long>(result.elapsedUs));
        m_VrrPresentReadyAvailable = false;
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
        return {0, false, true}; // Failure must never advertise GPU readiness.
    }
    return {LiGetMicroseconds() - startUs, true, true};
}

IPyroWaveSurfacePool* D3D11VARenderer::getPyroWaveSurfacePool()
{
    return m_PyroWaveSurfaces.get();
}

bool D3D11VARenderer::renderVideo(AVFrame* frame, uint64_t decodeBoundary)
{
    if (auto* pyroWaveRef = PyroWaveFrameRef::fromFrame(frame)) {
        return renderPyroWaveVideo(frame, pyroWaveRef);
    }

    const auto failGpuSynchronization = [this]() {
        // The asynchronous VRR path has no CPU decode wait to fall back on.
        // Once an ordering primitive fails, presenting this frame could read
        // an unfinished decoder surface or let the decoder recycle a surface
        // still used by rendering. Force normal device recovery instead.
        if (m_DecoderParams.enableVrr) {
            m_VrrPresentReadyAvailable = false;
            m_VrrFallbackReason =
                VrrFallbackReason::AdaptivePresentationUnavailable;
            queueRenderDeviceReset();
        }
        return false;
    };

    // Insert a fence to force the render context to wait for the decode context to finish writing
    if (m_DecodeDevice != m_RenderDevice) {
        SDL_assert(m_DecodeD2RFence);
        SDL_assert(m_RenderD2RFence);

        if (decodeBoundary != 0) {
            // captureDecodeBoundary() inserted this signal before any later
            // frame could add decoder work. Wait for this frame only.
            const HRESULT hr = m_RenderDeviceContext->Wait(m_RenderD2RFence.Get(),
                                                           decodeBoundary);
            if (FAILED(hr)) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 decode-to-render Wait() failed: %x (target=%llu)",
                    hr, static_cast<unsigned long long>(decodeBoundary));
                return failGpuSynchronization();
            }
        }
        else {
            // Legacy rendering and a failed boundary capture retain the
            // conservative render-time signal. Only these decode-context calls
            // need FFmpeg's lock; separate-device presentation never holds it.
            lockContext(this);
            const UINT64 fenceValue = m_D2RFenceValue++;
            const HRESULT signalResult = m_DecodeDeviceContext->Signal(
                m_DecodeD2RFence.Get(), fenceValue);
            bool synchronized = false;
            if (SUCCEEDED(signalResult)) {
                // The fallback signal needs the same producer submission as
                // the exact per-frame boundary above, before the other device
                // can wait on it. This does not wait for the GPU to finish.
                m_DecodeDeviceContext->Flush();
                const HRESULT waitResult = m_RenderDeviceContext->Wait(
                    m_RenderD2RFence.Get(), fenceValue);
                if (FAILED(waitResult)) {
                    SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 decode-to-render Wait() failed: %x (target=%llu)",
                        waitResult, static_cast<unsigned long long>(fenceValue));
                }
                else {
                    synchronized = true;
                }
            }
            else {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 decode-to-render Signal() failed: %x (target=%llu)",
                    signalResult, static_cast<unsigned long long>(fenceValue));
            }
            unlockContext(this);
            if (!synchronized) {
                return failGpuSynchronization();
            }
        }
    }

    UINT srvIndex;
    if (m_BindDecoderOutputTextures) {
        // Our indexing logic depends on a direct mapping into m_VideoTextureResourceViews
        // based on the texture index provided by FFmpeg.
        srvIndex = (uintptr_t)frame->data[1];
        SDL_assert(srvIndex < m_VideoTextureResourceViews.size());
        if (srvIndex >= m_VideoTextureResourceViews.size()) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "Unexpected texture index: %u",
                         srvIndex);
            return false;
        }
    }
    else {
        // Copy this frame into our video texture
        m_RenderDeviceContext->CopySubresourceRegion1(m_VideoTexture.Get(), 0, 0, 0, 0,
                                                      m_RenderSharedTextureArray.Get(),
                                                      (int)(intptr_t)frame->data[1],
                                                      nullptr, D3D11_COPY_DISCARD);

        // SRV 0 is always mapped to the video texture
        srvIndex = 0;
    }

    bool frameChanged = hasFrameFormatChanged(frame);

    // Bind our vertex buffer
    bindVideoVertexBuffer(frameChanged, frame);

    // Bind our CSC shader (and constant buffer, if required)
    bindColorConversion(frameChanged, frame);

    // Bind SRVs for this frame
    ID3D11ShaderResourceView* frameSrvs[] = { m_VideoTextureResourceViews[srvIndex][0].Get(), m_VideoTextureResourceViews[srvIndex][1].Get() };
    m_RenderDeviceContext->PSSetShaderResources(0, 2, frameSrvs);

    // Draw the video
    m_RenderDeviceContext->DrawIndexed(6, 0, 0);

    // Unbind SRVs for this frame
    ID3D11ShaderResourceView* nullSrvs[2] = {};
    m_RenderDeviceContext->PSSetShaderResources(0, 2, nullSrvs);

    // Insert a fence to force the decode context to wait for the render context to finish reading
    if (m_DecodeDevice != m_RenderDevice) {
        SDL_assert(m_DecodeR2DFence);
        SDL_assert(m_RenderR2DFence);

        // Because Pacer keeps a reference to the current frame until the next frame is rendered,
        // we insert a wait for the previous frame's fence value rather than the current one.
        // This means the fence should generally not cause a pipeline bubble for the decoder
        // unless rendering is taking much longer than expected.
        const HRESULT signalResult = m_RenderDeviceContext->Signal(m_RenderR2DFence.Get(), m_R2DFenceValue);
        if (SUCCEEDED(signalResult)) {
            lockContext(this);
            SDL_assert(m_R2DFenceValue > 0);
            const HRESULT waitResult = m_DecodeDeviceContext->Wait(
                m_DecodeR2DFence.Get(), m_R2DFenceValue - 1);
            if (FAILED(waitResult)) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 render-to-decode Wait() failed: %x (target=%llu)",
                    waitResult, static_cast<unsigned long long>(m_R2DFenceValue - 1));
            }
            unlockContext(this);
            m_R2DFenceValue++;
            if (FAILED(waitResult)) {
                return failGpuSynchronization();
            }
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                "D3D11 render-to-decode Signal() failed: %x (target=%llu)",
                signalResult, static_cast<unsigned long long>(m_R2DFenceValue));
            return failGpuSynchronization();
        }
    }

    return true;
}

// This function must NOT use any DXGI or ID3D11DeviceContext methods
// since it can be called on an arbitrary thread!
void D3D11VARenderer::notifyOverlayUpdated(Overlay::OverlayType type)
{
    HRESULT hr;

    SDL_Surface* newSurface = Session::get()->getOverlayManager().getUpdatedOverlaySurface(type);
    bool overlayEnabled = Session::get()->getOverlayManager().isOverlayEnabled(type);
    if (newSurface == nullptr && overlayEnabled) {
        // The overlay is enabled and there is no new surface. Leave the old texture alone.
        return;
    }

    // Keep the published resources intact while building their replacement.
    // In particular, the 10 Hz graph updates must not leave frames with no
    // overlay during texture upload, or erase it if resource creation fails.
    ComPtr<ID3D11Texture2D> oldTexture;
    ComPtr<ID3D11Buffer> oldVertexBuffer;
    ComPtr<ID3D11ShaderResourceView> oldTextureResourceView;

    // If the overlay is disabled, we're done
    if (!overlayEnabled) {
        SDL_AtomicLock(&m_OverlayLock);
        oldTexture = std::move(m_OverlayTextures[type]);
        oldVertexBuffer = std::move(m_OverlayVertexBuffers[type]);
        oldTextureResourceView = std::move(m_OverlayTextureResourceViews[type]);
        SDL_AtomicUnlock(&m_OverlayLock);
        SDL_FreeSurface(newSurface);
        return;
    }

    // Create a texture with our pixel data
    SDL_assert(!SDL_MUSTLOCK(newSurface));
    SDL_assert(newSurface->format->format == SDL_PIXELFORMAT_ARGB8888);

    D3D11_TEXTURE2D_DESC texDesc = {};
    texDesc.Width = newSurface->w;
    texDesc.Height = newSurface->h;
    texDesc.MipLevels = 1;
    texDesc.ArraySize = 1;
    texDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    texDesc.SampleDesc.Count = 1;
    texDesc.SampleDesc.Quality = 0;
    texDesc.Usage = D3D11_USAGE_IMMUTABLE;
    texDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    texDesc.CPUAccessFlags = 0;
    texDesc.MiscFlags = 0;

    D3D11_SUBRESOURCE_DATA texData = {};
    texData.pSysMem = newSurface->pixels;
    texData.SysMemPitch = newSurface->pitch;

    ComPtr<ID3D11Texture2D> newTexture;
    hr = m_RenderDevice->CreateTexture2D(&texDesc, &texData, &newTexture);
    if (FAILED(hr)) {
        SDL_FreeSurface(newSurface);
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::CreateTexture2D() failed: %x",
                     hr);
        return;
    }

    ComPtr<ID3D11ShaderResourceView> newTextureResourceView;
    hr = m_RenderDevice->CreateShaderResourceView((ID3D11Resource*)newTexture.Get(), nullptr, &newTextureResourceView);
    if (FAILED(hr)) {
        SDL_FreeSurface(newSurface);
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::CreateShaderResourceView() failed: %x",
                     hr);
        return;
    }

    ComPtr<ID3D11Buffer> newVertexBuffer;
    if (!createOverlayVertexBuffer(type, newSurface->w, newSurface->h, newVertexBuffer)) {
        SDL_FreeSurface(newSurface);
        return;
    }

    // The surface is no longer required
    SDL_FreeSurface(newSurface);
    newSurface = nullptr;

    SDL_AtomicLock(&m_OverlayLock);
    // Retire the previous set outside the lock; COM destruction can call into
    // the driver. Publish the complete replacement as one consistent set.
    oldTexture = std::move(m_OverlayTextures[type]);
    oldVertexBuffer = std::move(m_OverlayVertexBuffers[type]);
    oldTextureResourceView = std::move(m_OverlayTextureResourceViews[type]);
    m_OverlayVertexBuffers[type] = std::move(newVertexBuffer);
    m_OverlayTextures[type] = std::move(newTexture);
    m_OverlayTextureResourceViews[type] = std::move(newTextureResourceView);
    SDL_AtomicUnlock(&m_OverlayLock);
}

bool D3D11VARenderer::createOverlayVertexBuffer(Overlay::OverlayType type, int width, int height, ComPtr<ID3D11Buffer>& newVertexBuffer)
{
    SDL_FRect renderRect = {};

    if (type == Overlay::OverlayStatusUpdate) {
        // Bottom Left
        renderRect.x = 0;
        renderRect.y = 0;
    }
    else if (type == Overlay::OverlayDebug) {
        // Top left
        renderRect.x = 0;
        renderRect.y = m_DisplayHeight - height;
    }

    renderRect.w = width;
    renderRect.h = height;

    // Convert screen space to normalized device coordinates
    StreamUtils::screenSpaceToNormalizedDeviceCoords(&renderRect, m_DisplayWidth, m_DisplayHeight);

    VERTEX verts[] =
    {
        {renderRect.x, renderRect.y, 0, 1},
        {renderRect.x, renderRect.y+renderRect.h, 0, 0},
        {renderRect.x+renderRect.w, renderRect.y, 1, 1},
        {renderRect.x+renderRect.w, renderRect.y+renderRect.h, 1, 0},
    };

    D3D11_BUFFER_DESC vbDesc = {};
    vbDesc.ByteWidth = sizeof(verts);
    vbDesc.Usage = D3D11_USAGE_IMMUTABLE;
    vbDesc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vbDesc.CPUAccessFlags = 0;
    vbDesc.MiscFlags = 0;
    vbDesc.StructureByteStride = sizeof(VERTEX);

    D3D11_SUBRESOURCE_DATA vbData = {};
    vbData.pSysMem = verts;

    HRESULT hr = m_RenderDevice->CreateBuffer(&vbDesc, &vbData, &newVertexBuffer);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::CreateBuffer() failed: %x",
                     hr);
        return false;
    }

    return true;
}

bool D3D11VARenderer::notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO stateInfo)
{
    interruptFrameWait(false);
    if (stateInfo->stateChangeFlags & WINDOW_STATE_CHANGE_DISPLAY) {
        if (m_CompositionPresenter.active()) {
            // Recreate the manager for the new output. Its statistics identity
            // and directly displayable allocations belong to the old output.
            return false;
        }
        int adapterIndex, outputIndex;
        if (!SDL_DXGIGetOutputInfo(stateInfo->displayIndex,
                                   &adapterIndex, &outputIndex)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "SDL_DXGIGetOutputInfo() failed: %s",
                         SDL_GetError());
            return false;
        }

        // If the window moved to a different GPU, recreate the renderer
        // to see if we can use that new GPU for decoding
        if (adapterIndex != m_AdapterIndex) {
            return false;
        }

        // If an adapter was added or removed, we can't trust that our
        // old indexes are still valid for comparison.
        if (!m_Factory->IsCurrent()) {
            return false;
        }

        // A same-GPU display move keeps this renderer alive. Serialize the
        // refreshed swapchain eligibility with VRR preparation and Present.
        lockPresentation();
        if (!retirePreparedVrrFrameForMutation()) {
            unlockPresentation();
            return false;
        }
        refreshVrrDisplayState();
        unlockPresentation();

        // We've handled this state change
        stateInfo->stateChangeFlags &= ~WINDOW_STATE_CHANGE_DISPLAY;
    }

    if (stateInfo->stateChangeFlags & WINDOW_STATE_CHANGE_SIZE) {
        // Resize our swapchain and reconstruct size-dependent resources

        DXGI_SWAP_CHAIN_DESC1 swapchainDesc;
        m_SwapChain->GetDesc1(&swapchainDesc);

        // Exclude concurrent rendering and presentation
        lockPresentation();

        if (!retirePreparedVrrFrameForMutation()) {
            unlockPresentation();
            return false;
        }

        m_DisplayWidth = stateInfo->width;
        m_DisplayHeight = stateInfo->height;

        // Release the video vertex buffer so we will upload a new one after resize
        m_PyroWaveSetupFence = 0;
        m_VideoVertexBuffer.Reset();

        // Create new vertex buffers for active overlays
        SDL_AtomicLock(&m_OverlayLock);
        for (size_t i = 0; i < m_OverlayVertexBuffers.size(); i++) {
            if (!m_OverlayTextures[i]) {
                continue;
            }

            D3D11_TEXTURE2D_DESC textureDesc;
            m_OverlayTextures[i]->GetDesc(&textureDesc);
            createOverlayVertexBuffer((Overlay::OverlayType)i, textureDesc.Width, textureDesc.Height, m_OverlayVertexBuffers[i]);
        }
        SDL_AtomicUnlock(&m_OverlayLock);

        // We must release all references to the back buffer
        m_RenderTargetView.Reset();
        m_RenderDeviceContext->Flush();

        HRESULT hr = m_SwapChain->ResizeBuffers(0, stateInfo->width, stateInfo->height, DXGI_FORMAT_UNKNOWN, swapchainDesc.Flags);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "IDXGISwapChain::ResizeBuffers() failed: %x",
                         hr);
            unlockPresentation();
            return false;
        }

        if (m_CompositionPresenter.active()) {
            hr = m_CompositionPresenter.resize(stateInfo->width, stateInfo->height, swapchainDesc.Format);
            if (FAILED(hr)) {
                unlockPresentation();
                return false;
            }
        }

        // Reset swapchain-dependent resources (RTV, viewport, etc)
        if (!setupSwapchainDependentResources()) {
            unlockPresentation();
            return false;
        }

        // A same-monitor mode switch can arrive only as SIZE_CHANGED while
        // retaining the same rounded refresh rate. Refresh the physical
        // DisplayConfig signal and D3DKMT source after ResizeBuffers so a
        // trace cannot silently carry the old active/total geometry into the
        // new mode.
        refreshVrrDisplayState();

        unlockPresentation();

        // We've handled this state change
        stateInfo->stateChangeFlags &= ~WINDOW_STATE_CHANGE_SIZE;
    }

    // Check if we've handled all state changes
    return stateInfo->stateChangeFlags == 0;
}

bool D3D11VARenderer::checkDecoderSupport(IDXGIAdapter* adapter)
{
    HRESULT hr;
    Microsoft::WRL::ComPtr<ID3D11VideoDevice> videoDevice;

    DXGI_ADAPTER_DESC adapterDesc;
    hr = adapter->GetDesc(&adapterDesc);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "IDXGIAdapter::GetDesc() failed: %x",
                     hr);
        return false;
    }

    // Derive a ID3D11VideoDevice from our ID3D11Device.
    hr = m_RenderDevice.As(&videoDevice);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::QueryInterface(ID3D11VideoDevice) failed: %x",
                     hr);
        return false;
    }

    // Check if the format is supported by this decoder
    BOOL supported;
    switch (m_DecoderParams.videoFormat)
    {
    case VIDEO_FORMAT_H264:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_H264_VLD_NOFGT, DXGI_FORMAT_NV12, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support H.264 decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support H.264 decoding to NV12 format");
            return false;
        }
        break;

    case VIDEO_FORMAT_H264_HIGH8_444:
        // Unsupported by DXVA
        return false;

    case VIDEO_FORMAT_H265:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_HEVC_VLD_MAIN, DXGI_FORMAT_NV12, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC decoding to NV12 format");
            return false;
        }
        break;

    case VIDEO_FORMAT_H265_MAIN10:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_HEVC_VLD_MAIN10, DXGI_FORMAT_P010, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC Main10 decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC Main10 decoding to P010 format");
            return false;
        }
        break;

    case VIDEO_FORMAT_H265_REXT8_444:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&k_D3D11_DECODER_PROFILE_HEVC_VLD_MAIN_444, DXGI_FORMAT_AYUV, &supported)))
        {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC Main 444 8-bit decoding via D3D11VA");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC Main 444 8-bit decoding to AYUV format");
            return false;
        }
        break;

    case VIDEO_FORMAT_H265_REXT10_444:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&k_D3D11_DECODER_PROFILE_HEVC_VLD_MAIN10_444, DXGI_FORMAT_Y410, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC Main 444 10-bit decoding via D3D11VA");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support HEVC Main 444 10-bit decoding to Y410 format");
            return false;
        }
        break;

    case VIDEO_FORMAT_AV1_MAIN8:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_AV1_VLD_PROFILE0, DXGI_FORMAT_NV12, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 decoding to NV12 format");
            return false;
        }
        break;

    case VIDEO_FORMAT_AV1_MAIN10:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_AV1_VLD_PROFILE0, DXGI_FORMAT_P010, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 Main 10-bit decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 Main 10-bit decoding to P010 format");
            return false;
        }
        break;

    case VIDEO_FORMAT_AV1_HIGH8_444:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_AV1_VLD_PROFILE1, DXGI_FORMAT_AYUV, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 High 444 8-bit decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 High 444 8-bit decoding to AYUV format");
            return false;
        }
        break;

    case VIDEO_FORMAT_AV1_HIGH10_444:
        if (FAILED(videoDevice->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_AV1_VLD_PROFILE1, DXGI_FORMAT_Y410, &supported))) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 High 444 10-bit decoding");
            return false;
        }
        else if (!supported) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "GPU doesn't support AV1 High 444 10-bit decoding to Y410 format");
            return false;
        }
        break;

    default:
        SDL_assert(false);
        return false;
    }

    if (DXUtil::isFormatHybridDecodedByHardware(m_DecoderParams.videoFormat, adapterDesc.VendorId, adapterDesc.DeviceId)) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "GPU decoding for format %x is blocked due to hardware limitations",
                    m_DecoderParams.videoFormat);
        return false;
    }

    return true;
}

int D3D11VARenderer::getRendererAttributes()
{
    return RENDERER_ATTRIBUTE_HDR_SUPPORT;
}

int D3D11VARenderer::getDecoderCapabilities()
{
    return CAPABILITY_REFERENCE_FRAME_INVALIDATION_HEVC |
           CAPABILITY_REFERENCE_FRAME_INVALIDATION_AV1;
}

IFFmpegRenderer::InitFailureReason D3D11VARenderer::getInitFailureReason()
{
    // In the specific case where we found at least one D3D11 hardware device but none of the
    // enumerated devices have support for the specified codec, tell the FFmpeg decoder not to
    // bother trying other hwaccels. We don't want to try loading D3D9 if the device doesn't
    // even have hardware support for the codec.
    //
    // NB: We use feature level 11.0 support as a gate here because we want to avoid returning
    // this failure reason in cases where we might have an extremely old GPU with support for
    // DXVA2 on D3D9 but not D3D11VA on D3D11. I'm unsure if any such drivers/hardware exists,
    // but better be safe than sorry.
    //
    // NB2: We're also assuming that no GPU exists which lacks any D3D11 driver but has drivers
    // for non-DX APIs like Vulkan. I believe this is a Windows Logo requirement so it should be
    // safe to assume.
    //
    // NB3: Sigh, there *are* GPUs drivers with greater codec support available via Vulkan than
    // D3D11VA even when both D3D11 and Vulkan APIs are supported. This is the case for HEVC RExt
    // profiles that were not supported by Microsoft until the Windows 11 24H2 SDK. Don't report
    // that hardware support is missing for YUV444 profiles since the Vulkan driver may support it.
    if (m_DevicesWithFL11Support != 0 && m_DevicesWithCodecSupport == 0 && !(m_DecoderParams.videoFormat & VIDEO_FORMAT_MASK_YUV444)) {
        return InitFailureReason::NoHardwareSupport;
    }
    else {
        return InitFailureReason::Unknown;
    }
}

void D3D11VARenderer::lockContext(void *lock_ctx)
{
    auto me = (D3D11VARenderer*)lock_ctx;

    SDL_LockMutex(me->m_ContextLock);
}

void D3D11VARenderer::unlockContext(void *lock_ctx)
{
    auto me = (D3D11VARenderer*)lock_ctx;

    SDL_UnlockMutex(me->m_ContextLock);
}

void D3D11VARenderer::lockPresentation()
{
    SDL_LockMutex(m_PresentationLock);

    // A shared device has one immediate context for decoding and rendering,
    // so rendering must also exclude FFmpeg. Separate devices must not take
    // FFmpeg's lock here: holding it across Present serialized decode
    // submission behind presentation, and the collisions line up with the
    // cadence because the next frame's submission lands near this frame's
    // target. renderVideo() locks the decode context only for its own calls.
    if (m_DecodeDevice == m_RenderDevice) {
        lockContext(this);
    }
}

void D3D11VARenderer::unlockPresentation()
{
    if (m_DecodeDevice == m_RenderDevice) {
        unlockContext(this);
    }

    SDL_UnlockMutex(m_PresentationLock);
}

void D3D11VARenderer::initializeVrrPresentationState(SDL_Window* window,
                                                       DXGI_SWAP_CHAIN_DESC1* swapChainDesc)
{
    m_AllowTearing = false;
    m_VrrTearingSupported = false;
    m_VrrBorderlessFlipModel = false;
    m_VrrSameGpuOutput = false;
    m_VrrSwapChainAllowsTearing = false;
    m_VrrTearingFeatureQueryResultValid = false;
    m_VrrTearingFeatureQueryResult = 0;
    m_VrrTearingFeatureAllowsTearing = false;
    m_VrrSwapChainDescQueryResultValid = false;
    m_VrrSwapChainDescQueryResult = 0;
    m_VrrSwapChainFlags = 0;
    m_VrrSwapChainSwapEffect = 0;
    m_VrrFullscreenStateQueryResultValid = false;
    m_VrrFullscreenStateQueryResult = 0;
    m_VrrFullscreenExclusive = false;
    m_VrrWindowFlags = window != nullptr ?
        SDL_GetWindowFlags(window) : 0;
    m_VrrDesktopMonitorCount = static_cast<UINT>(
        std::max(0, GetSystemMetrics(SM_CMONITORS)));
    m_VrrWindowHandle = nullptr;
    m_VrrDisplayTiming = {};
    closeVrrRasterSource();
    const char* rasterSamplingEnv = SDL_getenv("MOONLIGHT_VRR_ALIGN");
    m_VrrRasterSamplingRequested =
        rasterSamplingEnv != nullptr &&
        rasterSamplingEnv[0] == '1' &&
        rasterSamplingEnv[1] == '\0';
    const char* syncFlipsEnv = SDL_getenv("MOONLIGHT_VRR_SYNC_FLIPS");
    m_VrrSyncFlips = syncFlipsEnv != nullptr &&
        syncFlipsEnv[0] == '1' && syncFlipsEnv[1] == '\0';
    SDL_SysWMinfo windowInfo;
    SDL_VERSION(&windowInfo.version);
    if (window != nullptr &&
            SDL_GetWindowWMInfo(window, &windowInfo) &&
            windowInfo.subsystem == SDL_SYSWM_WINDOWS) {
        m_VrrWindowHandle = windowInfo.info.win.window;
    }
    m_VrrSuspended = false;
    m_VrrFallbackReason = VrrFallbackReason::NoFallback;
    m_VrrPresentReadyAvailable = false;
    m_VrrPriorPresentCountValid = false;
    m_VrrPriorPresentCount = 0;
    m_VrrPriorFrameStatsValid = false;
    m_VrrPriorFrameStatsPresentCount = 0;
    m_VrrPriorFrameStatsTimeUs = 0;
    m_VrrPriorFrameStatsPresentRefreshSequence = 0;
    m_VrrPriorFrameStatsRefreshSequence = 0;

    if (m_DecoderParams.enableVrr) {
        // Prime the process-wide correlation and display snapshot during
        // renderer setup so the first deeply traced Present does not pay
        // one-time initialization cost on the pacing thread.
        (void)vrrQpcClockCorrelation();
        refreshVrrDisplayTiming();
    }

    // Record the flip chain's tearing capability for qualification and presentation.
    if (!m_DecoderParams.enableVsync || m_DecoderParams.enableVrr) {
        BOOL allowTearing = FALSE;
        HRESULT hr = m_Factory->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING,
                                                    &allowTearing,
                                                    sizeof(allowTearing));
        m_VrrTearingFeatureQueryResultValid = true;
        m_VrrTearingFeatureQueryResult = static_cast<int64_t>(hr);
        m_VrrTearingFeatureAllowsTearing = allowTearing != FALSE;
        if (SUCCEEDED(hr) && allowTearing) {
            m_VrrTearingSupported = true;
            swapChainDesc->Flags |= DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING;
            m_VrrSwapChainAllowsTearing = true;

            // Do not alter legacy V-Sync semantics.  Only the existing
            // non-VSync path uses this flag from renderFrame().
            if (!m_DecoderParams.enableVsync) {
                m_AllowTearing = true;
            }
        }
        else if (!m_DecoderParams.enableVsync) {
            if (SUCCEEDED(hr)) {
                SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                            "OS/GPU doesn't support DXGI_FEATURE_PRESENT_ALLOW_TEARING");
            }
            else {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                             "IDXGIFactory::CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING) failed: %x",
                             hr);
            }
        }
        else {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 VRR unavailable: DXGI_FEATURE_PRESENT_ALLOW_TEARING is unavailable (%x)",
                        hr);
        }
    }

    if (!m_DecoderParams.enableVrr) {
        return;
    }

    m_VrrPresentReadyAvailable = initializeVrrPresentReadyFence();
    if (!m_VrrPresentReadyAvailable) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR unavailable: GPU present-ready fencing is unavailable");
    }

    m_VrrBorderlessFlipModel = isBorderlessFullscreenWindow(window) &&
        (swapChainDesc->SwapEffect == DXGI_SWAP_EFFECT_FLIP_DISCARD ||
         swapChainDesc->SwapEffect == DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL);
    m_VrrSameGpuOutput = m_RenderAdapterIndex >= 0 &&
        m_RenderAdapterIndex == m_AdapterIndex;
    m_VrrFallbackReason = evaluateVrrEligibility(false);
    switch (m_VrrFallbackReason) {
    case VrrFallbackReason::NoFallback:
        break;
    case VrrFallbackReason::IneffectiveVsync:
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR unavailable: effective V-sync is disabled");
        break;
    case VrrFallbackReason::UnsupportedRenderer:
        if (!m_VrrBorderlessFlipModel) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 VRR unavailable: a borderless flip-model swapchain is required");
        }
        else {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 VRR unavailable: render adapter %d does not own output adapter %d",
                        m_RenderAdapterIndex,
                        m_AdapterIndex);
        }
        break;
    case VrrFallbackReason::InvalidRefresh:
        // Session already performs the strict query exactly once and preserves
        // the result for every renderer recreation. Do not silently substitute
        // a new display value or the legacy 60 Hz fallback here.
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR unavailable: the active display has no valid refresh rate");
        break;
    case VrrFallbackReason::MainThreadRenderer:
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR unavailable: the renderer cannot stay on the pacing worker thread");
        break;
    case VrrFallbackReason::AdaptivePresentationUnavailable:
        if (!m_VrrPresentReadyAvailable) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 VRR unavailable: GPU present-ready fencing is unavailable");
        }
        else {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 VRR unavailable: DXGI tearing support is unavailable");
        }
        break;
    case VrrFallbackReason::InitializationFailed:
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR unavailable: the flip-model swapchain lacks DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING");
        break;
    default:
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR unavailable: %s",
                    vrrFallbackReasonName(m_VrrFallbackReason));
        break;
    }
}

void D3D11VARenderer::refreshVrrDisplayState()
{
    if (!m_DecoderParams.enableVrr) {
        return;
    }

    DXGI_SWAP_CHAIN_DESC1 swapChainDesc = {};
    HRESULT swapChainDescResult = E_POINTER;
    if (m_SwapChain != nullptr) {
        swapChainDescResult = m_SwapChain->GetDesc1(&swapChainDesc);
    }
    m_VrrSwapChainDescQueryResultValid = m_SwapChain != nullptr;
    m_VrrSwapChainDescQueryResult =
        static_cast<int64_t>(swapChainDescResult);
    const bool gotSwapChainDesc = swapChainDescResult == S_OK;
    m_VrrSwapChainFlags =
        gotSwapChainDesc ? swapChainDesc.Flags : 0;
    m_VrrSwapChainSwapEffect =
        gotSwapChainDesc ?
            static_cast<uint32_t>(swapChainDesc.SwapEffect) : 0;

    BOOL fullscreenExclusive = FALSE;
    HRESULT fullscreenStateResult = E_POINTER;
    if (m_SwapChain != nullptr) {
        fullscreenStateResult = m_SwapChain->GetFullscreenState(
            &fullscreenExclusive, nullptr);
    }
    m_VrrFullscreenStateQueryResultValid = m_SwapChain != nullptr;
    m_VrrFullscreenStateQueryResult =
        static_cast<int64_t>(fullscreenStateResult);
    m_VrrFullscreenExclusive =
        fullscreenStateResult == S_OK &&
        fullscreenExclusive != FALSE;
    m_VrrWindowFlags = m_DecoderParams.window != nullptr ?
        SDL_GetWindowFlags(m_DecoderParams.window) : 0;
    m_VrrBorderlessFlipModel = gotSwapChainDesc &&
        fullscreenStateResult == S_OK &&
        !m_VrrFullscreenExclusive &&
        (m_VrrWindowFlags & SDL_WINDOW_FULLSCREEN_DESKTOP) ==
            SDL_WINDOW_FULLSCREEN_DESKTOP &&
        (swapChainDesc.SwapEffect == DXGI_SWAP_EFFECT_FLIP_DISCARD ||
         swapChainDesc.SwapEffect == DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL);
    m_VrrSwapChainAllowsTearing = gotSwapChainDesc &&
        (swapChainDesc.Flags & DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING) != 0;
    m_VrrSameGpuOutput = m_RenderAdapterIndex >= 0 &&
        m_RenderAdapterIndex == m_AdapterIndex;
    m_VrrDesktopMonitorCount = static_cast<UINT>(
        std::max(0, GetSystemMetrics(SM_CMONITORS)));
    refreshVrrDisplayTiming();

    VrrFallbackReason previousReason = m_VrrFallbackReason;
    // Keep the established display-update precedence: an output mismatch is
    // reported before a stale refresh snapshot, whereas initial setup logs the
    // stricter refresh qualification first.
    m_VrrFallbackReason = evaluateVrrEligibility(true);

    if (m_VrrFallbackReason != previousReason) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR display update: %s",
                    vrrFallbackReasonName(m_VrrFallbackReason));
    }
}

VrrFallbackReason D3D11VARenderer::evaluateVrrEligibility(
    bool prioritizeOutputCompatibility)
{
    if (!m_VrrBorderlessFlipModel ||
        (prioritizeOutputCompatibility && !m_VrrSameGpuOutput)) {
        return VrrFallbackReason::UnsupportedRenderer;
    }
    if (m_DecoderParams.vrrDisplayRefreshHz <= 0) {
        return VrrFallbackReason::InvalidRefresh;
    }
    if (!m_VrrSameGpuOutput) {
        return VrrFallbackReason::UnsupportedRenderer;
    }
    if (!isRenderThreadSupported()) {
        return VrrFallbackReason::MainThreadRenderer;
    }
    if (!m_VrrPresentReadyAvailable) {
        return VrrFallbackReason::AdaptivePresentationUnavailable;
    }
    if (!m_VrrTearingSupported && !m_CompositionRequested) {
        return VrrFallbackReason::AdaptivePresentationUnavailable;
    }
    if (!m_VrrSwapChainAllowsTearing && !m_CompositionRequested) {
        return VrrFallbackReason::InitializationFailed;
    }

    return VrrFallbackReason::NoFallback;
}

void D3D11VARenderer::releasePreparedVrrFrame()
{
    m_PyroWaveSetupFence = 0;
    m_CompositionPresenter.cancel();
    // Present() unbinds the render target itself.  A cancellation does not,
    // so explicitly remove the context's reference to the back buffer before
    // a resize/device reset can tear it down.
    if ((m_VrrFramePrepared || m_VrrPresentationLocked) &&
            m_RenderDeviceContext != nullptr) {
        m_RenderDeviceContext->OMSetRenderTargets(0, nullptr, nullptr);
    }

    m_VrrFramePrepared = false;
    m_VrrPreparedCompletion.clear();
    m_VrrPreparedDecodeBoundary = 0;
    m_VrrGpuReadyAttempted = false;
    m_VrrGpuReadySignalResultValid = false;
    m_VrrGpuReadySignalResult = 0;
    m_VrrGpuReadySetEventResultValid = false;
    m_VrrGpuReadySetEventResult = 0;
    m_VrrGpuReadyWaitResultValid = false;
    m_VrrGpuReadyWaitResult = 0;
    m_VrrGpuReadyTimingValid = false;
    m_VrrGpuReadySignalStartUs = 0;
    m_VrrGpuReadySignalEndUs = 0;
    m_VrrGpuReadyFlushStartUs = 0;
    m_VrrGpuReadyFlushEndUs = 0;
    m_VrrGpuReadySetEventStartUs = 0;
    m_VrrGpuReadySetEventEndUs = 0;
    m_VrrGpuReadyPollStartUs = 0;
    m_VrrGpuReadyPollEndUs = 0;
    m_VrrGpuReadyFenceValue = 0;
    m_VrrGpuReadyPollCompletedValue = 0;
    m_VrrGpuReadyCompletedBeforeWait = false;
    m_VrrGpuReadyWaitStartUs = 0;
    m_VrrGpuReadyTimeUs = 0;

    if (m_VrrPresentationLocked) {
        // Publish that this path no longer owns the mutex before releasing
        // it. A window callback can acquire the same mutex immediately after
        // unlock and must never mistake its own ownership for ours.
        m_VrrPresentationLocked = false;
        unlockPresentation();
    }
}

bool D3D11VARenderer::retirePreparedVrrFrameForMutation()
{
    if (!m_VrrFramePrepared) {
        return true;
    }

    // ResizeBuffers and composition/display replacement may not invalidate a
    // back buffer while this frame's GPU writes are outstanding. These state
    // changes are rare and already hold the presentation mutex, so drain the
    // bounded fence without releasing that mutex. A normally prepared frame
    // already has verified completion, so this becomes a state check.
    const bool completed = finishVrrPresentReady(false);
    if (!completed) {
        m_VrrFallbackReason =
            VrrFallbackReason::AdaptivePresentationUnavailable;
    }
    releasePreparedVrrFrame();
    if (!completed) {
        queueRenderDeviceReset();
    }
    return completed;
}

void D3D11VARenderer::populateVrrGpuReadyFeedback(
    VrrPresentFeedback& feedback) const
{
    feedback.gpuReadyAttempted = m_VrrGpuReadyAttempted;
    feedback.gpuReadySignalResultValid =
        m_VrrGpuReadySignalResultValid;
    feedback.gpuReadySignalResult = m_VrrGpuReadySignalResult;
    feedback.gpuReadySetEventResultValid =
        m_VrrGpuReadySetEventResultValid;
    feedback.gpuReadySetEventResult = m_VrrGpuReadySetEventResult;
    feedback.gpuReadyWaitResultValid =
        m_VrrGpuReadyWaitResultValid;
    feedback.gpuReadyWaitResult = m_VrrGpuReadyWaitResult;
    feedback.gpuReadyTimingValid = m_VrrGpuReadyTimingValid;
    feedback.gpuReadySignalStartUs = m_VrrGpuReadySignalStartUs;
    feedback.gpuReadySignalEndUs = m_VrrGpuReadySignalEndUs;
    feedback.gpuReadyFlushStartUs = m_VrrGpuReadyFlushStartUs;
    feedback.gpuReadyFlushEndUs = m_VrrGpuReadyFlushEndUs;
    feedback.gpuReadySetEventStartUs =
        m_VrrGpuReadySetEventStartUs;
    feedback.gpuReadySetEventEndUs =
        m_VrrGpuReadySetEventEndUs;
    feedback.gpuReadyPollStartUs = m_VrrGpuReadyPollStartUs;
    feedback.gpuReadyPollEndUs = m_VrrGpuReadyPollEndUs;
    feedback.gpuReadyFenceValue = m_VrrGpuReadyFenceValue;
    feedback.gpuReadyPollCompletedValue =
        m_VrrGpuReadyPollCompletedValue;
    feedback.gpuReadyCompletedBeforeWait =
        m_VrrGpuReadyCompletedBeforeWait;
    feedback.gpuReadyWaitStartUs = m_VrrGpuReadyWaitStartUs;
    feedback.gpuReadyTimeUs = m_VrrGpuReadyTimeUs;
}

void D3D11VARenderer::queueRenderDeviceReset()
{
    SDL_Event event = {};
    event.type = SDL_RENDER_DEVICE_RESET;
    SDL_PushEvent(&event);
}

bool D3D11VARenderer::prepareFrameForPresent(AVFrame* frame, uint64_t decodeBoundary,
                                             const VrrPresentRequest* request, VrrPrepareResult* result)
{
    if (frame == nullptr || m_RenderDeviceContext == nullptr ||
            m_RenderTargetView == nullptr || m_SwapChain == nullptr) {
        return false;
    }

    if (m_CompositionPresenter.active()) {
        ComPtr<ID3D11RenderTargetView> view;
        const HRESULT acquireResult = m_CompositionPresenter.acquire(&view);
        if (acquireResult != S_OK) {
            if (FAILED(acquireResult)) queueRenderDeviceReset();
            return false;
        }
        m_RenderTargetView = view;
    }

    // Clear the back buffer.
    const float clearColor[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    m_RenderDeviceContext->ClearRenderTargetView(m_RenderTargetView.Get(), clearColor);

    // Bind the back buffer. This needs to be done each time because Present()
    // unbinds the render target view.
    m_RenderDeviceContext->OMSetRenderTargets(1, m_RenderTargetView.GetAddressOf(), nullptr);

    // Render the video and overlays.  This is the complete preparation phase
    // shared by the legacy and VRR paths; only the final Present is split out.
    if (!renderVideo(frame, decodeBoundary)) {
        m_RenderDeviceContext->OMSetRenderTargets(0, nullptr, nullptr);
        return false;
    }
    if (m_RepairMarginUs && request && result && request->retainOriginal) {
        const uint64_t now = LiGetMicroseconds();
        const unsigned margin = m_DisplayWidth > 1920 || m_DisplayHeight > 1080 ? 4000 : 2000;
        const float phase = request->displayTargetUs >= now + margin ? request->repairPhase : 0;
        result->reconstructed = m_Repair.draw(m_RenderDeviceContext.Get(), m_RenderTargetView.Get(),
                                              request->repairSequence, phase);
        if (result->reconstructed) ++m_RepairPasses;
    }
    for (int i = 0; i < Overlay::OverlayMax; i++) {
        renderOverlay((Overlay::OverlayType)i);
    }

    if (frame->color_trc != m_LastColorTrc) {
        HRESULT hr;
        if (frame->color_trc == AVCOL_TRC_SMPTE2084) {
            hr = m_CompositionPresenter.active() ?
                m_CompositionPresenter.setColorSpace(DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020) :
                m_SwapChain->SetColorSpace1(DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020);
            if (FAILED(hr)) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                             "IDXGISwapChain::SetColorSpace1(DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020) failed: %x",
                             hr);
            }
        }
        else {
            hr = m_CompositionPresenter.active() ?
                m_CompositionPresenter.setColorSpace(DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709) :
                m_SwapChain->SetColorSpace1(DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);
            if (FAILED(hr)) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                             "IDXGISwapChain::SetColorSpace1(DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709) failed: %x",
                             hr);
            }
        }

        m_LastColorTrc = frame->color_trc;
    }

    return true;
}

bool D3D11VARenderer::initializeVrrPresentReadyFence()
{
    m_VrrPresentReadyFence.Reset();
    if (m_VrrPresentReadyFenceEvent != nullptr) {
        CloseHandle(m_VrrPresentReadyFenceEvent);
        m_VrrPresentReadyFenceEvent = nullptr;
    }
    m_VrrPresentReadyFenceValue = 0;

    // waitForDecode() keeps its own wake event so a stale present-ready
    // notification never costs the decode wait an extra poll, and vice versa.
    // Without it, the decode wait stays GPU-side only.
    if (m_VrrDecodeReadyEvent == nullptr) {
        m_VrrDecodeReadyEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (m_VrrDecodeReadyEvent == nullptr) {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "D3D11 VRR could not create the decode-ready event: %lu",
                        GetLastError());
        }
    }
    startDecodeCompletionWatch();

    HRESULT hr = m_RenderDevice->CreateFence(
        0, D3D11_FENCE_FLAG_NONE,
        IID_PPV_ARGS(&m_VrrPresentReadyFence));
    if (SUCCEEDED(hr)) {
        m_VrrPresentReadyFenceEvent = CreateEventW(
            nullptr, FALSE, FALSE, nullptr);
    }

    if (FAILED(hr) || m_VrrPresentReadyFenceEvent == nullptr) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR could not create the present-ready fence: %x",
                    hr);
        m_VrrPresentReadyFence.Reset();
        if (m_VrrPresentReadyFenceEvent != nullptr) {
            CloseHandle(m_VrrPresentReadyFenceEvent);
            m_VrrPresentReadyFenceEvent = nullptr;
        }
        return false;
    }

    return true;
}

bool D3D11VARenderer::beginVrrPresentReady()
{
    m_VrrGpuReadyAttempted = false;
    m_VrrGpuReadySignalResultValid = false;
    m_VrrGpuReadySignalResult = 0;
    m_VrrGpuReadySetEventResultValid = false;
    m_VrrGpuReadySetEventResult = 0;
    m_VrrGpuReadyWaitResultValid = false;
    m_VrrGpuReadyWaitResult = 0;
    m_VrrGpuReadyTimingValid = false;
    m_VrrGpuReadySignalStartUs = 0;
    m_VrrGpuReadySignalEndUs = 0;
    m_VrrGpuReadyFlushStartUs = 0;
    m_VrrGpuReadyFlushEndUs = 0;
    m_VrrGpuReadySetEventStartUs = 0;
    m_VrrGpuReadySetEventEndUs = 0;
    m_VrrGpuReadyPollStartUs = 0;
    m_VrrGpuReadyPollEndUs = 0;
    m_VrrGpuReadyFenceValue = 0;
    m_VrrGpuReadyPollCompletedValue = 0;
    m_VrrGpuReadyCompletedBeforeWait = false;
    m_VrrGpuReadyWaitStartUs = 0;
    m_VrrGpuReadyTimeUs = 0;
    if (!m_VrrPresentReadyAvailable ||
            m_VrrPresentReadyFence == nullptr ||
            m_VrrPresentReadyFenceEvent == nullptr) {
        return false;
    }

    // Queue a completion marker immediately after this frame's rendering.
    // The pacing worker will spend any remaining lead time waiting for its
    // cadence target after prepareFrame() has verified this exact value.
    // No deferred GPU wait may move the native Present past that target.
    const UINT64 fenceValue = ++m_VrrPresentReadyFenceValue;
    m_VrrPreparedCompletion.begin(fenceValue);
    m_VrrGpuReadyAttempted = true;
    m_VrrGpuReadyFenceValue = fenceValue;
    m_VrrGpuReadySignalStartUs = LiGetMicroseconds();
    HRESULT hr = m_RenderDeviceContext->Signal(
        m_VrrPresentReadyFence.Get(), fenceValue);
    m_VrrGpuReadySignalEndUs = LiGetMicroseconds();
    m_VrrGpuReadySignalResultValid = true;
    m_VrrGpuReadySignalResult = static_cast<int64_t>(hr);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR present-ready Signal() failed: %x", hr);
        m_VrrPresentReadyAvailable = false;
        return false;
    }

    m_VrrGpuReadyFlushStartUs = LiGetMicroseconds();
    m_RenderDeviceContext->Flush();
    m_VrrGpuReadyFlushEndUs = LiGetMicroseconds();
    m_VrrGpuReadySetEventStartUs = LiGetMicroseconds();
    hr = m_VrrPresentReadyFence->SetEventOnCompletion(
        fenceValue, m_VrrPresentReadyFenceEvent);
    m_VrrGpuReadySetEventEndUs = LiGetMicroseconds();
    m_VrrGpuReadySetEventResultValid = true;
    m_VrrGpuReadySetEventResult = static_cast<int64_t>(hr);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR present-ready SetEventOnCompletion() failed: %x",
                     hr);
        m_VrrPresentReadyAvailable = false;
        return false;
    }

    // GetCompletedValue() is a nonblocking observation. If the target value
    // is still incomplete, its call start is a conservative lower bound for
    // the eventual completion. If it is already complete, Signal() call start
    // remains the only defensible lower bound and this poll end is the upper
    // bound. The preparation completion wait supplies the completion upper
    // bound when rendering is still outstanding here.
    m_VrrGpuReadyPollStartUs = LiGetMicroseconds();
    const UINT64 completedValue =
        m_VrrPresentReadyFence->GetCompletedValue();
    m_VrrGpuReadyPollCompletedValue = completedValue;
    m_VrrGpuReadyPollEndUs = LiGetMicroseconds();
    if (completedValue == (std::numeric_limits<UINT64>::max)()) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR present-ready fence reported device removal after Signal() (target=%llu device=%x)",
                     static_cast<unsigned long long>(fenceValue),
                     m_RenderDevice->GetDeviceRemovedReason());
        m_VrrPresentReadyAvailable = false;
        return false;
    }
    m_VrrGpuReadyCompletedBeforeWait = completedValue >= fenceValue;
    return true;
}

bool D3D11VARenderer::finishVrrPresentReady(
    bool releasePresentationWhileWaiting)
{
    if (m_VrrPreparedCompletion.ready(m_VrrGpuReadyFenceValue)) {
        return true;
    }
    if (!m_VrrGpuReadyAttempted ||
            !m_VrrGpuReadySignalResultValid ||
            FAILED(static_cast<HRESULT>(m_VrrGpuReadySignalResult)) ||
            !m_VrrGpuReadySetEventResultValid ||
            FAILED(static_cast<HRESULT>(m_VrrGpuReadySetEventResult)) ||
            m_VrrPresentReadyFence == nullptr ||
            m_VrrPresentReadyFenceEvent == nullptr ||
            m_VrrGpuReadyFenceValue == 0) {
        return false;
    }

    const UINT64 fenceValue = m_VrrGpuReadyFenceValue;
    const ComPtr<ID3D11Fence> fence = m_VrrPresentReadyFence;
    const HANDLE fenceEvent = m_VrrPresentReadyFenceEvent;

    // Once the completion marker has been submitted, checking it needs
    // neither immediate context. Release presentation (and, on a shared
    // device, FFmpeg's lock with it) so window changes and decoding can
    // continue while rendering completes before the worker's target hold.
    const bool presentationReleased =
        releasePresentationWhileWaiting && m_VrrPresentationLocked;
    if (presentationReleased) {
        m_VrrPresentationLocked = false;
        unlockPresentation();
    }

    // Keep every wait result local while the mutex is released. A UI
    // display/resize callback may cancel the prepared frame in that interval;
    // it resets the member telemetry under the same mutex. Publishing after
    // reacquisition avoids racing that reset or attaching this completion to
    // a replacement frame.
    const uint64_t waitStartUs = LiGetMicroseconds();
    DWORD lastEventResult = WAIT_TIMEOUT;
    uint64_t initialPollStartUs = 0, initialPollEndUs = 0, initialCompletedValue = 0;
    bool sampledInitialPoll = false;
    const auto fenceWait = D3D11FenceWait::wait(fenceValue, LiGetMicroseconds,
        [&] {
            const auto pollStartUs = LiGetMicroseconds();
            const auto value = fence->GetCompletedValue();
            if (!sampledInitialPoll) {
                initialPollStartUs = pollStartUs;
                initialPollEndUs = LiGetMicroseconds();
                initialCompletedValue = value;
                sampledInitialPoll = true;
            }
            return value;
        },
        [&](unsigned timeoutMs) {
            lastEventResult = WaitForSingleObject(fenceEvent, timeoutMs);
            return lastEventResult == WAIT_OBJECT_0 || lastEventResult == WAIT_TIMEOUT;
        });
    // This is the result of the complete fence wait, including completion
    // polling. An individual event timeout is not a fence timeout.
    const DWORD waitResult = fenceWait.status == D3D11FenceWait::Status::Complete ? WAIT_OBJECT_0 :
        fenceWait.status == D3D11FenceWait::Status::Timeout ? WAIT_TIMEOUT : WAIT_FAILED;
    const uint64_t readyTimeUs = LiGetMicroseconds();

    if (presentationReleased) {
        lockPresentation();
        m_VrrPresentationLocked = true;
    }

    if (!m_VrrFramePrepared || m_VrrGpuReadyFenceValue != fenceValue) {
        // A window-state callback cancelled or replaced the frame while this
        // thread was outside the presentation mutex. Its reset is authoritative.
        return false;
    }

    m_VrrGpuReadyWaitStartUs = initialPollEndUs;
    // Readiness describes the exact completion check during preparation,
    // rather than the earlier poll immediately after submitting the marker.
    m_VrrGpuReadyPollStartUs = initialPollStartUs;
    m_VrrGpuReadyPollEndUs = initialPollEndUs;
    m_VrrGpuReadyPollCompletedValue = initialCompletedValue;
    m_VrrGpuReadyCompletedBeforeWait =
        fenceWait.status == D3D11FenceWait::Status::Complete && fenceWait.waitCalls == 0;
    m_VrrGpuReadyWaitResultValid = true;
    m_VrrGpuReadyWaitResult = waitResult;
    m_VrrGpuReadyTimeUs = readyTimeUs;

    if (waitResult != WAIT_OBJECT_0) {
        const uint64_t lockReacquireUs = LiGetMicroseconds() - readyTimeUs;
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR present-ready fence wait failed or timed out: %lu (target=%llu completed=%llu event=%lu device=%x)",
                     static_cast<unsigned long>(waitResult),
                     static_cast<unsigned long long>(fenceValue),
                     static_cast<unsigned long long>(fenceWait.completedValue),
                     static_cast<unsigned long>(lastEventResult),
                     m_RenderDevice->GetDeviceRemovedReason());
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
            "D3D11 VRR present-ready wait detail: stop=%s elapsed_us=%llu wait_calls=%u signal_us=%llu flush_us=%llu event_setup_us=%llu lock_reacquire_us=%llu decode_device=%x separate=%d bind=%d frame_decode_target=%llu",
            D3D11FenceWait::stopReasonName(fenceWait.stopReason),
            static_cast<unsigned long long>(fenceWait.elapsedUs), fenceWait.waitCalls,
            static_cast<unsigned long long>(m_VrrGpuReadySignalEndUs - m_VrrGpuReadySignalStartUs),
            static_cast<unsigned long long>(m_VrrGpuReadyFlushEndUs - m_VrrGpuReadyFlushStartUs),
            static_cast<unsigned long long>(m_VrrGpuReadySetEventEndUs - m_VrrGpuReadySetEventStartUs),
            static_cast<unsigned long long>(lockReacquireUs),
            m_DecodeDevice->GetDeviceRemovedReason(), m_DecodeDevice != m_RenderDevice,
            m_BindDecoderOutputTextures,
            static_cast<unsigned long long>(m_VrrPreparedDecodeBoundary));
        if (m_DecodeDevice != m_RenderDevice) {
            // Failure-only snapshots, observed after reacquiring presentation.
            // These are not simultaneous GPU observations. A newer decode signal
            // may already be queued; next_signal is not this frame's dependency.
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                "D3D11 VRR fence snapshot: d2r_decode=%llu d2r_render=%llu d2r_next_signal=%llu r2d_render=%llu r2d_decode=%llu r2d_next_signal=%llu",
                static_cast<unsigned long long>(m_DecodeD2RFence->GetCompletedValue()),
                static_cast<unsigned long long>(m_RenderD2RFence->GetCompletedValue()),
                static_cast<unsigned long long>(m_D2RFenceValue),
                static_cast<unsigned long long>(m_RenderR2DFence->GetCompletedValue()),
                static_cast<unsigned long long>(m_DecodeR2DFence->GetCompletedValue()),
                static_cast<unsigned long long>(m_R2DFenceValue));
        }
        m_VrrPresentReadyAvailable = false;
        return false;
    }

    m_VrrGpuReadyTimingValid = true;
    m_VrrPreparedCompletion.complete(fenceValue, true);
    return true;
}

HRESULT D3D11VARenderer::presentPreparedFrame(
    const DxgiPresentParameters& parameters, VrrPresentFeedback* capture)
{
    if (m_SwapChain == nullptr) {
        return E_FAIL;
    }

    if (m_CompositionPresenter.active()) {
        if (!capture) return m_CompositionPresenter.present(m_CompositionPresentId);
        D3D11CompositionPresenter::PresentResult timing;
        const HRESULT result = m_CompositionPresenter.present(
            0, LiGetMicroseconds, m_CompositionPresentId, &timing);
        capture->nativeBackendValid = true;
        capture->nativeBackend = VrrNativePresentationBackend::Composition;
        capture->presented = capture->submissionIdValid = capture->submissionTimeValid = result == S_OK;
        capture->submissionId = m_CompositionPresentId;
        capture->submissionTimeUs = timing.submissionTimeUs;
        D3D11CompositionPresenter::DisplayedFrame displayed;
        if (m_CompositionPresenter.pollDisplayedFrame(LiGetMicroseconds, displayed)) {
            capture->latchSampleValid = true;
            capture->latchTimeKind = Vrr13::PresentationTimeKind::DisplayEvent;
            capture->latchSubmissionId = displayed.id;
            capture->latchTimeUs = displayed.clock.timeUs;
            capture->presentationUncertaintyUs = displayed.clock.uncertaintyUs;
        }
        return result;
    }
    const uint64_t submissionUs = capture ? LiGetMicroseconds() : 0;
    const HRESULT result = parameters.present(*m_SwapChain.Get());
    m_DxgiAdmission.presented();
    if (capture && result == S_OK) {
        capture->nativeBackendValid = capture->presented = capture->submissionTimeValid = true;
        capture->nativeBackend = VrrNativePresentationBackend::Dxgi;
        capture->submissionTimeUs = submissionUs;
        capture->nativePresentParametersValid = true;
        capture->nativePresentSyncInterval = parameters.syncInterval;
        capture->nativePresentFlags = parameters.flags;
        queryDxgiPresentation(*capture, false);
    }
    return result;
}

UINT D3D11VARenderer::legacyPresentFlags() const
{
    if (m_AllowTearing) {
        SDL_assert(!m_DecoderParams.enableVsync);
        return DXGI_PRESENT_ALLOW_TEARING;
    }

    return 0;
}

bool D3D11VARenderer::probeNativePresentation(bool, bool borderless)
{
    BOOL supportsTearing = FALSE;
    return borderless && m_Factory && m_RenderAdapterIndex >= 0 && m_RenderAdapterIndex == m_AdapterIndex &&
        SUCCEEDED(m_Factory->CheckFeatureSupport(DXGI_FEATURE_PRESENT_ALLOW_TEARING, &supportsTearing, sizeof(supportsTearing))) &&
        supportsTearing;
}

IVrrFramePresenter* D3D11VARenderer::getVrrFramePresenter()
{
    return this;
}

VrrFallbackReason D3D11VARenderer::checkSupport() const
{
    if (m_VrrFallbackReason != VrrFallbackReason::NoFallback) {
        return m_VrrFallbackReason;
    }

    return m_DecoderParams.enableVrr && m_SwapChain != nullptr &&
        (m_CompositionPresenter.active() || m_VrrSwapChainAllowsTearing) ? VrrFallbackReason::NoFallback :
        VrrFallbackReason::InitializationFailed;
}

VrrPrepareResult D3D11VARenderer::prepareFrame(AVFrame* frame,
                                               uint64_t decodeBoundary)
{
    return prepareFrame(frame, decodeBoundary, {});
}

VrrPrepareResult D3D11VARenderer::prepareFrame(AVFrame* frame, uint64_t decodeBoundary,
                                               const VrrPresentRequest& request)
{
    VrrPrepareResult result;
    if (m_VrrSuspended || frame == nullptr) {
        return result;
    }

    // The contract guarantees one worker, but make an accidental second
    // preparation recoverable instead of leaking a retained presentation lock.
    if (m_VrrFramePrepared) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "D3D11 VRR discarded an unpresented prepared frame");
        result.feedback = cancelFrame();
        return result;
    }

    const auto admissionEpoch = m_DxgiAdmission.epoch();
    if (m_DxgiWaitableActive) {
        const auto admitted = m_DxgiAdmission.acquire(admissionEpoch,
            [] { return LiGetMicroseconds(); }, [this](unsigned timeoutMs) {
                const auto result = WaitForSingleObjectEx(m_DxgiFrameLatencyHandle.Get(), timeoutMs, FALSE);
                return result == WAIT_OBJECT_0 ? DxgiWaitable::Wake::Signalled :
                    result == WAIT_TIMEOUT ? DxgiWaitable::Wake::Timeout : DxgiWaitable::Wake::Failed;
            });
        if (admitted != DxgiWaitable::Status::Admitted) {
            if (admitted == DxgiWaitable::Status::Failed) queueRenderDeviceReset();
            if (admitted == DxgiWaitable::Status::Timeout) {
                const auto now = LiGetMicroseconds();
                if (m_DxgiWaitWarningUs == 0 || now - m_DxgiWaitWarningUs >= 1000000) {
                    SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "DXGI queue admission timed out; skipping frame without rendering");
                    m_DxgiWaitWarningUs = now;
                }
            }
            return result;
        }
    }

    // Serialize rendering preparation with swap-chain state (and with decode
    // on a shared device). With separate devices, renderVideo() takes FFmpeg's
    // lock only around its own decode-context fence calls.
    lockPresentation();
    m_VrrPresentationLocked = true;

    if (m_DxgiWaitableActive && m_DxgiAdmission.interrupted(admissionEpoch)) {
        releasePreparedVrrFrame();
        return result;
    }

    // Display-state changes share this lock with preparation through Present.
    // Check eligibility only after taking it so a UI callback cannot replace
    // swapchain state concurrently.
    if (checkSupport() != VrrFallbackReason::NoFallback) {
        releasePreparedVrrFrame();
        return result;
    }

    if (!prepareFrameForPresent(frame, decodeBoundary, &request, &result)) {
        releasePreparedVrrFrame();
        return result;
    }

    m_VrrPreparedDecodeBoundary = decodeBoundary;
    if (!beginVrrPresentReady()) {
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        populateVrrGpuReadyFeedback(result.feedback);
        result.feedback.cancelled = true;
        releasePreparedVrrFrame();
        queueRenderDeviceReset();
        return result;
    }

    // Publish the in-flight marker before releasing the presentation mutex so
    // resize/cancellation can retire its GPU writes.
    m_VrrFramePrepared = true;
    if (m_CompositionQueueBeforeReady && m_CompositionPresenter.active()) {
        // Composition orders display after drawing issued to its device.
        // Keep the decoder frame owned by the worker until our render marker
        // is verified after the native enqueue.
        result.prepared = true;
        populateVrrGpuReadyFeedback(result.feedback);
        m_VrrPresentationLocked = false;
        unlockPresentation();
        return result;
    }
    if (!finishVrrPresentReady(true)) {
        const bool frameCancelled = !m_VrrFramePrepared || m_VrrSuspended;
        if (!frameCancelled) {
            m_VrrFallbackReason =
                VrrFallbackReason::AdaptivePresentationUnavailable;
        }
        populateVrrGpuReadyFeedback(result.feedback);
        result.feedback.cancelled = true;
        releasePreparedVrrFrame();
        if (!frameCancelled) {
            queueRenderDeviceReset();
        }
        return result;
    }

    // The readiness wait released the mutex. Revalidate the prepared image
    // and display epoch after reacquiring it, before returning a usable frame.
    if (m_VrrSuspended || checkSupport() != VrrFallbackReason::NoFallback) {
        populateVrrGpuReadyFeedback(result.feedback);
        result.feedback.cancelled = true;
        releasePreparedVrrFrame();
        return result;
    }

    HRESULT deviceReason = m_RenderDevice->GetDeviceRemovedReason();
    if (FAILED(deviceReason)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR preparation detected device loss: %x",
                     deviceReason);
        populateVrrGpuReadyFeedback(result.feedback);
        result.feedback.cancelled = true;
        releasePreparedVrrFrame();
        queueRenderDeviceReset();
        return result;
    }

    result.prepared = true;
    // The exact rendering marker completed successfully. No GPU wait remains
    // at the submission boundary, and the decoder surface is safe to release.
    populateVrrGpuReadyFeedback(result.feedback);
    result.sourceFrameReusable = true;

    // Never hold the presentation mutex while the pacing worker waits for its
    // presentation target. On a shared device it includes FFmpeg's lock, and
    // keeping it here serializes D3D11VA decode behind pacing.
    m_VrrPresentationLocked = false;
    unlockPresentation();
    return result;
}

VrrPresentFeedback D3D11VARenderer::presentAdaptive(
    const VrrPresentRequest& request)
{
    VrrPresentFeedback feedback;

    if (!m_VrrPresentationLocked) {
        lockPresentation();
        m_VrrPresentationLocked = true;
    }

    if (!m_VrrFramePrepared || m_VrrSuspended) {
        return cancelFrame();
    }

    const bool deferRenderCompletion = m_CompositionQueueBeforeReady &&
        m_CompositionPresenter.active();
    if (!deferRenderCompletion &&
            !m_VrrPreparedCompletion.ready(m_VrrGpuReadyFenceValue)) {
        m_VrrFallbackReason =
            VrrFallbackReason::AdaptivePresentationUnavailable;
        populateVrrGpuReadyFeedback(feedback);
        feedback.cancelled = true;
        releasePreparedVrrFrame();
        queueRenderDeviceReset();
        return feedback;
    }

    // A window transition can run during the worker's cadence hold. Revalidate
    // the retained image before touching native state at the target boundary.
    if (m_VrrSuspended || checkSupport() != VrrFallbackReason::NoFallback) {
        if (deferRenderCompletion) return cancelFrame();
        populateVrrGpuReadyFeedback(feedback);
        feedback.cancelled = true;
        releasePreparedVrrFrame();
        return feedback;
    }

    const HRESULT deviceReason = m_RenderDevice->GetDeviceRemovedReason();
    if (FAILED(deviceReason)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "D3D11 VRR presentation detected device loss: %x",
                     deviceReason);
        if (deferRenderCompletion) {
            queueRenderDeviceReset();
            return cancelFrame();
        }
        populateVrrGpuReadyFeedback(feedback);
        feedback.cancelled = true;
        releasePreparedVrrFrame();
        queueRenderDeviceReset();
        return feedback;
    }

    populateVrrGpuReadyFeedback(feedback);

    if (request.collectDiagnostics) {
        // Reuse the observation made after the previous Present. This is the
        // most recent state available before this call, and avoids adding two
        // extra synchronous DXGI queries to every deeply traced frame.
        if (m_VrrPriorPresentCountValid) {
            feedback.presentCountBeforeValid = true;
            feedback.presentCountBefore = m_VrrPriorPresentCount;
        }
        if (m_VrrPriorFrameStatsValid) {
            feedback.frameStatsBeforeValid = true;
            feedback.frameStatsBeforePresentCount =
                m_VrrPriorFrameStatsPresentCount;
            feedback.frameStatsBeforeTimeUs = m_VrrPriorFrameStatsTimeUs;
            feedback.frameStatsBeforePresentRefreshSequence =
                m_VrrPriorFrameStatsPresentRefreshSequence;
            feedback.frameStatsBeforeRefreshSequence =
                m_VrrPriorFrameStatsRefreshSequence;
        }
    }

    if (m_CompositionPresenter.active()) {
        feedback.nativeBackendValid = true;
        feedback.nativeBackend = VrrNativePresentationBackend::Composition;
        feedback.nativePresentTimingValid = true;
        feedback.nativePresentStartUs = LiGetMicroseconds();
        D3D11CompositionPresenter::PresentResult nativeTarget;
        const HRESULT hr = request.displayTargetUs != 0 ?
            m_CompositionPresenter.present(request.displayTargetUs, LiGetMicroseconds,
                                           m_CompositionPresentId, &nativeTarget,
                                           request.compositionWait) :
            m_CompositionPresenter.present(m_CompositionPresentId);
        feedback.nativePresentEndUs = LiGetMicroseconds();
        // Preserve the enqueue boundary even if rendering is still in flight.
        // Drain on failure too: a rejected present does not cancel GPU reads.
        const bool completionFailed = deferRenderCompletion && !finishVrrPresentReady(false);
        if (deferRenderCompletion) populateVrrGpuReadyFeedback(feedback);
        if (completionFailed) {
            m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        }
        feedback.nativePresentResultValid = true;
        feedback.nativePresentResult = static_cast<int64_t>(hr);
        feedback.presented = hr == S_OK;
        feedback.cancelled = !feedback.presented;
        feedback.submissionTimeValid = feedback.presented;
        feedback.submissionTimeUs = feedback.presented ?
            (nativeTarget.submissionTimeUs != 0 ? nativeTarget.submissionTimeUs :
                                                 feedback.nativePresentStartUs) : 0;
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = feedback.presented ? m_CompositionPresentId : 0;
        feedback.nativeTargetValid = feedback.presented && request.displayTargetUs != 0;
        if (feedback.nativeTargetValid) {
            feedback.nativeTargetUs = nativeTarget.requestedTargetUs;
            feedback.nativeTargetTime100ns = nativeTarget.targetTime100ns;
            feedback.nativeTargetReferenceTime100ns = nativeTarget.referenceTime100ns;
            feedback.nativeTargetClockBeforeUs = nativeTarget.clockBeforeUs;
            feedback.nativeTargetClockAfterUs = nativeTarget.clockAfterUs;
            feedback.nativeTargetUncertaintyUs = nativeTarget.clockUncertaintyUs;
        }
        D3D11CompositionPresenter::DisplayedFrame displayed;
        if (m_CompositionPresenter.pollDisplayedFrame(LiGetMicroseconds, displayed)) {
            feedback.latchSampleValid = true;
            feedback.latchTimeKind = Vrr13::PresentationTimeKind::DisplayEvent;
            feedback.latchSubmissionId = displayed.id;
            feedback.latchTimeUs = displayed.clock.timeUs;
            feedback.presentationUncertaintyUs = displayed.clock.uncertaintyUs;
            feedback.nativeDisplayedDuration100ns = displayed.presentDuration100ns;
        }
        D3D11CompositionPresenter::PresentStatusFrame status;
        while (m_CompositionPresenter.pollPresentStatus(status)) {
            feedback.nativeStatusId = status.id;
            feedback.nativeStatus = static_cast<uint64_t>(status.status);
        }
        feedback.nativeOutstandingPresents = m_CompositionPresenter.outstandingPresents();
        feedback.nativeRetiringPresentId = m_CompositionPresenter.retiringPresentId();
        feedback.nativeSkippedFrames = m_CompositionPresenter.skippedFrames();
        feedback.nativeCanceledFrames = m_CompositionPresenter.canceledFrames();
        feedback.nativeDroppedStatusFrames = m_CompositionPresenter.droppedStatusFrames();
        if (!m_CompositionModeLogged && (m_CompositionPresenter.independentFrames() ||
                                        m_CompositionPresenter.composedFrames() >= 120)) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Windows presentation timing observed: %llu independent-flip events, %llu composed events, %llu rejected timestamps (QPC clock)",
                        static_cast<unsigned long long>(m_CompositionPresenter.independentFrames()),
                        static_cast<unsigned long long>(m_CompositionPresenter.composedFrames()),
                        static_cast<unsigned long long>(m_CompositionPresenter.rejectedDisplayFrames()));
            m_CompositionModeLogged = true;
        }
        releasePreparedVrrFrame();
        if (FAILED(hr) || completionFailed) queueRenderDeviceReset();
        return feedback;
    }

    feedback.nativeBackendValid = true;
    feedback.nativeBackend = VrrNativePresentationBackend::Dxgi;
    feedback.nativeVrrStateValid = true;
    feedback.nativeTearingSupported = m_VrrTearingSupported;
    feedback.nativeBorderlessFlipModel = m_VrrBorderlessFlipModel;
    feedback.nativeSameGpuOutput = m_VrrSameGpuOutput;
    feedback.nativeRenderAdapterLuidValid =
        m_VrrRenderAdapterLuidValid;
    feedback.nativeRenderAdapterLuid =
        m_VrrRenderAdapterLuid;
    feedback.nativeSwapChainAllowsTearing =
        m_VrrSwapChainAllowsTearing;
    feedback.nativeTearingFeatureQueryResultValid =
        m_VrrTearingFeatureQueryResultValid;
    feedback.nativeTearingFeatureQueryResult =
        m_VrrTearingFeatureQueryResult;
    feedback.nativeTearingFeatureAllowsTearing =
        m_VrrTearingFeatureAllowsTearing;
    feedback.nativeSwapChainDescQueryResultValid =
        m_VrrSwapChainDescQueryResultValid;
    feedback.nativeSwapChainDescQueryResult =
        m_VrrSwapChainDescQueryResult;
    feedback.nativeSwapChainFlags = m_VrrSwapChainFlags;
    feedback.nativeSwapChainSwapEffect =
        m_VrrSwapChainSwapEffect;
    feedback.nativeFullscreenStateQueryResultValid =
        m_VrrFullscreenStateQueryResultValid;
    feedback.nativeFullscreenStateQueryResult =
        m_VrrFullscreenStateQueryResult;
    feedback.nativeFullscreenExclusive =
        m_VrrFullscreenExclusive;
    feedback.nativeWindowFlags = m_VrrWindowFlags;
    feedback.nativePresentReadyAvailable =
        m_VrrPresentReadyAvailable;
    feedback.nativeForegroundWindow =
        m_VrrWindowHandle != nullptr &&
        GetForegroundWindow() == m_VrrWindowHandle;
    feedback.nativeVrrFallbackReason = m_VrrFallbackReason;
    feedback.nativeDesktopMonitorCount = m_VrrDesktopMonitorCount;
    const WindowsVblankVirtualization::Snapshot
        vblankVirtualization =
            WindowsVblankVirtualization::snapshot();
    feedback.nativeVblankVirtualizationProbeComplete =
        vblankVirtualization.probeComplete;
    feedback.nativeVblankVirtualizationCallAvailable =
        vblankVirtualization.callAvailable;
    feedback.nativeVblankVirtualizationResultValid =
        vblankVirtualization.resultValid;
    feedback.nativeVblankVirtualizationResult =
        vblankVirtualization.result;
    feedback.nativeVblankVirtualizationDisabled =
        vblankVirtualization.disabled;
    feedback.nativeDisplayConfigQueryResultValid =
        m_VrrDisplayTiming.queryResultValid;
    feedback.nativeDisplayConfigQueryResult =
        m_VrrDisplayTiming.queryResult;
    feedback.nativeDisplayPathValid = m_VrrDisplayTiming.pathValid;
    feedback.nativeDisplayPathFlags = m_VrrDisplayTiming.pathFlags;
    feedback.nativeDisplayTargetAvailable =
        m_VrrDisplayTiming.targetAvailable;
    feedback.nativeDisplaySourceAdapterLuid =
        m_VrrDisplayTiming.sourceAdapterLuid;
    feedback.nativeDisplaySourceId =
        m_VrrDisplayTiming.sourceId;
    feedback.nativeDisplayTargetAdapterLuid =
        m_VrrDisplayTiming.targetAdapterLuid;
    feedback.nativeDisplayTargetId =
        m_VrrDisplayTiming.targetId;
    feedback.nativeDisplayOutputTechnology =
        m_VrrDisplayTiming.outputTechnology;
    feedback.nativeDisplayRotation =
        m_VrrDisplayTiming.rotation;
    feedback.nativeDisplayScaling =
        m_VrrDisplayTiming.scaling;
    feedback.nativeDisplayPathRefreshNumerator =
        m_VrrDisplayTiming.pathRefreshNumerator;
    feedback.nativeDisplayPathRefreshDenominator =
        m_VrrDisplayTiming.pathRefreshDenominator;
    feedback.nativeDisplaySignalValid =
        m_VrrDisplayTiming.signalValid;
    feedback.nativeDisplaySignalPixelRateHz =
        m_VrrDisplayTiming.signalPixelRateHz;
    feedback.nativeDisplaySignalHSyncNumerator =
        m_VrrDisplayTiming.signalHSyncNumerator;
    feedback.nativeDisplaySignalHSyncDenominator =
        m_VrrDisplayTiming.signalHSyncDenominator;
    feedback.nativeDisplaySignalVSyncNumerator =
        m_VrrDisplayTiming.signalVSyncNumerator;
    feedback.nativeDisplaySignalVSyncDenominator =
        m_VrrDisplayTiming.signalVSyncDenominator;
    feedback.nativeDisplaySignalActiveWidth =
        m_VrrDisplayTiming.signalActiveWidth;
    feedback.nativeDisplaySignalActiveHeight =
        m_VrrDisplayTiming.signalActiveHeight;
    feedback.nativeDisplaySignalTotalWidth =
        m_VrrDisplayTiming.signalTotalWidth;
    feedback.nativeDisplaySignalTotalHeight =
        m_VrrDisplayTiming.signalTotalHeight;
    feedback.nativeDisplaySignalAdditionalInfoRaw =
        m_VrrDisplayTiming.signalAdditionalInfoRaw;
    feedback.nativeDisplaySignalScanLineOrdering =
        m_VrrDisplayTiming.signalScanLineOrdering;
    feedback.nativeRasterSamplingRequested =
        m_VrrRasterSamplingRequested;
    feedback.nativeRasterOpenResultValid =
        m_VrrRasterOpenResultValid;
    feedback.nativeRasterOpenResult = m_VrrRasterOpenResult;
    feedback.nativeRasterSourceValid = m_VrrRasterSourceValid;
    feedback.nativeRasterVidPnSourceId =
        m_VrrRasterVidPnSourceId;
    if (request.collectDiagnostics &&
            m_VrrRasterSamplingRequested &&
            m_VrrRasterSourceValid) {
        feedback.nativeRasterBeforePresent = sampleVrrRaster();
    }
    // Decide after metadata and optional diagnostics, immediately before the
    // native call. A completed present may still be actively scanning out;
    // neither missing statistics nor a CPU spacing floor proves blank.
    // Never spin for blank or disable this guard after observation failures.
    const bool latchedPresentation = D3D11PresentPolicy::latch(
        request.latchedPresentation,
        m_VrrSyncFlips || (m_DecoderParams.enableVsync && !m_DecoderParams.vrrDisplay),
        request.flipProtectionWindowUs,
        [&]() -> D3D11PresentPolicy::FlipObservation {
            D3D11PresentPolicy::FlipObservation observation;
            feedback.flipProtectionChecked = true;
            feedback.flipProtectionQueryStartUs = LiGetMicroseconds();
            observation.predecessorKnown = m_VrrPriorPresentCountValid;
            DXGI_FRAME_STATISTICS stats = {};
            const HRESULT result = m_SwapChain->GetFrameStatistics(&stats);
            feedback.frameStatsDisjoint = feedback.frameStatsDisjoint ||
                result == DXGI_ERROR_FRAME_STATISTICS_DISJOINT;
            feedback.flipProtectionQueryResult = static_cast<int64_t>(result);
            observation.statisticsValid = observation.predecessorKnown && result == S_OK &&
                stats.PresentCount <= m_VrrPriorPresentCount;
            observation.pending = observation.predecessorKnown && result == S_OK &&
                stats.PresentCount < m_VrrPriorPresentCount;
            feedback.flipProtectionPending = observation.pending;
            // A handle opened by GDI name is insufficient on cloned or
            // ambiguous outputs. Qualify the current physical path before
            // allowing its raster to authorize adaptive presentation.
            if (observation.statisticsValid && !observation.pending &&
                    feedback.nativeVblankVirtualizationDisabled &&
                    m_VrrSameGpuOutput && m_VrrDisplayTiming.pathValid &&
                    m_VrrDisplayTiming.targetAvailable && m_VrrDisplayTiming.signalValid &&
                    m_VrrRenderAdapterLuidValid &&
                    m_VrrDisplayTiming.sourceAdapterLuid == m_VrrRenderAdapterLuid &&
                    m_VrrDisplayTiming.sourceId == m_VrrRasterVidPnSourceId &&
                    m_VrrRasterMonitor != nullptr &&
                    MonitorFromWindow(m_VrrWindowHandle, MONITOR_DEFAULTTONULL) == m_VrrRasterMonitor) {
                const VrrNativeRasterSample raster = queryVrrRaster();
                feedback.nativeRasterBeforePresent = raster;
                observation.rasterValid = raster.queryResultValid && raster.queryResult == 0;
                observation.inVerticalBlank = raster.inVerticalBlank;
                observation.rasterQueryStartUs = raster.queryStartUs;
                observation.rasterQueryEndUs = raster.queryEndUs;
            }
            feedback.flipProtectionQueryEndUs = LiGetMicroseconds();
            return observation;
        }, [] { return LiGetMicroseconds(); });
    feedback.flipProtectionLatched = !request.latchedPresentation && latchedPresentation;
    // Synchronize unknown or risky observations. A fresh blank is only an
    // adaptive risk filter; it cannot reserve a later asynchronous flip.
    const auto presentParameters = DxgiPresentParameters::adaptive(
        latchedPresentation, DXGI_PRESENT_ALLOW_TEARING);
    feedback.nativePresentParametersValid = true;
    feedback.nativePresentSyncInterval = presentParameters.syncInterval;
    feedback.nativePresentFlags = presentParameters.flags;
    const uint64_t submissionTimeUs = LiGetMicroseconds();
    HRESULT hr = presentPreparedFrame(presentParameters);
    const uint64_t nativePresentEndUs = LiGetMicroseconds();
    if (request.collectDiagnostics &&
            m_VrrRasterSamplingRequested &&
            m_VrrRasterSourceValid) {
        feedback.nativeRasterAfterPresent = sampleVrrRaster();
    }
    feedback.nativePresentResultValid = true;
    feedback.nativePresentResult = static_cast<int64_t>(hr);
    if (request.collectDiagnostics || feedback.nativeRasterBeforePresent.queryResultValid) {
        feedback.nativePresentTimingValid = true;
        feedback.nativePresentStartUs = submissionTimeUs;
        feedback.nativePresentEndUs = nativePresentEndUs;
    }

    if (FAILED(hr)) {
        // Release before notifying the UI about device loss, but not before
        // all successful-Present observations below. Keeping the retained
        // renderer lock across the ID/statistics queries prevents a window or
        // mode reset from replacing the swapchain between Present() and the
        // evidence that is supposed to describe that same call.
        releasePreparedVrrFrame();
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "IDXGISwapChain::Present() failed on D3D11 VRR path: %x",
                     hr);
        queueRenderDeviceReset();
        feedback.cancelled = true;
        return feedback;
    }
    if (hr != S_OK) {
        // In particular, DXGI_STATUS_OCCLUDED is a successful HRESULT but
        // does not mean that the image reached a monitor.
        releasePreparedVrrFrame();
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                     "IDXGISwapChain::Present() returned non-display status on D3D11 VRR path: %x",
                     hr);
        feedback.cancelled = true;
        return feedback;
    }

    feedback.presented = true;
    feedback.submissionTimeValid = true;
    feedback.submissionTimeUs = submissionTimeUs;

    queryDxgiPresentation(feedback, request.collectDiagnostics);
    m_VrrPriorPresentCountValid = feedback.submissionIdValid;
    if (m_VrrPriorPresentCountValid) m_VrrPriorPresentCount = feedback.submissionId;
    m_VrrPriorFrameStatsValid = feedback.latchSampleValid;
    if (m_VrrPriorFrameStatsValid) {
        m_VrrPriorFrameStatsPresentCount = feedback.latchSubmissionId;
        m_VrrPriorFrameStatsTimeUs = feedback.latchTimeUs;
        m_VrrPriorFrameStatsPresentRefreshSequence = feedback.latchPresentRefreshSequence;
        m_VrrPriorFrameStatsRefreshSequence = feedback.latchRefreshSequence;
    }

    // Present(), both raster samples, and the DXGI ID/statistics queries are
    // now one state-consistent observation. Release only after their evidence
    // has been copied into feedback.
    releasePreparedVrrFrame();
    return feedback;
}

void D3D11VARenderer::queryDxgiPresentation(VrrPresentFeedback& feedback, bool collectDiagnostics)
{
    // Qualify the actual submission, not the mode requested by the user.
    // Prefer the output's fractional rate (e.g. 60000/1001) when available.
    if (m_DecoderParams.enableVsync && !m_DecoderParams.vrrDisplay &&
            feedback.nativePresentSyncInterval && !feedback.nativePresentFlags) {
        const auto& mode = m_VrrDisplayTiming;
        if (mode.pathValid && mode.pathRefreshNumerator && mode.pathRefreshDenominator) {
            feedback.captureFixedPeriodNs = (1000000000ULL * mode.pathRefreshDenominator +
                mode.pathRefreshNumerator / 2) / mode.pathRefreshNumerator;
        }
        else if (m_DecoderParams.vrrDisplayRefreshHz > 0) {
            feedback.captureFixedPeriodNs = 1000000000ULL / m_DecoderParams.vrrDisplayRefreshHz;
        }
    }

    // Observation-only presentation feedback. DXGI frame statistics describe
    // the most recent present that reached the screen, which may lag this
    // submission by several frames. PresentRefreshCount identifies its
    // refresh, but DXGI does not provide that refresh's timestamp.
    // SyncQPCTime is instead paired with SyncRefreshCount and is translated
    // onto the shared pacing clock as a raster-clock anchor. Never treat it as
    // the time of PresentRefreshCount. Failure (for example,
    // FRAME_STATISTICS_DISJOINT after a mode change or a composed swapchain)
    // leaves the sample invalid.
    UINT lastPresentCount = 0;
    if (collectDiagnostics) {
        feedback.submissionIdQueryStartUs = LiGetMicroseconds();
    }
    const HRESULT presentCountResult =
        m_SwapChain->GetLastPresentCount(&lastPresentCount);
    if (collectDiagnostics) {
        feedback.submissionIdQueryEndUs = LiGetMicroseconds();
    }
    feedback.submissionIdQueryResultValid = true;
    feedback.submissionIdQueryResult =
        static_cast<int64_t>(presentCountResult);
    if (presentCountResult == S_OK) {
        feedback.submissionIdValid = true;
        feedback.submissionId = lastPresentCount;
    }

    DXGI_FRAME_STATISTICS frameStats = {};
    uint64_t syncSampleTimeUs = 0;
    uint64_t syncQpcFrequency = 0;
    if (collectDiagnostics) {
        feedback.frameStatsQueryStartUs = LiGetMicroseconds();
    }
    const HRESULT frameStatsResult =
        m_SwapChain->GetFrameStatistics(&frameStats);
    feedback.captureDxgiObservedUs = LiGetMicroseconds();
    if (collectDiagnostics) {
        feedback.frameStatsQueryEndUs = feedback.captureDxgiObservedUs;
    }
    feedback.frameStatsQueryResultValid = true;
    feedback.frameStatsQueryResult =
        static_cast<int64_t>(frameStatsResult);
    feedback.frameStatsDisjoint = feedback.frameStatsDisjoint ||
        frameStatsResult == DXGI_ERROR_FRAME_STATISTICS_DISJOINT;
    const bool syncQpcTranslated =
        frameStatsResult == S_OK &&
        translateVrrSyncQpcTime(
            frameStats.SyncQPCTime, syncSampleTimeUs,
            syncQpcFrequency);
    if (frameStatsResult == S_OK &&
            frameStats.SyncQPCTime.QuadPart > 0 &&
            syncQpcFrequency != 0) {
        feedback.latchRawSyncQpcValid = true;
        feedback.latchRawSyncQpcTicks = static_cast<uint64_t>(
            frameStats.SyncQPCTime.QuadPart);
        feedback.latchRawSyncQpcFrequency = syncQpcFrequency;
        const VrrQpcClockCorrelation& correlation =
            vrrQpcClockCorrelation();
        if (correlation.valid &&
                correlation.referenceQpc > 0) {
            feedback.latchQpcCorrelationValid = true;
            feedback.latchQpcCorrelationReferenceTicks =
                static_cast<uint64_t>(correlation.referenceQpc);
            feedback.latchQpcCorrelationReferenceTimeUs =
                correlation.referenceTimeUs;
            feedback.latchQpcCorrelationSpanTicks =
                correlation.bracketSpanTicks;
        }
    }
    if (syncQpcTranslated) {
        feedback.latchSampleValid = true;
        feedback.latchTimeKind = Vrr13::PresentationTimeKind::RefreshReference;
        // Retain the schema-5 field name for compatibility. Its DXGI
        // semantics are the SyncRefreshCount clock sample documented above.
        feedback.latchTimeUs = syncSampleTimeUs;
        feedback.latchSubmissionId = frameStats.PresentCount;
        feedback.latchPresentRefreshSequence =
            frameStats.PresentRefreshCount;
        feedback.latchRefreshSequence = frameStats.SyncRefreshCount;
    }
}

VrrPresentFeedback D3D11VARenderer::cancelFrame()
{
    VrrPresentFeedback feedback;
    if (!m_VrrPresentationLocked) {
        lockPresentation();
        m_VrrPresentationLocked = true;
    }
    // A cancelled present still owns queued GPU reads. Drain its marker
    // before the worker may replace its deferred AVFrame or submit another
    // marker on this fence. No native Present is needed for cancellation.
    const bool completionFailed = m_VrrFramePrepared &&
        !finishVrrPresentReady(false);
    populateVrrGpuReadyFeedback(feedback);
    releasePreparedVrrFrame();
    if (completionFailed) {
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
    }
    feedback.cancelled = true;
    return feedback;
}

bool D3D11VARenderer::restoreFixedPresentation(VrrFallbackReason reason)
{
    // This is called synchronously only if the pacing worker could not start,
    // before it has prepared a frame.  ALLOW_TEARING is a swapchain capability,
    // not a requirement for every Present, so the existing swapchain safely
    // supports the legacy fixed path with Present(0, 0).  Do not recreate it.
    cancelFrame();
    if (m_CompositionPresenter.active()) {
        m_CompositionPresenter.reset();
        m_RenderTargetView.Reset();
        if (!setupSwapchainDependentResources()) {
            return false;
        }
        m_LastColorTrc = AVCOL_TRC_UNSPECIFIED;
    }
    // A failed worker startup falls back to the legacy Present-throttled path.
    // The creation flag must survive ResizeBuffers; simply stop CPU admission
    // waits and restore the ordinary queue limit on this still-valid chain.
    if (m_DxgiFrameLatencyHandle.IsValid()) {
        if (FAILED(m_SwapChain->SetMaximumFrameLatency(3))) return false;
        m_DxgiWaitableActive = false;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "DXGI waitable pacing disabled for fixed presentation fallback");
    }
    m_VrrSuspended = false;
    m_DecoderParams.enableVrr = false;
    m_VrrFallbackReason = reason == VrrFallbackReason::NoFallback ?
        VrrFallbackReason::InitializationFailed : reason;
    return true;
}

void D3D11VARenderer::setSuspended(bool suspended)
{
    m_VrrSuspended = suspended;
    if (suspended) {
        // Do not carry a pre-suspension scanout observation into the first
        // diagnostic sample after a window/mode transition.
        m_VrrPriorPresentCountValid = false;
        m_VrrPriorFrameStatsValid = false;
    }
}

uint64_t D3D11VARenderer::previousDisplayTimeUs(uint64_t presentId)
{
    lockPresentation();
    const auto displayed = m_VrrSuspended ? 0 :
        m_CompositionPresenter.previousDisplayTimeUs(presentId, LiGetMicroseconds);
    unlockPresentation();
    return displayed;
}

void D3D11VARenderer::refreshDisplayedFrame(uint64_t priorId, uint64_t nextSlotUs, uint64_t periodUs)
{
    uint64_t refreshId = 0;
    lockPresentation();
    if (m_CompositionGapRefresh && !m_VrrSuspended && !m_VrrFramePrepared)
        m_CompositionPresenter.refreshDisplayedFrame(priorId, nextSlotUs, periodUs,
                                                      LiGetMicroseconds, refreshId);
    unlockPresentation();
    if (refreshId) {
        ++m_AcceptedGapRefreshes;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Composition gap refresh present %llu repeats %llu",
                     static_cast<unsigned long long>(refreshId), static_cast<unsigned long long>(priorId));
    }
}

void D3D11VARenderer::clearScheduledPresentation()
{
    if (!m_CompositionPresenter.active()) return;
    const bool acquireLock = !m_VrrPresentationLocked;
    if (acquireLock) lockPresentation();
    const HRESULT hr = m_CompositionPresenter.clearQueuedPresents();
    if (acquireLock) unlockPresentation();
    if (FAILED(hr)) queueRenderDeviceReset();
}

void D3D11VARenderer::refreshVrrDisplayTiming()
{
    m_VrrDisplayTiming = {};
    closeVrrRasterSource();
    m_VrrDisplayTiming.queryResultValid = true;
    if (m_VrrWindowHandle == nullptr) {
        m_VrrDisplayTiming.queryResult = ERROR_INVALID_WINDOW_HANDLE;
        return;
    }

    MONITORINFOEXW monitorInfo = {};
    monitorInfo.cbSize = sizeof(monitorInfo);
    const HMONITOR monitor = MonitorFromWindow(
        m_VrrWindowHandle, MONITOR_DEFAULTTONEAREST);
    if (monitor == nullptr ||
            !GetMonitorInfoW(monitor, &monitorInfo)) {
        m_VrrDisplayTiming.queryResult = GetLastError();
        return;
    }

    // Open the raster for the final adaptive-flip veto and optional alignment
    // diagnostics. Protection also requires the unique physical path below;
    // an opened source alone must never qualify a cloned/ambiguous output.
    {
        D3DKMT_OPENADAPTERFROMGDIDISPLAYNAME openAdapter = {};
        wcsncpy_s(openAdapter.DeviceName, monitorInfo.szDevice, _TRUNCATE);
        const NTSTATUS openResult =
            D3DKMTOpenAdapterFromGdiDisplayName(&openAdapter);
        m_VrrRasterOpenResultValid = true;
        m_VrrRasterOpenResult = static_cast<int64_t>(openResult);
        if (openResult == 0) {
            m_VrrRasterSourceValid = true;
            m_VrrRasterMonitor = monitor;
            m_VrrRasterAdapter = openAdapter.hAdapter;
            m_VrrRasterVidPnSourceId = openAdapter.VidPnSourceId;
        }
    }

    // Windows 11 can expose a virtual desktop refresh independently from the
    // physical signal refresh. Prefer that view, then fall back for older
    // systems that reject the newer query flag.
    constexpr UINT32 queryFlagSets[] = {
        QDC_ONLY_ACTIVE_PATHS |
            QDC_VIRTUAL_MODE_AWARE |
            QDC_VIRTUAL_REFRESH_RATE_AWARE,
        QDC_ONLY_ACTIVE_PATHS | QDC_VIRTUAL_MODE_AWARE,
        QDC_ONLY_ACTIVE_PATHS,
    };
    std::vector<DISPLAYCONFIG_PATH_INFO> paths;
    std::vector<DISPLAYCONFIG_MODE_INFO> modes;
    LONG queryResult = ERROR_INVALID_PARAMETER;
    for (UINT32 flags : queryFlagSets) {
        for (int attempt = 0; attempt < 3; ++attempt) {
            UINT32 pathCount = 0;
            UINT32 modeCount = 0;
            queryResult = GetDisplayConfigBufferSizes(
                flags, &pathCount, &modeCount);
            if (queryResult != ERROR_SUCCESS) {
                break;
            }
            paths.assign(pathCount, DISPLAYCONFIG_PATH_INFO {});
            modes.assign(modeCount, DISPLAYCONFIG_MODE_INFO {});
            queryResult = QueryDisplayConfig(
                flags, &pathCount,
                paths.empty() ? nullptr : paths.data(),
                &modeCount,
                modes.empty() ? nullptr : modes.data(),
                nullptr);
            if (queryResult == ERROR_SUCCESS) {
                paths.resize(pathCount);
                modes.resize(modeCount);
                break;
            }
            if (queryResult != ERROR_INSUFFICIENT_BUFFER) {
                break;
            }
        }
        if (queryResult == ERROR_SUCCESS ||
                queryResult != ERROR_INVALID_PARAMETER) {
            break;
        }
    }
    m_VrrDisplayTiming.queryResult =
        static_cast<uint32_t>(queryResult);
    if (queryResult != ERROR_SUCCESS) {
        return;
    }

    VrrDisplayTimingSnapshot matchedTiming;
    uint32_t matchedPaths = 0;
    for (const DISPLAYCONFIG_PATH_INFO& path : paths) {
        DISPLAYCONFIG_SOURCE_DEVICE_NAME sourceName = {};
        sourceName.header.type = DISPLAYCONFIG_DEVICE_INFO_GET_SOURCE_NAME;
        sourceName.header.size = sizeof(sourceName);
        sourceName.header.adapterId = path.sourceInfo.adapterId;
        sourceName.header.id = path.sourceInfo.id;
        if (DisplayConfigGetDeviceInfo(&sourceName.header) !=
                ERROR_SUCCESS ||
                _wcsicmp(sourceName.viewGdiDeviceName,
                         monitorInfo.szDevice) != 0) {
            continue;
        }

        ++matchedPaths;
        matchedTiming.queryResultValid = true;
        matchedTiming.queryResult = ERROR_SUCCESS;
        matchedTiming.pathValid = true;
        matchedTiming.pathFlags = path.flags;
        matchedTiming.targetAvailable =
            path.targetInfo.targetAvailable != FALSE;
        matchedTiming.sourceAdapterLuid =
            packLuid(path.sourceInfo.adapterId);
        matchedTiming.sourceId = path.sourceInfo.id;
        matchedTiming.targetAdapterLuid =
            packLuid(path.targetInfo.adapterId);
        matchedTiming.targetId = path.targetInfo.id;
        matchedTiming.outputTechnology =
            static_cast<uint32_t>(
                path.targetInfo.outputTechnology);
        matchedTiming.rotation =
            static_cast<uint32_t>(path.targetInfo.rotation);
        matchedTiming.scaling =
            static_cast<uint32_t>(path.targetInfo.scaling);
        matchedTiming.pathRefreshNumerator =
            path.targetInfo.refreshRate.Numerator;
        matchedTiming.pathRefreshDenominator =
            path.targetInfo.refreshRate.Denominator;

        const bool virtualMode =
            (path.flags & DISPLAYCONFIG_PATH_SUPPORT_VIRTUAL_MODE) != 0;
        const UINT32 targetModeIndex = virtualMode ?
            path.targetInfo.targetModeInfoIdx :
            path.targetInfo.modeInfoIdx;
        const UINT32 invalidTargetModeIndex = virtualMode ?
            DISPLAYCONFIG_PATH_TARGET_MODE_IDX_INVALID :
            DISPLAYCONFIG_PATH_MODE_IDX_INVALID;
        if (targetModeIndex == invalidTargetModeIndex ||
                targetModeIndex >= modes.size()) {
            continue;
        }
        const DISPLAYCONFIG_MODE_INFO& mode = modes[targetModeIndex];
        if (mode.infoType != DISPLAYCONFIG_MODE_INFO_TYPE_TARGET ||
                mode.id != path.targetInfo.id ||
                mode.adapterId.HighPart !=
                    path.targetInfo.adapterId.HighPart ||
                mode.adapterId.LowPart !=
                    path.targetInfo.adapterId.LowPart) {
            continue;
        }

        const DISPLAYCONFIG_VIDEO_SIGNAL_INFO& signal =
            mode.targetMode.targetVideoSignalInfo;
        matchedTiming.signalValid = true;
        matchedTiming.signalPixelRateHz = signal.pixelRate;
        matchedTiming.signalHSyncNumerator =
            signal.hSyncFreq.Numerator;
        matchedTiming.signalHSyncDenominator =
            signal.hSyncFreq.Denominator;
        matchedTiming.signalVSyncNumerator =
            signal.vSyncFreq.Numerator;
        matchedTiming.signalVSyncDenominator =
            signal.vSyncFreq.Denominator;
        matchedTiming.signalActiveWidth = signal.activeSize.cx;
        matchedTiming.signalActiveHeight = signal.activeSize.cy;
        matchedTiming.signalTotalWidth = signal.totalSize.cx;
        matchedTiming.signalTotalHeight = signal.totalSize.cy;
        // Preserve the complete union word. Bits 0..15 are videoStandard,
        // bits 16..21 are the Miracast VSync divider, and the remainder is
        // reserved. Keeping the raw value avoids hiding future driver data.
        matchedTiming.signalAdditionalInfoRaw = signal.videoStandard;
        matchedTiming.signalScanLineOrdering =
            static_cast<uint32_t>(signal.scanLineOrdering);
    }

    // A cloned source can map the same GDI name to more than one target.
    // Refuse to guess which physical signal owns the window.
    if (matchedPaths == 1) {
        m_VrrDisplayTiming = matchedTiming;
    }
}

void D3D11VARenderer::closeVrrRasterSource()
{
    if (m_VrrRasterSourceValid) {
        D3DKMT_CLOSEADAPTER closeAdapter = {};
        closeAdapter.hAdapter = m_VrrRasterAdapter;
        D3DKMTCloseAdapter(&closeAdapter);
    }
    m_VrrRasterOpenResultValid = false;
    m_VrrRasterOpenResult = 0;
    m_VrrRasterSourceValid = false;
    m_VrrRasterMonitor = nullptr;
    m_VrrRasterAdapter = 0;
    m_VrrRasterVidPnSourceId = 0;
}

VrrNativeRasterSample D3D11VARenderer::sampleVrrRaster() const
{
    if (!m_VrrRasterSamplingRequested) {
        return {};
    }
    return queryVrrRaster();
}

VrrNativeRasterSample D3D11VARenderer::queryVrrRaster() const
{
    VrrNativeRasterSample sample;
    if (!m_VrrRasterSourceValid) {
        return sample;
    }

    D3DKMT_GETSCANLINE query = {};
    query.hAdapter = m_VrrRasterAdapter;
    query.VidPnSourceId = m_VrrRasterVidPnSourceId;
    sample.queryStartUs = LiGetMicroseconds();
    const NTSTATUS queryResult = D3DKMTGetScanLine(&query);
    sample.queryEndUs = LiGetMicroseconds();
    sample.queryResultValid = true;
    sample.queryResult = static_cast<int64_t>(queryResult);
    if (queryResult == 0) {
        sample.inVerticalBlank = query.InVerticalBlank != FALSE;
        sample.scanLine = query.ScanLine;
    }
    return sample;
}

bool D3D11VARenderer::setupRenderingResources()
{
    HRESULT hr;

    m_RenderDeviceContext->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

    // We use a common vertex shader for all pixel shaders
    {
        QByteArray vertexShaderBytecode = Path::readDataFile("d3d11_vertex.fxc");

        ComPtr<ID3D11VertexShader> vertexShader;
        hr = m_RenderDevice->CreateVertexShader(vertexShaderBytecode.constData(), vertexShaderBytecode.length(), nullptr, &vertexShader);
        if (SUCCEEDED(hr)) {
            m_RenderDeviceContext->VSSetShader(vertexShader.Get(), nullptr, 0);
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateVertexShader() failed: %x",
                         hr);
            return false;
        }

        const D3D11_INPUT_ELEMENT_DESC vertexDesc[] =
        {
            { "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 8, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        };
        ComPtr<ID3D11InputLayout> inputLayout;
        hr = m_RenderDevice->CreateInputLayout(vertexDesc, ARRAYSIZE(vertexDesc), vertexShaderBytecode.constData(), vertexShaderBytecode.length(), &inputLayout);
        if (SUCCEEDED(hr)) {
            m_RenderDeviceContext->IASetInputLayout(inputLayout.Get());
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateInputLayout() failed: %x",
                         hr);
            return false;
        }
    }

    {
        QByteArray overlayPixelShaderBytecode = Path::readDataFile("d3d11_overlay_pixel.fxc");

        hr = m_RenderDevice->CreatePixelShader(overlayPixelShaderBytecode.constData(), overlayPixelShaderBytecode.length(), nullptr, &m_OverlayPixelShader);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreatePixelShader() failed: %x",
                         hr);
            return false;
        }
    }

    for (int i = 0; i < PixelShaders::_COUNT; i++)
    {
        QByteArray videoPixelShaderBytecode = Path::readDataFile(k_VideoShaderNames[i]);

        hr = m_RenderDevice->CreatePixelShader(videoPixelShaderBytecode.constData(), videoPixelShaderBytecode.length(), nullptr, &m_VideoPixelShaders[i]);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreatePixelShader() failed: %x",
                         hr);
            return false;
        }
    }

    // We use a common sampler for all pixel shaders
    {
        D3D11_SAMPLER_DESC samplerDesc = {};
        samplerDesc.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        samplerDesc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
        samplerDesc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
        samplerDesc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        samplerDesc.MipLODBias = 0.0f;
        samplerDesc.MaxAnisotropy = 1;
        samplerDesc.ComparisonFunc = D3D11_COMPARISON_ALWAYS;
        samplerDesc.MinLOD = 0.0f;
        samplerDesc.MaxLOD = D3D11_FLOAT32_MAX;

        ComPtr<ID3D11SamplerState> sampler;
        hr = m_RenderDevice->CreateSamplerState(&samplerDesc,  &sampler);
        if (SUCCEEDED(hr)) {
            m_RenderDeviceContext->PSSetSamplers(0, 1, sampler.GetAddressOf());
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateSamplerState() failed: %x",
                         hr);
            return false;
        }
    }

    // We use a common index buffer for all geometry
    {
        const int indexes[] = {0, 1, 2, 3, 2, 1};
        D3D11_BUFFER_DESC indexBufferDesc = {};
        indexBufferDesc.ByteWidth = sizeof(indexes);
        indexBufferDesc.Usage = D3D11_USAGE_IMMUTABLE;
        indexBufferDesc.BindFlags = D3D11_BIND_INDEX_BUFFER;
        indexBufferDesc.CPUAccessFlags = 0;
        indexBufferDesc.MiscFlags = 0;
        indexBufferDesc.StructureByteStride = sizeof(int);

        D3D11_SUBRESOURCE_DATA indexBufferData = {};
        indexBufferData.pSysMem = indexes;
        indexBufferData.SysMemPitch = sizeof(int);

        ComPtr<ID3D11Buffer> indexBuffer;
        hr = m_RenderDevice->CreateBuffer(&indexBufferDesc, &indexBufferData, &indexBuffer);
        if (SUCCEEDED(hr)) {
            m_RenderDeviceContext->IASetIndexBuffer(indexBuffer.Get(), DXGI_FORMAT_R32_UINT, 0);
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateBuffer() failed: %x",
                         hr);
            return false;
        }
    }

    // Create our overlay blend state
    {
        D3D11_BLEND_DESC blendDesc = {};
        blendDesc.AlphaToCoverageEnable = FALSE;
        blendDesc.IndependentBlendEnable = FALSE;
        blendDesc.RenderTarget[0].BlendEnable = TRUE;
        blendDesc.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
        blendDesc.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
        blendDesc.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        blendDesc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        blendDesc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
        blendDesc.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        blendDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;

        hr = m_RenderDevice->CreateBlendState(&blendDesc, &m_OverlayBlendState);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateBlendState() failed: %x",
                         hr);
            return false;
        }
    }

    // Create and bind our video blend state
    {
        D3D11_BLEND_DESC blendDesc = {};
        blendDesc.AlphaToCoverageEnable = FALSE;
        blendDesc.IndependentBlendEnable = FALSE;
        blendDesc.RenderTarget[0].BlendEnable = FALSE;
        blendDesc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;

        hr = m_RenderDevice->CreateBlendState(&blendDesc, &m_VideoBlendState);
        if (SUCCEEDED(hr)) {
            m_RenderDeviceContext->OMSetBlendState(m_VideoBlendState.Get(), nullptr, 0xffffffff);
        }
        else {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateBlendState() failed: %x",
                         hr);
            return false;
        }
    }

    if (!setupSwapchainDependentResources()) {
        return false;
    }

    return true;
}

bool D3D11VARenderer::setupSwapchainDependentResources()
{
    m_Repair.resetHistory();
    HRESULT hr;

    // Create our render target view
    {
        ComPtr<ID3D11Resource> backBufferResource;
        hr = m_SwapChain->GetBuffer(0, IID_PPV_ARGS(&backBufferResource));
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "IDXGISwapChain::GetBuffer() failed: %x",
                         hr);
            return false;
        }

        hr = m_RenderDevice->CreateRenderTargetView(backBufferResource.Get(), nullptr, &m_RenderTargetView);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateRenderTargetView() failed: %x",
                         hr);
            return false;
        }
    }

    // Set a viewport that fills the window
    {
        D3D11_VIEWPORT viewport;

        viewport.TopLeftX = 0;
        viewport.TopLeftY = 0;
        viewport.Width = m_DisplayWidth;
        viewport.Height = m_DisplayHeight;
        viewport.MinDepth = 0;
        viewport.MaxDepth = 1;

        m_RenderDeviceContext->RSSetViewports(1, &viewport);
    }

    return true;
}

// NB: This can be called more than once (and with different frame dimensions!)
bool D3D11VARenderer::setupFrameRenderingResources(AVHWFramesContext* framesContext)
{
    auto d3d11vaFramesContext = (AVD3D11VAFramesContext*)framesContext->hwctx;

    // Open the decoder texture array on the renderer device if we're using separate devices
    if (m_DecodeDevice != m_RenderDevice) {
        ComPtr<IDXGIResource1> dxgiDecoderResource;

        HRESULT hr = d3d11vaFramesContext->texture_infos->texture->QueryInterface(IID_PPV_ARGS(&dxgiDecoderResource));
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Texture2D::QueryInterface(IDXGIResource1) failed: %x",
                         hr);
            return false;
        }

        HANDLE sharedHandle;
        hr = dxgiDecoderResource->CreateSharedHandle(nullptr, DXGI_SHARED_RESOURCE_READ, nullptr, &sharedHandle);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "IDXGIResource1::CreateSharedHandle() failed: %x",
                         hr);
            return false;
        }

        hr = m_RenderDevice->OpenSharedResource1(sharedHandle, IID_PPV_ARGS(&m_RenderSharedTextureArray));
        CloseHandle(sharedHandle);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device1::OpenSharedResource1() failed: %x",
                         hr);
            return false;
        }
    }
    else {
        d3d11vaFramesContext->texture_infos->texture->AddRef();
        m_RenderSharedTextureArray.Attach(d3d11vaFramesContext->texture_infos->texture);
    }

    // Query the format of the underlying texture array
    D3D11_TEXTURE2D_DESC textureDesc;
    m_RenderSharedTextureArray->GetDesc(&textureDesc);
    m_TextureFormat = textureDesc.Format;

    if (m_BindDecoderOutputTextures) {
        // Create SRVs for all textures in the decoder pool
        if (!setupTexturePoolViews(framesContext)) {
            return false;
        }
    }
    else {
        // Create our internal texture to copy and render
        if (!setupVideoTexture(framesContext)) {
            return false;
        }
    }

    return true;
}

std::vector<DXGI_FORMAT> D3D11VARenderer::getVideoTextureSRVFormats()
{
    if (m_DecoderParams.videoFormat & VIDEO_FORMAT_MASK_YUV444) {
        // YUV 4:4:4 formats don't use a second SRV
        return { (m_DecoderParams.videoFormat & VIDEO_FORMAT_MASK_10BIT) ?
                    DXGI_FORMAT_R10G10B10A2_UNORM : DXGI_FORMAT_R8G8B8A8_UNORM };
    }
    else if (m_DecoderParams.videoFormat & VIDEO_FORMAT_MASK_10BIT) {
        return { DXGI_FORMAT_R16_UNORM, DXGI_FORMAT_R16G16_UNORM };
    }
    else {
        return { DXGI_FORMAT_R8_UNORM, DXGI_FORMAT_R8G8_UNORM };
    }
}

bool D3D11VARenderer::setupVideoTexture(AVHWFramesContext* framesContext)
{
    SDL_assert(!m_BindDecoderOutputTextures);

    HRESULT hr;
    D3D11_TEXTURE2D_DESC texDesc = {};

    texDesc.Width = framesContext->width;
    texDesc.Height = framesContext->height;
    texDesc.MipLevels = 1;
    texDesc.ArraySize = 1;
    texDesc.Format = m_TextureFormat;
    texDesc.SampleDesc.Quality = 0;
    texDesc.SampleDesc.Count = 1;
    texDesc.Usage = D3D11_USAGE_DEFAULT;
    texDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    texDesc.CPUAccessFlags = 0;
    texDesc.MiscFlags = 0;

    hr = m_RenderDevice->CreateTexture2D(&texDesc, nullptr, &m_VideoTexture);
    if (FAILED(hr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "ID3D11Device::CreateTexture2D() failed: %x",
                     hr);
        return false;
    }

    // We will only have one set of SRVs
    m_VideoTextureResourceViews.resize(1);

    // Create SRVs for the texture
    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc = {};
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MostDetailedMip = 0;
    srvDesc.Texture2D.MipLevels = 1;
    size_t srvIndex = 0;
    for (DXGI_FORMAT srvFormat : getVideoTextureSRVFormats()) {
        SDL_assert(srvIndex < m_VideoTextureResourceViews[0].size());

        srvDesc.Format = srvFormat;
        hr = m_RenderDevice->CreateShaderResourceView(m_VideoTexture.Get(), &srvDesc, &m_VideoTextureResourceViews[0][srvIndex]);
        if (FAILED(hr)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "ID3D11Device::CreateShaderResourceView() failed: %x",
                         hr);
            return false;
        }

        srvIndex++;
    }

    return true;
}

bool D3D11VARenderer::setupTexturePoolViews(AVHWFramesContext* framesContext)
{
    AVD3D11VAFramesContext* d3d11vaFramesContext = (AVD3D11VAFramesContext*)framesContext->hwctx;

    SDL_assert(m_BindDecoderOutputTextures);

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc = {};
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY;
    srvDesc.Texture2DArray.MostDetailedMip = 0;
    srvDesc.Texture2DArray.MipLevels = 1;
    srvDesc.Texture2DArray.ArraySize = 1;

    m_VideoTextureResourceViews.resize(framesContext->initial_pool_size);

    // Create luminance and chrominance SRVs for each texture in the pool
    for (int i = 0; i < framesContext->initial_pool_size; i++) {
        HRESULT hr;

        // Our rendering logic depends on the texture index working to map into our SRV array
        SDL_assert(i == d3d11vaFramesContext->texture_infos[i].index);

        srvDesc.Texture2DArray.FirstArraySlice = d3d11vaFramesContext->texture_infos[i].index;

        size_t srvIndex = 0;
        for (DXGI_FORMAT srvFormat : getVideoTextureSRVFormats()) {
            SDL_assert(srvIndex < m_VideoTextureResourceViews[i].size());

            srvDesc.Format = srvFormat;
            hr = m_RenderDevice->CreateShaderResourceView(m_RenderSharedTextureArray.Get(),
                                                          &srvDesc,
                                                          &m_VideoTextureResourceViews[i][srvIndex]);
            if (FAILED(hr)) {
                SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                             "ID3D11Device::CreateShaderResourceView() failed: %x",
                             hr);
                return false;
            }

            srvIndex++;
        }
    }

    return true;
}

QString D3D11VARenderer::getCalibrationIdentity()
{
    ComPtr<IDXGIDevice> device;
    ComPtr<IDXGIAdapter> adapter;
    DXGI_ADAPTER_DESC desc{};
    LARGE_INTEGER driver{};
    if (!m_RenderDevice || FAILED(m_RenderDevice.As(&device)) ||
        FAILED(device->GetAdapter(&adapter)) || FAILED(adapter->GetDesc(&desc)) ||
        FAILED(adapter->CheckInterfaceSupport(__uuidof(IDXGIDevice), &driver))) return {};
    // Old readiness samples mixed asynchronous output with GPU completion.
    // Start fresh instead of restoring a buffer seed learned from that floor.
    return QString("D3D11|%1|%2|%3|%4|%5|%6|%7|allow-tearing=%8|decode-readiness=2|native-scheduled=%9")
        .arg(desc.VendorId).arg(desc.DeviceId).arg(desc.SubSysId).arg(desc.Revision)
        .arg(driver.QuadPart).arg(m_DecodeDevice == m_RenderDevice)
        .arg(m_CompositionPresenter.active() ? "composition" : "dxgi")
        .arg(1).arg(m_CompositionPresenter.active() ? 1 : 0) +
        (m_DxgiWaitableActive ? QString("|waitable=2") : QString()) +
        (m_RepairMarginUs ? QString("|fsr-judder=1") : QString());
}
