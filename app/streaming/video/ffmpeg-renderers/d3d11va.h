#pragma once

#include "dxgipresent.h"
#include "fsr/d3d11repair.h"
#include "dxgiwaitable.h"
#include "d3d11composition.h"
#include "d3d11decodecompletion.h"
#include "d3d11pyrowave.h"
#include "d3d11presentpolicy.h"
#include "ivrrframepresenter.h"
#include "renderer.h"

#include <d3d11_4.h>
#include <d3dkmthk.h>
#include <dxgi1_6.h>

#include <memory>
#include <thread>

extern "C" {
#include <libavutil/hwcontext_d3d11va.h>
}

#include <wrl/client.h>
#include <wrl/wrappers/corewrappers.h>

class D3D11VARenderer : public IFFmpegRenderer, public IVrrFramePresenter
{
public:
    QString getCalibrationIdentity() override;
    D3D11VARenderer(int decoderSelectionPass);
    virtual ~D3D11VARenderer() override;
    virtual bool initialize(PDECODER_PARAMETERS params) override;
    virtual bool prepareDecoderContext(AVCodecContext* context, AVDictionary**) override;
    virtual bool prepareDecoderContextInGetFormat(AVCodecContext* context, AVPixelFormat pixelFormat) override;
    virtual void renderFrame(AVFrame* frame) override;
    void renderFrameWithCaptureTiming(AVFrame* frame, const CapturePresentObserver& observer) override;
    VrrNativePresentationBackend sptpBackend() const override {
        return m_CompositionPresenter.active() ? VrrNativePresentationBackend::Composition :
                                                 VrrNativePresentationBackend::Unknown;
    }
    virtual IVrrFramePresenter* getVrrFramePresenter() override;

    // DXGI can switch to interval one; composition always provides native
    // presentation ordering. Both can honor a protected slot without a CPU floor.
    virtual bool canLatchAdaptivePresent() const override { return true; }
    // A VRR display flips each frame as it is presented; fixed refresh with
    // V-Sync waits for a refresh.
    bool alwaysSynchronizesAdaptivePresent() const override {
        return m_CompositionPresenter.active() || (m_DecoderParams.enableVsync && !m_DecoderParams.vrrDisplay);
    }
    bool supportsScheduledPresentation() const override { return m_CompositionPresenter.active(); }
    unsigned judderRepairMarginUs() const override { return m_RepairMarginUs; }
    bool probeNativePresentation(bool, bool borderless) override;
    bool supportsUltraLowLatencyVrr() const override { return m_CompositionPresenter.active(); }
    uint64_t previousDisplayTimeUs(uint64_t presentId) override;
    bool supportsGapRefresh() const override { return m_CompositionGapRefresh; }
    void refreshDisplayedFrame(uint64_t priorId, uint64_t nextSlotUs, uint64_t periodUs) override;
    void clearScheduledPresentation() override;
    void interruptFrameWait(bool stopping) override { m_DxgiAdmission.interrupt(stopping); }
    virtual VrrFallbackReason checkSupport() const override;
    virtual uint64_t captureDecodeBoundary() override;
    uint64_t waitForDecode(AVFrame* frame, uint64_t decodeBoundary) override;
    VrrDecodeReadiness observeDecodeReadiness(AVFrame* frame, uint64_t decodeBoundary) override;
    void prepareBeforeDecodeReady(AVFrame* frame) override;
    virtual VrrPrepareResult prepareFrame(AVFrame* frame,
                                          uint64_t decodeBoundary) override;
    VrrPrepareResult prepareFrame(AVFrame* frame, uint64_t decodeBoundary,
                                  const VrrPresentRequest& request) override;
    virtual VrrPresentFeedback presentAdaptive(
        const VrrPresentRequest& request) override;
    virtual VrrPresentFeedback cancelFrame() override;
    virtual void setSuspended(bool suspended) override;
    virtual bool restoreFixedPresentation(VrrFallbackReason reason) override;

    virtual void notifyOverlayUpdated(Overlay::OverlayType) override;
    virtual bool notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO stateInfo) override;
    virtual int getRendererAttributes() override;
    virtual int getDecoderCapabilities() override;
    virtual InitFailureReason getInitFailureReason() override;
    virtual IPyroWaveSurfacePool* getPyroWaveSurfacePool() override;

    enum PixelShaders {
        GENERIC_YUV_420,
        GENERIC_AYUV,
        GENERIC_Y410,
        GENERIC_YUV_PLANAR,
        _COUNT
    };

private:
    static void lockContext(void* lock_ctx);
    static void unlockContext(void* lock_ctx);
    void lockPresentation();
    void unlockPresentation();

    bool setupRenderingResources();
    bool m_CompositionRequested = false;
    bool m_CompositionQueueBeforeReady = false;
    bool m_CompositionOverlapRenderSetup = false;
    bool m_CompositionGapRefresh = false;
    uint64_t m_AcceptedGapRefreshes = 0;
    uint64_t m_PyroWaveSetupFence = 0;
    uint64_t m_OverlappedRenderSetups = 0;
    uint64_t m_OverlappedRenderSetupUs = 0;
    Microsoft::WRL::Wrappers::HandleT<Microsoft::WRL::Wrappers::HandleTraits::HANDLENullTraits> m_DxgiFrameLatencyHandle;
    DxgiWaitable::Admission m_DxgiAdmission;
    bool m_DxgiWaitableActive = false;
    uint64_t m_DxgiWaitWarningUs = 0;
    D3D11CompositionPresenter m_CompositionPresenter;
    uint64_t m_CompositionPresentId = 0;
    bool m_CompositionModeLogged = false;
    std::vector<DXGI_FORMAT> getVideoTextureSRVFormats();
    bool setupFrameRenderingResources(AVHWFramesContext* framesContext);
    bool setupSwapchainDependentResources();
    bool setupVideoTexture(AVHWFramesContext* framesContext); // for !m_BindDecoderOutputTextures
    bool setupTexturePoolViews(AVHWFramesContext* framesContext); // for m_BindDecoderOutputTextures
    bool prepareFrameForPresent(AVFrame* frame, uint64_t decodeBoundary = 0,
                                const VrrPresentRequest* request = nullptr,
                                VrrPrepareResult* result = nullptr);
    D3D11JudderRepair m_Repair;
    unsigned m_RepairMarginUs = 0;
    unsigned m_RepairPasses = 0;
    bool initializeVrrPresentReadyFence();
    bool beginVrrPresentReady();
    bool finishVrrPresentReady(bool releasePresentationWhileWaiting);
    HRESULT presentPreparedFrame(const DxgiPresentParameters& parameters,
                                 VrrPresentFeedback* capture = nullptr);
    void queryDxgiPresentation(VrrPresentFeedback& feedback, bool collectDiagnostics);
    UINT legacyPresentFlags() const;
    void initializeVrrPresentationState(SDL_Window* window,
                                        DXGI_SWAP_CHAIN_DESC1* swapChainDesc);
    void refreshVrrDisplayState();
    void refreshVrrDisplayTiming();
    void closeVrrRasterSource();
    VrrNativeRasterSample sampleVrrRaster() const;
    VrrNativeRasterSample queryVrrRaster() const;
    void populateVrrGpuReadyFeedback(VrrPresentFeedback& feedback) const;
    VrrFallbackReason evaluateVrrEligibility(
        bool prioritizeOutputCompatibility);
    bool retirePreparedVrrFrameForMutation();
    void releasePreparedVrrFrame();
    void queueRenderDeviceReset();
    void renderOverlay(Overlay::OverlayType type);
    bool createOverlayVertexBuffer(Overlay::OverlayType type, int width, int height, Microsoft::WRL::ComPtr<ID3D11Buffer>& newVertexBuffer);
    void bindColorConversion(bool frameChanged, AVFrame* frame);
    void bindVideoVertexBuffer(bool frameChanged, AVFrame* frame);
    bool renderVideo(AVFrame* frame, uint64_t decodeBoundary = 0);
    bool renderPyroWaveVideo(AVFrame* frame, PyroWaveFrameRef* ref);
    void bindPyroWaveRenderState(AVFrame* frame);
    VrrDecodeReadiness waitForPyroWaveDecode(const PyroWaveFrameRef* ref);
    bool isPyroWave() const { return (m_DecoderParams.videoFormat & VIDEO_FORMAT_MASK_PYROWAVE) != 0; }
    bool checkDecoderSupport(IDXGIAdapter* adapter);
    bool createDeviceByAdapterIndex(int adapterIndex, bool* adapterNotFound = nullptr);
    bool setupSharedDevice(IDXGIAdapter1* adapter);
    bool createSharedFencePair(UINT64 initialValue,
                               ID3D11Device5* dev1, ID3D11Device5* dev2,
                               Microsoft::WRL::ComPtr<ID3D11Fence>& dev1Fence,
                               Microsoft::WRL::ComPtr<ID3D11Fence>& dev2Fence);

    int m_DecoderSelectionPass;
    int m_DevicesWithFL11Support;
    int m_DevicesWithCodecSupport;

    enum class SupportedFenceType {
        None,
        NonMonitored,
        Monitored,
    };

    struct VrrDisplayTimingSnapshot {
        bool queryResultValid = false;
        uint32_t queryResult = 0;
        bool pathValid = false;
        uint32_t pathFlags = 0;
        bool targetAvailable = false;
        uint64_t sourceAdapterLuid = 0;
        uint32_t sourceId = 0;
        uint64_t targetAdapterLuid = 0;
        uint32_t targetId = 0;
        uint32_t outputTechnology = 0;
        uint32_t rotation = 0;
        uint32_t scaling = 0;
        uint32_t pathRefreshNumerator = 0;
        uint32_t pathRefreshDenominator = 0;
        bool signalValid = false;
        uint64_t signalPixelRateHz = 0;
        uint32_t signalHSyncNumerator = 0;
        uint32_t signalHSyncDenominator = 0;
        uint32_t signalVSyncNumerator = 0;
        uint32_t signalVSyncDenominator = 0;
        uint32_t signalActiveWidth = 0;
        uint32_t signalActiveHeight = 0;
        uint32_t signalTotalWidth = 0;
        uint32_t signalTotalHeight = 0;
        uint32_t signalAdditionalInfoRaw = 0;
        uint32_t signalScanLineOrdering = 0;
    };

    bool m_DebugLayer;
    Microsoft::WRL::ComPtr<IDXGIFactory5> m_Factory;
    // m_AdapterIndex identifies the output selected by SDL.  The renderer
    // may fall back to another adapter for decoding, so retain that index
    // separately for the VRR same-GPU check.
    int m_AdapterIndex;
    int m_RenderAdapterIndex;
    bool m_VrrRenderAdapterLuidValid;
    uint64_t m_VrrRenderAdapterLuid;
    Microsoft::WRL::ComPtr<ID3D11Device5> m_RenderDevice, m_DecodeDevice;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext4> m_RenderDeviceContext, m_DecodeDeviceContext;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_RenderSharedTextureArray;
    Microsoft::WRL::ComPtr<IDXGISwapChain4> m_SwapChain;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_RenderTargetView;
    Microsoft::WRL::ComPtr<ID3D11BlendState> m_VideoBlendState;
    Microsoft::WRL::ComPtr<ID3D11BlendState> m_OverlayBlendState;

    SupportedFenceType m_FenceType;
    Microsoft::WRL::ComPtr<ID3D11Fence> m_DecodeD2RFence, m_RenderD2RFence;
    UINT64 m_D2RFenceValue;
    Microsoft::WRL::ComPtr<ID3D11Fence> m_DecodeR2DFence, m_RenderR2DFence;
    UINT64 m_R2DFenceValue;
    // FFmpeg's D3D11VA lock for the decode device's immediate context.
    SDL_mutex* m_ContextLock;
    // Render context, swapchain and prepared VRR frame state. It includes
    // m_ContextLock only when decode and render share one immediate context.
    // Lock order: m_PresentationLock, then m_ContextLock.
    SDL_mutex* m_PresentationLock;
    bool m_BindDecoderOutputTextures;

    DECODER_PARAMETERS m_DecoderParams;
    DXGI_FORMAT m_TextureFormat;
    int m_DisplayWidth;
    int m_DisplayHeight;
    AVColorTransferCharacteristic m_LastColorTrc;

    bool m_AllowTearing;
    bool m_VrrTearingSupported;
    bool m_VrrBorderlessFlipModel;
    bool m_VrrSameGpuOutput;
    bool m_VrrSwapChainAllowsTearing;
    bool m_VrrTearingFeatureQueryResultValid;
    int64_t m_VrrTearingFeatureQueryResult;
    bool m_VrrTearingFeatureAllowsTearing;
    bool m_VrrSwapChainDescQueryResultValid;
    int64_t m_VrrSwapChainDescQueryResult;
    uint32_t m_VrrSwapChainFlags;
    uint32_t m_VrrSwapChainSwapEffect;
    bool m_VrrFullscreenStateQueryResultValid;
    int64_t m_VrrFullscreenStateQueryResult;
    bool m_VrrFullscreenExclusive;
    uint32_t m_VrrWindowFlags;
    UINT m_VrrDesktopMonitorCount;
    HWND m_VrrWindowHandle;
    VrrDisplayTimingSnapshot m_VrrDisplayTiming;
    bool m_VrrRasterSamplingRequested;
    // MOONLIGHT_VRR_SYNC_FLIPS=1 synchronizes every VRR flip instead of
    // per-frame tearing presents (see presentAdaptive).
    bool m_VrrSyncFlips = false;
    bool m_VrrRasterOpenResultValid;
    int64_t m_VrrRasterOpenResult;
    bool m_VrrRasterSourceValid;
    HMONITOR m_VrrRasterMonitor = nullptr;
    D3DKMT_HANDLE m_VrrRasterAdapter;
    D3DDDI_VIDEO_PRESENT_SOURCE_ID m_VrrRasterVidPnSourceId;
    bool m_VrrSuspended;
    VrrFallbackReason m_VrrFallbackReason;
    bool m_VrrFramePrepared;
    D3D11PresentPolicy::PreparedCompletion m_VrrPreparedCompletion;
    uint64_t m_VrrPreparedDecodeBoundary;
    bool m_VrrPresentationLocked;
    Microsoft::WRL::ComPtr<ID3D11Fence> m_VrrPresentReadyFence;
    UINT64 m_VrrPresentReadyFenceValue;
    HANDLE m_VrrPresentReadyFenceEvent;
    HANDLE m_VrrDecodeReadyEvent;
    // Timestamps every decode-to-render fence completion as it happens, for
    // frames the pacing worker collects after their decode has finished.
    void startDecodeCompletionWatch();
    void stopDecodeCompletionWatch();
    D3D11DecodeCompletion::Log m_DecodeCompletionLog;
    std::thread m_DecodeCompletionThread;
    HANDLE m_DecodeCompletionEvent = nullptr;
    HANDLE m_DecodeCompletionStopEvent = nullptr;
    bool m_VrrPresentReadyAvailable;
    bool m_VrrGpuReadyAttempted;
    bool m_VrrGpuReadySignalResultValid;
    int64_t m_VrrGpuReadySignalResult;
    bool m_VrrGpuReadySetEventResultValid;
    int64_t m_VrrGpuReadySetEventResult;
    bool m_VrrGpuReadyWaitResultValid;
    uint32_t m_VrrGpuReadyWaitResult;
    bool m_VrrGpuReadyTimingValid;
    uint64_t m_VrrGpuReadySignalStartUs;
    uint64_t m_VrrGpuReadySignalEndUs;
    uint64_t m_VrrGpuReadyFlushStartUs;
    uint64_t m_VrrGpuReadyFlushEndUs;
    uint64_t m_VrrGpuReadySetEventStartUs;
    uint64_t m_VrrGpuReadySetEventEndUs;
    uint64_t m_VrrGpuReadyPollStartUs;
    uint64_t m_VrrGpuReadyPollEndUs;
    uint64_t m_VrrGpuReadyFenceValue;
    uint64_t m_VrrGpuReadyPollCompletedValue;
    bool m_VrrGpuReadyCompletedBeforeWait;
    uint64_t m_VrrGpuReadyWaitStartUs;
    uint64_t m_VrrGpuReadyTimeUs;
    bool m_VrrPriorPresentCountValid;
    uint64_t m_VrrPriorPresentCount;
    bool m_VrrPriorFrameStatsValid;
    uint64_t m_VrrPriorFrameStatsPresentCount;
    uint64_t m_VrrPriorFrameStatsTimeUs;
    uint64_t m_VrrPriorFrameStatsPresentRefreshSequence;
    uint64_t m_VrrPriorFrameStatsRefreshSequence;

    std::array<Microsoft::WRL::ComPtr<ID3D11PixelShader>, PixelShaders::_COUNT> m_VideoPixelShaders;
    Microsoft::WRL::ComPtr<ID3D11Buffer> m_VideoVertexBuffer;

    // Only valid if !m_BindDecoderOutputTextures
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_VideoTexture;

    // Only index 0 is valid if !m_BindDecoderOutputTextures
    std::vector<std::array<Microsoft::WRL::ComPtr<ID3D11ShaderResourceView>, 2>> m_VideoTextureResourceViews;

    SDL_SpinLock m_OverlayLock;
    std::array<Microsoft::WRL::ComPtr<ID3D11Buffer>, Overlay::OverlayMax> m_OverlayVertexBuffers;
    std::array<Microsoft::WRL::ComPtr<ID3D11Texture2D>, Overlay::OverlayMax> m_OverlayTextures;
    std::array<Microsoft::WRL::ComPtr<ID3D11ShaderResourceView>, Overlay::OverlayMax> m_OverlayTextureResourceViews;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> m_OverlayPixelShader;

    AVBufferRef* m_HwDeviceContext;

    // PyroWave: planes written by the Vulkan decoder (null for other codecs)
    LUID m_RenderAdapterLuid = {};
    std::unique_ptr<D3D11PyroWaveSurfaces> m_PyroWaveSurfaces;
};
