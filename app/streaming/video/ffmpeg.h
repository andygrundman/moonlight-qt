#pragma once

#include <functional>
#include <memory>
#include <QQueue>
#include <set>

#include "../bandwidth.h"
#include "decoder.h"
#include "incomingframetiming.h"
#include "ffmpeg-renderers/renderer.h"
#include "ffmpeg-renderers/pacer/pacer.h"
#include "pyrowave/pyrowaveframing.h"
#include "pyrowave/pyrowavepacketlosswarning.h"

extern "C" {
#include <libavcodec/avcodec.h>
}

class PyroWaveDecoder;

class FFmpegVideoDecoder : public IVideoDecoder {
public:
    FFmpegVideoDecoder(bool testOnly);
    virtual ~FFmpegVideoDecoder() override;
    virtual bool initialize(PDECODER_PARAMETERS params) override;
    virtual bool isHardwareAccelerated() override;
    bool probeNativePresentation(bool allowTearing, bool borderless) const override;
    virtual bool isAlwaysFullScreen() override;
    virtual bool isHdrSupported() override;
    virtual int getDecoderCapabilities() override;
    virtual int getDecoderColorspace() override;
    virtual int getDecoderColorRange() override;
    virtual QSize getDecoderMaxResolution() override;
    virtual int submitDecodeUnit(PDECODE_UNIT du) override;
    virtual void renderFrameOnMainThread() override;
    virtual void setHdrMode(bool enabled) override;
    virtual bool notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO info) override;

    virtual IFFmpegRenderer* getBackendRenderer();
#ifdef Q_OS_DARWIN
    bool probeUltraLowLatencyVrr() const;
#endif

private:
    enum class TestMode {
        // No test frame and prepare for rendering
        NoTesting,

        // Submit only the test frame and do not prepare for rendering
        TestFrameOnly,

        // Submit the test frame and prepare for rendering
        TestFrame
    };

    bool completeInitialization(const AVCodec* decoder,
                                enum AVPixelFormat requiredFormat,
                                PDECODER_PARAMETERS params,
                                TestMode testMode,
                                bool useAlternateFrontend);

    bool initializeAVCodecContext(const AVCodec* decoder,
                                  enum AVPixelFormat requiredFormat,
                                  PDECODER_PARAMETERS params,
                                  TestMode testMode);

    bool finishRenderInitialization(PDECODER_PARAMETERS params);

    void stringifyVideoStats(VIDEO_STATS& stats, char* output, int length, bool detailed = false);
    void stringifyVideoStatsBody(VIDEO_STATS& stats, char* output, int length, bool detailed);

    void logVideoStats(VIDEO_STATS& stats, const char* title);

    void addVideoStats(VIDEO_STATS& src, VIDEO_STATS& dst);

    void syncPacerTelemetry();

    void finalizeActiveVideoStats();

    bool createFrontendRenderer(PDECODER_PARAMETERS params, bool useAlternateFrontend);

    static
    bool isDecoderMatchForParams(const AVCodec *decoder, PDECODER_PARAMETERS params);

    static
    bool isZeroCopyFormat(AVPixelFormat format);

    static
    int getAVCodecCapabilities(const AVCodec *codec);

    bool tryInitializeHwAccelDecoder(PDECODER_PARAMETERS params,
                                     int pass,
                                     QSet<const AVCodec*>& terminallyFailedHardwareDecoders);

    bool tryInitializeNonHwAccelDecoder(PDECODER_PARAMETERS params,
                                        bool requireZeroCopyFormat,
                                        QSet<const AVCodec*>& terminallyFailedHardwareDecoders);

    bool tryInitializeRendererForUnknownDecoder(const AVCodec* decoder,
                                                PDECODER_PARAMETERS params,
                                                bool tryHwAccel);

    bool tryInitializeRenderer(const AVCodec* decoder,
                               enum AVPixelFormat requiredFormat,
                               PDECODER_PARAMETERS params,
                               const AVCodecHWConfig* hwConfig,
                               IFFmpegRenderer::InitFailureReason* failureReason,
                               std::function<IFFmpegRenderer*()> createRendererFunc);

    static IFFmpegRenderer* createHwAccelRenderer(const AVCodecHWConfig* hwDecodeCfg, PDECODER_PARAMETERS params, int pass);

    bool initializeRendererInternal(IFFmpegRenderer* renderer, PDECODER_PARAMETERS params);

    static bool isSeparateTestDecoderRequired(const AVCodec* decoder);

    void reset();

    // PyroWave frames skip FFmpeg: a Vulkan decoder writes into surfaces owned
    // by the renderer, and these two calls stand in for avcodec send/receive.
    bool initializePyroWave(PDECODER_PARAMETERS params);
    int sendPyroWaveFrame(int length, uint32_t rtpTimestamp);
    int receiveFrame(AVFrame* frame);

    void writeBuffer(PLENTRY entry, int& offset);

    static
    enum AVPixelFormat ffGetFormat(AVCodecContext* context,
                                   const enum AVPixelFormat* pixFmts);

    void decoderThreadProc();

    static int decoderThreadProcThunk(void* context);

    AVPacket* m_Pkt;
    AVCodecContext* m_VideoDecoderCtx;
    enum AVPixelFormat m_RequiredPixelFormat;
    QByteArray m_DecodeBuffer;
    const AVCodecHWConfig* m_HwDecodeCfg;
    IFFmpegRenderer* m_BackendRenderer;
    IFFmpegRenderer* m_FrontendRenderer;
    int m_ConsecutiveFailedDecodes;
    Pacer* m_Pacer;
    bool m_TrackSptp = false;
    BandwidthTracker m_BwTracker;
    VIDEO_STATS m_ActiveWndVideoStats;
    VIDEO_STATS m_LastWndVideoStats;
    VIDEO_STATS m_GlobalVideoStats;
    PacerTelemetrySnapshot m_LastPacerTelemetry;
    PyroWavePacketLossWarning m_PyroWavePacketLossWarning;
    uint64_t m_LastTimingGraphUs = 0;
    bool m_VrrUsesMaximumBuffer = false;
    std::set<IFFmpegRenderer::RendererType> m_FailedRenderers;

    int m_FramesIn;
    int m_FramesOut;

    int m_LastFrameNumber;
    IncomingFrameTiming m_IncomingFrameTiming;
    int m_StreamFps;
    int m_OriginalVideoWidth;
    int m_OriginalVideoHeight;
    int m_VideoFormat;
    bool m_NeedsSpsFixup;
    bool m_TestOnly;
    TestMode m_CurrentTestMode;
    SDL_Thread* m_DecoderThread;
    SDL_atomic_t m_DecoderThreadShouldQuit;

    // Data buffers in the queued DU are not valid
    QQueue<DECODE_UNIT> m_FrameInfoQueue;
    // Parallel to m_FrameInfoQueue: when each packet was handed to the decoder.
    QQueue<uint64_t> m_FrameSubmitTimeQueue;
    // Parallel to m_FrameSubmitTimeQueue: deliberate hold before submission.
    QQueue<uint64_t> m_FrameDecodeHoldQueue;
    // Parallel to m_FrameDecodeHoldQueue: PyroWave packets zero-filled for loss.
    QQueue<uint32_t> m_FrameLostPacketsQueue;

#ifdef HAVE_PYROWAVE
    std::unique_ptr<PyroWaveDecoder> m_PyroWave;
#endif
    bool m_PyroWaveActive = false;
    QQueue<AVFrame*> m_PyroWaveOutput;
    // The current frame's RTP packets, and which were lost
    std::vector<PyroWaveFraming::Segment> m_PyroWavePackets;
    // Leading packets of the current frame that hold its coarsest wavelet level
    size_t m_PyroWaveCriticalPackets = 0;
    uint32_t m_PyroWaveRejectedFrames = 0;
    uint32_t m_PyroWavePartialFrames = 0;
    uint64_t m_PyroWaveLastErrorLogUs = 0;
    uint32_t m_PyroWaveHeldDecodes = 0;
    uint64_t m_PyroWaveHeldUs = 0;
    uint32_t m_PyroWaveStaleSkips = 0;
    // The current run of skipped frames, logged once a frame is decoded again
    uint32_t m_PyroWaveSkipRun = 0;
    // Smoothed RTP interval of consecutive frames, the source's actual cadence.
    uint64_t m_PyroWaveSourcePeriodUs = 0;
    uint32_t m_PyroWaveLastRtp = 0;
    int m_PyroWaveLastFrameNumber = -1;
    uint64_t m_PyroWaveSkipRunWaitUs = 0;
    uint64_t holdPyroWaveDecodeForPresent(uint32_t rtpTimestamp);

    static const uint8_t k_H264TestFrame[];
    static const uint8_t k_HEVCMainTestFrame[];
    static const uint8_t k_HEVCMain10TestFrame[];
    static const uint8_t k_AV1Main8TestFrame[];
    static const uint8_t k_AV1Main10TestFrame[];
    static const uint8_t k_h264High_444TestFrame[];
    static const uint8_t k_HEVCRExt8_444TestFrame[];
    static const uint8_t k_HEVCRExt10_444TestFrame[];
    static const uint8_t k_AV1High8_444TestFrame[];
    static const uint8_t k_AV1High10_444TestFrame[];

};
