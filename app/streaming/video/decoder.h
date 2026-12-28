#pragma once

#include <Limelight.h>
#include "SDL_compat.h"
#include "settings/streamingpreferences.h"
#include "ffmpeg-renderers/pacer/vrr/readinesswindow.h"

#define SDL_CODE_FRAME_READY 0

#define MAX_SLICES 4

typedef struct _VIDEO_STATS {
    uint32_t receivedFrames;
    uint32_t decodedFrames;
    uint32_t renderedFrames;
    uint32_t totalFrames;
    uint32_t networkDroppedFrames;
    uint32_t pacerDroppedFrames;
    // Received frames discarded before decoding because they were stale.
    uint32_t decoderSkippedFrames;
    // Pacer telemetry is merged into decoder-owned windows from coherent
    // cumulative snapshots. These remain zero on non-VRR pacing paths.
    bool vrrTelemetryActive;
    uint64_t vrrPacingDroppedFrames;
    uint64_t vrrEligibleFrames;
    uint64_t vrrPrepareLateFrames;
    Vrr13::ReadinessWindow::Snapshot vrrReadiness;
    uint64_t vrrOnTimeTargetPerMillion;
    bool vrrBufferAtLimit;
    uint64_t vrrQueueResidenceUs;
    uint64_t vrrDecodeWaitUs;
    uint64_t vrrBufferUs;
    uint64_t vrrPreparationUs, vrrPresentCallUs, vrrGpuReadyWaitUs;
    uint64_t vrrGpuReadyWaitFrames;
    uint64_t vrrPresentedFrames, vrrQueuePacingUs;
    uint64_t vrrLatchedFrames;
    uint64_t vrrMotionPairs;
    uint64_t vrrMotionHitches;
    uint64_t vrrCadenceIntervals;
    uint64_t vrrCadenceHitches;
    uint64_t vrrEstimatedCadenceIntervals;
    uint64_t vrrEstimatedCadenceHitches;
    uint64_t vrrTargetWaitEntryLateFrames;
    uint64_t vrrPresentFailedFrames;
    uint64_t vrrPresentCancelledFrames;
    uint64_t vrrSpacingCorrections;
    uint64_t vrrPrepareLatenessP50Us;
    uint64_t vrrPrepareLatenessP95Us;
    uint64_t vrrPrepareLatenessP99Us;
    int64_t vrrSubmitErrorP50Us;
    int64_t vrrSubmitErrorP95Us;
    int64_t vrrSubmitErrorP99Us;
    int64_t vrrSubmitErrorMaxUs;
    uint64_t vrrStateSequence;
    uint64_t vrrStateSampleTimeUs;
    int64_t vrrReadinessBudgetUs;
    uint64_t vrrTimingBudgetUs;
    uint64_t vrrRenderLeadUs;
    uint64_t vrrRenderWakeLeadUs;
    uint64_t vrrTargetWakeLeadUs;
    uint64_t vrrGuardUs;
    uint64_t vrrSourcePeriodUs;
    uint64_t vrrAppliedBufferUs, vrrBufferCapUs, vrrGpuReadinessLeadUs;
    uint64_t vrrAppliedSmoothingUs;
    uint16_t minHostProcessingLatency;         // low-res from RTP
    uint16_t maxHostProcessingLatency;         // low-res from RTP
    uint32_t totalHostProcessingLatency;       // low-res from RTP
    uint32_t framesWithHostProcessingLatency;  // low-res from RTP
    uint64_t totalReassemblyTimeUs;            // high-res (1us)
    uint64_t totalDecodeTimeUs;                // high-res (1us)
    uint64_t totalDecodeHoldTimeUs;            // deliberate pre-decode pacing wait
    uint64_t totalDecodeQueueTimeUs;           // high-res (1us), part of totalDecodeTimeUs
    uint64_t totalClientProcessingTimeUs;      // high-res (1us)
    uint64_t totalQueuePacingTimeUs;           // high-res (1us)
    // Only matched SPTP captures count. Keep predicted scanout separate.
    uint64_t sptpDisplayUs, sptpDisplaySamples;
    uint64_t sptpEstimateUs, sptpEstimateSamples;
    uint64_t totalRenderingTimeUs;             // high-res (1us)
    uint32_t lastRtt;                          // low-res from enet (1ms)
    uint32_t lastRttVariance;                  // low-res from enet (1ms)
    double totalFps;                           // high-res
    double receivedFps;                        // high-res
    double decodedFps;                         // high-res
    double renderedFps;                        // high-res
    double videoMegabitsPerSec;                // current video bitrate in Mbps, not including FEC overhead
    uint64_t measurementStartUs;               // microseconds
} VIDEO_STATS, *PVIDEO_STATS;

typedef struct _DECODER_PARAMETERS {
    SDL_Window* window;
    StreamingPreferences::VideoDecoderSelection vds;
    StreamingPreferences::RendererSelection renderer;

    int videoFormat;
    int width;
    int height;
    int frameRate;
    bool enableVsync;
    // The current output and renderer may qualify for native adaptive presentation.
    bool enableVrr;
    // The VRR setting with V-Sync: the display follows each submission. When
    // false with V-Sync, presentation is synchronized to fixed refreshes.
    bool vrrDisplay = false;
    bool ultraLowLatencyVrr = false;
    // Select the VRR-capable renderer without activating VRR presentation.
    // Used by the startup probe so negotiated color policy matches playback.
    bool preferVrrRenderer = false;
    int vrrLatencyMode = 0;
    VrrTimingOptions vrrTimingOptions;
    bool gamescopeMailbox = false;
    bool gamescopeRepaint = false;
    bool smoothVrrFrameTiming;
    bool fsrJudderRepair = false;
    // Strictly obtained during Session initialization. A value of zero means
    // the session was not qualified for VRR; Pacer must not substitute a
    // legacy 60 Hz fallback when this path is requested.
    int vrrDisplayRefreshHz;
    bool testOnly;
} DECODER_PARAMETERS, *PDECODER_PARAMETERS;

#define WINDOW_STATE_CHANGE_SIZE 0x01
#define WINDOW_STATE_CHANGE_DISPLAY 0x02
#define WINDOW_STATE_CHANGE_MINIMIZED 0x04
#define WINDOW_STATE_CHANGE_RESTORED 0x08
#define WINDOW_STATE_CHANGE_SUSPENDED 0x10

typedef struct _WINDOW_STATE_CHANGE_INFO {
    SDL_Window* window;
    uint32_t stateChangeFlags;

    // Populated if WINDOW_STATE_CHANGE_SIZE is set
    int width;
    int height;

    // Populated if WINDOW_STATE_CHANGE_DISPLAY is set
    int displayIndex;
} WINDOW_STATE_CHANGE_INFO, *PWINDOW_STATE_CHANGE_INFO;

class IVideoDecoder {
public:
    virtual ~IVideoDecoder() {}
    virtual bool initialize(PDECODER_PARAMETERS params) = 0;
    virtual bool isHardwareAccelerated() = 0;
    virtual bool probeNativePresentation(bool, bool) const { return false; }
    virtual bool isAlwaysFullScreen() = 0;
    virtual bool isHdrSupported() = 0;
    virtual int getDecoderCapabilities() = 0;
    virtual int getDecoderColorspace() = 0;
    virtual int getDecoderColorRange() = 0;
    virtual QSize getDecoderMaxResolution() = 0;
    virtual int submitDecodeUnit(PDECODE_UNIT du) = 0;
    virtual void renderFrameOnMainThread() = 0;
    virtual void setHdrMode(bool enabled) = 0;
    virtual bool notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO info) = 0;
};
