#pragma once

#include "../../decoder.h"
#include "../renderer.h"
#include "pacertelemetry.h"
#include "vrr/vrrtypes.h"

#include <QMutex>
#include <QWaitCondition>
#include <memory>

class BufferedRendererPresenter;
class VrrPacingWorker;

// Decoder pool allowance for the active frame, retained source, and waiting frames.
#define PACER_MAX_OUTSTANDING_FRAMES (VrrMaximumQueuedFrames + 2)

class Pacer
{
public:
    explicit Pacer(IFFmpegRenderer* renderer);
    ~Pacer();
    void shutdown();
    bool initialize(SDL_Window* window, int streamFps, bool vsync, bool nativePresentation,
                    int displayHz, bool framePacing, const QString& calibrationKey,
                    int latencyMode, VrrTimingOptions timingOptions, bool vrrDisplay = false,
                    bool requestSptp = false);
    bool tracksSptp() const { return m_TracksSptp; }
    bool usesNativePresentation() const { return m_NativePresentation; }
    void renderOnMainThread();
    void notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO info);
    void submitFrame(PacedFrame&& frame);
    PacerTelemetrySnapshot telemetrySnapshot() const;
    Overlay::TimingGraphSnapshot timingGraphSnapshot() const;
    CaptureLatencyStats captureLatencyStats() const;

private:
    IFFmpegRenderer* m_Renderer;
    PacerTelemetry m_Telemetry;
    bool m_NativePresentation = false;
    bool m_TracksSptp = false;
    std::unique_ptr<BufferedRendererPresenter> m_BufferedPresenter;
    std::unique_ptr<VrrPacingWorker> m_Worker;
};
