#include "pacer.h"
#include <CaptureClock.h>
#include "path.h"
#include "utils.h"
#include "vrrpacingworker.h"
#include "streaming/streamutils.h"

// A renderer with a single renderFrame operation borrows the worker's active
// frame until the native call returns. Main-thread renderers have one pending
// SDL handoff, which window changes and shutdown can interrupt before joining.
class BufferedRendererPresenter final : public IVrrFramePresenter
{
public:
    BufferedRendererPresenter(IFFmpegRenderer& renderer, PacerTelemetry& telemetry, bool vsync) :
        m_Renderer(renderer), m_Telemetry(telemetry),
        m_MainThread(!renderer.isRenderThreadSupported()), m_Synchronized(renderer.synchronizesBufferedPresentation(vsync)) {}

    ~BufferedRendererPresenter() override {
        if (m_MainThread) m_Renderer.cleanupRenderContext();
    }

    VrrFallbackReason checkSupport() const override { return VrrFallbackReason::NoFallback; }
    bool readsSourceOnlyAtPresent() const override { return true; }
    bool canLatchAdaptivePresent() const override { return m_Synchronized; }
    bool alwaysSynchronizesAdaptivePresent() const override { return m_Synchronized; }

    VrrPrepareResult prepareFrame(AVFrame* frame, uint64_t) override {
        QMutexLocker lock(&m_Lock);
        m_Frame = frame;
        m_FrameEpoch = m_Epoch;
        VrrPrepareResult result;
        result.prepared = !m_Stopping;
        return result;
    }

    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override {
        QMutexLocker lock(&m_Lock);
        VrrPresentFeedback cancelled;
        cancelled.cancelled = true;
        if (m_Stopping || m_FrameEpoch != m_Epoch || !m_Frame) return cancelled;
        m_CaptureStartUs = request.captureStartHostUs;
        m_Identity = request.captureIdentity;
        m_DecoderOutputUs = request.decoderOutputUs;
        if (!m_MainThread) {
            lock.unlock();
            return render();
        }

        SDL_Event event{};
        event.type = SDL_USEREVENT;
        event.user.code = SDL_CODE_FRAME_READY;
        m_Pending = SDL_PushEvent(&event) == 1;
        if (!m_Pending) return cancelled;
        m_Result = cancelled;
        while (m_Pending && !m_Stopping && m_FrameEpoch == m_Epoch) {
            m_Done.wait(&m_Lock);
        }
        m_Pending = false;
        return m_Result;
    }

    void renderOnMainThread() {
        QMutexLocker lock(&m_Lock);
        if (!m_Pending || m_Stopping || m_FrameEpoch != m_Epoch) return;
        m_Result = render();
        m_Pending = false;
        m_Done.wakeOne();
    }

    void interruptFrameWait(bool stopping) override {
        QMutexLocker lock(&m_Lock);
        ++m_Epoch;
        m_Stopping |= stopping;
        m_Done.wakeOne();
    }

    void finishOnWorkerThread() override {
        if (!m_MainThread) m_Renderer.cleanupRenderContext();
    }

private:
    VrrPresentFeedback render() {
        VrrPresentFeedback feedback;
        CapturePresentObserver observer;
        const auto history = m_Telemetry.captureHistory();
        if (auto capture = history.lock()) {
            observer = [history, epoch = capture->epoch(), hostUs = m_CaptureStartUs,
                        outputUs = m_DecoderOutputUs, identity = m_Identity](const VrrPresentFeedback& feedback) {
                if (auto active = history.lock()) {
                    active->recordFeedback(feedback, hostUs, outputUs, LiGetMicroseconds(), epoch, identity);
                }
            };
        }
        if (!m_MainThread) {
            m_Renderer.waitToRender();
            QMutexLocker lock(&m_Lock);
            if (m_Stopping || m_FrameEpoch != m_Epoch) {
                feedback.cancelled = true;
                return feedback;
            }
        }
        feedback.submissionTimeUs = LiGetMicroseconds();
        if (observer) m_Renderer.renderFrameWithCaptureTiming(m_Frame, observer);
        else m_Renderer.renderFrame(m_Frame);
        feedback.nativeBackend = VrrNativePresentationBackend::BufferedRenderer;
        feedback.nativeBackendValid = true;
        feedback.submissionTimeValid = true;
        feedback.presented = true; // Renderer handoff; no display observation is implied.
        return feedback;
    }

    IFFmpegRenderer& m_Renderer;
    PacerTelemetry& m_Telemetry;
    const bool m_MainThread;
    const bool m_Synchronized;
    QMutex m_Lock;
    QWaitCondition m_Done;
    FrameIdentity m_Identity;
    uint64_t m_Epoch = 0, m_FrameEpoch = 0, m_CaptureStartUs = 0, m_DecoderOutputUs = 0;
    bool m_Stopping = false, m_Pending = false;
    AVFrame* m_Frame = nullptr;
    VrrPresentFeedback m_Result;
};

Pacer::Pacer(IFFmpegRenderer* renderer) :
    m_Renderer(renderer),
    m_Telemetry(captureTimingRequested() ? LiGetCaptureClockEstimate : nullptr,
                !LiIsCaptureTimingEnabled()) {}

Pacer::~Pacer() { shutdown(); }

void Pacer::shutdown()
{
    if (auto capture = m_Telemetry.captureHistory().lock()) capture->close();
    m_Worker.reset();
    m_BufferedPresenter.reset();
}

PacerTelemetrySnapshot Pacer::telemetrySnapshot() const
{
    auto result = m_Telemetry.snapshot();
    if (auto history = m_Telemetry.captureHistory().lock())
        result.sptp = history->sptpTotals(LiGetMicroseconds());
    return result;
}

CaptureLatencyStats Pacer::captureLatencyStats() const
{
    return m_Telemetry.captureLatencyStats(LiGetMicroseconds());
}

Overlay::TimingGraphSnapshot Pacer::timingGraphSnapshot() const
{
    return m_Telemetry.timingGraphSnapshot(LiGetMicroseconds());
}

void Pacer::renderOnMainThread()
{
    if (m_BufferedPresenter) m_BufferedPresenter->renderOnMainThread();
}

bool Pacer::initialize(SDL_Window* window, int streamFps, bool vsync, bool nativePresentation,
                       int displayHz, bool framePacing, const QString& calibrationKey,
                       int latencyMode, VrrTimingOptions timingOptions, bool vrrDisplay, bool requestSptp)
{
    vrrDisplay = vrrDisplay && vsync;
    auto presenter = nativePresentation ? m_Renderer->getVrrFramePresenter() : nullptr;
    if (presenter) {
        const auto reason = presenter->checkSupport();
        if (reason != VrrFallbackReason::NoFallback) {
            if (!presenter->restoreFixedPresentation(reason)) return false;
            presenter = nullptr;
        }
    }
    m_NativePresentation = presenter != nullptr;
    if (!presenter) {
        m_BufferedPresenter = std::make_unique<BufferedRendererPresenter>(*m_Renderer, m_Telemetry, vsync);
        presenter = m_BufferedPresenter.get();
    }
    VrrSessionConfig config;
    config.latencyMode = latencyMode;
    config.timingOptions = timingOptions.resolved(latencyMode);
    config.streamRateHz = streamFps;
    config.displayRefreshHz = displayHz > 0 ? displayHz : StreamUtils::getDisplayRefreshRate(window);
    // A VRR display keeps the session identity, calibration and startup
    // reserve it had before fixed refresh shared the adaptive buffer. With
    // V-Sync on any other display, presentation lands on fixed refreshes.
    config.fixedRefresh = vsync && !vrrDisplay;
    if (auto history = m_Telemetry.captureHistory().lock()) {
        history->setFixedRefresh(config.fixedRefresh ? config.displayRefreshHz : 0);
        if (requestSptp) {
            m_TracksSptp = history->enableSptp(m_Renderer->sptpBackend(),
                                                LiGetFrameCaptureTimeUs, LiGetClockSyncStats);
        }
    }
    config.allowTearing = vrrDisplay || !vsync;
    config.presentAtSourceDeadline = !vsync && !presenter->alwaysSynchronizesAdaptivePresent();
    config.smoothFrameTiming = framePacing;
    if (!calibrationKey.isEmpty()) {
        // A saved reserve describes a settled VRR schedule. Fixed refresh
        // starts cold and adapts to this stream's frame delivery.
        config.cacheStartupReserve = vrrDisplay && m_NativePresentation &&
            WMUtils::allowsGamescopeStartupReserveCache();
        const QString display = QString::fromUtf8(SDL_GetDisplayName(SDL_GetWindowDisplayIndex(window)));
        config.calibrationKey = (vrrDisplay ?
            calibrationKey + QStringLiteral("|display=%1|stream=%2|refresh=%3")
                .arg(display).arg(streamFps).arg(config.displayRefreshHz) :
            calibrationKey + QStringLiteral("|display=%1|stream=%2|refresh=%3|native=%4")
                .arg(display).arg(streamFps).arg(config.displayRefreshHz).arg(m_NativePresentation)).toStdString();
        config.calibrationPath = Path::getCacheFileInfo("vrr13-calibration.json").absoluteFilePath().toStdString();
    }
    m_Worker = std::make_unique<VrrPacingWorker>(presenter, config, &m_Telemetry);
    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Adaptive buffer: %d FPS, %d Hz, %s presenter, V-Sync %s, %s, Frame Pacing %s",
                streamFps, config.displayRefreshHz, m_NativePresentation ? "native" : "buffered",
                vsync ? "on" : "off",
                vrrDisplay ? "variable refresh" : vsync ? "fixed refresh (whole-refresh buffer)" : "tearing allowed",
                framePacing ? "on" : "off");
    return m_Worker->start();
}

void Pacer::notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO info)
{
    if (m_Worker) m_Worker->notifyWindowChanged(info);
}

void Pacer::submitFrame(PacedFrame&& frame)
{
    m_Worker->submit(std::move(frame));
}
