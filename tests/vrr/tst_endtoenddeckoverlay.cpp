#include "streaming/video/ffmpeg.h"
#include "streaming/video/framecapturetimestamp.h"
#include "CaptureClock.h"
#include "streaming/video/ffmpeg-renderers/pacer/pacer.h"

#include "assertions.h"
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

static bool clockReady = true;
static int64_t clockOffsetUs = 0;
static bool readCaptureClock(uint64_t, LI_CAPTURE_CLOCK_ESTIMATE* clock)
{
    *clock = {clockOffsetUs, 250, 0};
    return clockReady;
}

#ifdef AV_CODEC_FLAG_COPY_OPAQUE
static void checkReorderedDecode()
{
    const AVCodec* encoder = avcodec_find_encoder(AV_CODEC_ID_MPEG2VIDEO);
    const AVCodec* decoder = avcodec_find_decoder(AV_CODEC_ID_MPEG2VIDEO);
    if (!encoder || !decoder) {
        std::cout << "FFmpeg reorder test skipped (MPEG-2 encoder or decoder unavailable)\n";
        return;
    }

    AVCodecContext* encode = avcodec_alloc_context3(encoder);
    AVCodecContext* decode = avcodec_alloc_context3(decoder);
    assert(encode && decode);
    encode->width = encode->height = 32;
    encode->time_base = {1, 60};
    encode->pix_fmt = AV_PIX_FMT_YUV420P;
    encode->max_b_frames = 2;
    decode->flags |= AV_CODEC_FLAG_COPY_OPAQUE;
    assert(avcodec_open2(encode, encoder, nullptr) == 0);
    assert(avcodec_open2(decode, decoder, nullptr) == 0);

    AVFrame* input = av_frame_alloc();
    AVFrame* output = av_frame_alloc();
    AVPacket* packet = av_packet_alloc();
    assert(input && output && packet);
    input->width = input->height = 32;
    input->format = AV_PIX_FMT_YUV420P;
    assert(av_frame_get_buffer(input, 0) == 0);
    std::vector<int64_t> submitted, displayed;

    const auto receive = [&] {
        int result;
        while ((result = avcodec_receive_frame(decode, output)) == 0) {
            assert(output->pts >= 0 && output->pts < 8);
            FrameIdentity identity;
            assert(FrameCaptureTimestamp::take(output, &identity) ==
                (output->pts == 3 ? 0 : 10000 + uint64_t(output->pts)));
            assert(identity.valid && identity.frameNumber == output->pts &&
                   identity.rtpTimestamp == uint32_t(output->pts * 750));
            assert(FrameCaptureTimestamp::take(output, &identity) == 0 && !identity.valid);
            displayed.push_back(output->pts);
            av_frame_unref(output);
        }
        assert(result == AVERROR(EAGAIN) || result == AVERROR_EOF);
    };
    const auto transfer = [&] {
        int result;
        while ((result = avcodec_receive_packet(encode, packet)) == 0) {
            submitted.push_back(packet->pts);
            FrameCaptureTimestamp::attach(packet, packet->pts == 3 ? 0 : 10000 + uint64_t(packet->pts),
                                          {int(packet->pts), uint32_t(packet->pts * 750), true});
            assert(avcodec_send_packet(decode, packet) == 0);
            av_packet_unref(packet);
            receive();
        }
        assert(result == AVERROR(EAGAIN) || result == AVERROR_EOF);
    };

    for (int i = 0; i < 8; ++i) {
        assert(av_frame_make_writable(input) == 0);
        for (int plane = 0; plane < 3; ++plane) {
            memset(input->data[plane], 128 + i, input->linesize[plane] * (plane ? 16 : 32));
        }
        input->pts = i;
        assert(avcodec_send_frame(encode, input) == 0);
        transfer();
    }
    assert(avcodec_send_frame(encode, nullptr) == 0);
    transfer();
    assert(avcodec_send_packet(decode, nullptr) == 0);
    receive();
    assert(submitted.size() == 8 && displayed.size() == 8 && submitted != displayed);
    av_frame_free(&input);
    av_frame_free(&output);
    av_packet_free(&packet);
    avcodec_free_context(&encode);
    avcodec_free_context(&decode);
    std::cout << "FFmpeg reordered decode: capture timestamps followed decoded frames\n";
}
#endif

static void checkOverlay(FFmpegVideoDecoder& decoder, VIDEO_STATS& stats, bool detailed,
                         const std::string& endpoint)
{
    char output[4096];
    decoder.stringifyVideoStats(stats, output, sizeof(output), detailed);
    const std::string text(output);
    assert(!text.empty() && text.back() == '\n');
    const auto lastStart = text.rfind('\n', text.size() - 2);
    assert(lastStart != std::string::npos);
    if (text.substr(lastStart + 1) != endpoint) {
        std::cerr << "Expected " << endpoint << "Actual " << text.substr(lastStart + 1);
        assert(false);
    }
    assert(text.find(endpoint) == lastStart + 1);
    assert(text.find("Host pacing: ") < lastStart);
    if (!detailed) {
        assert(text.find("Client timing") == std::string::npos);
        assert(text.find("Present timing issues") == std::string::npos);
        assert(text.find("post-output client") == std::string::npos);
        assert(text.find("Total Latency:") == std::string::npos);
        if (stats.vrrTelemetryActive) {
            assert(text.find("Adaptive buffer: 6.95 ms\nPacing score: 98.25% | Goal: 99.00%\n") < lastStart);
        }
    }
    if (stats.vrrTelemetryActive) {
        assert(text.find(detailed ? "GPU wait within rendering: " : "Adaptive buffer: ") < lastStart);
    }
}

static CAPTURE_CLOCK_TRACKER clockTracker;
static uint64_t clockTestNow;

static bool readTestTracker(uint64_t capture, LI_CAPTURE_CLOCK_ESTIMATE* estimate)
{
    return captureClockSelect(&clockTracker, clockTestNow, capture, estimate);
}

static void deliverProbe(uint64_t sent, uint64_t outbound, uint64_t inbound, int64_t offset)
{
    const uint64_t received = uint64_t(int64_t(sent + outbound) - offset);
    assert(captureClockBeginProbe(&clockTracker, sent));
    assert(captureClockAccept(&clockTracker, sent, received, received + 10, sent + outbound + inbound + 10));
}

static void checkClockStepOverlayReadiness()
{
    using Vrr13::PresentationTimeKind;
    const uint64_t start = 100000000;
    CapturePresentationHistory history(readTestTracker);
    Overlay::TimingGraphInput submit;
    submit.submitted = submit.idValid = true;
    const auto record = [&](uint64_t now, uint64_t hostCapture) {
        clockTestNow = now;
        submit.submissionUs = now;
        ++submit.submissionId;
        history.record(submit, hostCapture, 0, PresentationTimeKind::Unavailable);
        return history.stats(now);
    };

    deliverProbe(start, 300, 400, 0);
    assert(record(start + 5000, start + 1000).valid);
    deliverProbe(start + 200000, 300, 400, -16000000);
    assert(!record(start + 202000, start + 16199000).valid);
    deliverProbe(start + 400000, 300, 400, -16000000);
    const auto recovered = record(start + 402000, start + 16399000);
    assert(recovered.valid && recovered.eligible == 1);
    assert(recovered.uncertaintyUs >= 350 && recovered.uncertaintyUs < 400);

    clockTracker = {};
    history.reset();
    deliverProbe(start, 100, 5000, 0);
    deliverProbe(start + 200000, 2000, 200, 6000);
    const auto asymmetric = record(start + 205000, start + 196000);
    assert(asymmetric.valid && asymmetric.eligible == 1);
    assert(asymmetric.uncertaintyUs >= 1100 && asymmetric.uncertaintyUs < 1200);
    const uint64_t trueLatencyUs = 3000;
    assert(asymmetric.medianUs >= trueLatencyUs - asymmetric.uncertaintyUs &&
           asymmetric.medianUs <= trueLatencyUs + asymmetric.uncertaintyUs);
    clockTestNow += CAPTURE_CLOCK_WINDOW_US;
    assert(!history.stats(clockTestNow).valid);
    std::cout << "Production overlay history: clock-step recovery, asymmetric bound and stale readiness passed\n";
}

static void checkHighRefreshWindow()
{
    CaptureLatency latency;
    Overlay::TimingGraphInput submit;
    submit.submitted = submit.idValid = true;
    for (uint64_t i = 0; i < 2400; ++i) {
        submit.submissionId = i + 1;
        submit.submissionUs = 10000000 + i * 1000000 / 480;
        latency.record(submit, submit.submissionUs - 1000, 0, i == 0 ? 5000u : 100u, 0);
    }
    const auto stats = latency.stats(14999999);
    assert(stats.eligible == 2400 && stats.uncertaintyUs == 5000);
}

static void checkHevcIngressStats()
{
    FFmpegVideoDecoder decoder(true);
    decoder.m_VideoFormat = VIDEO_FORMAT_H265;
    decoder.m_VideoDecoderCtx = avcodec_alloc_context3(nullptr);
    assert(decoder.m_VideoDecoderCtx);
    decoder.m_VideoDecoderCtx->width = 2560;
    decoder.m_VideoDecoderCtx->height = 1440;

    using namespace std::chrono;
    const auto now = steady_clock::now();
    for (int i = 0; i <= 10; ++i) {
        decoder.m_BwTracker.updateBucket(250000, now - milliseconds(250 * i));
    }

    VIDEO_STATS stats{};
    stats.receivedFps = stats.totalFps = 116;
    stats.receivedFrames = stats.totalFrames = 2;
    stats.decodedFrames = stats.renderedFrames = 1;
    stats.totalReassemblyTimeUs = 600;
    char output[4096];
    decoder.stringifyVideoStats(stats, output, sizeof(output), false);
    const std::string text(output);
    assert(text.find("Video stream: 2560x1440 116.00 FPS (Codec: HEVC)\n") != std::string::npos);
    assert(text.find("Received video: 8.0 Mbps\n") != std::string::npos);
    assert(text.find("Frame reassembly: 0.30 ms\n") != std::string::npos);
}

class MainThreadRenderer : public IFFmpegRenderer
{
public:
    MainThreadRenderer() : IFFmpegRenderer(RendererType::Unknown) {}
    bool initialize(PDECODER_PARAMETERS) override { return true; }
    bool prepareDecoderContext(AVCodecContext*, AVDictionary**) override { return true; }
    bool isRenderThreadSupported() override { return false; }
    void renderFrame(AVFrame* frame) override {
        assert(SDL_ThreadID() == owner);
        lastFrame = frame->pts;
    }
    void cleanupRenderContext() override {
        assert(SDL_ThreadID() == owner);
        ++cleanups;
    }
    const SDL_threadID owner = SDL_ThreadID();
    int64_t lastFrame = 0;
    unsigned cleanups = 0;
};

static void checkMainThreadPacing()
{
    assert(SDL_InitSubSystem(SDL_INIT_EVENTS | SDL_INIT_TIMER) == 0);
    // A build without Wayland still records the swap entry, never an
    // error or a fabricated display event. No observer must still swap.
    unsigned swaps = 0, samples = 0;
    const CapturePresentObserver observer = [&](const VrrPresentFeedback& result) {
        ++samples;
        assert(result.nativeBackend == VrrNativePresentationBackend::BufferedRenderer);
        assert(result.presented && result.submissionTimeValid && !result.submissionIdValid);
        assert(!result.latchSampleValid && result.submissionTimeUs <= LiGetMicroseconds());
    };
    IFFmpegRenderer::observeSdlSwap({}, [&] { ++swaps; });
    IFFmpegRenderer::observeSdlSwap(observer, [&] { ++swaps; SDL_SetError("swap failed"); });
    assert(!samples);
    IFFmpegRenderer::observeSdlSwap(observer, [&] { ++swaps; });
    assert(swaps == 3 && samples == 1);

    MainThreadRenderer renderer;
    Pacer pacer(&renderer);
    assert(pacer.initialize(nullptr, 120, false, false, 120, false, {}, 1, {}));
    const auto submit = [&](int id) {
        AVFrame* frame = av_frame_alloc();
        assert(frame);
        frame->pts = id;
        pacer.submitFrame(PacedFrame(frame, id, id * 750, true, LiGetMicroseconds()));
        SDL_Event event{};
        do {
            assert(SDL_WaitEventTimeout(&event, 1000) == 1);
        } while (event.type != SDL_USEREVENT || event.user.code != SDL_CODE_FRAME_READY);
    };
    submit(1);
    pacer.renderOnMainThread();
    assert(renderer.lastFrame == 1);
    submit(2);
    WINDOW_STATE_CHANGE_INFO change{};
    change.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
    pacer.notifyWindowChanged(&change);
    pacer.renderOnMainThread();
    assert(renderer.lastFrame == 1);
    change.stateChangeFlags = WINDOW_STATE_CHANGE_RESTORED;
    pacer.notifyWindowChanged(&change);
    submit(3);
    pacer.shutdown(); // The worker has posted the handoff and the owner is joining it.
    assert(renderer.lastFrame == 1 && renderer.cleanups == 1);
    SDL_QuitSubSystem(SDL_INIT_EVENTS | SDL_INIT_TIMER);
}

int main()
{
    checkMainThreadPacing();
    checkHevcIngressStats();
    checkClockStepOverlayReadiness();
    checkHighRefreshWindow();
#ifdef AV_CODEC_FLAG_COPY_OPAQUE
    checkReorderedDecode();
#endif
    unsetenv("MOONLIGHT_CAPTURE_TIMING");
    FFmpegVideoDecoder decoder(true);
    decoder.m_VideoFormat = VIDEO_FORMAT_PYROWAVE;
    decoder.m_Pacer = new Pacer(nullptr);
    auto& telemetry = decoder.m_Pacer->m_Telemetry;
    telemetry.m_CaptureHistory = std::make_shared<CapturePresentationHistory>(readCaptureClock);

    VIDEO_STATS stats{};
    stats.receivedFrames = stats.totalFrames = 2;
    stats.decodedFrames = stats.renderedFrames = 1;
    stats.totalHostProcessingLatency = 36;
    stats.framesWithHostProcessingLatency = 2;
    stats.lastRtt = 3;
    stats.totalReassemblyTimeUs = 9400;
    stats.totalDecodeTimeUs = 3850;
    stats.totalDecodeHoldTimeUs = 1250;
    stats.totalClientProcessingTimeUs = 4950;
    stats.totalQueuePacingTimeUs = 2800;
    stats.totalRenderingTimeUs = 1000;
    stats.vrrAppliedBufferUs = 5700;
    stats.vrrAppliedSmoothingUs = 1250;
    stats.vrrTelemetryActive = true;
    stats.vrrStateSequence = 1;
    stats.vrrPresentedFrames = 1;
    stats.vrrReadiness.samples = 1;
    stats.vrrReadiness.intervalPolicy = true;
    stats.vrrReadiness.interval.evaluatedUs = 100000;
    stats.vrrReadiness.interval.failedUs = 1750;
    stats.vrrReadiness.interval.weightedLossUs = 1750;
    stats.vrrOnTimeTargetPerMillion = 990000;
    const char* aggregate = "Pipeline to handoff only: estimated mean 18.05 ms\n";
    const char* unknown = "Capture to display: N/A\n";
    const char* os = "Capture to OS display: median 12.0 | p95 12.0 ms (clock \xC2\xB1" "0.3 ms)\n";
    for (const bool detailed : {false, true}) checkOverlay(decoder, stats, detailed, aggregate);

    LiGetMicroseconds();
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    const uint64_t now = LiGetMicroseconds();
    assert(now > 24000);
    using Vrr13::PresentationTimeKind;
    VrrPresentFeedback submit;
    submit.nativeBackendValid = true;
    submit.nativeBackend = VrrNativePresentationBackend::Vulkan;
    submit.presented = submit.submissionTimeValid = submit.submissionIdValid = true;
    submit.submissionId = 1;
    submit.submissionTimeUs = now - 18000;
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    const char* handoff = "Capture to submit only: median 6.0 | p95 6.0 ms (clock \xC2\xB1" "0.3 ms)\n";
    for (const bool detailed : {false, true}) checkOverlay(decoder, stats, detailed, handoff);

    VrrPresentFeedback display;
    display.nativeBackendValid = display.latchSampleValid = true;
    display.nativeBackend = submit.nativeBackend;
    display.latchSubmissionId = 1;
    display.latchTimeKind = PresentationTimeKind::DisplayEvent;
    display.presentationUncertaintyUs = 50;
    display.latchTimeUs = now - 13000;
    display.captureDisplayIsNested = true;
    telemetry.recordCapturePresentation(display, 0, 0, now);
    checkOverlay(decoder, stats, false, handoff);
    display.captureDisplayIsNested = false;
    display.latchTimeKind = PresentationTimeKind::DisplayEstimate;
    telemetry.recordCapturePresentation(display, 0, 0, now);
    for (const bool detailed : {false, true}) {
        checkOverlay(decoder, stats, detailed,
            "Capture to display (Gamescope est.): median 11.0 | p95 11.0 ms (clock \xC2\xB1" "0.3 ms)\n");
    }
    display.latchTimeUs = now - 12000;
    display.latchTimeKind = PresentationTimeKind::DisplayEvent;
    telemetry.recordCapturePresentation(display, 0, 0, now);
    for (const bool detailed : {false, true}) checkOverlay(decoder, stats, detailed, os);

    clockReady = false;
    checkOverlay(decoder, stats, true, aggregate);
    clockReady = true;
    checkOverlay(decoder, stats, true, aggregate);
    VIDEO_STATS fixed{};
    checkOverlay(decoder, fixed, false, unknown);
    checkOverlay(decoder, fixed, true, unknown);
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    telemetry.recordCapturePresentation(display, 0, 0, now);
    checkOverlay(decoder, fixed, false, os);
    checkOverlay(decoder, fixed, true, os);

    const auto epoch = telemetry.m_CaptureHistory->epoch();
    telemetry.resetCaptureLatency();
    telemetry.m_CaptureHistory->recordFeedback(submit, now - 24000, 0, now, epoch);
    checkOverlay(decoder, fixed, false, unknown);
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    clockOffsetUs = 7000;
    auto later = submit;
    later.submissionId = 2;
    later.submissionTimeUs = now - 10000;
    telemetry.recordCapturePresentation(later, now - 22000, 0, now);
    // The newly mapped submission is valid; the old display event is not.
    checkOverlay(decoder, fixed, false,
        "Capture to submit only: median 5.0 | p95 5.0 ms (clock \xC2\xB1" "0.3 ms)\n");
    clockOffsetUs = 0;

    // A delayed DXGI report on frame 2 identifies frame 1 at the refresh
    // after the sample. The poll time and the raw QPC are both wrong endpoints.
    submit.nativeBackend = later.nativeBackend = VrrNativePresentationBackend::Dxgi;
    submit.captureFixedPeriodNs = later.captureFixedPeriodNs = 8333333;
    later.latchSampleValid = later.latchQpcCorrelationValid = true;
    later.latchRawSyncQpcFrequency = 10000000;
    later.latchTimeKind = PresentationTimeKind::RefreshReference;
    later.latchSubmissionId = 1;
    later.latchPresentRefreshSequence = 100;
    later.latchRefreshSequence = 99;
    later.latchTimeUs = now - 16333;
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now - 17000);
    telemetry.recordCapturePresentation(later, now - 15000, 0, now - 2000);
    checkOverlay(decoder, stats, false, "Capture to display (DXGI est.): median 16.0 | p95 16.0 ms\n");
    checkOverlay(decoder, stats, true,
        "Capture to display (DXGI est.): median 16.0 [5.7-22.3] | p95 16.0 [5.7-22.3] ms (1/2 matched)\n");
    assert(!telemetry.timingGraphSnapshot().points.size());

    telemetry.resetCaptureLatency();
    submit.captureFixedPeriodNs = 0; // No fixed refresh model for VRR.
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now - 17000);
    telemetry.recordCapturePresentation(later, now - 15000, 0, now - 2000);
    checkOverlay(decoder, stats, false,
        "Capture to display (DXGI): median 5.7-22.3 | p95 5.7-22.3 ms\n");
    submit.captureFixedPeriodNs = 8333333;

    // The compositor can return its prediction before scanout. It must
    // match an accepted submission and its time must pass before HUD use.
    telemetry.resetCaptureLatency();
    submit.nativeBackend = VrrNativePresentationBackend::Vulkan;
    submit.captureFifo = true;
    submit.capturePrediction = {1, now - 13000, 50};
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now - 16000);
    assert(!telemetry.m_CaptureHistory->stats(now - 14000).displayed);
    assert(telemetry.m_CaptureHistory->stats(now - 13000).displayed == 1);
    checkOverlay(decoder, stats, false,
        "Capture to display (Gamescope est.): median 11.0 | p95 11.0 ms (clock \xC2\xB1" "0.3 ms)\n");
    submit.capturePrediction = {};
    submit.captureFifo = false;
    telemetry.recordCapturePresentation(display, 0, 0, now);
    checkOverlay(decoder, stats, false, os);
    assert(!telemetry.timingGraphSnapshot().points.size());

    // A missing protocol still leaves the output rate for eligible fixed
    // sessions. VRR without any prior samples cannot assume a fixed period.
    for (auto backend : {VrrNativePresentationBackend::Wayland, VrrNativePresentationBackend::Vulkan,
                         VrrNativePresentationBackend::Metal, VrrNativePresentationBackend::BufferedRenderer}) {
        telemetry.resetCaptureLatency();
        telemetry.m_CaptureHistory->setFixedRefresh(120);
        submit.nativeBackend = backend;
        submit.submissionTimeUs = now - 22000;
        telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
        checkOverlay(decoder, stats, false,
            "Capture to display (refresh model): median 3.7-21.0 ms (0-1 extra refresh)\n");
    }
    telemetry.resetCaptureLatency();
    submit.nativeBackend = VrrNativePresentationBackend::Metal;
    submit.submissionTimeUs = now - 18000;
    submit.captureNextRefreshUs = now - 15000;
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    checkOverlay(decoder, stats, true,
        "Capture to display (refresh model): median 8.7-17.6 ms (0-1 extra refresh)\n");
    telemetry.resetCaptureLatency();
    telemetry.m_CaptureHistory->setFixedRefresh(0);
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    checkOverlay(decoder, stats, false, handoff);
    auto nextDrawable = submit;
    nextDrawable.submissionId = 2;
    nextDrawable.submissionTimeUs = now - 7000;
    nextDrawable.captureNextRefreshUs = now - 2000;
    telemetry.recordCapturePresentation(nextDrawable, now - 13000, 0, now);
    assert(!telemetry.m_CaptureHistory->stats(now - 3000).predicted);
    checkOverlay(decoder, stats, false, "Capture to display (target model): median 8.7-22.3 ms (est.)\n");
    auto presented = display;
    presented.nativeBackend = VrrNativePresentationBackend::Metal;
    telemetry.recordCapturePresentation(presented, 0, 0, now);
    checkOverlay(decoder, stats, false, os);
    telemetry.resetCaptureLatency();
    submit.nativeBackend = VrrNativePresentationBackend::SampleLayer;
    submit.captureLayerReady = true;
    submit.submissionTimeUs = now - 18000;
    submit.captureNextRefreshUs = now - 15000;
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    checkOverlay(decoder, stats, false,
        "Capture to display (refresh model): median 8.7-17.6 ms (0-1 extra refresh)\n");
    auto observed = display;
    observed.nativeBackend = submit.nativeBackend;
    observed.latchTimeKind = PresentationTimeKind::DisplayEstimate;
    observed.captureLayerEarliestUs = now - 7000;
    observed.latchTimeUs = now - 2000;
    telemetry.recordCapturePresentation(observed, 0, 0, now);
    checkOverlay(decoder, stats, false,
        "Capture to video layer (est.): median 16.7-22.3 | p95 16.7-22.3 ms\n");
    submit.captureNextRefreshUs = 0;
    telemetry.resetCaptureLatency();
    telemetry.m_CaptureHistory->setFixedRefresh(120);
    submit.submissionTimeUs = now - 22000;
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    checkOverlay(decoder, stats, false,
        "Capture to display (refresh model): median 3.7-21.0 ms (0-1 extra refresh)\n");
    telemetry.resetCaptureLatency();
    submit.captureLayerReady = false;
    submit.submissionTimeUs = now - 18000;
    telemetry.recordCapturePresentation(submit, now - 24000, 0, now);
    checkOverlay(decoder, stats, false, handoff);

    // Without a negotiated clock, replace the 4.95 ms Present term with
    // 15 ms from decoder output to matched display. No guessed queue depth.
    clockReady = false;
    for (auto backend : {VrrNativePresentationBackend::Dxgi, VrrNativePresentationBackend::Composition,
                         VrrNativePresentationBackend::Vulkan, VrrNativePresentationBackend::Metal,
                         VrrNativePresentationBackend::Wayland, VrrNativePresentationBackend::SampleLayer}) {
        telemetry.m_CaptureHistory = std::make_shared<CapturePresentationHistory>(readCaptureClock, true);
        submit.nativeBackend = later.nativeBackend = backend;
        submit.submissionTimeUs = now - 21000;
        telemetry.recordCapturePresentation(submit, 0, now - 23000, now - 17000);
        if (backend == VrrNativePresentationBackend::Dxgi) {
            checkOverlay(decoder, stats, false, "Estimated pipeline to display (refresh model): mean 17.10-33.77 ms\n");
            telemetry.recordCapturePresentation(later, 0, now - 12000, now - 2000);
            checkOverlay(decoder, stats, false, "Pipeline to display (DXGI est.): estimated mean 28.10 ms\n");
            submit.submissionTimeUs = now - 18000;
            telemetry.resetCaptureLatency();
            submit.captureFixedPeriodNs = 0;
            telemetry.recordCapturePresentation(submit, 0, now - 20000, now - 17000);
            telemetry.recordCapturePresentation(later, 0, now - 12000, now - 2000);
            checkOverlay(decoder, stats, false, "Estimated pipeline to display (DXGI): mean 15.10-31.10 ms\n");
        }
        else {
            checkOverlay(decoder, stats, false, aggregate);
            display.nativeBackend = backend;
            display.latchTimeUs = now - 8000;
            const bool layer = backend == VrrNativePresentationBackend::SampleLayer;
            display.latchTimeKind = layer ? PresentationTimeKind::DisplayEstimate : PresentationTimeKind::DisplayEvent;
            telemetry.recordCapturePresentation(display, 0, 0, now);
            checkOverlay(decoder, stats, false, layer ?
                "Pipeline to video layer (est.): estimated mean 28.10 ms\n" :
                "Pipeline to OS display: estimated mean 28.10 ms\n");
        }
    }

    for (auto backend : {VrrNativePresentationBackend::Wayland, VrrNativePresentationBackend::Vulkan,
                         VrrNativePresentationBackend::Metal, VrrNativePresentationBackend::SampleLayer}) {
        telemetry.m_CaptureHistory = std::make_shared<CapturePresentationHistory>(readCaptureClock, true);
        telemetry.m_CaptureHistory->setFixedRefresh(120);
        submit.nativeBackend = backend;
        submit.submissionTimeUs = now - 21000;
        const bool layer = backend == VrrNativePresentationBackend::SampleLayer;
        submit.captureLayerReady = layer;
        submit.captureFixedPeriodNs = layer ? 8333333 : 0;
        submit.captureNextRefreshUs = layer ? now - 15000 : 0;
        telemetry.recordCapturePresentation(submit, 0, now - 23000, now);
        checkOverlay(decoder, stats, false, layer ?
            "Estimated pipeline to display (refresh model): mean 21.10-29.43 ms\n" :
            "Estimated pipeline to display (refresh model): mean 17.10-33.77 ms\n");
    }
    setenv("MOONLIGHT_CAPTURE_TIMING", "0", 1);
    checkOverlay(decoder, stats, false, aggregate);
    checkOverlay(decoder, stats, true, aggregate);
    checkOverlay(decoder, fixed, false, unknown);
    checkOverlay(decoder, fixed, true, unknown);
    std::cout << "Production video stats: exact final row and all endpoints passed (compact and advanced)\n";
}
