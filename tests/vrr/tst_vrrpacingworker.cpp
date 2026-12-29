#include "../../app/streaming/video/performancestats.h"
#include "../../app/streaming/video/ffmpeg-renderers/pacer/vrr/profile.h"
#include "../../app/streaming/video/ffmpeg-renderers/pacer/vrr/profilecodec.h"
#include "../../app/streaming/video/ffmpeg-renderers/pacer/vrr/vrrframedroppolicy.h"
#include "../../app/streaming/video/ffmpeg-renderers/pacer/vrrpacingworker.h"
#include "../../app/streaming/video/ffmpeg-renderers/d3d11presentpolicy.h"
#include "vrrtestfakes.h"

#include <SDL.h>

#include <QCryptographicHash>
#include <QFile>
#include <QTemporaryDir>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

std::chrono::steady_clock::time_point g_TestClockOrigin =
    std::chrono::steady_clock::now();
std::atomic_uint64_t g_FrozenTestClockUs { 0 };
std::atomic_uint64_t g_SteppedTestClockUs { 0 };
std::atomic_int64_t g_TestClockOffsetUs { 0 };
int failures = 0;

void expect(bool condition, const char* message)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

void resetFakeClock()
{
    g_TestClockOrigin = std::chrono::steady_clock::now();
    g_FrozenTestClockUs.store(0);
    g_TestClockOffsetUs.store(0);
}

// The worker has real threads and waits. Freeze only while presenter gates
// establish the queue under test, so stale-age boundaries do not depend on
// whether the test machine was descheduled for another few milliseconds.
class FrozenTestClock {
public:
    FrozenTestClock()
    {
        g_FrozenTestClockUs.store(std::max<uint64_t>(LiGetMicroseconds(), 1));
    }

    ~FrozenTestClock() { resume(); }

    void advance(uint64_t durationUs)
    {
        g_FrozenTestClockUs.fetch_add(durationUs);
    }

    void resume()
    {
        const uint64_t frozenUs = g_FrozenTestClockUs.load();
        if (frozenUs == 0) return;
        const int64_t elapsedUs =
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - g_TestClockOrigin).count();
        g_TestClockOffsetUs.store(static_cast<int64_t>(frozenUs) - elapsedUs);
        g_FrozenTestClockUs.store(0);
    }
};

bool waitFor(const std::function<bool()>& predicate,
             std::chrono::milliseconds timeout = std::chrono::milliseconds(2000))
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!predicate()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

QByteArray readExpandedTrace(const QString& tracePath)
{
    QFile traceFile(tracePath);
    if (!traceFile.open(QIODevice::ReadOnly)) {
        return {};
    }
    const QByteArray encoded = traceFile.readAll();
    constexpr int magicLength = 7;
    if (!encoded.startsWith("MLVRR1\n")) {
        return encoded;
    }

    QByteArray expanded;
    int offset = magicLength;
    while (offset < encoded.size()) {
        if (encoded.size() - offset < 4) {
            return {};
        }
        const unsigned char* length =
            reinterpret_cast<const unsigned char*>(encoded.constData() + offset);
        const uint32_t compressedBytes =
            static_cast<uint32_t>(length[0]) |
            (static_cast<uint32_t>(length[1]) << 8) |
            (static_cast<uint32_t>(length[2]) << 16) |
            (static_cast<uint32_t>(length[3]) << 24);
        offset += 4;
        if (compressedBytes > static_cast<uint32_t>(encoded.size() - offset)) {
            return {};
        }
        const QByteArray chunk = qUncompress(
            reinterpret_cast<const uchar*>(encoded.constData() + offset),
            static_cast<int>(compressedBytes));
        if (chunk.isEmpty()) {
            return {};
        }
        expanded.append(chunk);
        offset += static_cast<int>(compressedBytes);
    }
    return expanded;
}

VrrSessionConfig enabledConfig()
{
    VrrSessionConfig config;
    config.displayRefreshHz = 120;
    config.streamRateHz = 60;
    return config;
}

PacerTelemetrySnapshot telemetryStats(const PacerTelemetry& telemetry)
{
    return telemetry.snapshot();
}

PacedFrame frame(int number, TrackedFrameLifetime& lifetime)
{
    return makeTrackedPacedFrame(number,
                                 static_cast<uint32_t>((number - 1) * 1500),
                                 LiGetMicroseconds(),
                                 lifetime);
}

class ResumePreparationPresenter : public FakeVrrFramePresenter {
public:
    explicit ResumePreparationPresenter(uint64_t poison, uint64_t steady = 400) :
        poisonUs(poison), steadyUs(steady) {}
    VrrPrepareResult prepareFrame(AVFrame* input, uint64_t boundary,
                                  const VrrPresentRequest& request) override
    {
        const unsigned count = ++preparations;
        const auto cost = count == 1 ? 400000 : count == 2 ? 400 : count == 3 ? poisonUs : steadyUs;
        std::this_thread::sleep_for(std::chrono::microseconds(cost));
        setPresentCancelled(count == 2);
        return FakeVrrFramePresenter::prepareFrame(input, boundary, request);
    }
    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        auto result = FakeVrrFramePresenter::presentAdaptive(request);
        if (result.presented && !result.cancelled) {
            std::lock_guard<std::mutex> lock(progressLock);
            normalPresentations.push_back(result.submissionTimeUs);
        }
        return result;
    }
    const uint64_t poisonUs;
    const uint64_t steadyUs;
    std::atomic_uint preparations {0};
    std::mutex progressLock;
    std::vector<uint64_t> normalPresentations;
};

void testResumePreparationKeepsWorkerPresenting()
{
    for (const uint64_t poisonUs : {29081u, 42248u, 45002u, 40000u}) {
        resetFakeClock();
        const bool overload = poisonUs == 40000;
        ResumePreparationPresenter backend(poisonUs, overload ? 40000 : 400);
        auto config = enabledConfig();
        config.streamRateHz = 116;
        config.latencyMode = 1;
        PacerTelemetry telemetry;
        constexpr int count = 160;
        TrackedFrameLifetime lifetime[count];
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "resume preparation worker must start");
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < count; ++i) {
                const uint32_t ticks = uint32_t(uint64_t(i) * 90000 / 116);
                std::this_thread::sleep_until(start +
                    std::chrono::microseconds(uint64_t(ticks) * 100 / 9));
                worker.submit(makeTrackedPacedFrame(i + 1, ticks, LiGetMicroseconds(), lifetime[i]));
            }
            // Inspect before the source stops supplying successors: otherwise
            // hasQueuedFrame()==false alone can accidentally rescue the bug.
            std::lock_guard<std::mutex> lock(backend.progressLock);
            expect(backend.normalPresentations.size() >= (overload ? 8u : 40u),
                   "the real worker must keep presenting while 116 FPS successors continue arriving");
            if (backend.normalPresentations.size() >= 3) {
                expect(backend.normalPresentations[2] - backend.normalPresentations[1] <= 250000,
                       "the real worker must recover within 250 ms of the poisoned preparation");
                uint64_t worstGapUs = 0;
                for (size_t i = 1; i < backend.normalPresentations.size(); ++i)
                    worstGapUs = std::max(worstGapUs,
                        backend.normalPresentations[i] - backend.normalPresentations[i - 1]);
                expect(worstGapUs <= 250000,
                       "recurrent loss of worker presentation progress must fail even if average throughput passes");
            }
        }
        if (overload)
            expect(telemetryStats(telemetry).vrrPacingDroppedFrames > 0,
                   "sustained real overload must continue shedding work while presenting");
        for (const auto& item : lifetime)
            expect(item.releases == 1, "resume recovery must release each admitted or shed image exactly once");
    }
}

class PreparedFramePresenter : public FakeVrrFramePresenter {
public:
    struct Ticket : VrrPreparedFrame {
        explicit Ticket(std::atomic_uint& count) : waits(count) {}
        bool wait(const std::function<bool()>& interrupted) override
        {
            ++waits;
            return VrrPreparedFrame::wait(interrupted);
        }
        std::atomic_uint& waits;
    };
    std::vector<std::shared_ptr<VrrPreparedFrame>> tickets;
    std::atomic_uint activated { 0 };
    std::atomic_uint waits { 0 };
    bool automaticCompletion = true;
    bool stopped = false;

    std::shared_ptr<VrrPreparedFrame> queueFramePreparation(AVFrame* input, uint64_t) override
    {
        auto ticket = std::make_shared<Ticket>(waits);
        ticket->timing.startUs = LiGetMicroseconds();
        ticket->timing.decodeReadyUs = uint64_t(input->pkt_dts);
        ticket->timing.renderStartUs = LiGetMicroseconds();
        ticket->timing.renderEndUs = LiGetMicroseconds();
        ticket->timing.readyUs = LiGetMicroseconds();
        tickets.push_back(ticket);
        if (automaticCompletion) ticket->complete(true);
        return ticket;
    }
    VrrPrepareResult activatePreparedFrame(const std::shared_ptr<VrrPreparedFrame>&,
        AVFrame* input, uint64_t boundary, const VrrPresentRequest& request) override
    {
        ++activated;
        return prepareFrame(input, boundary, request);
    }
    void stopFramePreparation() override { stopped = true; }
};

void testPreparedFramesOverlapAndTrace()
{
    resetFakeClock();
    QTemporaryDir directory;
    const QString path = directory.filePath("prepared.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    PreparedFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    TrackedFrameLifetime first, second, pending;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "prepared-frame worker must start");
        auto a = frame(1, first);
        a.frame()->pkt_dts = a.decoderOutputUs();
        a.setDeliveryTimeline(1, 1, 0);
        worker.submit(std::move(a));
        expect(backend.waitForPrepareCount(1), "completed stage must activate on the pacing thread");
        auto b = frame(2, second);
        b.frame()->pkt_dts = b.decoderOutputUs();
        b.setDeliveryTimeline(2, 2, 0);
        worker.submit(std::move(b));
        expect(backend.tickets.size() == 2 && backend.tickets[1]->wait([] { return false; }),
               "next image preparation must advance while the pacing thread owns the previous image");
        backend.releasePreparation();
        expect(backend.waitForPresentCount(2), "both completed images must be presented");
        expect(backend.activated == 2 && backend.waitedDecodeBoundaries().empty(),
               "prepared images must not repeat the decode wait on the pacing thread");
        backend.automaticCompletion = false;
        auto c = frame(3, pending);
        c.frame()->pkt_dts = c.decoderOutputUs();
        const auto priorWaits = backend.waits.load();
        worker.submit(std::move(c));
        expect(waitFor([&] { return backend.waits > priorWaits; }),
               "shutdown fixture must include a dequeued image awaiting GPU preparation");
    }
    expect(backend.stopped && first.releases == 1 && second.releases == 1 && pending.releases == 1,
           "prepared-frame shutdown must stop preparation and release each image exactly once");
    const auto graph = telemetry.timingGraphSnapshot().points;
    expect(!graph.empty() && graph.back().extraDelayUs == telemetryStats(telemetry).vrrAppliedSmoothingUs,
           "frametime and stats must publish the same frame's planned extra phase");
    expect(graph.size() == 2 && graph[0].targetUs && graph[0].submissionUs &&
               graph[1].targetUs && graph[1].submissionUs,
           "normal prepared presentations must publish individual target and submission observations for live stats");
    expect(graph.size() == 2 && graph[0].networkReadyUs == 1 && graph[1].networkReadyUs == 2 &&
               graph[0].decoderReadyUs == graph[0].decoderOutputUs &&
               graph[1].decoderReadyUs == graph[1].decoderOutputUs,
           "input graph must retain frame-specific network and proven staged decoder readiness");
    expect(graph.size() == 2 && graph[0].toleranceUs == 200 && graph[1].toleranceUs == 200,
           "input graph must carry the active Smooth profile tolerance on each frame");
    const auto lines = readExpandedTrace(path).split('\n');
    const auto columns = lines.value(0).split(',');
    int stagedRows = 0;
    for (int i = 1; i < lines.size(); ++i) {
        const auto row = lines[i].split(',');
        if (row.size() != columns.size()) continue;
        const auto value = [&](const char* name) {
            return row.value(columns.indexOf(name)).toULongLong();
        };
        if (!value("prepared_ahead")) continue;
        ++stagedRows;
        expect(value("stage_ready_us") <= value("decision_us") &&
               value("stage_start_us") >= value("pacer_arrival_us") &&
               value("decode_sync_wait_us") == 0,
               "stage timestamps must retain actual overlap without inventing a pacing-thread decode wait");
    }
    expect(stagedRows == 2, "each prepared image must retain stage timing in its trace row");
    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_PREPARED_TRACE");
    if (exportPath && exportPath[0]) {
        QFile::remove(QString::fromLocal8Bit(exportPath));
        expect(QFile::copy(path, QString::fromLocal8Bit(exportPath)),
               "prepared-frame fixture must export for exact replay");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

void testSlowPreparedFramesKeepPresenting()
{
    for (int mode : {0, 1, 2}) {
        resetFakeClock();
        PreparedFramePresenter backend;
        backend.automaticCompletion = false;
        PacerTelemetry telemetry;
        std::array<TrackedFrameLifetime, 5> lifetimes;
        auto config = enabledConfig();
        config.latencyMode = mode;
        config.streamRateHz = 120;
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "slow preparation worker must start");
            const auto submit = [&](int i) {
                auto input = makeTrackedPacedFrame(i + 1, i * 750,
                                                  LiGetMicroseconds(), lifetimes[i]);
                input.frame()->pkt_dts = input.decoderOutputUs();
                worker.submit(std::move(input));
            };
            submit(0);
            for (int i = 0; i < 4; ++i) {
                expect(waitFor([&] { return backend.waits > unsigned(i); }),
                       "worker must wait for the next incomplete image");
                // Every render exceeds the age limit. A newer admitted image
                // is not ready, so discarding the completed one freezes video.
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
                submit(i + 1);
                backend.tickets[i]->timing.renderEndUs = LiGetMicroseconds();
                backend.tickets[i]->timing.readyUs = LiGetMicroseconds();
                backend.tickets[i]->complete(true);
                expect(backend.waitForPresentCount(i + 1),
                       "slow completed preparation must present despite a newer queued frame");
            }
            expect(backend.presentedFrames() == std::vector<int>({1, 2, 3, 4}),
                   "sustained preparation overload must keep making visible progress");
        }
        for (const auto& lifetime : lifetimes)
            expect(lifetime.releases == 1, "slow-stage frames must release exactly once");
    }
}

void testPreparedFrameCancellationAndBound()
{
    resetFakeClock();
    PreparedFramePresenter backend;
    backend.automaticCompletion = false;
    PacerTelemetry telemetry;
    std::array<TrackedFrameLifetime, 5> lifetimes;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "pending preparation worker must start");
        auto first = frame(1, lifetimes[0]);
        first.frame()->pkt_dts = first.decoderOutputUs();
        worker.submit(std::move(first));
        for (int i = 1; i < 5; ++i) {
            auto input = frame(i + 1, lifetimes[i]);
            input.frame()->pkt_dts = input.decoderOutputUs();
            worker.submit(std::move(input));
        }
        expect(waitFor([&] { return backend.tickets[0]->cancelled() ||
                                   backend.tickets[1]->cancelled(); }),
               "capacity eviction must cancel the corresponding preparation ticket");
        expect(backend.activated == 0,
               "an unfinished GPU image must never reach activation or presentation");
    }
    expect(backend.stopped, "shutdown must interrupt pending preparation without needing completion");
    for (const auto& ticket : backend.tickets)
        expect(ticket->cancelled(), "shutdown must cancel every admitted ticket");
    for (const auto& lifetime : lifetimes)
        expect(lifetime.releases == 1, "cancelled preparation must release each admitted frame exactly once");
}

void testPreparedFrameSuspendAndFallback()
{
    for (bool suspend : {false, true}) {
        resetFakeClock();
        PreparedFramePresenter backend;
        backend.automaticCompletion = false;
        PacerTelemetry telemetry;
        TrackedFrameLifetime first, second;
        {
            VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
            expect(worker.start(), "preparation lifecycle worker must start");
            auto input = frame(1, first);
            input.frame()->pkt_dts = input.decoderOutputUs();
            worker.submit(std::move(input));
            if (suspend) {
                WINDOW_STATE_CHANGE_INFO state = {};
                state.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
                worker.notifyWindowChanged(&state);
                expect(waitFor([&] { return backend.tickets[0]->cancelled(); }),
                       "suspension must abandon pending offscreen work without presenting it");
                backend.automaticCompletion = true;
                state.stateChangeFlags = WINDOW_STATE_CHANGE_RESTORED;
                worker.notifyWindowChanged(&state);
                auto fresh = frame(2, second);
                fresh.frame()->pkt_dts = fresh.decoderOutputUs();
                worker.submit(std::move(fresh));
                expect(backend.waitForPresentCount(1) &&
                       backend.presentedFrames() == std::vector<int>{2},
                       "restore must present only a fresh completed image");
            }
            else {
                backend.tickets[0]->complete(false);
                expect(backend.waitForPresentCount(1) && backend.activated == 0 &&
                       backend.waitedDecodeBoundaries().size() == 1,
                       "failed offscreen preparation must safely use the ordinary decode/render path");
            }
        }
        expect(first.releases == 1 && (!suspend || second.releases == 1),
               "suspension and fallback must preserve exact source ownership");
    }
}

void testCapabilityRejection()
{
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;

    backend.setSupport(
        VrrFallbackReason::AdaptivePresentationUnavailable);
    VrrPacingWorker unsupportedWorker(&backend, enabledConfig(), &telemetry);
    expect(!unsupportedWorker.start(),
           "worker must reject an unsupported VRR presentation backend");
}

void testPresentationRequestSelectedBeforePreparation()
{
    for (int mode : {0, 1, 2}) {
        for (int rate : {60, 115, 116, 120}) {
            resetFakeClock();
            FakeVrrFramePresenter backend;
            backend.setCanLatch(true);
            backend.blockPreparation();
            PacerTelemetry telemetry;
            TrackedFrameLifetime lifetime;
            auto config = enabledConfig();
            config.streamRateHz = rate;
            config.latencyMode = mode;
            {
                VrrPacingWorker worker(&backend, config, &telemetry);
                expect(worker.start(), "worker must start for swapchain mode selection");
                worker.submit(frame(1, lifetime));
                expect(backend.waitForPrepareCount(1), "preparation must receive the mode before acquiring an image");
                const auto prepared = backend.prepareRequests();
                expect(prepared.size() == 1 && !prepared[0].latchedPresentation,
                       "the first frame must remain adaptive at every rate before preparation");
                expect(backend.presentRequests().empty(), "selection must precede native presentation");
                // A slow recreation must not change the request at Present.
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
                backend.releasePreparation();
                expect(backend.waitForPresentCount(1), "a late recreation must still present the prepared frame");
                const auto presented = backend.presentRequests();
                expect(presented.size() == 1 && !prepared.empty() &&
                       presented[0].latchedPresentation == prepared[0].latchedPresentation &&
                       presented[0].collectDiagnostics == prepared[0].collectDiagnostics,
                       "preparation and presentation must receive the same mode after a delay");
                expect(presented.size() == 1 && presented[0].flipProtectionWindowUs != 0,
                       "the first adaptive submission must require native protection even without a prior present identity");
                expect(waitFor([&telemetry] { return telemetryStats(telemetry).vrrPrepareLateFrames != 0; }),
                       "swapchain preparation delays must remain accounted for in timing telemetry");
                expect(telemetryStats(telemetry).vrrCadenceIntervals == 0 &&
                           telemetryStats(telemetry).vrrCadenceHitches == 0,
                       "preparation lateness cannot manufacture measured cadence or hitches");
            }
            expect(lifetime.releases.load() == 1, "mode preparation must release its decoder frame exactly once");
        }
    }
}

void testEmptyQueueDoesNotRepeatFrames()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime second;
    VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
    expect(worker.start(), "worker must start for idle queue coverage");
    worker.submit(frame(1, first));
    expect(backend.waitForPresentCount(1), "first frame must present");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    expect(backend.presentCount() == 1,
           "an empty queue must not generate repeated presentations");
    worker.submit(frame(2, second));
    expect(backend.waitForPresentCount(2),
           "a new frame must wake the idle worker");
}

void testQueueCapacityAndDrops(int latencyMode, size_t capacity)
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    // Active frame, `capacity` queued successors, and one freshest arrival.
    std::vector<TrackedFrameLifetime> lifetimes(capacity + 2);
    VrrSessionConfig config = enabledConfig();
    config.latencyMode = latencyMode;

    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "worker must start for a capable backend");
        worker.submit(frame(1, lifetimes[0]));
        expect(backend.waitForPrepareCount(1),
               "first worker frame must enter the preparation gate");

        // The active frame and `capacity` successors absorb a short decoder
        // burst. One more successor evicts only the
        // oldest queued frame.
        for (size_t i = 1; i <= capacity; ++i) {
            worker.submit(frame(static_cast<int>(i) + 1, lifetimes[i]));
        }
        worker.submit(frame(50, lifetimes[capacity + 1]));
        const PacerTelemetrySnapshot stats = telemetryStats(telemetry);
        expect(stats.vrrPacingDroppedFrames == 1 &&
                   stats.pacerDroppedFrames == 1,
               "a short successor burst must be buffered with only capacity overflow coalesced");
        expect(stats.vrrReadiness.samples == 1 && stats.vrrReadiness.misses == 1 &&
                   stats.vrrReadiness.dropped == 1,
               "capacity eviction must count as one readiness miss even without tracing");

        const uint64_t releaseUs = LiGetMicroseconds();
        backend.releasePreparation();
        expect(backend.waitForPresentCount(1),
               "releasing preparation must present the active frame");
        expect(backend.waitForPresentCount(static_cast<int>(capacity) + 1),
               "overflow recovery must drain every retained successor");

        std::vector<int> expectedFrames {1};
        for (size_t i = 3; i <= capacity + 1; ++i) {
            expectedFrames.push_back(static_cast<int>(i));
        }
        expectedFrames.push_back(50);
        const std::vector<int> presentedFrames = backend.presentedFrames();
        expect(presentedFrames.size() >= expectedFrames.size() &&
                   std::equal(expectedFrames.begin(), expectedFrames.end(),
                              presentedFrames.begin()),
               "queue overflow must retain the freshest successors in cadence order");
        const std::vector<uint64_t> calls = backend.presentCallTimesUs();
        expect(calls.size() >= 2 && calls[1] >= releaseUs &&
                   calls[1] - releaseUs < 100000,
               "overflow recovery must promptly rebase to the freshest frame");
    }

    expect(backend.cancelCount() == 1,
           "worker shutdown must release the presenter exactly once");
    expect(telemetryStats(telemetry).vrrReadiness.samples == capacity + 2 &&
               telemetryStats(telemetry).vrrReadiness.dropped == 1,
           "completion accounting must count each presented or evicted frame once");
}

class AdmissionWaitPresenter : public FakeVrrFramePresenter {
public:
    std::atomic<bool> entered{false};
    std::atomic<bool> interrupted{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> watchdogExpired{false};
    VrrPrepareResult prepareFrame(AVFrame*, uint64_t) override
    {
        entered.store(true);
        watchdogExpired.store(!waitFor([&] { return interrupted.load(); }));
        return {};
    }
    void interruptFrameWait(bool stop) override
    {
        if (stop) stopping.store(true);
        interrupted.store(true);
    }
};

void testAdmissionWaitInterruption()
{
    for (bool windowChange : {false, true}) {
        resetFakeClock();
        AdmissionWaitPresenter backend;
        PacerTelemetry telemetry;
        TrackedFrameLifetime lifetime;
        {
            VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
            expect(worker.start(), "admission interruption worker must start");
            worker.submit(frame(1, lifetime));
            expect(waitFor([&] { return backend.entered.load(); }), "worker must enter admission wait");
            if (windowChange) {
                WINDOW_STATE_CHANGE_INFO info = {};
                info.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
                worker.notifyWindowChanged(&info);
                expect(backend.interrupted.load() && !backend.stopping.load(),
                       "window notification must interrupt admission without stopping the presenter");
            }
        }
        expect(backend.stopping.load() && !backend.watchdogExpired.load(),
               "shutdown must interrupt native admission before joining the worker");
        expect(lifetime.releases == 1, "interrupted admission must release its decoded frame exactly once");
    }
}

void testLatePreparedFramePresentsImmediately()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for late-presentation recovery");
        worker.submit(frame(1, lifetime));
        expect(backend.waitForPrepareCount(1),
               "frame must enter preparation before simulating a stall");

        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        backend.releasePreparation();
        expect(backend.waitForPresentCount(1),
               "a late prepared frame must present instead of being cancelled");
        expect(waitFor([&telemetry] {
                   return telemetryStats(telemetry).vrrEligibleFrames >= 1;
               }),
               "late preparation telemetry must publish with the presentation");
        const PacerTelemetrySnapshot stats = telemetryStats(telemetry);
        expect(stats.vrrPacingDroppedFrames == 0,
               "a late observation must not manufacture a pacing drop");
        expect(stats.vrrPrepareLateFrames >= 1,
               "late preparation must remain visible in timing telemetry");
    }
}

void testQueuedStaleFrameYieldsToFreshSuccessor()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime stale;
    TrackedFrameLifetime fresh;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for queued-stale recovery");
        worker.submit(frame(1, first));
        expect(backend.waitForPrepareCount(1),
               "active frame must enter preparation before queueing successors");

        worker.submit(frame(2, stale));
        worker.submit(frame(3, fresh));
        // Frame 2's planned slot sits one cushion (a little over a 60 FPS
        // period) after its stamp. Holding the pipeline 70 ms leaves that
        // tick more than a whole period in the past while frame 3 is
        // available. It is stale content, not a pacing deadline to honor.
        std::this_thread::sleep_for(std::chrono::milliseconds(70));
        backend.releasePreparation();

        expect(backend.waitForPresentCount(2),
               "the active frame and freshest successor must present");
        expect(waitFor([&telemetry] {
                   return telemetryStats(telemetry).vrrPacingDroppedFrames >= 1;
               }),
               "an obsolete queued frame must count as a pacing drop");

        const std::vector<int> presentedFrames = backend.presentedFrames();
        expect(presentedFrames.size() >= 2 && presentedFrames[0] == 1 &&
                   presentedFrames[1] == 3,
               "a stale queued frame must yield to its fresher successor");
    }
}

void testExpiredQueueSkipsBlockingDecode()
{
    for (int mode : {0, 1, 2}) {
        resetFakeClock();
        QTemporaryDir directory;
        const QString path = directory.filePath("early-stale.vrrtrace");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
        FakeVrrFramePresenter backend;
        backend.blockPreparation();
        backend.blockDecodeFrame(2);
        PacerTelemetry telemetry;
        TrackedFrameLifetime first, stale, fresh;
        auto config = enabledConfig();
        config.latencyMode = mode;
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "early-stale worker must start");
            backend.setDecodeBoundary(1);
            worker.submit(frame(1, first));
            expect(backend.waitForPrepareCount(1), "first frame must establish queue gate");
            FrozenTestClock clock;
            backend.setDecodeBoundary(2);
            worker.submit(frame(2, stale));
            clock.advance(70000);
            backend.setDecodeBoundary(3);
            worker.submit(frame(3, fresh));
            clock.resume();
            backend.releasePreparation();
            const bool recovered = backend.waitForPresentCount(2);
            // Always release the fake gate, including when testing a broken
            // worker, so the regression fails without hanging teardown.
            backend.releaseDecode();
            expect(recovered, "expired queued work must not enter its blocking decode wait");
            expect(backend.waitedDecodeBoundaries() == std::vector<uint64_t>({1, 3}),
                   "only the retained frames may wait for backend decode completion");
            expect(backend.presentedFrames() == std::vector<int>({1, 3}),
                   "recovery must deliver the fresh successor");
            expect(telemetryStats(telemetry).vrrPacingDroppedFrames == 1,
                   "early rejection must count exactly one client drop");
        }
        expect(first.releases == 1 && stale.releases == 1 && fresh.releases == 1,
               "early stale recovery must release every image exactly once");
        const QByteArray trace = readExpandedTrace(path);
        expect(trace.contains(",queue_stale,"),
               "early rejection must be distinguishable from a post-decode stale drop");
        const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_EARLY_STALE_TRACE");
        if (exportPath && exportPath[0] && mode == 1) {
            QFile::remove(QString::fromLocal8Bit(exportPath));
            expect(QFile::copy(path, QString::fromLocal8Bit(exportPath)),
                   "early-stale fixture must export for exact replay");
        }
        qputenv("MOONLIGHT_VRR_TRACE", "");
    }

    // A 120-to-20 FPS source transition needs the slower adjacent interval,
    // not only the preceding fitted 120 FPS period.
    const PacedFrame a(nullptr, 2, 750, true, 1000);
    const PacedFrame slower(nullptr, 3, 5250, true, 51000);
    expect(!VrrFrameDropPolicy::beforeDecodeWait(a, slower, 1000, 51000, 8333),
           "source-rate reduction must not prematurely reject queued work");
    const PacedFrame discontinuous(nullptr, 3, 749, true, 51000);
    expect(!VrrFrameDropPolicy::beforeDecodeWait(a, discontinuous, 1000, 71000, 8333),
           "backward source timestamps must defer to normal discontinuity handling");
    const PacedFrame steady(nullptr, 4, 6000, true, 1000);
    const PacedFrame successor(nullptr, 5, 7500, true, 51000);
    expect(!VrrFrameDropPolicy::beforeDecodeWait(
               steady, successor, 1000, 51000, 16667, 65000),
           "a queued frame inside learned Smooth playout must survive the two-period stale gate");
    expect(VrrFrameDropPolicy::beforeDecodeWait(
               steady, successor, 1000, 90000, 16667, 65000),
           "work beyond the learned playout window must still skip blocking decode");
}

void testSinglePeriodQueueDelayPreservesFluidity()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime retained;
    TrackedFrameLifetime fresh;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(),
               "worker must start for single-period queue recovery");
        worker.submit(frame(1, first));
        expect(backend.waitForPrepareCount(1),
               "active frame must enter preparation before queueing successors");

        worker.submit(frame(2, retained));
        worker.submit(frame(3, fresh));
        // This crosses the 60 FPS source period but frame 2's tick, one
        // cushion after its stamp, is still ahead. The captured production
        // bug dropped content at this boundary despite a valid future target.
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        backend.releasePreparation();

        expect(backend.waitForPresentCount(3),
               "a one-period queue delay must retain every frame");
        const std::vector<int> presentedFrames = backend.presentedFrames();
        expect(presentedFrames.size() >= 3 &&
                   presentedFrames[0] == 1 &&
                   presentedFrames[1] == 2 &&
                   presentedFrames[2] == 3,
               "ordinary pipeline occupancy must preserve frame order");
        expect(telemetryStats(telemetry).vrrPacingDroppedFrames == 0,
               "ordinary pipeline occupancy must not manufacture a pacing drop");
    }
}

void testLatencyFixDropBoundaries()
{
    VrrTimingDecision decision;
    decision.sourcePeriodUs = 8333;
    decision.targetUs = 50000;
    expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 8334, true),
           "latency fix must retain ordinary one-period worker occupancy");
    expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 16666, true),
           "latency fix must retain the exact two-period boundary");
    expect(VrrFrameDropPolicy::beforeRender(decision, 8333, 16667, true),
           "latency fix may replace work older than two periods when a successor exists");
    expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 12500, false),
           "ordinary VRR must retain its two-period age tolerance");
    expect(VrrFrameDropPolicy::afterRenderWait(decision, 10000, 26667, true),
           "latency fix must replace work beyond two periods even when the target is ahead");
    expect(!VrrFrameDropPolicy::afterRenderWait(decision, 10000, 26666, true),
           "post-wait replacement must preserve the exact two-period boundary");
    expect(!VrrFrameDropPolicy::afterRenderWait(decision, 10000, 18334, false),
           "ordinary post-wait policy must retain its target-relative horizon");
    expect(!VrrFrameDropPolicy::afterRenderWait(decision, 10000, 66666, true, 40000),
           "decode service must not turn the exact queue-age boundary into a post-wait drop");
    expect(VrrFrameDropPolicy::afterRenderWait(decision, 10000, 66667, true, 40000),
           "real queue or scheduler delay beyond the boundary must still yield to a successor");
    expect(VrrFrameDropPolicy::afterRenderWait(decision, 10000, 66667, false, 40000),
           "decode service cannot forgive a later target-relative scheduling stall");
    decision.playoutDelayUs = 65000;
    expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 50000, false, 65000),
           "a ready frame inside learned playout must not be marked stale before rendering");
    expect(!VrrFrameDropPolicy::afterRenderWait(decision, 10000, 60000, true, 0, 65000),
           "render waiting inside learned playout must not discard the frame");
    expect(VrrFrameDropPolicy::afterRenderWait(decision, 10000, 90000, false, 0, 65000),
           "target-relative stale checks must not count playout delay twice");
    expect(VrrFrameDropPolicy::ageExcludingDecodeWaitUs(10, 20, 40000) == 0 &&
               VrrFrameDropPolicy::ageExcludingDecodeWaitUs(20, 10, 40000) == 0,
           "service-age subtraction must not wrap on a reversed or coarsely sampled clock");

    decision.sourcePeriodUs = 9000;
    decision.presentationFloorPushUs = 4500;
    expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 0, true),
           "half-period floor debt is not sufficient for replacement");
    ++decision.presentationFloorPushUs;
    expect(VrrFrameDropPolicy::beforeRender(decision, 8333, 0, true),
           "active latency fix may shed material floor debt below exact refresh");
    expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 0, false),
           "ordinary below-refresh playback must keep its natural debt recovery");
    for (bool latencyFix : {false, true}) {
        expect(!VrrFrameDropPolicy::beforeRender(decision, 8333, 18000, latencyFix, 4500, true),
               "late rescue must retain a display-floor-delayed frame within the queue-age bound");
        expect(VrrFrameDropPolicy::beforeRender(decision, 8333, 18001, latencyFix, 4500, true),
               "late rescue must still shed actual backlog beyond two source periods");
    }
    expect(!VrrFrameDropPolicy::beforeRender(decision, 10000, 9000, true, 4500, true),
           "near-refresh rescue must not mistake display spacing alone for stale work");

    decision.sourcePeriodUs = std::numeric_limits<uint64_t>::max();
    expect(VrrFrameDropPolicy::maximumAgeUs(decision) ==
               std::numeric_limits<uint64_t>::max(),
           "age tolerance multiplication must saturate instead of wrapping");
    expect(VrrFrameDropPolicy::staleHorizonUs(8333, 2,
               std::numeric_limits<uint64_t>::max() - 100) ==
               std::numeric_limits<uint64_t>::max(),
           "learned-delay addition must saturate instead of wrapping");
}

void runLatencyFixQueuedRecovery(int streamRateHz,
                                bool fresherSuccessor,
                                unsigned int agePerMille = 1500,
                                bool advanceClockBeforeArrival = false,
                                int latencyMode = 0)
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.setCanLatch(true);
    backend.blockPreparation();
    backend.setPreparationLimit(1);
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime queued;
    TrackedFrameLifetime fresh;
    VrrSessionConfig config = enabledConfig();
    config.streamRateHz = streamRateHz;
    config.latencyMode = latencyMode;
    const bool replaceQueued = fresherSuccessor && agePerMille > 2000;
    auto makeFrame = [streamRateHz](int number, TrackedFrameLifetime& lifetime) {
        return makeTrackedPacedFrame(number,
            static_cast<uint32_t>((number - 1) * 90000 / streamRateHz),
            LiGetMicroseconds(), lifetime);
    };

    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "latency-fix queue worker must start");
        worker.submit(makeFrame(1, first));
        const bool entered = backend.waitForPrepareCount(1);
        expect(entered, "first frame must enter the controlled preparation gate");
        if (!entered) {
            backend.setPreparationLimit(std::numeric_limits<size_t>::max());
            backend.releasePreparation();
            return;
        }

        FrozenTestClock clock;
        if (advanceClockBeforeArrival) clock.advance(100000);
        worker.submit(makeFrame(2, queued));
        if (fresherSuccessor) worker.submit(makeFrame(3, fresh));
        // Queue age, rather than time since process startup, controls the
        // replacement. Wall time spent in the gates cannot change it.
        clock.advance((1000000ULL / streamRateHz) * agePerMille / 1000);
        backend.releasePreparation();
        expect(backend.waitForPrepareCount(2),
               "a retained successor must reach preparation after the first present");
        const std::vector<int> prepared = backend.preparedFrames();
        if (prepared.size() != 2 || prepared[0] != 1 || prepared[1] != (replaceQueued ? 3 : 2)) {
            const auto stats = telemetryStats(telemetry);
            const auto points = telemetry.timingGraphSnapshot().points;
            std::fprintf(stderr, "queue boundary: rate=%d mode=%d age=%u expectedReplace=%d prepared=%d buffer=%llu carry=%llu extra=%llu\n",
                         streamRateHz, latencyMode, agePerMille, replaceQueued,
                         prepared.size() > 1 ? prepared[1] : -1,
                         (unsigned long long)stats.vrrAppliedBufferUs,
                         (unsigned long long)(points.empty() ? 0 : points.back().trajectoryCarryUs),
                         (unsigned long long)stats.vrrAppliedSmoothingUs);
        }
        expect(prepared.size() == 2 && prepared[0] == 1 &&
                   prepared[1] == (replaceQueued ? 3 : 2),
               "the selected latency policy must control stale replacement before preparation");
        expect(telemetryStats(telemetry).vrrPacingDroppedFrames ==
                   (replaceQueued ? 1U : 0U),
               "queue recovery must count exactly the expected optional replacement");
        if (replaceQueued) {
            expect(queued.releases.load() == 1,
                   "the skipped decoded image must be released before preparing its successor");
        }
        clock.resume();
        backend.setPreparationLimit(std::numeric_limits<size_t>::max());
        const size_t expectedPresents = fresherSuccessor && !replaceQueued ? 3 : 2;
        expect(backend.waitForPresentCount(expectedPresents),
               "every retained image must drain after the preparation gate opens");
        const std::vector<int> expected = replaceQueued ? std::vector<int>{1, 3} :
            fresherSuccessor ? std::vector<int>{1, 2, 3} : std::vector<int>{1, 2};
        expect(backend.presentedFrames() == expected,
               "optional latest-frame replacement must preserve retained frame order");
    }
    expect(first.releases.load() == 1 && queued.releases.load() == 1 &&
               fresh.releases.load() == (fresherSuccessor ? 1U : 0U),
           "presented and skipped decoded images must each be released exactly once");
}

void testLatencyFixQueuedRecovery()
{
    runLatencyFixQueuedRecovery(120, true);
    runLatencyFixQueuedRecovery(116, true);
    // Admission protects learned input delay plus up to one source period
    // of retained recovery. At 2.5 periods this fixture can be exactly on
    // that protected boundary; use genuine overload beyond it instead.
    runLatencyFixQueuedRecovery(120, true, 3500);
    runLatencyFixQueuedRecovery(116, true, 3500);
    runLatencyFixQueuedRecovery(120, true);
    runLatencyFixQueuedRecovery(110, true);
    runLatencyFixQueuedRecovery(120, false);

    const QByteArray priorTracePath = qgetenv("MOONLIGHT_VRR_TRACE");
    qputenv("MOONLIGHT_VRR_TRACE", "");
    // Admission time must exist even without diagnostics. Advancing the
    // application clock first exposes an accidental zero age origin while
    // the actual queued frame is only half a source interval old.
    runLatencyFixQueuedRecovery(120, true, 500, true);
    qputenv("MOONLIGHT_VRR_TRACE", priorTracePath.constData());
}

void testLatencyPresetsQueuedRecovery()
{
    for (int rate : {60, 100, 110}) {
        for (int mode : {0, 1, 2}) {
            // A single interval is normal worker occupancy for every preset.
            runLatencyFixQueuedRecovery(rate, true, 1500, false, mode);
            // Even Low Latency must keep the only available image.
            runLatencyFixQueuedRecovery(rate, false, 1500, false, mode);
        }
    }
    for (int mode : {1, 2}) {
        runLatencyFixQueuedRecovery(100, true, 500, true, mode);
    }
}

void testDecodeWaitDoesNotExpireReadyFrame()
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    expect(traceDirectory.isValid(),
           "decode-wait timing test must create a temporary directory");
    const QString tracePath = traceDirectory.filePath("decode-wait.vrrtrace");
    const QByteArray tracePathBytes = QFile::encodeName(tracePath);
    qputenv("MOONLIGHT_VRR_TRACE", tracePathBytes.constData());
    FakeVrrFramePresenter backend;
    backend.setCanLatch(true);
    backend.blockPreparation();
    backend.blockDecodeFrame(2);
    backend.setPreparationLimit(1);
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime delayed;
    TrackedFrameLifetime fresh;
    VrrSessionConfig config = enabledConfig();
    config.streamRateHz = 120;
    auto makeFrame = [](int number, TrackedFrameLifetime& lifetime) {
        return makeTrackedPacedFrame(number, (number - 1) * 750,
                                      LiGetMicroseconds(), lifetime);
    };
    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "decode-wait latency-fix worker must start");
        worker.submit(makeFrame(1, first));
        expect(backend.waitForPrepareCount(1),
               "first image must hold the worker before the decode gate");
        FrozenTestClock clock;
        // Early preparation now reaches this gate before the first target.
        // Let the next source interval elapse before admitting frame 2; the
        // frozen clock must not prevent frame 1 from reaching its own target.
        clock.advance(8333);
        worker.submit(makeFrame(2, delayed));
        clock.advance(5000);
        backend.releasePreparation();
        expect(backend.waitForPresentCount(1),
               "first image must present before the queued decode gate");
        expect(backend.waitForDecodeWaitCount(1),
               "second image must enter the controlled GPU-readiness wait");
        clock.advance(21000);
        worker.submit(makeFrame(3, fresh));
        backend.releaseDecode();
        expect(backend.waitForPrepareCount(2),
               "the ready image must reach preparation after its decode wait");
        expect(backend.preparedFrames() == std::vector<int>({1, 2}),
               "decode service must not expire an image admitted with only five milliseconds of queue age");
        expect(telemetryStats(telemetry).vrrPacingDroppedFrames == 0 &&
                   delayed.releases.load() == 0,
               "an unverified successor must not displace the image whose decode wait just completed");
        clock.resume();
        backend.setPreparationLimit(std::numeric_limits<size_t>::max());
        expect(backend.waitForPresentCount(3), "both images must present after decode-wait recovery");
        expect(backend.presentedFrames() == std::vector<int>({1, 2, 3}),
               "decode-wait recovery must retain presentation order");
    }
    expect(first.releases.load() == 1 && delayed.releases.load() == 1 &&
               fresh.releases.load() == 1,
           "decode-wait recovery must release every source surface exactly once");

    const QByteArray expandedTrace = readExpandedTrace(tracePath);
    const QList<QByteArray> lines = expandedTrace.split('\n');
    const QList<QByteArray> columns = lines.value(0).split(',');
    const int frameColumn = columns.indexOf("frame");
    const int decoderOutputColumn = columns.indexOf("decoder_output_us");
    const int decodeCompleteColumn = columns.indexOf("decode_complete_us");
    const int decodeWaitColumn = columns.indexOf("decode_sync_wait_us");
    const int dequeueColumn = columns.indexOf("dequeue_us");
    const int staleAgeColumn = columns.indexOf("stale_age_us");
    bool verifiedDecodeBoundary = false;
    for (int i = 1; i < lines.size(); ++i) {
        const QList<QByteArray> fields = lines[i].split(',');
        if (fields.value(frameColumn) != "2") continue;
        const uint64_t decoderOutputUs = fields.value(decoderOutputColumn).toULongLong();
        const uint64_t decodeCompleteUs = fields.value(decodeCompleteColumn).toULongLong();
        const uint64_t decodeWaitUs = fields.value(decodeWaitColumn).toULongLong();
        const uint64_t dequeueUs = fields.value(dequeueColumn).toULongLong();
        const uint64_t staleAgeUs = fields.value(staleAgeColumn).toULongLong();
        const uint64_t expectedStaleAgeMinUs =
            VrrTimingController(config).parameters().playoutSourceMappingDecoderOutput != 0 ?
                26000 : 0;
        verifiedDecodeBoundary = decoderOutputUs != 0 && decodeWaitUs == 21000 &&
            dequeueUs > decoderOutputUs && decodeCompleteUs >= dequeueUs &&
            decodeCompleteUs - dequeueUs >= decodeWaitUs &&
            decodeCompleteUs - decoderOutputUs > decodeWaitUs &&
            staleAgeUs >= expectedStaleAgeMinUs;
        break;
    }
    expect(verifiedDecodeBoundary,
           "GPU readiness must keep the residual wait separate from its post-wait completion upper bound");
    qputenv("MOONLIGHT_VRR_TRACE", "");
}

void testRepeatedDecodeContentionKeepsPresenting()
{
    // Reproduce the live freeze: each image finishes GPU decode after the
    // age cutoff, and a newer image arrives during every wait. None of those
    // successors is known to be ready. Dropping the completed image on each
    // iteration makes the worker run indefinitely without presenting.
    constexpr int count = 8;
    for (int mode : {0, 1, 2}) {
        resetFakeClock();
        QTemporaryDir directory;
        const QString path = directory.filePath("decode-contention.vrrtrace");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
        FakeVrrFramePresenter backend;
        backend.blockDecodeFrame(1);
        backend.setPreparationLimit(0);
        PacerTelemetry telemetry;
        std::array<TrackedFrameLifetime, count + 1> lifetimes;
        auto config = enabledConfig();
        config.streamRateHz = 120;
        config.latencyMode = mode;
        auto makeFrame = [&](int number) {
            return makeTrackedPacedFrame(number, (number - 1) * 750,
                LiGetMicroseconds(), lifetimes[number - 1]);
        };
        int submitted = 1;
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "decode-contention worker must start");
            std::unique_ptr<FrozenTestClock> clock = std::make_unique<FrozenTestClock>();
            worker.submit(makeFrame(1));
            for (int number = 1; number <= count; ++number) {
                const bool waiting = backend.waitForDecodeWaitCount(number);
                expect(waiting, "each retained image must enter the controlled decode wait");
                if (!waiting) break;
                if (!clock) {
                    clock = std::make_unique<FrozenTestClock>();
                }
                clock->advance(40000);
                worker.submit(makeFrame(++submitted));
                // Freeze only the synthetic GPU delay. The target waiter
                // needs an advancing clock to produce replay-valid render
                // deadlines and preparation timestamps.
                clock.reset();
                backend.releaseDecode();
                const bool prepared = backend.waitForPrepareCount(number);
                expect(prepared, "repeated slow decode must keep producing prepared images");
                if (!prepared) break;
                backend.blockDecodeFrame(number + 1);
                backend.setPreparationLimit(number);
                const bool presented = backend.waitForPresentCount(number);
                expect(presented, "every completed decode must make presentation progress under contention");
                if (!presented) break;
            }
            std::vector<int> expected;
            for (int number = 1; number <= count; ++number) expected.push_back(number);
            expect(backend.presentedFrames() == expected,
                   "a continuous supply of unfinished successors must not starve ready images in any preset");
            expect(telemetryStats(telemetry).vrrPacingDroppedFrames == 0,
                   "decode service alone must not count as stale queue residence");
            // Release all gates even on failure so the regression reports an
            // assertion instead of hanging in worker shutdown.
            backend.releaseDecode();
            backend.setPreparationLimit(std::numeric_limits<size_t>::max());
        }
        for (int i = 0; i < submitted; ++i) {
            expect(lifetimes[i].releases == 1,
                   "contention recovery must release each decoder surface exactly once");
        }
        const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_CONTENTION_TRACE");
        if (exportPath && exportPath[0] && mode == 1) {
            QFile::remove(QString::fromLocal8Bit(exportPath));
            expect(QFile::copy(path, QString::fromLocal8Bit(exportPath)),
                   "decode-contention fixture must export for exact replay");
        }
        qputenv("MOONLIGHT_VRR_TRACE", "");
    }
}

void testFirstFrameDecodeReadinessTrace()
{
    resetFakeClock();
    QTemporaryDir directory;
    expect(directory.isValid(), "first-frame readiness fixture needs a trace directory");
    const QString path = directory.filePath("first-decode-wait.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    FakeVrrFramePresenter backend;
    backend.blockDecodeFrame(1);
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "first-frame readiness worker must start");
        FrozenTestClock clock;
        auto input = frame(1, lifetime);
        clock.advance(1000);
        worker.submit(std::move(input));
        expect(backend.waitForDecodeWaitCount(1), "first frame must enter its GPU wait");
        clock.advance(2000);
        backend.releaseDecode();
        clock.resume();
        expect(backend.waitForPresentCount(1), "first frame must present after GPU readiness");
    }
    const auto lines = readExpandedTrace(path).split('\n');
    const auto columns = lines.value(0).split(',');
    const auto fields = lines.value(1).split(',');
    auto value = [&](const char* name) {
        return fields.value(columns.indexOf(name)).toULongLong();
    };
    expect(value("decode_sync_wait_us") >= 2000 &&
               value("decode_complete_us") >= value("dequeue_us") + value("decode_sync_wait_us") &&
               value("decode_complete_us") - value("decoder_output_us") > value("decode_sync_wait_us") &&
               value("decode_complete_us") > value("pacer_arrival_us") &&
               value("dequeue_us") > value("decoder_output_us"),
           "first decision must retain immutable output, residual wait, and the post-wait completion bound");
    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_DECODE_TRACE");
    if (exportPath && exportPath[0]) {
        QFile::remove(QString::fromLocal8Bit(exportPath));
        expect(QFile::copy(path, QString::fromLocal8Bit(exportPath)),
               "first-frame decode fixture must export for exact replay");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

void testShortAndAlreadyCompleteDecodeReadiness()
{
    // Reproduce the HEVC capture: output was returned almost six milliseconds
    // before the worker's short (or already-complete) GPU fence observation.
    class ReadinessPresenter : public FakeVrrFramePresenter {
    public:
        uint64_t waitUs = 0;
        bool observed = true;
        VrrDecodeReadiness observeDecodeReadiness(AVFrame*, uint64_t) override
        {
            g_FrozenTestClockUs.fetch_add(waitUs);
            return {waitUs, observed, true};
        }
    };
    for (const auto waitUs : {uint64_t(0), uint64_t(83), uint64_t(200), uint64_t(201)}) {
        for (const bool observed : {false, true}) {
            if (!observed && waitUs != 0) continue;
            resetFakeClock();
            QTemporaryDir directory;
            const QString path = directory.filePath("short-decode.vrrtrace");
            qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
            ReadinessPresenter backend;
            backend.waitUs = waitUs;
            backend.observed = observed;
            PacerTelemetry telemetry;
            TrackedFrameLifetime lifetime;
            uint64_t outputUs = 0;
            {
                VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
                expect(worker.start(), "short decode readiness worker must start");
                FrozenTestClock clock;
                auto input = frame(1, lifetime);
                outputUs = input.decoderOutputUs();
                clock.advance(5803);
                worker.submit(std::move(input));
                expect(backend.waitForPrepareCount(1), "readiness observation must reach preparation");
                clock.resume();
                expect(backend.waitForPresentCount(1), "short decode readiness frame must present");
            }
            const auto lines = readExpandedTrace(path).split('\n');
            const auto columns = lines.value(0).split(',');
            const auto fields = lines.value(1).split(',');
            const auto value = [&](const char* name) {
                return fields.value(columns.indexOf(name)).toULongLong();
            };
            expect(value("decoder_output_us") == outputUs &&
                       value("decode_sync_wait_us") == waitUs &&
                       value("decode_readiness_observed") == uint64_t(observed),
                   "readiness evidence must preserve immutable output and actual CPU wait");
            expect(columns.contains("decode_completion_exact") && value("decode_completion_exact") == 0,
                   "a completion the backend did not timestamp must be recorded as a collection-time bound");
            const auto graph = telemetry.timingGraphSnapshot().points;
            if (observed) {
                expect(value("decode_complete_us") >= value("dequeue_us") + waitUs &&
                           value("decode_complete_us") >= outputUs + 5803 &&
                           value("source_time_us") == value("decode_complete_us"),
                       "short and zero-wait GPU observations must seed completion-based mapping after the queue");
                expect(graph.size() == 1 && graph[0].decoderReadyUs == value("decode_complete_us"),
                       "the graph must use the same proven completion bound as scheduling");
            }
            else {
                expect(graph.size() == 1 && graph[0].decoderReadyUs == 0,
                       "an unavailable asynchronous completion must remain unknown in the graph");
            }
            const char* exportPrefix = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_SHORT_DECODE_TRACE");
            if (exportPrefix && exportPrefix[0]) {
                const QString destination = QString::fromLocal8Bit(exportPrefix) +
                    QString("-%1-%2.vrrtrace").arg(waitUs).arg(observed ? "observed" : "unknown");
                QFile::remove(destination);
                expect(QFile::copy(path, destination), "short-readiness fixture must export for exact replay");
            }
            qputenv("MOONLIGHT_VRR_TRACE", "");
        }
    }
}

void testTimestampedDecodeCompletion()
{
    // The decode finished 2.5 ms after decoder output while the frame spent
    // 5.8 ms in the pacing queue. A backend that timestamped the completion
    // reports that time, not the time the worker collected the frame.
    class TimestampedPresenter : public FakeVrrFramePresenter {
    public:
        uint64_t completedUs = 0;
        VrrDecodeReadiness observeDecodeReadiness(AVFrame*, uint64_t) override
        {
            return {0, true, true, completedUs};
        }
    };
    resetFakeClock();
    QTemporaryDir directory;
    const QString path = directory.filePath("timestamped-decode.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
    TimestampedPresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime;
    uint64_t outputUs = 0;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "timestamped decode completion worker must start");
        FrozenTestClock clock;
        auto input = frame(1, lifetime);
        outputUs = input.decoderOutputUs();
        backend.completedUs = outputUs + 2500;
        clock.advance(5803);
        worker.submit(std::move(input));
        expect(backend.waitForPrepareCount(1), "timestamped completion must reach preparation");
        clock.resume();
        expect(backend.waitForPresentCount(1), "timestamped completion frame must present");
    }
    const auto lines = readExpandedTrace(path).split('\n');
    const auto columns = lines.value(0).split(',');
    const auto fields = lines.value(1).split(',');
    const auto value = [&](const char* name) {
        return fields.value(columns.indexOf(name)).toULongLong();
    };
    expect(value("decode_complete_us") == outputUs + 2500 && value("decode_completion_exact") == 1 &&
               value("decode_readiness_observed") == 1 && value("decode_sync_wait_us") == 0,
           "a timestamped completion must reach the trace unchanged by the later collection time");
    expect(value("decode_complete_us") < value("dequeue_us") &&
               value("source_time_us") == value("decode_complete_us"),
           "a timestamped completion earlier than the dequeue must anchor the source mapping");
    const auto graph = telemetry.timingGraphSnapshot().points;
    expect(graph.size() == 1 && graph[0].decoderReadyUs == value("decode_complete_us"),
           "the graph must show the same timestamped completion as scheduling");
    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_TIMESTAMPED_DECODE_TRACE");
    if (exportPath && exportPath[0]) {
        QFile::remove(QString::fromLocal8Bit(exportPath));
        expect(QFile::copy(path, QString::fromLocal8Bit(exportPath)),
               "timestamped-completion fixture must export for exact replay");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
}

class NativeScheduledPresenter : public FakeVrrFramePresenter {
public:
    struct Enqueue {
        uint64_t targetUs = 0;
        uint64_t atUs = 0;
        bool accepted = false;
    };

    int lateAttempt = 0;
    uint64_t lateExtraUs = 500;
    int failedAttempt = 0;
    std::atomic_uint clears { 0 };
    std::atomic_uint queuedNativeFrames { 0 };

    NativeScheduledPresenter() { setCanLatch(true); }
    bool alwaysSynchronizesAdaptivePresent() const override { return true; }
    bool supportsScheduledPresentation() const override { return true; }

    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        const int attempt = ++m_Attempts;
        if (attempt == lateAttempt) {
            // Model native work before acceptance, with an actual enqueue
            // boundary later than the deadline requested by the worker.
            g_FrozenTestClockUs.store(std::max(LiGetMicroseconds(), request.displayTargetUs + lateExtraUs));
        }
        auto feedback = FakeVrrFramePresenter::presentAdaptive(request);
        feedback.nativeBackendValid = true;
        feedback.nativeBackend = VrrNativePresentationBackend::Composition;
        feedback.nativeTargetValid = request.displayTargetUs != 0;
        feedback.nativeTargetUs = request.displayTargetUs;
        if (attempt == failedAttempt) {
            feedback.presented = false;
            feedback.cancelled = true;
            feedback.nativeTargetValid = false;
            feedback.nativeTargetUs = 0;
            feedback.submissionIdValid = false;
            feedback.submissionId = 0;
            feedback.nativePresentResult = -1;
            feedback.submissionTimeValid = false;
            feedback.submissionTimeUs = 0;
        }
        else {
            feedback.submissionIdValid = true;
            feedback.submissionId = ++m_AcceptedId;
            ++queuedNativeFrames;
        }
        {
            std::lock_guard<std::mutex> lock(m_EnqueueMutex);
            m_Enqueues.push_back({request.displayTargetUs, LiGetMicroseconds(), feedback.presented});
        }
        return feedback;
    }

    void clearScheduledPresentation() override
    {
        queuedNativeFrames.store(0);
        ++clears;
    }

    std::vector<Enqueue> enqueues() const
    {
        std::lock_guard<std::mutex> lock(m_EnqueueMutex);
        return m_Enqueues;
    }

private:
    std::atomic_int m_Attempts { 0 };
    uint64_t m_AcceptedId = 0;
    mutable std::mutex m_EnqueueMutex;
    std::vector<Enqueue> m_Enqueues;
};

void testGapRefreshOnFrameStart()
{
    class Presenter : public NativeScheduledPresenter {
    public:
        bool supportsGapRefresh() const override { return true; }
        void refreshDisplayedFrame(uint64_t id, uint64_t slot, uint64_t period) override
        {
            priorId = id;
            nextSlot = slot;
            periodUs = period;
            ++refreshes;
        }
        std::atomic_uint refreshes{0};
        std::atomic_uint64_t priorId{0}, nextSlot{0}, periodUs{0};
    } backend;
    resetFakeClock();
    PacerTelemetry telemetry;
    std::array<TrackedFrameLifetime, 9> lifetimes;
    auto config = enabledConfig();
    config.displayRefreshHz = config.streamRateHz = 120;
    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "gap refresh worker must start");
        for (unsigned i = 0; i < 8; ++i) {
            worker.submit(makeTrackedPacedFrame(i + 1, i * 750, LiGetMicroseconds(), lifetimes[i]));
            expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == i + 1; }),
                   "source presentations must complete normally");
        }
        constexpr uint32_t nextRtp = 7 * 750 + 1402;
        VrrPacingWorker::notifyFrameStart(10, nextRtp);
        VrrPacingWorker::notifyFrameStart(9, 8 * 750);
        expect(waitFor([&] {
            VrrPacingWorker::notifyFrameStart(9, nextRtp);
            return backend.refreshes.load() != 0;
        }), "first packet of a long adjacent interval wakes the idle worker");
        const auto accepted = backend.enqueues();
        expect(accepted.size() == 8 && backend.priorId == 8 && backend.periodUs == 8333 &&
               backend.nextSlot == accepted.back().targetUs + 15577,
               "the repeat uses the last real present and the next RTP slot");
        VrrPacingWorker::notifyFrameStart(9, nextRtp);
        worker.submit(makeTrackedPacedFrame(9, nextRtp, LiGetMicroseconds(), lifetimes[8]));
        expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 9; }),
               "the next game frame presents normally");
    }
    VrrPacingWorker::notifyFrameStart(10, 8054);
    expect(backend.refreshes == 1 && backend.enqueues().size() == 9 &&
           telemetryStats(telemetry).vrrPacingDroppedFrames == 0,
           "repeated notices and late teardown callbacks do not add or drop content");
}

void testCompositorAdmissionKeepsDecodedFrameReplaceable()
{
    resetFakeClock();
    class Backend : public NativeScheduledPresenter {
    public:
        std::atomic_bool slotOpen { true };
        std::atomic_bool waitingForSlot { false };

        VrrCompositorCadence compositorCadence() const override { return VrrCompositorCadence::GamescopeFifo; }
        bool keepsNewestQueuedFrame() const override { return true; }
        bool waitForFrameAdmission() override
        {
            if (slotOpen.load()) return true;
            waitingForSlot.store(true);
            SDL_Delay(1);
            return false;
        }
        VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
        {
            slotOpen.store(false);
            return NativeScheduledPresenter::presentAdaptive(request);
        }
    } backend;
    PacerTelemetry telemetry;
    std::array<TrackedFrameLifetime, 3> lifetimes;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "compositor-paced worker must start");
        worker.submit(frame(1, lifetimes[0]));
        expect(backend.waitForPresentCount(1), "first frame must take the open slot");
        expect(waitFor([&] { return backend.waitingForSlot.load(); }),
               "worker must wait for admission before picking another frame");
        worker.submit(frame(2, lifetimes[1]));
        worker.submit(frame(3, lifetimes[2]));
        expect(lifetimes[1].releases.load() == 1,
               "newer decoder output must replace the frame waiting for admission");
        backend.slotOpen.store(true);
        expect(backend.waitForPresentCount(2), "opening the slot must resume playback");
    }
    expect(backend.presentedFrames() == std::vector<int>({1, 3}),
           "compositor should receive only the latest decoder output at admission");
    for (const auto& lifetime : lifetimes)
        expect(lifetime.releases.load() == 1, "worker must release each decoded frame exactly once");
}

void testSoftwareSmoothingFollowsNativeCadenceOwnership()
{
    class Backend : public NativeScheduledPresenter {
    public:
        VrrCompositorCadence cadence = VrrCompositorCadence::Disabled;

        VrrCompositorCadence compositorCadence() const override { return cadence; }
    };
    // A VRR display keeps its smoothing whatever paces the commits, as it did
    // before fixed refresh shared the buffer. Fixed refresh never retimes:
    // the compositor owns cadence and scoring is refresh-quantized.
    struct Case {
        VrrCompositorCadence cadence;
        bool fixedRefresh;
        uint64_t expectedSmoothing;
        uint64_t expectedSlots;
    };
    for (const Case& test : {Case{VrrCompositorCadence::WaylandFrameCallback, false, VrrSmoothingNativeToleranceBounded, 0},
                             Case{VrrCompositorCadence::GamescopeFifo, false, VrrSmoothingNativeToleranceBounded, 0},
                             Case{VrrCompositorCadence::Disabled, false, VrrSmoothingNativeToleranceBounded, 0},
                             Case{VrrCompositorCadence::WaylandFrameCallback, true, VrrSmoothingOff, 2},
                             Case{VrrCompositorCadence::GamescopeFifo, true, VrrSmoothingOff, 2}}) {
        resetFakeClock();
        QTemporaryDir directory;
        expect(directory.isValid(), "cadence ownership fixture must create a trace directory");
        const auto path = directory.filePath("cadence-ownership.vrrtrace");
        const auto previousTrace = qgetenv("MOONLIGHT_VRR_TRACE");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path));
        Backend backend;
        backend.cadence = test.cadence;
        auto config = enabledConfig();
        config.streamRateHz = 120;
        config.smoothFrameTiming = true;
        config.fixedRefresh = test.fixedRefresh;
        PacerTelemetry telemetry;
        TrackedFrameLifetime lifetime;
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "cadence ownership fixture must start");
            worker.submit(frame(1, lifetime));
            expect(backend.waitForPresentCount(1), "cadence ownership fixture must present");
        }
        qputenv("MOONLIGHT_VRR_TRACE", previousTrace);
        const auto lines = readExpandedTrace(path).split('\n');
        const auto index = lines.value(0).split(',').indexOf("param_smoothing_mode");
        bool valid = false;
        const auto recorded = lines.value(1).split(',').value(index).toULongLong(&valid);
        expect(valid && recorded == test.expectedSmoothing,
            "only fixed refresh should suppress software smoothing, whatever paces the commits");
        const auto slotsIndex = lines.value(0).split(',').indexOf("param_fixed_refresh_slots");
        const auto refreshSlots = lines.value(1).split(',').value(slotsIndex).toULongLong(&valid);
        expect(slotsIndex >= 0 && valid && refreshSlots == test.expectedSlots,
            "a natively scheduled fixed-refresh presenter scores on refresh slots without a worker plan");
    }
}

void testGamescopePacesEarlySubmissions(int streamRateHz)
{
    class Backend : public NativeScheduledPresenter {
    public:
        VrrCompositorCadence compositorCadence() const override { return VrrCompositorCadence::GamescopeFifo; }
        VrrPresentFeedback presentAdaptive(const VrrPresentRequest&) override
        {
            // Gamescope accepts these frames for its next repaint.
            return NativeScheduledPresenter::presentAdaptive({});
        }
    } backend;
    resetFakeClock();
    g_SteppedTestClockUs.store(1000000);
    QTemporaryDir directory;
    const QString path = directory.filePath("gamescope.vrrtrace");
    const QByteArray priorTrace = qgetenv("MOONLIGHT_VRR_TRACE");
    const QByteArray priorDeep = qgetenv("MOONLIGHT_VRR_DEEP_TRACE");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path));
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    PacerTelemetry telemetry;
    std::array<TrackedFrameLifetime, 12> lifetimes;
    auto config = enabledConfig();
    config.streamRateHz = streamRateHz;
    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "Gamescope timing worker must start");
        unsigned ticks = 0;
        for (unsigned i = 0; i < lifetimes.size(); ++i) {
            // Alternate delivery jitter while the source drops to 60 FPS.
            if (i) ticks += i < 5 ? 90000 / streamRateHz : 1500;
            const auto arrival = 1000000 + ticks * 100 / 9 + (i % 2 == 0 ? 3500 : 0);
            g_SteppedTestClockUs.store(std::max<uint64_t>(g_SteppedTestClockUs.load(), arrival));
            worker.submit(makeTrackedPacedFrame(i + 1, ticks, LiGetMicroseconds(), lifetimes[i]));
            expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == i + 1; }),
                   "Gamescope must submit each input before receiving the next one");
        }
    }
    g_SteppedTestClockUs.store(0);
    qputenv("MOONLIGHT_VRR_TRACE", priorTrace);
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", priorDeep);
    const auto lines = readExpandedTrace(path).split('\n');
    const auto columns = lines.value(0).split(',');
    uint64_t previousEntry = 0, previousEnqueue = 0;
    unsigned rows = 0, held = 0, heldBeyondRefresh = 0;
    for (const auto& line : lines.mid(1)) {
        const auto fields = line.split(',');
        if (fields.size() != columns.size()) continue;
        const auto value = [&](const char* key) { return fields.value(columns.indexOf(key)).toULongLong(); };
        const uint64_t entry = value("target_wait_initial_us");
        const uint64_t end = value("target_wait_final_us");
        if (entry) {
            const uint64_t deadline = value("original_target_us") - (previousEnqueue - previousEntry);
            // The fixture advances 100 us per clock read.
            expect(end >= deadline && end <= std::max(deadline, entry) + 200,
                   "Gamescope wait must honor the controller's buffered source deadline");
            held += end > entry;
            heldBeyondRefresh += value("playout_delay_us") > 0 && end > entry &&
                deadline > previousEntry + value("display_period_us");
        }
        else if (rows == 0) {
            expect(end == 0, "the first compositor frame has no submission phase to preserve");
        }
        expect(end <= value("present_start_us") && value("native_target_us") == 0,
               "Gamescope pacing must precede the actual untargeted FIFO submit");
        previousEntry = value("present_start_us");
        previousEnqueue = value("submission_boundary_us");
        ++rows;
    }
    expect(rows == lifetimes.size() && held > 0 && heldBeyondRefresh > 0,
           "Gamescope must apply buffer even after the preceding frame's next refresh");
}

void testJudderRepairWorker(bool matched = false)
{
    class Presenter : public NativeScheduledPresenter {
    public:
        unsigned judderRepairMarginUs() const override { return 2000; }
        bool repairsAtDisplayCadence() const override { return matchedRate; }
        bool matchedRate = false;
    } backend;
    backend.matchedRate = matched;
    resetFakeClock();
    QTemporaryDir directory;
    const auto path = directory.filePath("repair.vrrtrace");
    const auto priorTrace = qgetenv("MOONLIGHT_VRR_TRACE");
    const auto priorDeep = qgetenv("MOONLIGHT_VRR_DEEP_TRACE");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path));
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    PacerTelemetry telemetry;
    std::array<TrackedFrameLifetime, 48> lifetimes;
    auto config = enabledConfig();
    config.streamRateHz = matched ? 120 : 116;
    config.timingOptions = {500, 9950, 60, 500};
    {
        FrozenTestClock clock;
        g_FrozenTestClockUs.store(1000000);
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "repair worker must start");
        for (unsigned i = 0; i < lifetimes.size(); ++i) {
            const auto ticks = matched ? (i + 1) * 750 + (i % 2 ? 65 : 0) :
                                         (i + 1) * 1500 + (i % 2 ? 90 : -90);
            const auto now = 1000000 + uint64_t(ticks) * 100 / 9;
            g_FrozenTestClockUs.store(now);
            auto input = makeTrackedPacedFrame(i + 1, ticks, now, lifetimes[i]);
            input.setDecoderOutputComplete(true);
            input.setDeliveryTimeline(now - 5000, now - 4500, now - 4000);
            worker.submit(std::move(input));
            if (!waitFor([&] { return backend.enqueues().size() > i; })) {
                expect(false, "repair must submit before holding the next dequeue");
                break;
            }
            const auto target = backend.enqueues()[i].targetUs;
            g_FrozenTestClockUs.store(std::max(now, target));
            if (!waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == i + 1; })) {
                expect(false, "each real picture must complete exactly once");
                break;
            }
        }
        clock.resume();
    }
    qputenv("MOONLIGHT_VRR_TRACE", priorTrace);
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", priorDeep);
    unsigned corrections = 0, scheduled = 0;
    for (const auto& request : backend.prepareRequests())
        if (request.retainOriginal && request.repairPhase > 0) ++corrections;
    const auto lines = readExpandedTrace(path).split('\n');
    const auto columns = lines.value(0).split(',');
    for (const auto& line : lines.mid(1)) {
        const auto fields = line.split(',');
        if (fields.size() != columns.size()) continue;
        const auto value = [&](const char* key) { return fields.value(columns.indexOf(key)).toULongLong(); };
        if (!value("fsr_period_us")) continue;
        expect(value("fsr_target_us") == value("native_target_us") && !value("fsr_reconstructed"),
               "a shader skip must preserve the accepted native deadline");
        ++scheduled;
    }
    expect(corrections > 0, "worker must pass correction phases");
    expect(matched ? scheduled == 0 : scheduled > 24,
           "only scheduled repair can replace the native deadline");
}

void testNativeScheduledEnqueueCadenceAndLifecycle()
{
    for (const char* variant : {"accepted", "late", "failed", "absorb"}) {
        resetFakeClock();
        QTemporaryDir directory;
        const QString path = directory.filePath("native-scheduled.vrrtrace");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
        qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
        NativeScheduledPresenter backend;
        backend.lateAttempt = std::string(variant) == "late" ? 2 : 0;
        backend.failedAttempt = std::string(variant) == "failed" ? 2 : 0;
        PacerTelemetry telemetry;
        std::array<TrackedFrameLifetime, 7> lifetimes;
        auto session = enabledConfig();
        session.streamRateHz = 120;
        session.latencyMode = 2;
        session.absorbMicrostutter = std::string(variant) == "absorb";
        unsigned clearCountBeforeShutdown = 0;
        unsigned completed = 0;
        {
            // Explicit stepping proves ordering without depending on the
            // scheduler delivering the test thread within a fraction of a ms.
            FrozenTestClock clock;
            g_FrozenTestClockUs.store(1000000);
            VrrPacingWorker worker(&backend, session, &telemetry);
            expect(worker.start(), "native scheduled worker fixture must start");
            const auto submit = [&](int index) {
                worker.submit(makeTrackedPacedFrame(index + 1, uint32_t(index * 750),
                                                    LiGetMicroseconds(), lifetimes[index]));
            };
            submit(0);
            bool successorAlreadyQueued = false;
            uint64_t priorLogicalUs = 0;
            for (int i = 0; i < 6; ++i) {
                if (i != 0 && !successorAlreadyQueued) submit(i);
                successorAlreadyQueued = false;
                const bool enqueued = waitFor([&] { return backend.enqueues().size() > size_t(i); });
                expect(enqueued, "prepared native frame must enqueue before its worker cadence hold");
                if (!enqueued) {
                    // Resume time before destroying a worker whose old wait
                    // implementation may still own an outstanding deadline.
                    clock.resume();
                    break;
                }
                const auto event = backend.enqueues()[i];
                expect(event.targetUs != 0,
                       "native presentation must receive the controller's display deadline");
                if (priorLogicalUs) {
                    expect(event.targetUs >= priorLogicalUs + 8333,
                           "successive accepted native deadlines must clear one display period");
                }
                if (i != 1 || backend.lateAttempt == 0) {
                    expect(event.atUs < event.targetUs,
                           "ready native frames must enqueue before the display deadline");
                }
                else {
                    expect(event.atUs == event.targetUs + 500,
                           "late native fixture must preserve the actual enqueue boundary");
                }
                if (i == 0) {
                    // Deliver a replacement while the first image is native
                    // owned. It must remain queued, not be prepared early.
                    submit(1);
                    successorAlreadyQueued = true;
                    expect(telemetryStats(telemetry).vrrPresentedFrames == 0 &&
                               backend.preparedFrames().size() == 1,
                           "native acceptance must precede worker completion and the next dequeue");
                    g_FrozenTestClockUs.store(event.targetUs - 1);
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    expect(telemetryStats(telemetry).vrrPresentedFrames == 0 &&
                               backend.preparedFrames().size() == 1,
                           "worker completion and the next preparation must wait until the native deadline");
                }
                g_FrozenTestClockUs.store(std::max(LiGetMicroseconds(), event.targetUs + 75));
                ++completed;
                const unsigned expectedPresents = completed - (backend.failedAttempt != 0 && completed >= 2 ? 1 : 0);
                const unsigned expectedDrops = backend.failedAttempt != 0 && completed >= 2 ? 1 : 0;
                expect(waitFor([&] {
                    const auto stats = telemetryStats(telemetry);
                    return stats.vrrPresentedFrames >= expectedPresents &&
                        stats.vrrPacingDroppedFrames >= expectedDrops;
                }), "native outcome must complete after the logical deadline");
                if (event.accepted) priorLogicalUs = std::max(event.atUs, event.targetUs);
            }
            if (std::string(variant) == "accepted") {
                const unsigned priorClears = backend.clears.load();
                WINDOW_STATE_CHANGE_INFO changed {};
                changed.stateChangeFlags = WINDOW_STATE_CHANGE_DISPLAY;
                worker.notifyWindowChanged(&changed);
                expect(waitFor([&] { return backend.clears.load() > priorClears; }),
                       "display epoch change must clear native queued deadlines on the worker");
                expect(backend.queuedNativeFrames == 0,
                       "no native queue entry from the old display epoch may remain");
                submit(6);
                expect(waitFor([&] { return backend.enqueues().size() == 7; }),
                       "fresh presentation must resume after clearing the native display epoch");
                if (backend.enqueues().size() == 7) {
                    const auto fresh = backend.enqueues().back();
                    g_FrozenTestClockUs.store(std::max(LiGetMicroseconds(), fresh.targetUs + 75));
                    expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 7; }),
                           "fresh native frame must complete under the new display epoch");
                    ++completed;
                }
            }
            clearCountBeforeShutdown = backend.clears.load();
            clock.resume();
        }
        expect(completed >= 6 && backend.clears.load() > clearCountBeforeShutdown &&
                   backend.queuedNativeFrames == 0,
               "shutdown must clear accepted native work without a replacement submission");
        for (unsigned i = 0; i < completed; ++i) {
            expect(lifetimes[i].releases == 1,
                   "native scheduled source ownership must release each frame exactly once");
        }
        const auto expanded = readExpandedTrace(path);
        const auto lines = expanded.split('\n');
        const auto columns = lines.value(0).split(',');
        unsigned rows = 0;
        uint64_t acceptedLogicalUs = 0;
        bool observedLate = false;
        bool observedFailure = false;
        bool observedEpoch = false;
        for (int i = 1; i < lines.size(); ++i) {
            const auto fields = lines[i].split(',');
            if (fields.size() != columns.size()) continue;
            const auto value = [&](const char* name) {
                return fields.value(columns.indexOf(name)).toULongLong();
            };
            ++rows;
            expect(value("native_scheduled_presentation") == 1 &&
                       value("param_native_scheduled_presentation") == 1 &&
                       value("native_target_us") == (value("presented") ? value("target_us") : 0) &&
                       value("native_backend_valid") == 1 && value("native_backend") == 3,
                   "scheduled trace must preserve the capability and native display deadline");
            if (session.absorbMicrostutter) {
                expect(value("param_playout_smoothing_own_movement") == 1 &&
                           value("render_start_us") == value("decision_us"),
                       "timed Absorb applies its own correction and prepares immediately");
            }
            expect(value("target_wait_entry_us") >= value("present_end_us") &&
                       value("target_wait_final_us") >= value("target_us"),
                   "native trace must place the worker cadence hold after enqueue and through the deadline");
            if (value("presented")) {
                const uint64_t logical = std::max(value("submission_boundary_us"), value("native_target_us"));
                expect(value("scheduling_boundary_us") == logical &&
                           (!acceptedLogicalUs || value("target_us") >= acceptedLogicalUs + 8333),
                       "scheduling feedback must use accepted deadlines while tracing actual native enqueue");
                observedLate |= value("submission_boundary_us") > value("native_target_us");
                acceptedLogicalUs = logical;
                observedEpoch |= value("external_rebase_applied") != 0 && value("frame") == 7;
            }
            else {
                observedFailure = true;
                expect(value("cancelled") == 1 &&
                           value("scheduling_boundary_us") == value("submission_boundary_us"),
                       "failed native enqueue must not claim the unaccepted future deadline as its boundary");
            }
        }
        expect(rows == completed && expanded.contains("#vrr_trace_footer,"),
               "scheduled fixture must close with one terminal row per delivery and a clean footer");
        expect((backend.lateAttempt != 0) == observedLate &&
                   (backend.failedAttempt != 0) == observedFailure &&
                   (std::string(variant) == "accepted") == observedEpoch,
               "scheduled fixtures must retain their late, failure, and epoch evidence");
        const char* exportPrefix = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_NATIVE_SCHEDULED_TRACE");
        if (exportPrefix && exportPrefix[0]) {
            const QString destination = QString::fromLocal8Bit(exportPrefix) +
                QString("-%1.vrrtrace").arg(QString::fromLatin1(variant));
            QFile::remove(destination);
            expect(QFile::copy(path, destination),
                   "native scheduled fixture must export separately for exact replay");
        }
        qputenv("MOONLIGHT_VRR_TRACE", "");
        qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
    }
}

void testTelemetrySnapshotsRemainCumulative()
{
    PacedFrame readinessProbe(nullptr, 1, 0, false, 100);
    readinessProbe.noteGpuReadyUs(250);
    expect(readinessProbe.decoderOutputUs() == 100 &&
               readinessProbe.decodeCompleteUs() == 250,
           "GPU readiness must not rewrite the decoder-output timestamp");

    // Four independent histories exceed the Windows default test stack.
    // Production owns one telemetry object inside the heap-allocated pacer.
    // Keep this multi-history fixture on the heap without changing assertions.
    // Motion must reveal host-timed judder even when source fidelity is perfect.
    auto motionStorage = std::make_unique<PacerTelemetry>();
    auto& motion = *motionStorage;
    VrrTelemetrySample motionSample;
    motionSample.presented = true;
    motionSample.submissionUs = 1000000;
    motion.recordVrrFrame(motionSample);
    for (int i = 0; i < 6; ++i) {
        motionSample.submissionUs += i % 2 ? 16000 : 10000;
        motion.recordVrrFrame(motionSample);
    }
    expect(motion.snapshot().vrrMotionPairs == 5 &&
               motion.snapshot().vrrMotionHitches == 5,
           "alternating host-spaced output must lower motion cadence");
    motionSample.motionDiscontinuity = true;
    motionSample.submissionUs += 1000000;
    motion.recordVrrFrame(motionSample);
    motionSample.motionDiscontinuity = false;
    for (int i = 0; i < 3; ++i) {
        motionSample.submissionUs += 16667;
        motion.recordVrrFrame(motionSample);
    }
    expect(motion.snapshot().vrrMotionPairs == 7 &&
               motion.snapshot().vrrMotionHitches == 5,
           "an epoch reset must exclude downtime and stable lower FPS must score cleanly");
    motion.recordVrrDrop();
    motionSample.submissionUs += 33334;
    motion.recordVrrFrame(motionSample);
    expect(motion.snapshot().vrrMotionHitches == 6,
           "a local drop must not hide the resulting motion hitch");

    auto legacyTelemetryStorage = std::make_unique<PacerTelemetry>();
    auto& legacyTelemetry = *legacyTelemetryStorage;
    // Decode synchronization must not inflate the visible queue statistic.
    auto decodeTelemetryStorage = std::make_unique<PacerTelemetry>();
    auto& decodeTelemetry = *decodeTelemetryStorage;
    VrrTelemetrySample decodeSample;
    decodeSample.presented = true;
    decodeSample.clientProcessingTimeUs = 10000;
    decodeSample.renderingTimeUs = 1000;
    decodeSample.decodeWaitUs = 4000;
    decodeTelemetry.recordVrrFrame(decodeSample);
    const auto decodeSnapshot = decodeTelemetry.snapshot();
    expect(decodeSnapshot.totalQueuePacingTimeUs == 5000 &&
           decodeSnapshot.totalClientProcessingTimeUs == 10000 &&
           decodeSnapshot.totalRenderingTimeUs == 1000 &&
           decodeSnapshot.vrrDecodeWaitUs == 4000,
           "decode synchronization is diagnostic time, not visible queue delay");
    legacyTelemetry.recordLegacyFrame(100, 40);
    const PacerTelemetrySnapshot legacySnapshot =
        telemetryStats(legacyTelemetry);
    expect(legacySnapshot.renderedFrames == 1 &&
               legacySnapshot.totalClientProcessingTimeUs == 100 &&
               legacySnapshot.totalQueuePacingTimeUs == 60 &&
               legacySnapshot.totalRenderingTimeUs == 40,
           "legacy timing must use the same exact client-processing partition");

    auto telemetryStorage = std::make_unique<PacerTelemetry>();
    auto& telemetry = *telemetryStorage;
    telemetry.beginVrrSession();

    constexpr uint64_t frameCount = 512;
    std::atomic_bool producerDone { false };
    std::thread producer([&telemetry, &producerDone, frameCount] {
        for (uint64_t i = 1; i <= frameCount; ++i) {
            VrrTelemetrySample sample;
            sample.decisionTimeUs = i;
            sample.clientProcessingTimeUs = i * 3;
            sample.renderingTimeUs = i * 2;
            sample.preparationUs = i;
            sample.presentCallUs = i;
            sample.gpuReadyWaitUs = i;
            sample.gpuReadyWaitValid = i % 2 == 0;
            sample.latched = i % 2 == 0;
            sample.prepareLate = (i % 2) == 0;
            sample.preparationLatenessUs = i;
            sample.cadenceIntervals = i / 2;
            sample.cadenceHitches = i / 128;
            sample.submitErrorUs = static_cast<int64_t>(i) - 450;
            sample.spacingCorrected = (i % 8) == 0;
            sample.presented = true;
            sample.readinessBudgetUs = static_cast<int64_t>(i);
            sample.timingBudgetUs = i * 3;
            sample.renderLeadUs = i * 4;
            sample.renderWakeLeadUs = i * 5;
            sample.targetWakeLeadUs = i * 6;
            sample.guardUs = i * 7;
            sample.sourcePeriodUs = i * 8;
            telemetry.recordVrrFrame(sample);
        }
        producerDone.store(true);
    });

    uint64_t previousSequence = 0;
    uint64_t previousRenderedFrames = 0;
    bool monotonic = true;
    while (!producerDone.load()) {
        const PacerTelemetrySnapshot snapshot = telemetryStats(telemetry);
        monotonic = monotonic && snapshot.sequence >= previousSequence &&
            snapshot.renderedFrames >= previousRenderedFrames;
        previousSequence = snapshot.sequence;
        previousRenderedFrames = snapshot.renderedFrames;
    }
    producer.join();

    VrrTelemetrySample delayedSubmission;
    delayedSubmission.decisionTimeUs = frameCount + 1;
    delayedSubmission.cadenceIntervals = frameCount / 2;
    delayedSubmission.cadenceHitches = frameCount / 128;
    delayedSubmission.targetWaitEntryLate = true;
    delayedSubmission.clientProcessingTimeUs = 1000000;
    delayedSubmission.renderingTimeUs = 900000;
    delayedSubmission.preparationUs = 800000;
    delayedSubmission.presentCallUs = 100000;
    delayedSubmission.gpuReadyWaitUs = 700000;
    delayedSubmission.gpuReadyWaitValid = true;
    delayedSubmission.latched = true;
    telemetry.recordVrrFrame(delayedSubmission);

    const PacerTelemetrySnapshot finalSnapshot = telemetryStats(telemetry);
    constexpr uint64_t sequenceSum = frameCount * (frameCount + 1) / 2;
    expect(finalSnapshot.vrrPreparationUs == sequenceSum &&
               finalSnapshot.vrrPresentCallUs == sequenceSum &&
               finalSnapshot.vrrGpuReadyWaitUs == (frameCount / 2) * (frameCount / 2 + 1) &&
               finalSnapshot.vrrGpuReadyWaitFrames == frameCount / 2 &&
               finalSnapshot.vrrLatchedFrames == frameCount / 2 &&
               finalSnapshot.vrrPresentedFrames == frameCount &&
               finalSnapshot.vrrQueuePacingUs == sequenceSum,
           "stage costs must exclude failed work and GPU detail must count only valid measurements");
    expect(finalSnapshot.vrrCadenceIntervals == frameCount / 2 &&
               finalSnapshot.vrrCadenceHitches == frameCount / 128,
           "publishing cumulative cadence snapshots must not count them repeatedly");
    expect(monotonic,
           "telemetry snapshots must not regress while another thread publishes");
    expect(finalSnapshot.vrrActive &&
               finalSnapshot.renderedFrames == frameCount &&
               finalSnapshot.vrrEligibleFrames == frameCount + 1,
           "cumulative telemetry must retain every published frame");
    expect(finalSnapshot.totalClientProcessingTimeUs == sequenceSum * 3 &&
               finalSnapshot.totalQueuePacingTimeUs == sequenceSum &&
               finalSnapshot.totalRenderingTimeUs == sequenceSum * 2 &&
               finalSnapshot.totalClientProcessingTimeUs ==
                   finalSnapshot.totalQueuePacingTimeUs +
                       finalSnapshot.totalRenderingTimeUs,
           "presented-frame timing must be paired and partition client processing exactly");
    expect(finalSnapshot.vrrPrepareLateFrames == frameCount / 2 &&
               finalSnapshot.vrrPrepareLatenessP50Us == 384 &&
               finalSnapshot.vrrPrepareLatenessP95Us == 500 &&
               finalSnapshot.vrrPrepareLatenessP99Us == 510 &&
               finalSnapshot.vrrTargetWaitEntryLateFrames == 1 &&
               finalSnapshot.vrrSubmitErrorP50Us == -2 &&
               finalSnapshot.vrrSubmitErrorP95Us == 56 &&
               finalSnapshot.vrrSubmitErrorP99Us == 61 &&
               finalSnapshot.vrrSubmitErrorMaxUs == 62 &&
               finalSnapshot.vrrPresentFailedFrames == 1 &&
               finalSnapshot.vrrStateSequence == finalSnapshot.sequence,
           "telemetry must keep bounded timing distributions and output outcomes separate");
    telemetry.recordLegacyFrame(9000, 1000);
    const auto mixed = telemetryStats(telemetry);
    expect(mixed.renderedFrames == frameCount + 1 && mixed.vrrPresentedFrames == frameCount &&
               mixed.vrrQueuePacingUs == sequenceSum && mixed.vrrPreparationUs == sequenceSum,
           "legacy fallback frames must not dilute the separate VRR cost breakdown");
}

void testSuspendDiscardAndFreshFrame()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime queuedOne;
    TrackedFrameLifetime queuedTwo;
    TrackedFrameLifetime fresh;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start before exercising suspension");
        worker.submit(frame(1, first));
        expect(backend.waitForPrepareCount(1),
               "active frame must be preparing before suspension");
        worker.submit(frame(2, queuedOne));
        worker.submit(frame(3, queuedTwo));

        WINDOW_STATE_CHANGE_INFO minimized {};
        minimized.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
        worker.notifyWindowChanged(&minimized);
        expect(telemetryStats(telemetry).vrrPacingDroppedFrames >= 2,
               "minimize must synchronously discard queued VRR frames");

        backend.releasePreparation();
        expect(backend.waitForCancelCount(1),
               "suspension while preparing must cancel the acquired image");
        expect(waitFor([&backend] { return backend.suspendedCount() == 1; }),
               "worker must suspend the presenter on its own thread");
        expect(backend.presentCount() == 0,
               "a suspended active frame must not be presented");

        WINDOW_STATE_CHANGE_INFO restored {};
        restored.stateChangeFlags = WINDOW_STATE_CHANGE_RESTORED;
        worker.notifyWindowChanged(&restored);
        worker.submit(frame(4, fresh));
        expect(backend.waitForPresentCount(1),
               "a fresh frame after restore must use a rebased timeline");
        expect(waitFor([&backend] { return backend.resumedCount() == 1; }),
               "resume must reach the presenter before fresh presentation");
        expect(backend.presentedFrames().front() == 4,
               "pre-suspend frames must not survive restoration");
    }
}

void testCancelledPreparedFenceTrace()
{
    resetFakeClock();
    QTemporaryDir directory;
    const QString path = directory.filePath("cancelled-fence.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path).constData());
    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    backend.setCancelCompletesPreparedFence(true);
    PacerTelemetry telemetry;
    TrackedFrameLifetime interrupted, fresh;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "cancelled-fence worker must start");
        worker.submit(frame(1, interrupted));
        expect(backend.waitForPrepareCount(1), "interrupted image must enter preparation");
        const uint64_t at = LiGetMicroseconds();
        VrrPresentFeedback pending;
        pending.gpuReadyAttempted = true;
        pending.gpuReadySignalResultValid = true;
        pending.gpuReadySetEventResultValid = true;
        pending.gpuReadySignalStartUs = pending.gpuReadySignalEndUs = at;
        pending.gpuReadyFlushStartUs = pending.gpuReadyFlushEndUs = at;
        pending.gpuReadySetEventStartUs = pending.gpuReadySetEventEndUs = at;
        pending.gpuReadyPollStartUs = pending.gpuReadyPollEndUs = at;
        pending.gpuReadyFenceValue = 1;
        backend.setPrepareFeedback(pending);
        WINDOW_STATE_CHANGE_INFO minimized {};
        minimized.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
        worker.notifyWindowChanged(&minimized);
        backend.releasePreparation();
        expect(backend.waitForCancelCount(1), "prepared cancellation must drain its submitted fence");
        expect(waitFor([&] { return backend.suspendedCount() == 1; }),
               "fence cancellation must finish before suspension");
        backend.setPrepareFeedback({});
        backend.setCancelCompletesPreparedFence(false);
        WINDOW_STATE_CHANGE_INFO restored {};
        restored.stateChangeFlags = WINDOW_STATE_CHANGE_RESTORED;
        worker.notifyWindowChanged(&restored);
        worker.submit(frame(2, fresh));
        expect(backend.waitForPresentCount(1), "presentation must resume after the fence drain");
    }
    expect(interrupted.releases == 1 && fresh.releases == 1,
           "interrupted fence ownership must release both sources once");
    const auto lines = readExpandedTrace(path).split('\n');
    const auto columns = lines.value(0).split(',');
    bool drained = false, untrained = false;
    for (const auto& line : lines) {
        const auto fields = line.split(',');
        if (fields.size() != columns.size()) continue;
        if (fields.value(columns.indexOf("frame")) == "1") {
            drained = fields.value(columns.indexOf("disposition")) == "interrupted" &&
                fields.value(columns.indexOf("gpu_ready_timing_valid")) == "1" &&
                fields.value(columns.indexOf("gpu_ready_wait_us")).toULongLong() >= 1000;
        }
        if (fields.value(columns.indexOf("frame")) == "2") {
            untrained = fields.value(columns.indexOf("gpu_readiness_lead_us")) == "0";
        }
    }
    expect(drained && untrained,
           "cancelled fence completion must be traced without training future readiness");
    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_CANCELLED_FENCE_TRACE");
    if (exportPath && exportPath[0]) {
        QFile::remove(QString::fromLocal8Bit(exportPath));
        expect(QFile::copy(path, QString::fromLocal8Bit(exportPath)),
               "cancelled-fence fixture must export for exact replay");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
}

void testDeferredSurfaceLifetime()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime second;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for deferred lifetime testing");
        worker.submit(frame(1, first));
        expect(backend.waitForPresentCount(1), "first frame must present");
        expect(first.releases.load() == 0,
               "a presented decoder surface must remain deferred");

        worker.submit(frame(2, second));
        expect(backend.waitForPresentCount(2), "second frame must present");
        expect(waitFor([&first] { return first.releases.load() == 1; }),
               "the next result must release the prior deferred surface");
        expect(second.releases.load() == 0,
               "the current surface must remain deferred");
    }

    expect(second.releases.load() == 1,
           "worker destruction must release the final deferred surface");
}

void testReusableSurfaceReleasedWithoutSuccessor()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.setSourceFrameReusable(true);
    PacerTelemetry telemetry;
    TrackedFrameLifetime reusable;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for reusable lifetime testing");
        worker.submit(frame(1, reusable));
        expect(backend.waitForPresentCount(1), "reusable frame must present");
        expect(waitFor([&reusable] { return reusable.releases.load() == 1; }),
               "a GPU-complete decoder surface must release without a successor");
        const std::vector<int> presented = backend.presentedFrames();
        expect(presented.size() == 1 && presented.front() == 1,
               "presentation must not depend on the released source frame");
    }

    expect(reusable.releases.load() == 1,
           "worker destruction must not release a reusable surface twice");
}

void testDecodeBoundaryCapturedBeforeQueueAndPreparedExactly()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.setDecodeBoundary(73);
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for decode-boundary testing");
        worker.submit(frame(1, lifetime));
        expect(backend.waitForPresentCount(1),
               "decode-boundary frame must present");
        const std::vector<uint64_t> boundaries =
            backend.preparedDecodeBoundaries();
        expect(backend.decodeBoundaryCaptureCount() == 1,
               "each submitted frame must capture one decoder boundary");
        expect(boundaries.size() == 1 && boundaries.front() == 73,
               "preparation must receive the submitted frame's exact boundary");
        expect(backend.waitedDecodeBoundaries() == boundaries,
               "the pre-schedule decode wait must receive the same frame-specific boundary as preparation");
    }
}

void testCancelledPresentationCountsAsDroppedOutput()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.setPresentCancelled(true);
    PacerTelemetry telemetry;
    TrackedFrameLifetime cancelled;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for cancellation classification");
        worker.submit(frame(1, cancelled));
        expect(backend.waitForPresentCount(1),
               "cancelled presentation fixture must still submit its frame");
        expect(waitFor([&telemetry] {
                   const PacerTelemetrySnapshot stats = telemetryStats(telemetry);
                   return stats.pacerDroppedFrames == 1 &&
                       stats.vrrPacingDroppedFrames == 1 &&
                       stats.vrrPresentCancelledFrames == 1;
               }),
               "a cancelled presentation must increment both pacing drop counters");
        const PacerTelemetrySnapshot stats = telemetryStats(telemetry);
        expect(stats.renderedFrames == 0 && stats.vrrEligibleFrames == 1 &&
                   stats.vrrPresentFailedFrames == 0,
               "a cancelled presentation must not count as rendered output");
    }
}

void testPresentCallSpacingSetsDisplayFloor()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime second;
    VrrSessionConfig atRefresh = enabledConfig();
    atRefresh.streamRateHz = 120;

    {
        VrrPacingWorker worker(&backend, atRefresh, &telemetry);
        expect(worker.start(), "worker must start for presentation spacing");
        worker.submit(makeTrackedPacedFrame(1, 0, LiGetMicroseconds(), first));
        expect(backend.waitForPresentCount(1), "first spacing frame must present");
        worker.submit(makeTrackedPacedFrame(2, 750, LiGetMicroseconds(), second));
        expect(backend.waitForPresentCount(2), "second spacing frame must present");

        const std::vector<uint64_t> calls = backend.presentCallTimesUs();
        expect(calls.size() >= 2 && calls[1] >= calls[0] + 8333,
               "present calls must remain at least one display period apart");
    }
}

void testBlockingPresentUsesWorkerCallBoundary()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.setPresentDelayUs(20000);
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime second;
    VrrSessionConfig config = enabledConfig();
    config.displayRefreshHz = 60;

    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "worker must start for blocking presentation testing");
        worker.submit(frame(1, first));
        expect(backend.waitForPresentCount(1), "blocking first present must return");

        backend.setPresentDelayUs(0);
        worker.submit(frame(2, second));
        expect(backend.waitForPresentCount(2), "second frame must present");

        const std::vector<uint64_t> calls = backend.presentCallTimesUs();
        const std::vector<uint64_t> returns = backend.presentReturnTimesUs();
        constexpr uint64_t displayPeriodUs = 16666;
        expect(calls.size() >= 2 &&
                   calls[1] >= calls[0] + displayPeriodUs,
               "the worker-owned call boundary must enforce display spacing");
        expect(calls.size() >= 2 && returns.size() >= 1 &&
                   calls[1] < returns[0] + displayPeriodUs,
               "a blocking presenter must not add a second display period");
    }
}

void testSubmissionErrorCapturesPresentOverhead()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    backend.setPreSubmissionDelayUs(1000);
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;

    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "worker must start for submission-error testing");
        worker.submit(frame(1, first));
        expect(backend.waitForPresentCount(1),
               "submission-error fixture must present its frame");
        expect(waitFor([&telemetry] {
                   return telemetryStats(telemetry).vrrEligibleFrames >= 1;
               }),
               "submission-error telemetry must publish with the presentation");

        const PacerTelemetrySnapshot stats = telemetryStats(telemetry);
        expect(stats.vrrSubmitErrorP50Us > 0 &&
                   stats.vrrSubmitErrorMaxUs > 0 &&
                   stats.vrrPresentFailedFrames == 0,
               "post-target present overhead must be reported as submission error, not output failure");
    }
}

void testFailedPreparationCancellationHonorsDisplayFloor()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime failed;
    VrrSessionConfig config = enabledConfig();
    config.displayRefreshHz = 20;

    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "worker must start for cancellation timing");

        backend.blockPreparation();
        worker.submit(frame(1, first));
        expect(backend.waitForPrepareCount(1), "priming frame must prepare");
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
        backend.releasePreparation();
        expect(backend.waitForPresentCount(1),
               "priming frame must establish the display floor");

        backend.setPreparationSucceeds(false);
        backend.setCancellationMaySubmit(true);
        backend.setCancelSubmits(true);
        worker.submit(frame(2, failed));
        expect(backend.waitForPresentCount(2),
               "failed preparation must release its image by cancellation");

        const std::vector<uint64_t> calls = backend.presentCallTimesUs();
        expect(calls.size() >= 2 && calls[1] >= calls[0] + 50000,
               "a cancellation that may submit must honor the display floor");
        expect(backend.cancelCount() >= 1,
               "failed preparation must invoke the cancellation boundary");
    }
}

void testSuspendedPreparedCancellationHonorsDisplayFloor()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime suspended;
    VrrSessionConfig config = enabledConfig();
    config.displayRefreshHz = 20;

    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "worker must start for suspended cancellation timing");

        backend.blockPreparation();
        worker.submit(frame(1, first));
        expect(backend.waitForPrepareCount(1), "priming frame must prepare");
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
        backend.releasePreparation();
        expect(backend.waitForPresentCount(1),
               "priming frame must establish the display floor");

        backend.setCancellationMaySubmit(true);
        backend.setCancelSubmits(true);
        backend.blockPreparation();
        worker.submit(frame(2, suspended));
        expect(backend.waitForPrepareCount(2),
               "second frame must acquire its image before suspension");

        WINDOW_STATE_CHANGE_INFO minimized {};
        minimized.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
        worker.notifyWindowChanged(&minimized);
        backend.releasePreparation();
        expect(backend.waitForPresentCount(2),
               "suspension must cancel an acquired image even if release submits");

        const std::vector<uint64_t> calls = backend.presentCallTimesUs();
        expect(calls.size() >= 2 && calls[1] >= calls[0] + 50000,
               "suspending cancellation must honor the display floor");
        expect(backend.cancelCount() >= 1,
               "suspension must invoke the cancellation boundary");
    }
}

void testImmutablePresentationContract()
{
    resetFakeClock();
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;
    TrackedFrameLifetime second;
    VrrSessionConfig immutableConfig = enabledConfig();
    immutableConfig.streamRateHz = 116;

    {
        VrrPacingWorker worker(&backend, immutableConfig, &telemetry);
        expect(worker.start(), "worker must start for presentation contract testing");
        worker.submit(frame(1, first));
        expect(backend.waitForPresentCount(1), "first contract frame must present");
        worker.submit(frame(2, second));
        expect(backend.waitForPresentCount(2), "second contract frame must present");
    }

    const std::vector<int> presentedFrames = backend.presentedFrames();
    expect(presentedFrames.size() == 2 && presentedFrames[0] == 1 &&
               presentedFrames[1] == 2,
           "the minimal presenter contract must preserve frame order");
    const std::vector<VrrPresentRequest> requests = backend.presentRequests();
    expect(requests.size() == 2 && !requests[0].latchedPresentation &&
               !requests[1].latchedPresentation,
           "an immutable presenter must never receive a per-present latch request");
}

void testTraceCapturesEveryDeliveredFrame()
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    expect(traceDirectory.isValid(),
           "replay trace test must create a temporary directory");
    const QString tracePath = traceDirectory.filePath("vrr-replay.csv");
    const QByteArray tracePathBytes = QFile::encodeName(tracePath);
    qputenv("MOONLIGHT_VRR_TRACE", tracePathBytes.constData());
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");

    FakeVrrFramePresenter backend;
    backend.blockPreparation();
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetimes[11];
    // The burst below (frames 2-5 and 11) overflows the four-frame queue.
    VrrSessionConfig traceConfig = enabledConfig();
    traceConfig.latencyMode = 1;
    {
        VrrPacingWorker worker(&backend, traceConfig, &telemetry);
        expect(worker.start(), "worker must start for replay tracing");
        worker.submit(frame(1, lifetimes[0]));
        expect(backend.waitForPrepareCount(1),
               "replay trace must hold one active frame");
        for (int frameNumber = 2; frameNumber <= 5; ++frameNumber) {
            worker.submit(frame(frameNumber, lifetimes[frameNumber - 1]));
        }
        worker.submit(frame(11, lifetimes[10]));
        backend.releasePreparation();
        expect(backend.waitForPresentCount(5),
               "replay trace test must drain retained frames");

        WINDOW_STATE_CHANGE_INFO minimized {};
        minimized.stateChangeFlags = WINDOW_STATE_CHANGE_MINIMIZED;
        worker.notifyWindowChanged(&minimized);
        // The fake publishes its present count before the worker writes the
        // terminal trace. This fixture tests accounting, not intentional trace
        // loss under producer/writer contention; let the preceding row drain.
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        worker.submit(frame(6, lifetimes[5]));

        WINDOW_STATE_CHANGE_INFO restored {};
        restored.stateChangeFlags = WINDOW_STATE_CHANGE_RESTORED;
        worker.notifyWindowChanged(&restored);
        worker.submit(frame(7, lifetimes[6]));
        expect(backend.waitForPresentCount(6),
               "restored trace frame must present after an explicit rebase");

        WINDOW_STATE_CHANGE_INFO resized {};
        resized.stateChangeFlags = WINDOW_STATE_CHANGE_SIZE;
        resized.width = 1920;
        resized.height = 1080;
        worker.notifyWindowChanged(&resized);
        worker.submit(frame(8, lifetimes[7]));
        expect(backend.waitForPresentCount(7),
               "first frame after a geometry refresh must use a new trace epoch");

        backend.blockPreparation();
        worker.submit(frame(9, lifetimes[8]));
        expect(backend.waitForPrepareCount(8),
               "display-epoch race test must hold an in-flight frame");
        WINDOW_STATE_CHANGE_INFO displayChanged {};
        displayChanged.stateChangeFlags = WINDOW_STATE_CHANGE_DISPLAY;
        displayChanged.displayIndex = 0;
        worker.notifyWindowChanged(&displayChanged);
        backend.releasePreparation();
        expect(backend.waitForCancelCount(1),
               "an in-flight frame must be cancelled after display state changes");
        expect(backend.presentCount() == 7,
               "a decision from the prior display epoch must not be presented");

        worker.submit(frame(10, lifetimes[9]));
        expect(backend.waitForPresentCount(8),
               "the post-interrupt frame must start the refreshed display epoch");
    }

    const QByteArray expandedTrace = readExpandedTrace(tracePath);
    const QList<QByteArray> lines = expandedTrace.split('\n');
    const QList<QByteArray> columns = lines.value(0).split(',');
    const int frameColumn = columns.indexOf("frame");
    const int rtpColumn = columns.indexOf("rtp_timestamp");
    const int arrivalColumn = columns.indexOf("pacer_arrival_us");
    const int decisionValidColumn = columns.indexOf("decision_valid");
    const int dispositionColumn = columns.indexOf("disposition");
    const int externalRebaseColumn =
        columns.indexOf("external_rebase_applied");
    const int externalRebaseFlagsColumn =
        columns.indexOf("external_rebase_flags");
    const int midframeWindowStateFlagsColumn =
        columns.indexOf("midframe_window_state_flags");
    const QList<QByteArray> controllerDiagnosticNames {
        "readiness_phase_us",
        "readiness_demand_us",
        "applied_readiness_reserve_us",
        "render_baseline_us",
        "render_insurance_us",
        "pacing_latency_budget_us",
        "cadence_sample_count",
        "rate_candidate_sample_count",
        "readiness_sample_count",
        "preparation_sample_count",
        "render_scheduler_sample_count",
        "target_scheduler_sample_count",
        "clean_spacing_frames",
        "phase_error_frames",
        "readiness_model_valid",
        "render_wait_initial_us",
        "render_wait_active_budget_us",
        "render_wait_coarse_sleep_count",
        "render_wait_coarse_requested_total_us",
        "render_wait_coarse_requested_wake_us",
        "render_wait_coarse_return_us",
        "render_wait_coarse_clock_stalled",
        "render_wait_active_entered",
        "render_wait_active_start_us",
        "render_wait_active_limit_us",
        "render_wait_active_yield_count",
        "render_wait_active_clock_stalled",
        "render_wait_active_yield_limit_reached",
        "target_wait_initial_us",
        "target_wait_active_budget_us",
        "target_wait_coarse_sleep_count",
        "target_wait_coarse_requested_total_us",
        "target_wait_coarse_requested_wake_us",
        "target_wait_coarse_return_us",
        "target_wait_coarse_clock_stalled",
        "target_wait_active_entered",
        "target_wait_active_start_us",
        "target_wait_active_limit_us",
        "target_wait_active_yield_count",
        "target_wait_active_clock_stalled",
        "target_wait_active_yield_limit_reached",
    };
    QList<int> controllerDiagnosticColumns;
    for (const QByteArray& name : controllerDiagnosticNames) {
        controllerDiagnosticColumns.append(columns.indexOf(name));
    }
    const QList<QByteArray> nativeEvidenceNames {
        "native_backend_valid",
        "native_backend",
        "native_present_result_valid",
        "native_present_result",
        "native_present_parameters_valid",
        "native_present_sync_interval",
        "native_present_flags",
        "native_vrr_state_valid",
        "native_tearing_supported",
        "native_borderless_flip_model",
        "native_same_gpu_output",
        "native_render_adapter_luid_valid",
        "native_render_adapter_luid",
        "native_swap_chain_allows_tearing",
        "native_tearing_feature_query_result_valid",
        "native_tearing_feature_query_result",
        "native_tearing_feature_allows_tearing",
        "native_swap_chain_desc_query_result_valid",
        "native_swap_chain_desc_query_result",
        "native_swap_chain_flags",
        "native_swap_chain_swap_effect",
        "native_fullscreen_state_query_result_valid",
        "native_fullscreen_state_query_result",
        "native_fullscreen_exclusive",
        "native_window_flags",
        "native_present_ready_available",
        "native_foreground_window",
        "native_vrr_fallback_reason",
        "native_desktop_monitor_count",
        "native_vblank_virtualization_probe_complete",
        "native_vblank_virtualization_call_available",
        "native_vblank_virtualization_result_valid",
        "native_vblank_virtualization_result",
        "native_vblank_virtualization_disabled",
        "native_display_config_query_result_valid",
        "native_display_config_query_result",
        "native_display_path_valid",
        "native_display_path_flags",
        "native_display_target_available",
        "native_display_source_adapter_luid",
        "native_display_source_id",
        "native_display_target_adapter_luid",
        "native_display_target_id",
        "native_display_output_technology",
        "native_display_rotation",
        "native_display_scaling",
        "native_display_path_refresh_numerator",
        "native_display_path_refresh_denominator",
        "native_display_signal_valid",
        "native_display_signal_pixel_rate_hz",
        "native_display_signal_hsync_numerator",
        "native_display_signal_hsync_denominator",
        "native_display_signal_vsync_numerator",
        "native_display_signal_vsync_denominator",
        "native_display_signal_active_width",
        "native_display_signal_active_height",
        "native_display_signal_total_width",
        "native_display_signal_total_height",
        "native_display_signal_additional_info_raw",
        "native_display_signal_scanline_ordering",
        "gpu_ready_attempted",
        "gpu_ready_signal_result_valid",
        "gpu_ready_signal_result",
        "gpu_ready_set_event_result_valid",
        "gpu_ready_set_event_result",
        "gpu_ready_wait_result_valid",
        "gpu_ready_wait_result",
        "gpu_ready_signal_start_us",
        "gpu_ready_signal_end_us",
        "gpu_ready_flush_start_us",
        "gpu_ready_flush_end_us",
        "gpu_ready_set_event_start_us",
        "gpu_ready_set_event_end_us",
        "native_raster_sampling_requested",
        "native_raster_open_result_valid",
        "native_raster_open_result",
        "native_raster_source_valid",
        "native_raster_vidpn_source_id",
        "native_raster_before_query_result_valid",
        "native_raster_before_query_result",
        "native_raster_before_query_start_us",
        "native_raster_before_query_end_us",
        "native_raster_before_in_vertical_blank",
        "native_raster_before_scanline",
        "native_raster_after_query_result_valid",
        "native_raster_after_query_result",
        "native_raster_after_query_start_us",
        "native_raster_after_query_end_us",
        "native_raster_after_in_vertical_blank",
        "native_raster_after_scanline",
        "submission_id_query_result_valid",
        "submission_id_query_result",
        "submission_id_query_start_us",
        "submission_id_query_end_us",
        "frame_stats_query_result_valid",
        "frame_stats_query_result",
        "frame_stats_query_start_us",
        "frame_stats_query_end_us",
        "latch_raw_sync_qpc_valid",
        "latch_raw_sync_qpc_ticks",
        "latch_raw_sync_qpc_frequency_hz",
        "latch_qpc_correlation_valid",
        "latch_qpc_correlation_reference_ticks",
        "latch_qpc_correlation_reference_time_us",
        "latch_qpc_correlation_span_ticks",
    };
    QList<int> nativeEvidenceColumns;
    for (const QByteArray& name : nativeEvidenceNames) {
        nativeEvidenceColumns.append(columns.indexOf(name));
    }
    expect(frameColumn >= 0 && rtpColumn >= 0 && arrivalColumn >= 0 &&
               decisionValidColumn >= 0 && dispositionColumn >= 0 &&
               externalRebaseColumn >= 0 &&
               externalRebaseFlagsColumn >= 0 &&
               midframeWindowStateFlagsColumn >= 0 &&
               std::all_of(
                   controllerDiagnosticColumns.cbegin(),
                   controllerDiagnosticColumns.cend(),
                   [](int column) { return column >= 0; }) &&
               std::all_of(
                   nativeEvidenceColumns.cbegin(),
                   nativeEvidenceColumns.cend(),
                   [](int column) { return column >= 0; }),
           "replay schema must expose raw arrivals and terminal disposition");

    bool observedFrames[12] = {};
    bool observedCapacityDrop = false;
    bool observedRejectedArrival = false;
    bool observedRestoreRebase = false;
    bool observedGeometryRebase = false;
    bool observedMidframeDisplayInterrupt = false;
    bool observedPostInterruptDisplayRebase = false;
    bool observedCleanFooter = false;
    QByteArray observedFooterHash;
    int rowCount = 0;
    for (int i = 1; i < lines.size(); ++i) {
        if (lines[i].isEmpty()) {
            continue;
        }
        if (lines[i].startsWith("#vrr_trace_footer,")) {
            const QByteArray hashMarker("decoded_sha256=");
            const int hashOffset = lines[i].indexOf(hashMarker);
            const QByteArray footerHash = hashOffset >= 0 ?
                lines[i].mid(hashOffset + hashMarker.size()) :
                QByteArray();
            observedFooterHash = footerHash;
            observedCleanFooter =
                lines[i].contains("format_version=2") &&
                lines[i].contains("clean_shutdown=1") &&
                lines[i].contains("arrival_sequence_allocated=11") &&
                lines[i].contains("rows_enqueued=11") &&
                lines[i].contains("rows_dropped=0") &&
                lines[i].contains("size_capped=0") &&
                lines[i].contains("write_failed=0") &&
                footerHash.size() == 64 &&
                std::all_of(
                    footerHash.cbegin(), footerHash.cend(),
                    [](char value) {
                        return (value >= '0' && value <= '9') ||
                            (value >= 'a' && value <= 'f');
                    });
            continue;
        }
        const QList<QByteArray> fields = lines[i].split(',');
        expect(fields.size() == columns.size(),
               "every replay row must match the declared schema");
        if (fields.size() != columns.size()) {
            continue;
        }
        ++rowCount;
        const int frameNumber = fields[frameColumn].toInt();
        if (frameNumber >= 1 && frameNumber <= 11) {
            observedFrames[frameNumber] = true;
        }
        expect(fields[rtpColumn].toULongLong() ==
                   static_cast<uint64_t>((frameNumber - 1) * 1500),
               "replay trace must preserve each raw RTP timestamp");
        expect(fields[arrivalColumn].toULongLong() != 0,
               "replay trace must capture the pacer arrival instant");
        if (fields[decisionValidColumn] == "0") {
            for (int diagnosticColumn : controllerDiagnosticColumns) {
                expect(fields[diagnosticColumn] == "0",
                       "producer-side terminal rows must not inspect worker-owned controller state");
            }
            for (int evidenceColumn : nativeEvidenceColumns) {
                expect(fields[evidenceColumn] == "0",
                       "nondecision rows must not invent native outcome or QPC evidence");
            }
        }
        if (frameNumber == 2 &&
            fields[dispositionColumn] == "queue_capacity") {
            observedCapacityDrop = true;
            expect(fields[decisionValidColumn] == "0",
                   "pre-schedule eviction must not invent a timing decision");
        }
        if (frameNumber == 6 &&
            fields[dispositionColumn] == "arrival_rejected") {
            observedRejectedArrival = true;
            expect(fields[decisionValidColumn] == "0",
                    "suspended arrival must not invent a timing decision");
        }
        if (frameNumber == 7 &&
                fields[dispositionColumn] == "presented") {
            observedRestoreRebase =
                fields[decisionValidColumn] == "1" &&
                fields[externalRebaseColumn] == "1" &&
                fields[externalRebaseFlagsColumn] ==
                    QByteArray::number(
                        WINDOW_STATE_CHANGE_MINIMIZED |
                        WINDOW_STATE_CHANGE_RESTORED) &&
                fields[midframeWindowStateFlagsColumn] == "0";
        }
        if (frameNumber == 8 &&
                fields[dispositionColumn] == "presented") {
            observedGeometryRebase =
                fields[decisionValidColumn] == "1" &&
                fields[externalRebaseColumn] == "1" &&
                fields[externalRebaseFlagsColumn] ==
                    QByteArray::number(
                        WINDOW_STATE_CHANGE_SIZE) &&
                fields[midframeWindowStateFlagsColumn] == "0";
        }
        if (frameNumber == 9 &&
                fields[dispositionColumn] == "interrupted") {
            observedMidframeDisplayInterrupt =
                fields[decisionValidColumn] == "1" &&
                fields[externalRebaseColumn] == "0" &&
                fields[externalRebaseFlagsColumn] == "0" &&
                fields[midframeWindowStateFlagsColumn] ==
                    QByteArray::number(
                        WINDOW_STATE_CHANGE_DISPLAY);
        }
        if (frameNumber == 10 &&
                fields[dispositionColumn] == "presented") {
            observedPostInterruptDisplayRebase =
                fields[decisionValidColumn] == "1" &&
                fields[externalRebaseColumn] == "1" &&
                fields[externalRebaseFlagsColumn] ==
                    QByteArray::number(
                        WINDOW_STATE_CHANGE_DISPLAY) &&
                fields[midframeWindowStateFlagsColumn] == "0";
        }
    }
    expect(rowCount == 11,
           "trace must contain exactly one terminal row per delivered frame");
    expect(observedFrames[1] && observedFrames[2] && observedFrames[3] &&
               observedFrames[4] && observedFrames[5] && observedFrames[6] &&
               observedFrames[7] && observedFrames[8] &&
               observedFrames[9] && observedFrames[10] && observedFrames[11],
           "trace must not omit evicted or presented deliveries");
    expect(observedCapacityDrop,
           "trace must identify the frame evicted by queue capacity");
    expect(observedRejectedArrival,
           "trace must retain frames rejected before queue admission");
    expect(observedRestoreRebase,
           "trace must distinguish an explicit window-state rebase from an internal controller reset");
    expect(observedGeometryRebase,
           "trace must begin a new epoch after renderer geometry/display state refresh");
    expect(observedMidframeDisplayInterrupt,
           "trace must identify a display change that interrupts an in-flight frame");
    expect(observedPostInterruptDisplayRebase,
           "the first frame after a mid-frame display change must carry its exact rebase cause");
    expect(observedCleanFooter,
           "trace must end with exact clean-close row accounting");
    const int footerOffset = expandedTrace.indexOf("#vrr_trace_footer,");
    const QByteArray expectedFooterHash = footerOffset >= 0 ?
        QCryptographicHash::hash(
            expandedTrace.left(footerOffset),
            QCryptographicHash::Sha256).toHex() :
        QByteArray();
    expect(!expectedFooterHash.isEmpty() &&
               observedFooterHash == expectedFooterHash,
           "trace footer must authenticate the decoded header and rows");

    qputenv("MOONLIGHT_VRR_TRACE", "");
}



void testSmoothnessTraceCapturesReadinessPolicy()
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    expect(traceDirectory.isValid(),
           "smoothness policy trace test must create a temporary directory");
    const QString tracePath = traceDirectory.filePath("vrr-smoothness-policy.csv");
    const QByteArray tracePathBytes = QFile::encodeName(tracePath);
    qputenv("MOONLIGHT_VRR_TRACE", tracePathBytes.constData());
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");

    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime;
    VrrSessionConfig smoothnessConfig = enabledConfig();
    {
        VrrPacingWorker worker(&backend, smoothnessConfig, &telemetry);
        expect(worker.start(),
               "worker must start for playout policy tracing");
        worker.submit(frame(1, lifetime));
        expect(backend.waitForPresentCount(1),
               "smoothness policy trace must present one frame");
    }

    const QList<QByteArray> lines = readExpandedTrace(tracePath).split('\n');
    const QList<QByteArray> columns = lines.value(0).split(',');
    const int dispositionColumn = columns.indexOf("disposition");
    const int lowPercentileColumn =
        columns.indexOf("param_readiness_low_percentile");
    const int loosePercentileColumn =
        columns.indexOf("param_readiness_loose_percentile");
    const int sourceDelayColumn =
        columns.indexOf("param_source_playout_delay_us");
    const int timestampPlayoutColumn =
        columns.indexOf("param_timestamp_playout_enabled");
    const int retainReserveColumn =
        columns.indexOf("param_retain_readiness_on_phase_reset");
    const int adaptiveColumn =
        columns.indexOf("param_playout_delay_adaptive");
    const int offsetGateColumn = columns.indexOf("param_playout_offset_cadence_gate");
    const int offsetRateColumn = columns.indexOf("param_playout_offset_slew_us_per_second");
    const int offsetClockColumn = columns.indexOf("param_playout_offset_source_clock");
    const int offsetStepColumn = columns.indexOf("param_playout_offset_maximum_step_us");
    const int playoutDelayColumn = columns.indexOf("playout_delay_us");
    expect(dispositionColumn >= 0 && !columns.contains("additional_queued_frame") &&
               lowPercentileColumn >= 0 && loosePercentileColumn >= 0 &&
               sourceDelayColumn >= 0 && timestampPlayoutColumn >= 0 &&
               retainReserveColumn >= 0 && adaptiveColumn >= 0 &&
               playoutDelayColumn >= 0 && offsetGateColumn >= 0 &&
               offsetRateColumn >= 0 && offsetClockColumn >= 0 &&
               offsetStepColumn >= 0,
           "smoothness trace must expose its resolved playout policy and the applied delay");

    bool foundPresentedRow = false;
    for (int i = 1; i < lines.size(); ++i) {
        if (lines[i].isEmpty() || lines[i].startsWith("#vrr_trace_footer,")) {
            continue;
        }
        const QList<QByteArray> fields = lines[i].split(',');
        if (fields.value(dispositionColumn) != "presented") {
            continue;
        }
        foundPresentedRow = true;
        const auto field = [&](const char* name) { return fields.value(columns.indexOf(name)).toULongLong(); };
        expect(field("buffer_update_valid") == 1 && field("buffer_update_frame") == field("frame") &&
               field("buffer_cap_us") >= field("playout_delay_us") &&
               field("buffer_queue_limit_us") >= field("buffer_cap_us") &&
               field("buffer_request_before_us") == field("buffer_request_after_us"),
               "the cold-start trace must expose caps and its actual outcome without invented growth");
        expect(field("param_playout_interval_initial_warmup_us") == 500000 &&
                   field("param_playout_interval_initial_minimum_samples") == 32 &&
                   field("buffer_calibration_complete") == 0 && field("buffer_calibration_samples") == 0,
               "cold-start tracing must capture the calibration policy without inventing learned evidence");
        expect(fields.value(lowPercentileColumn) == "0" &&
                   fields.value(loosePercentileColumn) == "80" &&
                   fields.value(sourceDelayColumn) == "3000" &&
                   fields.value(timestampPlayoutColumn) == "1" &&
                   fields.value(adaptiveColumn) == "1" &&
                   fields.value(retainReserveColumn) == "0" &&
                   fields.value(offsetGateColumn) == "1" &&
                   fields.value(offsetRateColumn) == "2400" &&
                   fields.value(offsetClockColumn) == "1" &&
                   fields.value(offsetStepColumn) == "100" &&
                   fields.value(playoutDelayColumn).toULongLong() >= 1000,
                "the session must record the single adaptive timestamp playout policy");
    }
    expect(foundPresentedRow,
           "smoothness policy trace must contain a presented row");

    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

void testFailedCancellationNativeEvidenceIsTraced()
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    expect(traceDirectory.isValid(),
           "failed cancellation trace test must create a temporary directory");
    const QString tracePath =
        traceDirectory.filePath("vrr-cancellation-failure.csv");
    const QByteArray tracePathBytes = QFile::encodeName(tracePath);
    qputenv("MOONLIGHT_VRR_TRACE", tracePathBytes.constData());
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");

    FakeVrrFramePresenter backend;
    backend.setPreparationSucceeds(false);
    backend.setCancellationMaySubmit(true);
    backend.setCancelSubmits(false);
    PacerTelemetry telemetry;
    TrackedFrameLifetime failed;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(),
               "worker must start for failed cancellation tracing");
        worker.submit(frame(1, failed));
        expect(backend.waitForCancelCount(1),
               "failed preparation must attempt native cancellation");
    }

    const QByteArray expandedTrace = readExpandedTrace(tracePath);
    const QList<QByteArray> lines = expandedTrace.split('\n');
    const QList<QByteArray> columns = lines.value(0).split(',');
    const QList<QByteArray> fields = lines.value(1).split(',');
    const int dispositionColumn = columns.indexOf("disposition");
    const int backendValidColumn = columns.indexOf("native_backend_valid");
    const int backendColumn = columns.indexOf("native_backend");
    const int resultValidColumn =
        columns.indexOf("native_present_result_valid");
    const int resultColumn = columns.indexOf("native_present_result");
    expect(fields.size() == columns.size() &&
               dispositionColumn >= 0 &&
               backendValidColumn >= 0 &&
               backendColumn >= 0 &&
               resultValidColumn >= 0 &&
               resultColumn >= 0,
           "failed cancellation trace must retain a complete row");
    if (fields.size() == columns.size() &&
            dispositionColumn >= 0 &&
            backendValidColumn >= 0 &&
            backendColumn >= 0 &&
            resultValidColumn >= 0 &&
            resultColumn >= 0) {
        expect(fields[dispositionColumn] == "preparation_failed" &&
                   fields[backendValidColumn] == "1" &&
                   fields[backendColumn] == "2" &&
                   fields[resultValidColumn] == "1" &&
                   fields[resultColumn] == "-1",
               "failed native cancellation must not be collapsed into generic cancellation");
    }

    qputenv("MOONLIGHT_VRR_TRACE", "");
}

// Model Metal's asynchronous drawable callback: a later submission reports
// the display event for its predecessor, using a local serial ID and an
// already-converted Moonlight timestamp. No DXGI query fields are available.
class MetalFeedbackPresenter : public FakeVrrFramePresenter {
public:
    uint64_t uncertaintyUs = 250;
    bool failPreparation = false;

    VrrPrepareResult prepareFrame(AVFrame* frame, uint64_t boundary) override
    {
        auto result = FakeVrrFramePresenter::prepareFrame(frame, boundary);
        // Metal waits for its render command buffer before the deadline hold.
        // Preserve the CPU completion bracket without D3D11 fence/event data.
        const uint64_t startUs = LiGetMicroseconds();
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        const uint64_t readyUs = LiGetMicroseconds();
        result.feedback.gpuReadyAttempted = true;
        result.feedback.gpuReadyWaitStartUs = startUs;
        result.feedback.gpuReadyTimeUs = readyUs;
        result.feedback.gpuReadyPollStartUs = startUs;
        result.feedback.gpuReadyPollEndUs = readyUs;
        result.feedback.gpuReadyWaitResultValid = true;
        result.feedback.gpuReadyWaitResult = failPreparation ? 2 : 0;
        result.feedback.gpuReadyTimingValid = !failPreparation;
        result.prepared &= !failPreparation;
        result.sourceFrameReusable = true;
        m_GpuFeedback = result.feedback;
        return result;
    }

    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        auto feedback = withReadiness(FakeVrrFramePresenter::presentAdaptive(request));
        feedback.nativeBackend = VrrNativePresentationBackend::Metal;
        feedback.nativePresentTimingValid = true;
        feedback.nativePresentStartUs = feedback.submissionTimeUs;
        feedback.nativePresentEndUs = LiGetMicroseconds();
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = ++m_Serial;
        if (m_PreviousSubmissionUs != 0) {
            feedback.latchSampleValid = true;
            feedback.latchTimeKind = Vrr13::PresentationTimeKind::DisplayEvent;
            feedback.latchSubmissionId = m_Serial - 1;
            feedback.latchTimeUs = m_PreviousSubmissionUs + 1000;
            feedback.presentationUncertaintyUs = uncertaintyUs;
        }
        m_PreviousSubmissionUs = feedback.submissionTimeUs;
        return feedback;
    }

    VrrPresentFeedback cancelFrame() override
    {
        return withReadiness(FakeVrrFramePresenter::cancelFrame());
    }

private:
    VrrPresentFeedback withReadiness(VrrPresentFeedback feedback)
    {
        feedback.gpuReadyAttempted = m_GpuFeedback.gpuReadyAttempted;
        feedback.gpuReadyWaitStartUs = m_GpuFeedback.gpuReadyWaitStartUs;
        feedback.gpuReadyTimeUs = m_GpuFeedback.gpuReadyTimeUs;
        feedback.gpuReadyPollStartUs = m_GpuFeedback.gpuReadyPollStartUs;
        feedback.gpuReadyPollEndUs = m_GpuFeedback.gpuReadyPollEndUs;
        feedback.gpuReadyWaitResultValid = m_GpuFeedback.gpuReadyWaitResultValid;
        feedback.gpuReadyWaitResult = m_GpuFeedback.gpuReadyWaitResult;
        feedback.gpuReadyTimingValid = m_GpuFeedback.gpuReadyTimingValid;
        m_GpuFeedback = {};
        return feedback;
    }

    uint64_t m_Serial = 0;
    uint64_t m_PreviousSubmissionUs = 0;
    VrrPresentFeedback m_GpuFeedback;
};

class SynchronizedCompositionPresenter : public FakeVrrFramePresenter {
public:
    bool scheduled = false;
    bool supportsScheduledPresentation() const override { return scheduled; }
    uint64_t previousDisplayTimeUs(uint64_t id) override
    {
        if (!scheduled || id != m_Id || !m_PreviousSubmissionUs) return 0;
        const auto display = m_PreviousSubmissionUs + 500;
        return display <= LiGetMicroseconds() ? display : 0;
    }

    bool alwaysSynchronizesAdaptivePresent() const override { return true; }

    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        auto feedback = FakeVrrFramePresenter::presentAdaptive(request);
        feedback.nativeBackend = VrrNativePresentationBackend::Composition;
        feedback.nativeTargetValid = request.displayTargetUs != 0;
        feedback.nativeTargetUs = request.displayTargetUs;
        feedback.nativePresentTimingValid = true;
        feedback.nativePresentStartUs = feedback.submissionTimeUs;
        feedback.nativePresentEndUs = LiGetMicroseconds();
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = ++m_Id;
        if (m_PreviousSubmissionUs) {
            feedback.latchSampleValid = true;
            feedback.latchTimeKind = Vrr13::PresentationTimeKind::DisplayEvent;
            feedback.latchSubmissionId = m_Id - 1;
            feedback.latchTimeUs = m_PreviousSubmissionUs + 500;
            feedback.presentationUncertaintyUs = 1;
        }
        m_PreviousSubmissionUs = feedback.submissionTimeUs;
        return feedback;
    }

private:
    uint64_t m_Id = 0, m_PreviousSubmissionUs = 0;
};

// DXGI reports the preceding image's refresh identity and a separately sampled
// refresh clock. Keep this evidence distinct from a native display event.
class DelayedDxgiRefreshPresenter : public FakeVrrFramePresenter {
public:
    DelayedDxgiRefreshPresenter(bool virtualizationDisabled, uint64_t disjointId) :
        m_VirtualizationDisabled(virtualizationDisabled), m_DisjointId(disjointId)
    {}

    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        auto feedback = FakeVrrFramePresenter::presentAdaptive(request);
        feedback.nativeBackend = VrrNativePresentationBackend::Dxgi;
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = ++m_Id;
        feedback.nativeVblankVirtualizationDisabled = m_VirtualizationDisabled;
        feedback.frameStatsDisjoint = m_Id == m_DisjointId;
        if (m_PreviousSubmissionUs) {
            feedback.latchSampleValid = !feedback.frameStatsDisjoint;
            feedback.latchTimeKind = Vrr13::PresentationTimeKind::RefreshReference;
            feedback.latchSubmissionId = m_Id - 1;
            feedback.latchPresentRefreshSequence = m_Id - 1;
            feedback.latchRefreshSequence = m_Id - 1;
            feedback.latchTimeUs = m_PreviousSubmissionUs + 1000;
            feedback.latchRawSyncQpcValid = true;
            feedback.latchRawSyncQpcTicks = feedback.latchTimeUs;
            feedback.latchRawSyncQpcFrequency = 1000000;
            feedback.latchQpcCorrelationValid = true;
            feedback.latchQpcCorrelationReferenceTicks = feedback.latchTimeUs;
            feedback.latchQpcCorrelationReferenceTimeUs = feedback.latchTimeUs;
            feedback.latchQpcCorrelationSpanTicks = 100;
        }
        m_PreviousSubmissionUs = feedback.submissionTimeUs;
        return feedback;
    }

private:
    const bool m_VirtualizationDisabled;
    const uint64_t m_DisjointId;
    uint64_t m_Id = 0, m_PreviousSubmissionUs = 0;
};

class GuardOnlyDxgiPresenter : public FakeVrrFramePresenter {
public:
    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        // Hold the simulated native operation's clock still so scheduler
        // preemption cannot turn the fresh-blank fixture into a stale one.
        FrozenTestClock clock;
        VrrPresentFeedback feedback;
        feedback.nativeBackendValid = true;
        feedback.nativeBackend = VrrNativePresentationBackend::Dxgi;
        feedback.nativeVrrStateValid = true;
        feedback.nativeTearingSupported = true;
        feedback.nativeBorderlessFlipModel = true;
        feedback.nativeSameGpuOutput = true;
        feedback.nativeRenderAdapterLuidValid = true;
        feedback.nativeRenderAdapterLuid = 0x1234;
        feedback.nativeSwapChainAllowsTearing = true;
        feedback.nativeTearingFeatureQueryResultValid = true;
        feedback.nativeTearingFeatureAllowsTearing = true;
        feedback.nativeSwapChainDescQueryResultValid = true;
        feedback.nativeSwapChainFlags = 0x840; // Tearing and frame-latency handle.
        feedback.nativeSwapChainSwapEffect = 4; // FLIP_DISCARD.
        feedback.nativeFullscreenStateQueryResultValid = true;
        feedback.nativeWindowFlags = 0x1001; // SDL_WINDOW_FULLSCREEN_DESKTOP.
        feedback.nativePresentReadyAvailable = true;
        feedback.nativeForegroundWindow = true;
        feedback.nativeDesktopMonitorCount = 1;
        feedback.nativeVblankVirtualizationProbeComplete = true;
        feedback.nativeVblankVirtualizationCallAvailable = true;
        feedback.nativeVblankVirtualizationResultValid = true;
        feedback.nativeVblankVirtualizationDisabled = true;
        feedback.nativeDisplayConfigQueryResultValid = true;
        feedback.nativeDisplayPathValid = true;
        feedback.nativeDisplayPathFlags = 1;
        feedback.nativeDisplayTargetAvailable = true;
        feedback.nativeDisplaySourceAdapterLuid = 0x1234;
        feedback.nativeDisplaySourceId = 1;
        feedback.nativeDisplayTargetAdapterLuid = 0x1234;
        feedback.nativeDisplayTargetId = 1;
        feedback.nativeDisplayRotation = 1;
        feedback.nativeDisplayScaling = 1;
        feedback.nativeDisplayPathRefreshNumerator = 120;
        feedback.nativeDisplayPathRefreshDenominator = 1;
        feedback.nativeDisplaySignalValid = true;
        feedback.nativeDisplaySignalPixelRateHz = 297000000;
        feedback.nativeDisplaySignalHSyncNumerator = 135000;
        feedback.nativeDisplaySignalHSyncDenominator = 1;
        feedback.nativeDisplaySignalVSyncNumerator = 120;
        feedback.nativeDisplaySignalVSyncDenominator = 1;
        feedback.nativeDisplaySignalActiveWidth = 1920;
        feedback.nativeDisplaySignalActiveHeight = 1080;
        feedback.nativeDisplaySignalTotalWidth = 2200;
        feedback.nativeDisplaySignalTotalHeight = 1125;
        feedback.nativeDisplaySignalScanLineOrdering = 1;
        feedback.nativeRasterOpenResultValid = true;
        feedback.nativeRasterSourceValid = true;
        feedback.nativeRasterVidPnSourceId = 1;
        const bool latched = D3D11PresentPolicy::latch(
            request.latchedPresentation, false, request.flipProtectionWindowUs,
            [&] {
                D3D11PresentPolicy::FlipObservation observation;
                feedback.flipProtectionChecked = true;
                feedback.flipProtectionQueryStartUs = LiGetMicroseconds();
                observation.predecessorKnown = m_Id != 0;
                observation.statisticsValid = observation.predecessorKnown;
                if (observation.statisticsValid) {
                    auto& raster = feedback.nativeRasterBeforePresent;
                    raster.queryResultValid = true;
                    raster.queryStartUs = LiGetMicroseconds();
                    raster.queryResult = m_Id == 3 ? -1 : 0;
                    raster.inVerticalBlank = m_Id == 1;
                    raster.scanLine = m_Id == 2 ? 500 : 0;
                    raster.queryEndUs = LiGetMicroseconds();
                    observation.rasterValid = raster.queryResult == 0;
                    observation.inVerticalBlank = raster.inVerticalBlank;
                    observation.rasterQueryStartUs = raster.queryStartUs;
                    observation.rasterQueryEndUs = raster.queryEndUs;
                }
                feedback.flipProtectionQueryEndUs = LiGetMicroseconds();
                return observation;
            }, [] { return LiGetMicroseconds(); });
        feedback.flipProtectionLatched = !request.latchedPresentation && latched;
        feedback.nativePresentParametersValid = true;
        feedback.nativePresentSyncInterval = latched ? 1 : 0;
        feedback.nativePresentFlags = latched ? 0 : 0x200;
        const auto submitted = FakeVrrFramePresenter::presentAdaptive(request);
        feedback.presented = submitted.presented;
        feedback.cancelled = submitted.cancelled;
        feedback.submissionTimeValid = submitted.submissionTimeValid;
        feedback.submissionTimeUs = submitted.submissionTimeUs;
        feedback.nativePresentResultValid = true;
        feedback.nativePresentTimingValid = request.collectDiagnostics ||
            feedback.nativeRasterBeforePresent.queryResultValid;
        if (feedback.nativePresentTimingValid) {
            feedback.nativePresentStartUs = submitted.submissionTimeUs;
            feedback.nativePresentEndUs = LiGetMicroseconds();
        }
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = ++m_Id;
        feedback.submissionIdQueryResultValid = true;
        // No post-Present display observation is supplied by this fixture.
        feedback.frameStatsQueryResultValid = true;
        feedback.frameStatsQueryResult = -2147467259LL;
        return feedback;
    }
private:
    uint64_t m_Id = 0;
};

// Model both D3D11 fence placements using the same trace contract. Advancing
// the test clock makes a long render deterministic without relying on an OS
// sleep to cross the target. The prepared image owns its rendered output;
// successful early completion therefore permits release of the decoder input.
class D3D11ReadinessPresenter : public FakeVrrFramePresenter {
public:
    D3D11ReadinessPresenter(FrozenTestClock& clock,
                           TrackedFrameLifetime& lifetime,
                           bool completeDuringPreparation,
                           uint64_t gpuWorkUs, bool enqueueBeforeReady) :
        m_Clock(clock), m_Lifetime(lifetime),
        m_CompleteDuringPreparation(completeDuringPreparation),
        m_GpuWorkUs(gpuWorkUs), m_EnqueueBeforeReady(enqueueBeforeReady)
    {
        if (m_EnqueueBeforeReady) setCanLatch(true);
    }

    bool alwaysSynchronizesAdaptivePresent() const override { return m_EnqueueBeforeReady; }
    bool supportsScheduledPresentation() const override { return m_EnqueueBeforeReady; }

    VrrPrepareResult prepareFrame(AVFrame* frame, uint64_t boundary) override
    {
        auto result = FakeVrrFramePresenter::prepareFrame(frame, boundary);
        const uint64_t markerUs = LiGetMicroseconds();
        m_Readiness = {};
        m_Readiness.gpuReadyAttempted = true;
        m_Readiness.gpuReadySignalResultValid = true;
        m_Readiness.gpuReadySetEventResultValid = true;
        m_Readiness.gpuReadySignalStartUs = markerUs;
        m_Readiness.gpuReadySignalEndUs = markerUs;
        m_Readiness.gpuReadyFlushStartUs = markerUs;
        m_Readiness.gpuReadyFlushEndUs = markerUs;
        m_Readiness.gpuReadySetEventStartUs = markerUs;
        m_Readiness.gpuReadySetEventEndUs = markerUs;
        m_Readiness.gpuReadyPollStartUs = markerUs;
        m_Readiness.gpuReadyPollEndUs = markerUs;
        m_Readiness.gpuReadyFenceValue = 1;
        if (m_CompleteDuringPreparation) completeFence();
        result.feedback = m_Readiness;
        result.sourceFrameReusable = m_CompleteDuringPreparation;
        m_Clock.resume();
        return result;
    }

    VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override
    {
        sourceReleasedBeforePresent = m_Lifetime.releases.load() == 1;
        if (!m_CompleteDuringPreparation && !m_EnqueueBeforeReady) completeFence();
        auto feedback = FakeVrrFramePresenter::presentAdaptive(request);
        const auto submission = feedback;
        const uint64_t nativeEndUs = LiGetMicroseconds();
        if (m_EnqueueBeforeReady) completeFence();
        feedback = m_Readiness;
        feedback.presented = submission.presented;
        feedback.cancelled = submission.cancelled;
        feedback.submissionTimeValid = submission.submissionTimeValid;
        feedback.submissionTimeUs = submission.submissionTimeUs;
        feedback.nativeBackendValid = true;
        // Composition uses the same D3D11 fence but has a portable serial-ID
        // acceptance contract. This fixture has no real DXGI capability or
        // display-statistics queries and must not claim their evidence.
        feedback.nativeBackend = VrrNativePresentationBackend::Composition;
        feedback.nativePresentResultValid = true;
        feedback.nativePresentTimingValid = true;
        feedback.nativePresentStartUs = feedback.submissionTimeUs;
        feedback.nativePresentEndUs = nativeEndUs;
        feedback.nativeTargetValid = m_EnqueueBeforeReady;
        feedback.nativeTargetUs = m_EnqueueBeforeReady ? request.displayTargetUs : 0;
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = 1;
        return feedback;
    }

    std::atomic_bool sourceReleasedBeforePresent { false };

private:
    void completeFence()
    {
        const uint64_t waitStartUs = LiGetMicroseconds();
        m_Readiness.gpuReadyPollStartUs = waitStartUs;
        m_Readiness.gpuReadyPollEndUs = waitStartUs;
        m_Readiness.gpuReadyWaitStartUs = waitStartUs;
        if (g_FrozenTestClockUs.load()) m_Clock.advance(m_GpuWorkUs);
        else g_TestClockOffsetUs.fetch_add(static_cast<int64_t>(m_GpuWorkUs));
        m_Readiness.gpuReadyTimeUs = LiGetMicroseconds();
        m_Readiness.gpuReadyWaitResultValid = true;
        m_Readiness.gpuReadyTimingValid = true;
    }

    FrozenTestClock& m_Clock;
    TrackedFrameLifetime& m_Lifetime;
    const bool m_CompleteDuringPreparation;
    const uint64_t m_GpuWorkUs;
    const bool m_EnqueueBeforeReady;
    VrrPresentFeedback m_Readiness;
};

void testD3D11ReadinessBeforeTarget()
{
    for (const auto placement : {0, 1, 2}) {
        const bool completeInPrepare = placement == 1;
        const bool enqueueBeforeReady = placement == 2;
        for (const uint64_t gpuWorkUs : {uint64_t(1000), uint64_t(30000)}) {
            resetFakeClock();
            QTemporaryDir directory;
            const QString tracePath = directory.filePath("d3d11-readiness.vrrtrace");
            qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath));
            qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
            FrozenTestClock clock;
            TrackedFrameLifetime lifetime;
            D3D11ReadinessPresenter backend(clock, lifetime, completeInPrepare, gpuWorkUs,
                                           enqueueBeforeReady);
            PacerTelemetry telemetry;
            {
                VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
                expect(worker.start(), "D3D11 readiness fixture must start");
                worker.submit(frame(1, lifetime));
                expect(backend.waitForPresentCount(1),
                       "both early and late GPU completion must present their completed image");
                expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 1; }),
                       "D3D11 readiness telemetry must include the completed image");
                expect(backend.sourceReleasedBeforePresent.load() == completeInPrepare,
                       "only verified prepare-time completion may release the decoder surface before Present");
            }
            expect(lifetime.releases == 1,
                   "both fence placements must release the decoder input exactly once");
            const auto lines = readExpandedTrace(tracePath).split('\n');
            const auto columns = lines.value(0).split(',');
            const auto fields = lines.value(1).split(',');
            const auto value = [&](const char* name) {
                return fields.value(columns.indexOf(name)).toULongLong();
            };
            expect(fields.size() == columns.size() && value("presented") == 1 &&
                       value("gpu_ready_timing_valid") == 1 &&
                       value("gpu_ready_wait_result_valid") == 1 &&
                       value("gpu_ready_wait_result") == 0 &&
                       value("gpu_ready_wait_us") >= gpuWorkUs &&
                       value("scheduling_boundary_us") >= value("target_us"),
                   "successful GPU completion must retain readiness evidence and respect the cadence target");
            if (completeInPrepare) {
                expect(value("gpu_ready_time_us") <= value("prepare_end_us") &&
                           value("prepare_end_us") <= value("target_wait_entry_us") &&
                           value("gpu_ready_wait_start_us") < value("prepare_end_us"),
                       "the render fence must complete during preparation before the target hold begins");
                expect(gpuWorkUs == 1000 ?
                           value("gpu_ready_time_us") < value("target_us") :
                           (value("gpu_ready_time_us") > value("target_us") &&
                            value("target_deadline_already_elapsed") == 1),
                       "readiness must precede a reachable target and preserve an elapsed target when rendering is late");
                expect(telemetryStats(telemetry).vrrGpuReadyWaitUs == value("gpu_ready_wait_us"),
                       "prepare-time GPU service must be counted once even when final feedback repeats the completion");
            }
            else if (enqueueBeforeReady) {
                expect(value("native_target_us") == value("target_us") &&
                           value("submission_boundary_us") < value("target_us") &&
                           value("gpu_ready_wait_start_us") >= value("native_present_end_us"),
                       "Composition must enqueue the unchanged target before draining render work");
            }
            else {
                expect(value("gpu_ready_wait_start_us") >= value("prepare_end_us") &&
                           value("gpu_ready_wait_start_us") >= value("present_start_us"),
                       "historical deferred-fence traces must retain their distinct Present-time placement");
            }
            if (const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_D3D11_READINESS_TRACE")) {
                if (*exportPath) {
                    const QString destination = QString::fromLocal8Bit(exportPath) +
                        (enqueueBeforeReady ? ".queued" : completeInPrepare ? ".prepare" : ".deferred") +
                        (gpuWorkUs == 1000 ? ".ready.vrrtrace" : ".late.vrrtrace");
                    QFile::remove(destination);
                    expect(QFile::copy(tracePath, destination),
                           "both fence placements must export unchanged schema fixtures for exact replay");
                }
            }
            qputenv("MOONLIGHT_VRR_TRACE", "");
            qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
        }
    }
}

void testSynchronizedCompositionFeedback(bool scheduled)
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    expect(traceDirectory.isValid(), "composition feedback trace directory must exist");
    const QString tracePath = traceDirectory.filePath("composition-feedback.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath));
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    SynchronizedCompositionPresenter backend;
    backend.scheduled = scheduled;
    backend.setCanLatch(true);
    auto config = enabledConfig();
    config.streamRateHz = 116;
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime[24];
    {
        VrrPacingWorker worker(&backend, config, &telemetry);
        expect(worker.start(), "composition feedback worker must start");
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < 24; ++i) {
            const uint32_t ticks = uint32_t(uint64_t(i) * 90000 / 116);
            std::this_thread::sleep_until(start + std::chrono::microseconds(uint64_t(ticks) * 100 / 9));
            worker.submit(makeTrackedPacedFrame(i + 1, ticks, LiGetMicroseconds(), lifetime[i]));
            expect(backend.waitForPresentCount(size_t(i + 1)),
                   "composition fixture must submit each frame");
        }
        expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 24; }),
               "composition telemetry must include the final result");
    }
    const auto requests = backend.presentRequests();
    expect(requests.size() == 24 && std::all_of(requests.begin(), requests.end(),
        [](const VrrPresentRequest& request) { return request.latchedPresentation; }),
        "the worker must request native synchronization on every composition frame");
    const auto graph = telemetry.timingGraphSnapshot().points;
    size_t displayIntervals = 0;
    for (size_t i = 0; i < graph.size(); ++i) {
        uint64_t interval;
        displayIntervals += Overlay::timingGraphInterval(graph, i, Overlay::TimingGraphLane::Display, interval);
    }
    expect(displayIntervals == 22,
           "delayed composition display events must populate the magenta lane for their own frames");
    const auto lines = readExpandedTrace(tracePath).split('\n');
    const auto columns = lines.value(0).split(',');
    const int capability = columns.indexOf("param_native_synchronized_presentation");
    expect(capability >= 0 && lines.value(1).split(',').value(capability) == "1",
           "exact replay must capture the presenter's constant synchronized mode");
    const int nearRefresh = columns.indexOf("param_scheduled_near_refresh");
    const int previous = columns.indexOf("previous_display_us");
    expect(nearRefresh >= 0 && previous >= 0 &&
           lines.value(1).split(',').value(nearRefresh) == (scheduled ? "1" : "0"),
           "the captured policy must distinguish scheduled composition");
    const bool observed = std::any_of(lines.begin() + 1, lines.end(), [previous](const QByteArray& line) {
        return line.split(',').value(previous).toULongLong() != 0;
    });
    expect(observed == scheduled, "only scheduled composition may peek the previous display event");
    const bool held = std::any_of(requests.begin(), requests.end(), [](const VrrPresentRequest& request) {
        return request.compositionWait.releaseUs != 0;
    });
    expect(held == scheduled, "matched early composition flips must qualify the scheduled hold");
    const auto exportName = scheduled ? "MOONLIGHT_VRR_TEST_EXPORT_NEAR_TRACE" :
                                        "MOONLIGHT_VRR_TEST_EXPORT_COMPOSITION_TRACE";
    if (const char* exportPath = SDL_getenv(exportName)) {
        if (*exportPath) expect(QFile::copy(tracePath, QString::fromLocal8Bit(exportPath)),
                              "composition feedback fixture must export for exact replay");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

void testDxgiConfirmedRefreshFeedback()
{
    for (int scenario = 0; scenario < 3; ++scenario) {
        resetFakeClock();
        const bool virtualizationDisabled = scenario != 0;
        const bool disjoint = scenario == 2;
        DelayedDxgiRefreshPresenter backend(virtualizationDisabled, disjoint ? 4 : 0);
        auto config = enabledConfig();
        config.streamRateHz = 116;
        PacerTelemetry telemetry;
        TrackedFrameLifetime lifetime[6];
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "DXGI refresh feedback worker must start");
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < 6; ++i) {
                const uint32_t ticks = uint32_t(uint64_t(i) * 90000 / 116);
                std::this_thread::sleep_until(start +
                    std::chrono::microseconds(uint64_t(ticks) * 100 / 9));
                worker.submit(makeTrackedPacedFrame(i + 1, ticks,
                    LiGetMicroseconds(), lifetime[i]));
                expect(backend.waitForPresentCount(size_t(i + 1)),
                       "DXGI refresh fixture must submit each frame");
            }
            expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 6; }),
                   "DXGI refresh telemetry must include the final result");
        }
        const auto graph = telemetry.timingGraphSnapshot().points;
        expect(graph.size() == 6, "DXGI refresh graph must retain every submitted frame");
        size_t confirmedFrames = 0, confirmedIntervals = 0;
        for (size_t i = 0; i < graph.size(); ++i) {
            const auto& point = graph[i];
            if (point.displayUs) {
                ++confirmedFrames;
                expect(point.displayKind == Overlay::TimingGraphDisplayKind::ConfirmedRefresh &&
                           point.displayUs == point.submissionUs + 1000,
                       "delayed DXGI refresh feedback must match its own earlier submission without becoming a display event");
            }
            uint64_t interval = 0;
            confirmedIntervals += Overlay::timingGraphInterval(
                graph, i, Overlay::TimingGraphLane::Display, interval);
        }
        expect(confirmedFrames == (virtualizationDisabled ? (disjoint ? 4 : 5) : 0) &&
                   confirmedIntervals == (virtualizationDisabled ? (disjoint ? 2 : 4) : 0),
               "only unvirtualized DXGI refresh evidence may populate the graph, with no join across disjoint statistics");
        const auto stats = telemetryStats(telemetry);
        expect(stats.vrrCadenceIntervals == 0 && stats.vrrCadenceHitches == 0,
               "confirmed DXGI refresh timing must not populate native display-event diagnostics");
        for (const auto& frameLifetime : lifetime)
            expect(frameLifetime.releases == 1,
                   "DXGI refresh feedback must release each source frame exactly once");
    }
}

void testDxgiGuardWithoutAlignmentTrace()
{
    resetFakeClock();
    // This fixture tests native guard evidence at an eligible source cadence.
    // Advance virtual time on clock samples so both producer and worker
    // scheduling are independent of host descheduling. Native probes still
    // freeze their own operation below through FrozenTestClock.
    g_SteppedTestClockUs.store(1000000);
    QTemporaryDir directory;
    expect(directory.isValid(), "DXGI guard trace directory must exist");
    const QString tracePath = directory.filePath("dxgi-guard.vrrtrace");
    const QByteArray previousTrace = qgetenv("MOONLIGHT_VRR_TRACE");
    const QByteArray previousDeep = qgetenv("MOONLIGHT_VRR_DEEP_TRACE");
    const QByteArray previousAlignment = qgetenv("MOONLIGHT_VRR_ALIGN");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath));
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
    qputenv("MOONLIGHT_VRR_ALIGN", "0");
    GuardOnlyDxgiPresenter backend;
    backend.setCanLatch(true);
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime[4];
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "DXGI guard trace worker must start");
        const uint64_t sourceStartUs = g_SteppedTestClockUs.load();
        for (int i = 0; i < 4; ++i) {
            const uint64_t sourceSlotUs = sourceStartUs + uint64_t(i) * 16667;
            expect(i == 0 || g_SteppedTestClockUs.load() <= sourceSlotUs,
                   "native guard fixture must complete before its next source slot");
            if (i != 0) g_SteppedTestClockUs.store(sourceSlotUs);
            worker.submit(frame(i + 1, lifetime[i]));
            expect(backend.waitForPresentCount(size_t(i + 1)),
                   "DXGI guard fixture must present every frame");
            expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == uint64_t(i + 1); }),
                   "native guard fixture must finish each slot before advancing input time");
        }
        expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 4; }),
               "DXGI guard telemetry must contain the final result");
    }
    g_SteppedTestClockUs.store(0);
    const auto expanded = readExpandedTrace(tracePath);
    const auto lines = expanded.split('\n');
    const auto columns = lines.value(0).split(',');
    int rows = 0;
    for (int i = 1; i < lines.size(); ++i) {
        if (lines[i].isEmpty() || lines[i].startsWith("#vrr_trace_footer,")) continue;
        const auto fields = lines[i].split(',');
        const auto value = [&](const char* name) {
            return fields.value(columns.indexOf(name)).toULongLong();
        };
        ++rows;
        expect(fields.size() == columns.size() && value("trace_schema") == 6 &&
                   value("native_raster_sampling_requested") == 0 &&
                   value("native_raster_after_query_result_valid") == 0 &&
                   value("latch_valid") == 0 && value("latch_time_kind") == 0,
               "guard-only trace must retain schema 6 without alignment, after probes, or fabricated display events");
        const bool adaptive = rows == 2;
        expect(value("native_present_sync_interval") == (adaptive ? 0 : 1) &&
                   value("native_present_flags") == (adaptive ? 0x200 : 0) &&
                   value("flip_protection_latched") == (adaptive ? 0 : 1),
               "unknown, active, and failed guard evidence must synchronize while a fresh blank remains adaptive");
        if (rows > 1) {
            expect(value("native_raster_before_query_result_valid") == 1 &&
                       value("native_present_timing_valid") == 1 &&
                       value("flip_protection_checked") == 1 &&
                       value("flip_protection_pending") == 0 &&
                       value("flip_protection_query_start_us") <= value("native_raster_before_query_start_us") &&
                       value("native_raster_before_query_start_us") <= value("native_raster_before_query_end_us") &&
                       value("native_raster_before_query_end_us") <= value("flip_protection_query_end_us") &&
                       value("flip_protection_query_end_us") <= value("native_present_start_us"),
                   "before-only guard evidence must retain native timing and its enclosing decision bracket");
        }
    }
    expect(rows == 4, "DXGI guard trace must contain every controller decision");
    expect(telemetryStats(telemetry).vrrCadenceIntervals == 0,
           "guard raster timing must not populate native display-event cadence");
    for (const auto& frameLifetime : lifetime)
        expect(frameLifetime.releases == 1, "DXGI guard fixture must release each source once");
    if (const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_GUARD_TRACE")) {
        if (*exportPath) {
            QFile exported(QString::fromLocal8Bit(exportPath));
            expect(exported.open(QIODevice::WriteOnly) &&
                       exported.write(expanded) == expanded.size(),
                   "guard-only trace must export complete CSV replay input");
        }
    }
    qputenv("MOONLIGHT_VRR_TRACE", previousTrace);
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", previousDeep);
    qputenv("MOONLIGHT_VRR_ALIGN", previousAlignment);
}

void testMetalPresentationFeedback()
{
    for (uint64_t uncertaintyUs : {uint64_t(250), uint64_t(501)}) {
        resetFakeClock();
        QTemporaryDir traceDirectory;
        expect(traceDirectory.isValid(), "Metal feedback trace directory must exist");
        const QString tracePath = traceDirectory.filePath("metal-feedback.vrrtrace");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath));
        qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");

        MetalFeedbackPresenter backend;
        backend.uncertaintyUs = uncertaintyUs;
        // Force the shared controller to request protected slots near refresh,
        // then return to wider source spacing. Metal's native mode is constant.
        backend.setCanLatch(true);
        auto config = enabledConfig();
        config.streamRateHz = 120;
        PacerTelemetry telemetry;
        TrackedFrameLifetime lifetime[40];
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "Metal feedback worker must start");
            const auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < 40; ++i) {
                const int ticks = i < 24 ? i * 750 : 24 * 750 + (i - 24) * 1500;
                std::this_thread::sleep_until(start + std::chrono::microseconds(int64_t(ticks) * 100 / 9));
                worker.submit(makeTrackedPacedFrame(i + 1, uint32_t(ticks),
                                                   LiGetMicroseconds(), lifetime[i]));
                expect(backend.waitForPresentCount(size_t(i + 1)),
                       "Metal feedback fixture must submit each frame");
            }
            expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == 40; }),
                   "Metal feedback telemetry must include the final result");
        }

        const auto requests = backend.presentRequests();
        bool hadLatchedRequest = false;
        bool returnedToAdaptive = false;
        for (const auto& request : requests) {
            hadLatchedRequest |= request.latchedPresentation;
            returnedToAdaptive |= hadLatchedRequest && !request.latchedPresentation;
        }
        expect(hadLatchedRequest && returnedToAdaptive,
               "Metal feedback fixture must cross requested latch modes");
        expect(uncertaintyUs <= 500 ? telemetryStats(telemetry).vrrCadenceIntervals > 15 :
                                    telemetryStats(telemetry).vrrCadenceIntervals == 0,
               "only matched Metal display events with bounded clock uncertainty may count native cadence");

        const auto expanded = readExpandedTrace(tracePath);
        const auto lines = expanded.split('\n');
        const auto columns = lines.value(0).split(',');
        uint64_t rows = 0, samples = 0;
        for (int i = 1; i < lines.size(); ++i) {
            if (lines[i].isEmpty() || lines[i].startsWith("#vrr_trace_footer,")) continue;
            const auto fields = lines[i].split(',');
            const auto field = [&](const char* name) { return fields.value(columns.indexOf(name)).toULongLong(); };
            ++rows;
            expect(fields.size() == columns.size() &&
                       field("native_backend_valid") == 1 && field("native_backend") == 4 &&
                       field("native_present_result_valid") == 1 && field("native_present_result") == 0 &&
                       field("submission_id_valid") == 1 && field("submission_id") == rows &&
                       field("native_present_parameters_valid") == 0 && field("native_vrr_state_valid") == 0 &&
                       field("submission_id_query_result_valid") == 0 && field("frame_stats_query_result_valid") == 0 &&
                       field("latch_raw_sync_qpc_valid") == 0 && field("latch_qpc_correlation_valid") == 0 &&
                       field("gpu_ready_timing_valid") == 1 && field("gpu_ready_wait_result_valid") == 1 &&
                       field("gpu_ready_wait_result") == 0 &&
                       field("gpu_ready_signal_result_valid") == 0 && field("gpu_ready_set_event_result_valid") == 0 &&
                       field("gpu_ready_fence_value") == 0 &&
                       field("gpu_ready_completion_lower_bound_us") == field("gpu_ready_poll_start_us") &&
                       field("gpu_ready_completion_upper_bound_us") == field("gpu_ready_time_us"),
                   "Metal trace must retain serial IDs and native acceptance without fabricating DXGI evidence");
            if (rows > 1) {
                ++samples;
                expect(field("latch_valid") == 1 && field("latch_time_kind") == 2 &&
                           field("latch_submission_id") == rows - 1 &&
                           field("presentation_uncertainty_us") == uncertaintyUs,
                       "Metal trace must preserve delayed display-event identity and clock uncertainty");
            }
        }
        expect(rows == 40 && samples == 39, "Metal fixture must retain every frame and delayed display event");
        for (const auto& frameLifetime : lifetime)
            expect(frameLifetime.releases == 1, "Metal feedback must preserve source-frame ownership");

        if (uncertaintyUs == 250) {
            const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_METAL_TRACE");
            if (exportPath && exportPath[0]) {
                QFile exported(QString::fromLocal8Bit(exportPath));
                expect(exported.open(QIODevice::WriteOnly) && exported.write(expanded) == expanded.size(),
                       "Metal feedback fixture must export complete replay input");
            }
        }
        qputenv("MOONLIGHT_VRR_TRACE", "");
        qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
    }
}

void testMetalFailedPreparationFeedback()
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    const QString tracePath = traceDirectory.filePath("metal-preparation-failed.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath));
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    MetalFeedbackPresenter backend;
    backend.failPreparation = true;
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime;
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "failed Metal preparation worker must start");
        worker.submit(frame(1, lifetime));
        expect(backend.waitForCancelCount(1), "failed Metal preparation must release its drawable");
    }
    const auto expanded = readExpandedTrace(tracePath);
    const auto lines = expanded.split('\n');
    const auto columns = lines.value(0).split(',');
    const auto fields = lines.value(1).split(',');
    const auto value = [&](const char* name) { return fields.value(columns.indexOf(name)).toULongLong(); };
    expect(fields.value(columns.indexOf("disposition")) == "preparation_failed" &&
               value("native_backend_valid") == 0 && value("native_present_result_valid") == 0 &&
               value("submission_id_valid") == 0 && value("cancelled") == 1 && value("presented") == 0 &&
               value("gpu_ready_attempted") == 1 && value("gpu_ready_wait_result_valid") == 1 &&
               value("gpu_ready_wait_result") == 2 && value("gpu_ready_timing_valid") == 0 &&
               value("gpu_ready_poll_end_us") >= value("gpu_ready_poll_start_us") &&
               value("gpu_ready_signal_result_valid") == 0 && value("gpu_ready_set_event_result_valid") == 0,
           "failed Metal preparation must preserve GPU failure while retaining no native Present evidence");
    expect(lifetime.releases == 1, "failed Metal preparation must free its input once");
    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_METAL_TRACE");
    if (exportPath && exportPath[0]) {
        QFile exported(QString::fromLocal8Bit(exportPath) + QStringLiteral(".failed"));
        expect(exported.open(QIODevice::WriteOnly) && exported.write(expanded) == expanded.size(),
               "failed Metal preparation fixture must export complete replay input");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

void testReconnectPreservesCompletedTraces()
{
    resetFakeClock();
    QTemporaryDir directory;
    expect(directory.isValid(), "reconnect trace directory must exist");
    const QString tracePath = directory.filePath("capture.vrrtrace");
    qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath).constData());
    QByteArray previous;
    for (int connection = 1; connection <= 3; ++connection) {
        FakeVrrFramePresenter backend;
        TrackedFrameLifetime lifetime;
        {
            VrrPacingWorker worker(&backend, enabledConfig(), nullptr);
            expect(worker.start(), "reconnected worker must start");
            worker.submit(frame(connection, lifetime));
            expect(backend.waitForPresentCount(1), "reconnected stream must present");
        }
        if (connection > 1) {
            expect(readExpandedTrace(directory.filePath(
                       QStringLiteral("capture-connection-%1.vrrtrace").arg(connection - 1))) == previous,
                   "reconnect must preserve the previous complete trace unchanged");
        }
        const QByteArray current = readExpandedTrace(tracePath);
        expect(current.contains("clean_shutdown=1,arrival_sequence_allocated=1"),
               "canonical trace path must contain the latest complete connection");
        expect(current != previous, "new connection must write its own frame data");
        previous = current;
    }
    expect(!readExpandedTrace(directory.filePath("capture-connection-1.vrrtrace")).isEmpty(),
           "third connection must retain the first archived capture");
    qputenv("MOONLIGHT_VRR_TRACE", "");
}

void testDeepTraceRequestsNativeObservationsWithoutChangingMode(bool cacheStartupReserve)
{
    resetFakeClock();
    QTemporaryDir traceDirectory;
    expect(traceDirectory.isValid(),
           "deep diagnostics test must create a temporary directory");
    const QString tracePath = traceDirectory.filePath("vrr-deep-trace.vrrtrace");
    const QByteArray tracePathBytes = QFile::encodeName(tracePath);
    // Match the Settings checkbox: update the process environment after SDL
    // initialized, without relying on SDL2-compat's cached environment copy.
    SDL_setenv("MOONLIGHT_VRR_TRACE", "", 1);
    SDL_setenv("MOONLIGHT_VRR_DEEP_TRACE", "0", 1);
    expect(qputenv("MOONLIGHT_VRR_TRACE", tracePathBytes), "checkbox trace path must be set");
    expect(qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1"), "checkbox deep tracing must be set");
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime first;

    auto cachedConfig = enabledConfig();
    // Exercise a combination that cannot be reconstructed from a preset name.
    cachedConfig.timingOptions = {750, 9725, 30, 1500};
    cachedConfig.calibrationPath = traceDirectory.filePath("profile.json").toStdString();
    cachedConfig.calibrationKey = "replay-test";
    cachedConfig.cacheStartupReserve = cacheStartupReserve;
    Vrr13::Reserve cachedHistory(20);
    for (int i = 0; i < 256; ++i)
        cachedHistory.observe(4000000, 8000000, Vrr13::Reserve::Second + int64_t(i) * 16667000);
    const auto resolvedConfig = vrrProductionSessionConfig(cachedConfig);
    const auto resolvedPolicy = vrrTimingParametersForSession(resolvedConfig,
        backend.canLatchAdaptivePresent() && backend.alwaysSynchronizesAdaptivePresent(),
        backend.canLatchAdaptivePresent() && backend.alwaysSynchronizesAdaptivePresent() && backend.supportsScheduledPresentation());
    const auto cacheKey = Vrr13::calibrationKey(QStringLiteral("replay-test"),
        QByteArray::fromStdString(vrrCalibrationPolicy(resolvedPolicy)),
        backend.canLatchAdaptivePresent(), resolvedConfig.allowTearing);
    expect(Vrr13::saveProfile(QString::fromStdString(cachedConfig.calibrationPath),
                             cacheKey, cachedHistory), "test calibration must save");
    constexpr uint64_t startupSeedUs = 8000;
    expect(Vrr13::saveStartDelay(traceDirectory.filePath("vrr-start-delay.json"),
                                cacheKey, startupSeedUs),
           "warm startup fixture must save its settled delay seed");
    {
        VrrPacingWorker worker(&backend, cachedConfig, &telemetry);
        expect(worker.start(), "worker must start for deep diagnostics testing");
        auto input = frame(1, first);
        input.setLostPackets(12);
        worker.submit(std::move(input));
        expect(backend.waitForPresentCount(1),
               "deep diagnostics must not suppress presentation");
    }

    const std::vector<VrrPresentRequest> requests = backend.presentRequests();
    expect(requests.size() == 1 && requests[0].collectDiagnostics,
           "deep trace must request adjacent native observations");
    expect(requests.size() == 1 && !requests[0].latchedPresentation,
           "deep trace must not change the controller presentation mode");

    const QByteArray expandedTrace = readExpandedTrace(tracePath);
    const QList<QByteArray> lines = expandedTrace.split('\n');
    const QByteArray header = lines.value(0);
    const QByteArray row = lines.value(1);
    const QList<QByteArray> columns = header.split(',');
    const QList<QByteArray> fields = row.split(',');
    expect(columns.size() == fields.size(), "diagnostic columns must align with every value");
    expect(fields.value(columns.indexOf("param_playout_delay_start_seed_valid")) ==
               (cacheStartupReserve ? "1" : "0") &&
           fields.value(columns.indexOf("param_playout_delay_start_seed_us")).toULongLong() ==
               (cacheStartupReserve ? startupSeedUs : 0),
           "the controller must use the saved startup reserve only when caching is enabled");
    expect(columns.contains("lost_packets") && fields.value(columns.indexOf("lost_packets")) == "12",
           "trace must preserve packet loss so replay can reproduce buffer eligibility");
    expect(columns.contains("decoder_output_us") &&
               fields.value(columns.indexOf("decoder_output_us")).toULongLong() > 0 &&
               fields.value(columns.indexOf("decoder_output_us")).toULongLong() ==
                   fields.value(columns.indexOf("decode_complete_us")).toULongLong(),
           "a frame without a blocking fence wait must keep decoder output as its readiness boundary");
    expect(fields.value(columns.indexOf("session_latency_mode")) ==
               QByteArray::number(cachedConfig.latencyMode) &&
               fields.value(columns.indexOf("calibration_loaded")) == "1" &&
               fields.value(columns.indexOf("initial_cached_samples")).toULongLong() >= 240 &&
               fields.value(columns.indexOf("history_version")) == "20" &&
               fields.value(columns.indexOf("history_state_valid")) == "1",
           "capture must identify the active preset and loaded calibration independently of native present results");
    expect(fields.value(columns.indexOf("param_playout_delay_maximum_period_per_mille")) == "750" &&
           fields.value(columns.indexOf("param_playout_on_time_target_per_million")) == "972500" &&
           fields.value(columns.indexOf("param_playout_readiness_window_us")) == "30000000" &&
           fields.value(columns.indexOf("param_playout_interval_tolerance_us")) == "1500",
           "capture must record the actual custom settings rather than the preset defaults");
    expect(columns.contains("presentation_uncertainty_us") &&
           fields.value(columns.indexOf("presentation_uncertainty_us")) == "0",
           "trace must preserve non-DXGI clock uncertainty, defaulting to zero for legacy presenters");
    std::vector<int64_t> profile;
    expect(columns.contains("original_target_us") &&
           decodeVrrPlayoutProfile(fields.value(columns.indexOf("playout_initial_profile")), profile),
           "capture must carry its original deadline and complete starting calibration");
    Vrr13::Reserve restored(20);
    expect(restored.loadProfile(profile) && restored.common() == 4000000 && restored.evidence() == 0,
           "captured calibration must restore prior history without inventing fresh successes");
    expect(fields.value(columns.indexOf("param_playout_prediction_only")) == "1" &&
               !columns.contains("param_playout_responsive_buffer") &&
               fields.value(columns.indexOf("param_smoothing_mode")).toULongLong() == VrrSmoothingWorkerCeilingBounded &&
               fields.value(columns.indexOf("param_playout_smoothing_own_movement")) == "1" &&
               fields.value(columns.indexOf("param_playout_native_hitch_adaptation")) == "0",
           "capture must identify production interval-quality adaptation for exact replay");
    expect(header.contains("frame_receive_us") &&
               header.contains("frame_reassembled_us") &&
               header.contains("decode_submit_us") &&
               header.contains("native_present_call_us") &&
               header.contains("presenter_submission_time_valid") &&
               header.contains("presenter_submission_time_us") &&
               header.contains("presenter_submission_time_used") &&
               header.contains("gpu_ready_attempted") &&
               header.contains("gpu_ready_signal_result_valid") &&
               header.contains("gpu_ready_signal_result") &&
               header.contains("gpu_ready_set_event_result_valid") &&
               header.contains("gpu_ready_set_event_result") &&
               header.contains("gpu_ready_wait_result_valid") &&
               header.contains("gpu_ready_wait_result") &&
               header.contains("gpu_ready_signal_start_us") &&
               header.contains("gpu_ready_signal_end_us") &&
               header.contains("gpu_ready_flush_start_us") &&
               header.contains("gpu_ready_flush_end_us") &&
               header.contains("gpu_ready_set_event_start_us") &&
               header.contains("gpu_ready_set_event_end_us") &&
               header.contains("gpu_ready_poll_start_us") &&
               header.contains("gpu_ready_poll_end_us") &&
               header.contains("gpu_ready_fence_value") &&
               header.contains("gpu_ready_poll_completed_value") &&
               header.contains("gpu_ready_completed_before_wait") &&
               header.contains("gpu_ready_completion_lower_bound_us") &&
               header.contains("gpu_ready_completion_upper_bound_us") &&
               header.contains("gpu_ready_completion_uncertainty_us") &&
               header.contains("gpu_ready_wait_us") &&
               header.contains(
                   "native_display_signal_additional_info_raw") &&
               header.contains("tear_classification") &&
               header.contains("spacing_deficit_us") &&
               header.contains("spacing_guard_feedback_us") &&
               header.contains("spacing_corrected") &&
               header.contains("spacing_recheck_us") &&
               header.contains("spacing_corrected_floor_us") &&
               header.contains("submission_id_query_start_us") &&
               header.contains("submission_id_query_end_us") &&
               header.contains("frame_stats_query_start_us") &&
               header.contains("frame_stats_query_end_us") &&
               header.contains("completion_queue_depth") &&
               header.contains("latch_present_refresh_seq"),
           "deep trace must identify presenter, native, tear, spacing, queue, and renderer-readiness timing");
    expect(row.startsWith("6,"),
           "new captures must use parameterized trace schema 6");
    expect(!row.isEmpty() && header.count(',') == row.count(','),
           "deep trace rows must match the CSV schema");
    const int submissionBoundaryColumn =
        columns.indexOf("submission_boundary_us");
    const int presenterSubmissionValidColumn =
        columns.indexOf("presenter_submission_time_valid");
    const int presenterSubmissionTimeColumn =
        columns.indexOf("presenter_submission_time_us");
    const int presenterSubmissionUsedColumn =
        columns.indexOf("presenter_submission_time_used");
    expect(fields.size() == columns.size() &&
               submissionBoundaryColumn >= 0 &&
               presenterSubmissionValidColumn >= 0 &&
               presenterSubmissionTimeColumn >= 0 &&
               presenterSubmissionUsedColumn >= 0,
           "deep trace must retain a complete presenter submission-timing row");
    if (fields.size() == columns.size() &&
            submissionBoundaryColumn >= 0 &&
            presenterSubmissionValidColumn >= 0 &&
            presenterSubmissionTimeColumn >= 0 &&
            presenterSubmissionUsedColumn >= 0) {
        expect(fields[presenterSubmissionValidColumn] == "1" &&
                   fields[presenterSubmissionUsedColumn] == "1" &&
                   fields[presenterSubmissionTimeColumn] ==
                       fields[submissionBoundaryColumn],
               "worker submission boundary must preserve the presenter's exact native-call timestamp");
    }
    expect(expandedTrace.contains(
               "#vrr_trace_footer,format_version=2,clean_shutdown=1,"
               "arrival_sequence_allocated=1,rows_enqueued=1,"
               "rows_dropped=0,size_capped=0,write_failed=0,"
               "decoded_sha256="),
           "compressed traces must retain the clean-close accounting footer");
    QFile traceFile(tracePath);
    expect(traceFile.size() > 7 && traceFile.size() < expandedTrace.size(),
           "recommended traces must be chunk-compressed on disk");
    expect(traceFile.size() < 16384,
           "one deep trace row must remain compact");

    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_TRACE");
    if (exportPath != nullptr && exportPath[0] != '\0') {
        QFile::remove(QString::fromLocal8Bit(exportPath));
        expect(QFile::copy(tracePath, QString::fromLocal8Bit(exportPath)),
               "deep trace test must export its replay fixture when requested");
    }

    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

void testFixedReserveReplacementRequiresReadySuccessor()
{
    // Unverified, immediately proven, proven after a real wait, and proof
    // unavailable on reservation but acquired on the following worker loop.
    for (int readinessMode : {0, 1, 2, 3}) {
        const bool proven = readinessMode == 1 || readinessMode == 2;
        resetFakeClock();
        g_TestClockOffsetUs.store(1000000);
        QTemporaryDir directory;
        const auto path = directory.filePath("fixed-reserve-replacement.vrrtrace");
        const auto oldTrace = qgetenv("MOONLIGHT_VRR_TRACE");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(path));
        class Backend : public NativeScheduledPresenter {
        public:
            int readinessMode = 0;
            int currentFrame = 0;
            std::atomic_bool injected { false };
            std::mutex observationsMutex;
            std::map<int, unsigned> observations;
            VrrDecodeReadiness observeDecodeReadiness(AVFrame* image, uint64_t) override {
                const int number = int(reinterpret_cast<intptr_t>(image->opaque));
                std::lock_guard<std::mutex> lock(observationsMutex);
                const auto observation = ++observations[number];
                const uint64_t waitUs = readinessMode == 2 ? 400 : readinessMode == 3 ? 250 : 0;
                g_TestClockOffsetUs.fetch_add(int64_t(waitUs));
                return {waitUs, readinessMode == 1 || readinessMode == 2 ||
                    (readinessMode == 3 && observation > 1), true};
            }
            VrrPrepareResult prepareFrame(AVFrame* image, uint64_t boundary, const VrrPresentRequest& request) override {
                currentFrame = int(reinterpret_cast<intptr_t>(image->opaque));
                return FakeVrrFramePresenter::prepareFrame(image, boundary, request);
            }
            VrrPresentFeedback presentAdaptive(const VrrPresentRequest& request) override {
                if (currentFrame >= 64 && !injected.exchange(true)) {
                    const auto now = LiGetMicroseconds();
                    const auto late = request.displayTargetUs + 5000;
                    if (late > now) g_TestClockOffsetUs.fetch_add(int64_t(late - now));
                }
                return NativeScheduledPresenter::presentAdaptive(request);
            }
        } backend;
        backend.readinessMode = readinessMode;
        PacerTelemetry telemetry;
        std::array<TrackedFrameLifetime, 160> lifetimes;
        auto config = enabledConfig();
        config.smoothFrameTiming = true;
        config.absorbMicrostutter = true;
        config.streamRateHz = config.displayRefreshHz = 120;
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "fixed-reserve replacement worker starts");
            const auto origin = LiGetMicroseconds();
            for (int i = 0; i < 160; ++i) {
                const auto output = origin + uint64_t(i) * 8333;
                while (LiGetMicroseconds() < output) SDL_Delay(1);
                auto input = makeTrackedPacedFrame(i + 1, uint32_t(i * 750), output, lifetimes[i]);
                input.setDeliveryTimeline(output - 800, output - 600, output - 500);
                input.setDecoderOutputComplete(false);
                worker.submit(std::move(input));
            }
            expect(waitFor([&] {
                const auto s = telemetryStats(telemetry);
                return s.vrrPresentedFrames + s.vrrPacingDroppedFrames >= 160;
            }), "fixed-reserve replacement must keep making progress");
            expect(backend.injected.load(), "fixture establishes a measured late native acceptance");
        }
        unsigned replacements = 0, deferred = 0, retainedWaits = 0, presented = 0;
        const auto lines = readExpandedTrace(path).split('\n');
        const auto columns = lines.value(0).split(',');
        for (const auto column : {"disposition", "decode_sync_wait_us", "decode_complete_us",
                "dequeue_us", "decision_us", "trajectory_resync_dropped", "trajectory_successor_proof"})
            expect(columns.contains(column), "readiness contract requires its actual lifecycle trace columns");
        for (const auto& line : lines) {
            const auto row = line.split(',');
            if (row.size() != columns.size()) continue;
            const auto value = [&](const char* name) { return row.value(columns.indexOf(name)).toULongLong(); };
            if (row.value(columns.indexOf("disposition")) == "presented") {
                ++presented;
                if (readinessMode == 2) {
                    expect(value("decode_sync_wait_us") == 400,
                           "completed reservation wait must be charged once, not omitted or charged twice");
                    expect(value("decode_complete_us") >= value("dequeue_us") + 400 &&
                               value("decode_complete_us") <= value("decision_us"),
                           "reserved completion retains its actual observation inside this frame's lifecycle");
                }
                if (readinessMode == 3 && value("decode_sync_wait_us") == 500) ++retainedWaits;
            }
            if (row.value(columns.indexOf("trajectory_resync_dropped")) == "1") {
                ++replacements;
                expect(row.value(columns.indexOf("trajectory_successor_proof")) == "2",
                       "native replacement requires verified decode completion for its reserved successor");
            }
            deferred += row.value(columns.indexOf("trajectory_resync_deferred")) == "1";
        }
        std::fprintf(stderr, "fixed-reserve worker mode %d: replacements %u, deferred %u, retried waits %u, presented %u\n",
            readinessMode, replacements, deferred, retainedWaits, presented);
        expect(proven ? replacements > 0 : replacements == 0 && deferred > 0,
               "replace excessive full-rate phase only when a successor is proven ready");
        if (proven) {
            for (const auto& observation : backend.observations)
                expect(observation.second == 1, "reserved GPU readiness must be consumed once with its original timestamp");
        }
        if (readinessMode == 3)
            expect(retainedWaits > 0, "failed reservation wait and later successful wait must both remain visible");
        expect(presented > 100, "phase recovery must preserve presentation progress, including failed readiness proof");
        for (const auto& lifetime : lifetimes)
            expect(lifetime.releases == 1, "replacement, fallback and shutdown must release each frame exactly once");
        if (const auto exportRoot = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_FIXED_RESERVE_TRACE")) {
            const auto suffix = readinessMode == 0 ? "-unverified.vrrtrace" : readinessMode == 1 ? "-ready.vrrtrace" :
                readinessMode == 2 ? "-waited.vrrtrace" : "-retried.vrrtrace";
            const auto destination = QString::fromLocal8Bit(exportRoot) + suffix;
            QFile::remove(destination);
            expect(QFile::copy(path, destination), "replacement worker fixture exports for exact replay");
        }
        if (oldTrace.isNull()) qunsetenv("MOONLIGHT_VRR_TRACE"); else qputenv("MOONLIGHT_VRR_TRACE", oldTrace);
    }
}

void testTrajectoryReadySuccessorReservation() {
    resetFakeClock();
    g_TestClockOffsetUs.store(1000000); // Delivery stages precede first output without unsigned underflow.
    const auto oldAdaptive=qgetenv("MOONLIGHT_VRR_EXPERIMENTAL_ADAPTIVE_BUFFER");
    const auto oldBounded=qgetenv("MOONLIGHT_VRR_BOUNDED_CATCHUP");
    const auto oldTrace=qgetenv("MOONLIGHT_VRR_TRACE");
    const auto oldDeep=qgetenv("MOONLIGHT_VRR_DEEP_TRACE");
    qputenv("MOONLIGHT_VRR_EXPERIMENTAL_ADAPTIVE_BUFFER","1");qputenv("MOONLIGHT_VRR_BOUNDED_CATCHUP","1");qputenv("MOONLIGHT_VRR_DEEP_TRACE","1");
    QTemporaryDir directory;const auto path=directory.filePath("trajectory-reservation.vrrtrace");qputenv("MOONLIGHT_VRR_TRACE",QFile::encodeName(path));
    NativeScheduledPresenter backend;backend.lateAttempt=64;backend.lateExtraUs=1000;backend.blockDecodeFrame(65);
    PacerTelemetry telemetry;TrackedFrameLifetime life[66];
    auto config=enabledConfig();config.streamRateHz=120;config.displayRefreshHz=120;
    config.timingOptions.targetHundredths=9950;config.timingOptions.historySeconds=200;
    {
        VrrPacingWorker worker(&backend,config,&telemetry);expect(worker.start(),"trajectory reservation worker starts");
        const uint64_t sourceOrigin=LiGetMicroseconds();
        const auto input=[&](int i,uint64_t outputUs) {auto f=makeTrackedPacedFrame(i,uint32_t((i-1)*750),outputUs,life[i-1]);
            const auto hostProduction=sourceOrigin-20000+uint64_t(i-1)*8333;
            expect(hostProduction<=outputUs-600 && outputUs<=LiGetMicroseconds(),
                   "network bunching remains after sender production and completed output precedes observation");
            f.setDeliveryTimeline(outputUs-800,outputUs-600,outputUs-500);
            if(i==24) f.setLostPackets(1);
            if(i==64) f.setDecoderOutputComplete(false);
            return f;};
        for(int i=1;i<=64;++i) {
            const auto output=sourceOrigin+uint64_t(i-1)*8333;
            while(LiGetMicroseconds()<output) SDL_Delay(1);
            worker.submit(input(i,output));
            expect(backend.waitForPresentCount(i),"warmup establishes qualified accepted source cadence");
        }
        const auto bunchedOutput=LiGetMicroseconds();
        FrozenTestClock acceptedClock;
        worker.submit(input(65,bunchedOutput-200));expect(backend.waitForDecodeWaitCount(1),"active successor is held before scheduling to admit known-ready replacement");
        worker.submit(input(66,bunchedOutput-100));
        acceptedClock.resume(); // Preserve late anchor, permit waits, and never claim future output complete.
        backend.releaseDecode();
        expect(waitFor([&] {
            const auto stats = telemetryStats(telemetry);
            return stats.vrrPresentedFrames + stats.vrrPacingDroppedFrames == 66;
        }), "the bunched pair both reach a terminal disposition");
    }
    g_FrozenTestClockUs.store(0);
    const auto rows=readExpandedTrace(path).split('\n');const auto columns=rows.value(0).split(',');
    int dropped=0,presented=0;
    bool stalePredecessor=false, successorPresented=false;
    for(int i=1;i<rows.size();++i) {if(rows[i].isEmpty()||rows[i].startsWith("#"))continue;const auto f=rows[i].split(',');
        const bool drop=f.value(columns.indexOf("trajectory_resync_dropped"))=="1";
        if (drop) ++dropped;
        const auto disposition = f.value(columns.indexOf("disposition"));
        const int frame = f.value(columns.indexOf("frame")).toInt();
        if (frame == 65 && disposition == "stale") {
            stalePredecessor = f.value(columns.indexOf("completion_queue_depth")).toUInt() > 0;
        }
        if (frame == 66) successorPresented = disposition == "presented";
        presented += disposition == "presented";
    }
    const auto graph=telemetry.timingGraphSnapshot().points;
    size_t matched=0,eligible=0,ineligible=0;
    bool lossIneligible=false,unknownGpuEligible=false;
    for(const auto& point:graph) {
        bool found=false;
        for(int i=1;i<rows.size();++i) {
            if(rows[i].isEmpty()||rows[i].startsWith("#"))continue;
            const auto fields=rows[i].split(',');
            const auto u=[&](const char* n){return fields.value(columns.indexOf(n)).toULongLong();};
            if(fields.value(columns.indexOf("disposition"))!="presented" || u("submission_boundary_us")!=point.submissionUs)continue;
            found=true; ++matched;
            const bool expectedEligible=u("param_playout_input_percentile_enabled") && u("input_percentile_last_input_eligible") &&
                u("input_percentile_last_input_observation_us")==point.submissionUs;
            if(point.producerEligible!=expectedEligible) std::fprintf(stderr,"graph eligibility mismatch: frame=%s cpu=%llu eligible=%d expected=%d graphEnabled=%d lastObserved=%llu lastEligible=%llu\n",fields.value(columns.indexOf("frame")).constData(),(unsigned long long)point.submissionUs,point.producerEligible,expectedEligible,point.inputPercentileEnabled,(unsigned long long)u("input_percentile_last_input_observation_us"),(unsigned long long)u("input_percentile_last_input_eligible"));
            expect(point.producerEligible==expectedEligible,
                   "published producer eligibility belongs to the same CPU submission, including cold invalid input");
            expect(point.producerRequiredUs==fields.value(columns.indexOf("input_percentile_last_input_required_us")).toLongLong(),
                   "graph producer requirement copies the exact signed causal controller observation");
            expect(point.inputToleranceUs==u("param_playout_interval_tolerance_us"),
                   "worker graph copies the active VRR18 interval tolerance");
            expect(point.inputProbabilityPpm == 995000 && point.inputWindowUs == 200000000 &&
                       !point.inputPercentileEnabled,
                   "graph publishes the VRR18 timing target and custom history");
            expect(point.inputSamples==u("input_percentile_recent_eligible") && point.inputAbsorbed==u("input_percentile_recent_absorbed") &&
                point.inputMissed==u("input_percentile_recent_missed") && point.trajectoryCarryUs==u("trajectory_carry_us"),
                   "graph copies current-window causal outcomes and same-plan pacing carry");
            if(u("frame")==24) lossIneligible=!point.producerEligible && u("lost_packets")==1;
            if(u("frame")==64) unknownGpuEligible=!point.producerEligible && point.decoderReadyUs==0;
            eligible+=point.producerEligible; ineligible+=!point.producerEligible;
            break;
        }
        expect(found,"every graph point matches its own presented trace row rather than a predecessor observation");
    }
    expect(matched == size_t(presented) && eligible == 0 && ineligible == matched,
           "interval feedback does not report historical predictor eligibility");
    expect(lossIneligible && unknownGpuEligible,"worker preserves packet-loss identity and leaves unknown GPU readiness unverified");
    expect(dropped == 0 && successorPresented && presented + int(stalePredecessor) == 66,
           "bounded catch-up never drops for phase; only the stale predecessor may yield to its queued successor");
    for(const auto& lifetime:life) expect(lifetime.releases==1,"reservation and shutdown account every frame exactly once");
    if(const auto output=SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_TRAJECTORY_RESERVATION_TRACE")) {
        QFile::remove(QString::fromLocal8Bit(output));expect(QFile::copy(path,QString::fromLocal8Bit(output)),"reservation fixture exports for strict replay");
    }
    const auto restore=[](const char* n,const QByteArray& v){if(v.isNull())qunsetenv(n);else qputenv(n,v);};
    restore("MOONLIGHT_VRR_EXPERIMENTAL_ADAPTIVE_BUFFER",oldAdaptive);restore("MOONLIGHT_VRR_BOUNDED_CATCHUP",oldBounded);
    restore("MOONLIGHT_VRR_TRACE",oldTrace);restore("MOONLIGHT_VRR_DEEP_TRACE",oldDeep);
}

void testExperimentalInputPercentileActivationTrace()
{
    const QByteArray priorMode = qgetenv("MOONLIGHT_VRR_EXPERIMENTAL_ADAPTIVE_BUFFER");
    const QByteArray priorCatchup = qgetenv("MOONLIGHT_VRR_BOUNDED_CATCHUP");
    const QByteArray priorAccounting = qgetenv("MOONLIGHT_VRR_INPUT_ACCOUNTING");
    const QByteArray priorLegacy = qgetenv("MOONLIGHT_VRR_EXPERIMENTAL_INPUT_PERCENTILE");
    const QByteArray priorHistory = qgetenv("MOONLIGHT_VRR_INPUT_HISTORY_SECONDS");
    const QByteArray priorTrace = qgetenv("MOONLIGHT_VRR_TRACE");
    const QByteArray priorDeep = qgetenv("MOONLIGHT_VRR_DEEP_TRACE");
    // Retired policy switches must not disable today's production policy.
    qputenv("MOONLIGHT_VRR_EXPERIMENTAL_ADAPTIVE_BUFFER", "0");
    qputenv("MOONLIGHT_VRR_BOUNDED_CATCHUP", "0");
    qputenv("MOONLIGHT_VRR_INPUT_ACCOUNTING", "0");
    // The retired percentage switch must not override the profile target.
    qputenv("MOONLIGHT_VRR_EXPERIMENTAL_INPUT_PERCENTILE", "99.99");
    qputenv("MOONLIGHT_VRR_INPUT_HISTORY_SECONDS", "60");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    struct LogCapture { std::mutex mutex; std::vector<std::string> messages; } logs;
    SDL_LogOutputFunction previousOutput = nullptr;void* previousData = nullptr;
    SDL_LogGetOutputFunction(&previousOutput, &previousData);
    const auto previousPriority = SDL_LogGetPriority(SDL_LOG_CATEGORY_APPLICATION);
    SDL_LogSetPriority(SDL_LOG_CATEGORY_APPLICATION, SDL_LOG_PRIORITY_INFO);
    SDL_LogSetOutputFunction([](void* data, int, SDL_LogPriority, const char* message) {
        auto* capture = static_cast<LogCapture*>(data);
        std::lock_guard<std::mutex> lock(capture->mutex);
        capture->messages.emplace_back(message);
    }, &logs);
    struct Case { int mode, target, history; };
    const Case cases[] = {{0,0,0},{1,0,0},{2,0,0},{1,9900,10},{1,9950,200},{1,9999,300},{1,-1,1},{1,10000,999},{1,9500,120}};
    const bool expectedBoundedCatchup = true;
    for (size_t caseIndex=0;caseIndex<std::size(cases);++caseIndex) {
        resetFakeClock();
        // Delivery stages precede output even when setup takes <800 us.
        g_TestClockOffsetUs.store(1000000);
        QTemporaryDir directory;
        expect(directory.isValid(), "adaptive activation trace needs a temporary directory");
        const QString tracePath = directory.filePath("experimental-worker.vrrtrace");
        qputenv("MOONLIGHT_VRR_TRACE", QFile::encodeName(tracePath));
        { std::lock_guard<std::mutex> lock(logs.mutex);logs.messages.clear(); }
        FakeVrrFramePresenter backend;
        PacerTelemetry telemetry;
        TrackedFrameLifetime lifetime[3];
        auto config = enabledConfig();
        config.latencyMode = cases[caseIndex].mode;
        config.timingOptions.targetHundredths = cases[caseIndex].target;
        config.timingOptions.historySeconds = cases[caseIndex].history;
        if(caseIndex==4) config.timingOptions.toleranceUs=750; // Exact user99.50percent/200s/0.75ms fixture.
        const auto normalPolicy = vrrTimingParametersForSession(config);
        const auto effective = config.timingOptions.resolved(config.latencyMode);
        const auto expected = uint64_t(effective.targetHundredths)*100;
        const auto expectedWindow = uint64_t(effective.historySeconds)*1000000;
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "experimental adaptive worker must start");
            uint64_t sourceOriginUs = 0;
            for (int i = 0; i < 3; ++i) {
                if(caseIndex==4 && i>0) g_TestClockOffsetUs.fetch_add(40000);
                auto input = frame(i + 1, lifetime[i]);
                if (i == 0) sourceOriginUs = input.decoderOutputUs();
                input.setDeliveryTimeline(input.decoderOutputUs()-800,input.decoderOutputUs()-600,input.decoderOutputUs()-500);
                if(caseIndex==4 && i==1) input.setDeliveryTimeline(input.decoderOutputUs()-1000,input.decoderOutputUs()-500,input.decoderOutputUs()-200);
                if (caseIndex == 4 && i == 2) {
                    // Network follows the known 60 FPS source slot; decode
                    // is late. An offset from current output accidentally
                    // made network late too when worker waits grew longer.
                    const uint64_t sourceSlotUs = sourceOriginUs + uint64_t(i) * 1000000 / 60;
                    expect(sourceSlotUs <= input.decoderOutputUs() - 200,
                           "decode-only fixture must preserve causal delivery ordering");
                    input.setDeliveryTimeline(sourceSlotUs - 800, sourceSlotUs - 600,
                                              input.decoderOutputUs() - 200);
                }
                worker.submit(std::move(input));
                expect(backend.waitForPresentCount(size_t(i + 1)),
                       "adaptive activation fixture must present each input");
                expect(waitFor([&] { return telemetryStats(telemetry).vrrPresentedFrames == uint64_t(i + 1); }),
                       "adaptive activation fixture must complete each input");
            }
        }
        bool loggedTarget = false;
        const std::string expectedText = QString::number(expected/10000.0, 'f', 2).toStdString();
        { std::lock_guard<std::mutex> lock(logs.mutex);
          for (const auto& message : logs.messages) {
              if (message.find("Adaptive buffer") != std::string::npos && message.find(expectedText) != std::string::npos &&
                  message.find(std::to_string(effective.historySeconds) + " s history") != std::string::npos)
                  loggedTarget = true;
          }
        }
        expect(loggedTarget, "worker startup diagnostic must identify effective profile target and history");
        const auto lines = readExpandedTrace(tracePath).split('\n');
        const auto columns = lines.value(0).split(',');
        int rows = 0;
        for (int i = 1; i < lines.size(); ++i) {
            if (lines[i].isEmpty() || lines[i].startsWith("#")) continue;
            const auto fields = lines[i].split(',');
            ++rows;
            expect(fields.size() == columns.size() &&
                       fields.value(columns.indexOf("param_playout_vrr18_interval_feedback")).toULongLong() ==
                           Vrr18LatchedDirectGrowthBudget &&
                       fields.value(columns.indexOf("param_playout_input_percentile_enabled")) == "0" &&
                       fields.value(columns.indexOf("param_playout_on_time_target_per_million")).toULongLong() == expected &&
                       fields.value(columns.indexOf("param_playout_readiness_window_us")).toULongLong() == expectedWindow,
                   "worker trace must serialize adaptive probability and history from the effective profile");
            expect(columns.indexOf("param_bounded_catchup_enabled")>=0 &&
                       fields.value(columns.indexOf("param_bounded_catchup_enabled")).toULongLong()==uint64_t(expectedBoundedCatchup),
                   "worker trace captures production bounded catchup");
            expect(columns.indexOf("trajectory_target_us")>=0 && columns.indexOf("trajectory_resync_dropped")>=0 &&
                       columns.indexOf("trajectory_resync_deferred")>=0 &&
                       (!expectedBoundedCatchup || fields.value(columns.indexOf("trajectory_plans")).toULongLong()>0),
                   "worker trace carries planned recovery trajectory and actual resync lifecycle flags");
            expect(fields.value(columns.indexOf("param_playout_on_time_target_per_million")).toULongLong() ==
                       normalPolicy.playoutOnTimeTargetPerMillion,
                   "adaptive activation must preserve selected interval quality target diagnostics");
            expect(fields.value(columns.indexOf("param_playout_interval_tolerance_us")).toULongLong() ==
                       uint64_t(effective.toleranceUs),
                   "worker trace serializes the effective interval tolerance");
            expect(fields.value(columns.indexOf("input_percentile_probability_ppm")).toULongLong() == 0 &&
                       fields.value(columns.indexOf("input_percentile_window_us")).toULongLong() == 0,
                   "live traces keep the historical predictor inactive");
            expect(columns.indexOf("input_percentile_recent_eligible") >= 0 &&
                       columns.indexOf("input_percentile_recent_absorbed") >= 0 &&
                       columns.indexOf("input_percentile_recent_missed") >= 0 &&
                       fields.value(columns.indexOf("input_percentile_recent_eligible")).toULongLong() <=
                           fields.value(columns.indexOf("input_percentile_eligible")).toULongLong() &&
                       fields.value(columns.indexOf("input_percentile_recent_absorbed")).toULongLong() <=
                           fields.value(columns.indexOf("input_percentile_absorbed")).toULongLong() &&
                       fields.value(columns.indexOf("input_percentile_recent_missed")).toULongLong() <=
                           fields.value(columns.indexOf("input_percentile_missed")).toULongLong(),
                   "trace distinguishes bounded history outcomes from cumulative input outcomes");
            expect(columns.indexOf("input_percentile_last_input_eligible") >= 0 &&
                       columns.indexOf("input_percentile_last_input_required_us") >= 0 &&
                       columns.indexOf("input_percentile_last_input_observation_us") >= 0 &&
                       columns.indexOf("input_percentile_growth_blocked") >= 0 &&
                       fields.value(columns.indexOf("input_percentile_last_input_observation_us")).toULongLong() == 0,
                   "schema-6 predictor diagnostics remain inactive under interval feedback");
            if(caseIndex==4 && rows>=2) {
                const bool network=fields.value(columns.indexOf("input_network_buffer_miss"))=="1";
                const bool decode=fields.value(columns.indexOf("input_decode_buffer_miss"))=="1";
                const auto missAt=fields.value(columns.indexOf("input_buffer_miss_observation_us")).toULongLong();
                expect(rows==2 ? network&&decode : !network&&decode,
                       "real worker forwards causal network-plus-decode and decode-only buffer-line events");
                expect(missAt>0, "worker stage event retains its causal observation time");
            }
            expect(columns.indexOf("input_network_buffer_miss") >= 0 &&
                       columns.indexOf("input_decode_buffer_miss") >= 0 &&
                       columns.indexOf("input_buffer_miss_observation_us") >= 0 &&
                       columns.indexOf("input_percentile_last_buffer_miss_us") >= 0 &&
                       columns.indexOf("input_percentile_last_network_miss_us") >= 0 &&
                       columns.indexOf("input_percentile_last_decoder_miss_us") >= 0 &&
                       columns.indexOf("input_percentile_network_misses") >= 0 &&
                       columns.indexOf("input_percentile_decoder_misses") >= 0,
                   "worker trace exposes independent network/decode buffer-line diagnostics");
            expect(columns.indexOf("input_percentile_release_samples") >= 0 &&
                       columns.indexOf("input_percentile_release_misses") >= 0 &&
                       columns.indexOf("input_percentile_effective_fall_rate_us_per_second") >= 0 &&
                       fields.value(columns.indexOf("input_percentile_release_misses")).toULongLong() <=
                           fields.value(columns.indexOf("input_percentile_release_samples")).toULongLong() &&
                       fields.value(columns.indexOf("input_percentile_effective_fall_rate_us_per_second")).toULongLong() <= 1000 &&
                       columns.indexOf("input_percentile_release_factor_ppm") < 0 &&
                       columns.indexOf("input_percentile_hold_until_us") < 0,
                   "trace reports current release evidence without retired constant fields");
        }
        expect(rows == 3, "adaptive activation trace must retain all three worker outcomes");
        if (caseIndex==4) {
            if (const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_INPUT_PERCENTILE_TRACE")) {
                if (*exportPath) {
                    QFile::remove(QString::fromLocal8Bit(exportPath));
                    expect(QFile::copy(tracePath, QString::fromLocal8Bit(exportPath)),
                           "profile-based adaptive worker trace must export for exact replay");
                }
            }
        }
    }
    SDL_LogSetOutputFunction(previousOutput, previousData);
    SDL_LogSetPriority(SDL_LOG_CATEGORY_APPLICATION, previousPriority);
    const auto restore = [](const char* name, const QByteArray& value) {
        if (value.isNull()) qunsetenv(name);
        else qputenv(name, value);
    };
    restore("MOONLIGHT_VRR_EXPERIMENTAL_ADAPTIVE_BUFFER", priorMode);
    restore("MOONLIGHT_VRR_BOUNDED_CATCHUP", priorCatchup);
    restore("MOONLIGHT_VRR_INPUT_ACCOUNTING", priorAccounting);
    restore("MOONLIGHT_VRR_EXPERIMENTAL_INPUT_PERCENTILE", priorLegacy);
    restore("MOONLIGHT_VRR_INPUT_HISTORY_SECONDS", priorHistory);
    restore("MOONLIGHT_VRR_TRACE", priorTrace);
    restore("MOONLIGHT_VRR_DEEP_TRACE", priorDeep);
}

void testTraceCapturesAllowTearingWithoutChangingController()
{
    for (bool allowTearing : {true, false}) {
        resetFakeClock();
        QTemporaryDir directory;
        expect(directory.isValid(), "permission trace fixture needs a temporary directory");
        const QString tracePath = directory.filePath("vrr-permission.vrrtrace");
        const QByteArray tracePathBytes = QFile::encodeName(tracePath);
        qputenv("MOONLIGHT_VRR_TRACE", tracePathBytes.constData());
        qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
        FakeVrrFramePresenter backend;
        PacerTelemetry telemetry;
        TrackedFrameLifetime lifetime;
        auto config = enabledConfig();
        config.allowTearing = allowTearing;
        const auto parameters = vrrTimingParametersForSession(config);
        auto controlConfig = config;
        controlConfig.allowTearing = !allowTearing;
        const auto controlParameters = vrrTimingParametersForSession(controlConfig);
#define VRR_EXPECT_PERMISSION_INDEPENDENT_PARAMETER(type, jsonName, memberName, defaultValue) \
        expect(parameters.memberName == controlParameters.memberName, \
               "Allow tearing must leave controller parameter " #jsonName " unchanged");
        VRR_TIMING_PARAMETER_FIELDS(VRR_EXPECT_PERMISSION_INDEPENDENT_PARAMETER)
#undef VRR_EXPECT_PERMISSION_INDEPENDENT_PARAMETER
        {
            VrrPacingWorker worker(&backend, config, &telemetry);
            expect(worker.start(), "permission fixture worker must start");
            worker.submit(frame(1, lifetime));
            expect(backend.waitForPresentCount(1), "both permission arms must present");
        }
        const auto requests = backend.presentRequests();
        expect(requests.size() == 1 && !requests[0].latchedPresentation,
               "native permission must not manufacture a controller latch request");
        const QByteArray expanded = readExpandedTrace(tracePath);
        const auto lines = expanded.split('\n');
        const auto columns = lines.value(0).split(',');
        const auto fields = lines.value(1).split(',');
        expect(columns.size() == fields.size() &&
                   columns.indexOf("session_allow_tearing") == columns.indexOf("latency_test_phase") + 1 &&
                   columns.indexOf("buffer_cap_us") == columns.indexOf("session_allow_tearing") + 1,
               "appended diagnostics must preserve the schema-6 permission position and row alignment");
        expect(fields.value(columns.indexOf("session_allow_tearing")) ==
                   (allowTearing ? "1" : "0"),
               "trace must identify the snapshotted native permission arm");
        expect(fields.value(columns.indexOf("trace_schema")) == "6" &&
                   fields.value(columns.indexOf("latched_present")) == "0",
               "the off arm keeps the existing schema and recorded controller decision");
        if (!allowTearing) {
            const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_NO_TEAR_TRACE");
            if (exportPath && exportPath[0]) {
                QFile::remove(QString::fromLocal8Bit(exportPath));
                expect(QFile::copy(tracePath, QString::fromLocal8Bit(exportPath)),
                       "off-arm trace must export its exact replay fixture when requested");
            }
        }
        qputenv("MOONLIGHT_VRR_TRACE", "");
        qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
    }
}

void testTraceQueueConcurrency()
{
    Vrr13::TraceQueue<uint64_t, 4> bounded;
    for (uint64_t i = 0; i < 4; ++i) expect(bounded.push(uint64_t(i)), "trace queue must accept its capacity");
    expect(!bounded.push(99), "a full trace queue must reject immediately");
    for (uint64_t i = 0, value = 0; i < 4; ++i)
        expect(bounded.pop(value) && value == i, "trace queue must preserve order across wrap");
    uint64_t value = 0;
    expect(!bounded.pop(value), "an empty trace queue must reject immediately");
    struct Row { uint64_t producer = 0, sequence = 0, checksum = 0; };
    Vrr13::TraceQueue<Row, 1024> queue;
    constexpr unsigned producers = 3, rows = 20000;
    std::array<std::thread, producers> threads;
    for (unsigned p = 0; p < producers; ++p) {
        threads[p] = std::thread([&, p] {
            for (unsigned i = 0; i < rows; ++i) {
                Row row{p, i, (uint64_t(p) << 32) ^ i ^ 0xabcddcba};
                while (!queue.push(std::move(row))) std::this_thread::yield();
            }
        });
    }
    std::array<uint64_t, producers> next{};
    bool valid = true;
    for (unsigned i = 0; i < producers * rows;) {
        Row row;
        if (!queue.pop(row)) { std::this_thread::yield(); continue; }
        valid &= row.producer < producers;
        if (row.producer < producers) valid &= row.sequence == next[row.producer]++;
        valid &= row.checksum == ((row.producer << 32) ^ row.sequence ^ 0xabcddcba);
        ++i;
    }
    for (auto& thread : threads) thread.join();
    expect(valid, "concurrent trace producers must publish complete rows exactly once and in producer order");
}

void exportWarmHistoryReplayFixture()
{
    const char* exportPath = SDL_getenv("MOONLIGHT_VRR_TEST_EXPORT_WARM_TRACE");
    if (!exportPath || !exportPath[0]) return;
    resetFakeClock();
    qputenv("MOONLIGHT_VRR_TRACE", exportPath);
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "1");
    FakeVrrFramePresenter backend;
    PacerTelemetry telemetry;
    TrackedFrameLifetime lifetime[180];
    {
        VrrPacingWorker worker(&backend, enabledConfig(), &telemetry);
        expect(worker.start(), "warm-history replay worker must start");
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < 180; ++i) {
            std::this_thread::sleep_until(start + std::chrono::microseconds(int64_t(i) * 16667));
            if (i == 120) {
                expect(backend.waitForPresentCount(120), "feedback fixture must drain before its controlled stall");
                backend.blockPreparation();
            }
            auto paced = frame(i + 1, lifetime[i]);
            if (i == 120) paced.setLostPackets(12);
            worker.submit(std::move(paced));
            if (i == 120) {
                expect(backend.waitForPrepareCount(121), "feedback fixture must enter preparation before its controlled stall");
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                backend.releasePreparation();
            }
        }
        expect(backend.waitForPresentCount(180), "warm-history replay must drain every submitted frame");
    }
    qputenv("MOONLIGHT_VRR_TRACE", "");
    qputenv("MOONLIGHT_VRR_DEEP_TRACE", "0");
}

} // namespace

// VrrPacingWorker uses the common monotonic clock. The isolated test owns an
// equivalent steady-clock epoch so it needs no network or streaming runtime.
extern "C" uint64_t LiGetMicroseconds(void)
{
    const uint64_t frozenUs = g_FrozenTestClockUs.load();
    if (frozenUs != 0) return frozenUs;
    if (g_SteppedTestClockUs.load() != 0)
        return g_SteppedTestClockUs.fetch_add(100);
    const int64_t elapsedUs =
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - g_TestClockOrigin).count();
    return static_cast<uint64_t>(elapsedUs + g_TestClockOffsetUs.load());
}

void testReadinessWindow()
{
    auto windowStorage = std::make_unique<Vrr13::ReadinessWindow>();
    auto& window = *windowStorage;
    for (uint64_t late : {uint64_t(0), uint64_t(1000), uint64_t(2000), uint64_t(2001)})
        window.record(1000000, late, false);
    window.record(1000000, 0, true);
    auto result = window.snapshot();
    expect(result.samples == 5 && result.misses == 4 && result.over1ms == 2 &&
               result.over2ms == 1 && result.dropped == 1,
           "readiness must retain strict deadlines, separate severity, and count drops as misses");
    result = window.snapshot(0, true);
    expect(result.samples == 5 && result.misses == 2 && result.over1ms == 2 &&
               result.over2ms == 1 && result.dropped == 1,
           "thresholded readiness must tolerate through 1 ms and sparse 1-2 ms misses");
    auto prevalentSoftStorage = std::make_unique<Vrr13::ReadinessWindow>();
    auto& prevalentSoft = *prevalentSoftStorage;
    prevalentSoft.record(1000000, 1500, false);
    prevalentSoft.record(1000000, 1500, false);
    prevalentSoft.record(1000000, 0, false);
    result = prevalentSoft.snapshot(0, true);
    expect(result.samples == 3 && result.misses == 2,
           "1-2 ms readiness misses must count only when they exceed half the window");
    expect(window.snapshot(31000000).samples == 0,
           "the thirty-second outcome window must expire without another frame");
    window.record(32000000, 0, false);
    window.record(31999999, 0, false);
    result = window.snapshot();
    expect(result.samples == 2 && result.misses == 0 && result.atUs == 32000000,
           "old failures must expire and reversed producer lock order must preserve both outcomes");
}

void testReceiveDeadlineMath()
{
    namespace D = VrrReceiveDeadline;
    const uint64_t nowUs = 5000000000ULL; // beyond 32 bits of microseconds
    const uint64_t anchor = D::pack(0xFFFFFF00u, nowUs + 3000);
    expect(D::deadlineUs(anchor, 0xFFFFFF00u, nowUs) == nowUs + 3000,
           "the anchor frame's deadline must survive 32-bit packing");
    // 900 ticks later wraps the RTP counter: 900 / 90 kHz = 10 ms.
    expect(D::deadlineUs(anchor, 0xFFFFFF00u + 900u, nowUs) == nowUs + 13000,
           "a later frame must extrapolate at the RTP rate across wrap");
    expect(D::deadlineUs(anchor, 0xFFFFFF00u - 90u, nowUs) == nowUs + 2000,
           "an earlier frame must extrapolate backwards");
    expect(D::deadlineUs(anchor, 0xFFFFFF00u + 900000u, nowUs) == 0,
           "a frame from another source epoch must not use the anchor");
    expect(D::deadlineUs(0, 0xFFFFFF00u, nowUs) == 0,
           "no published anchor means no deadline");
    const uint64_t pastAnchor = D::pack(10, nowUs - 4000);
    expect(D::deadlineUs(pastAnchor, 10, nowUs) == nowUs - 4000,
           "a deadline already in the past must stay in the past");
    expect(D::pack(0, 0) != 0, "a published anchor must never read as unpublished");

    D::RecentDuration cost;
    expect(!cost.ready(), "reassembly cost must not be used before enough samples");
    for (uint64_t i = 0; i < D::RecentDuration::kWindow; i++) {
        cost.observe(1000, 1000 + 1000 + i * 10);
    }
    cost.observe(0, 5000);
    cost.observe(6000, 5000);
    expect(cost.ready(), "reassembly cost must become ready");
    const uint64_t p95 = cost.percentileUs();
    expect(p95 >= 2190 && p95 <= 2220,
           "reassembly cost must track a high percentile and ignore invalid samples");

    D::RecentDuration gpuCost;
    for (size_t i = 0; i < D::RecentDuration::kWindow; ++i) {
        gpuCost.observeGpuCompletion(1000, 1500, 1500);
    }
    expect(!gpuCost.ready(),
           "CPU decoder output alone must not qualify as GPU completion history");
    for (size_t i = 0; i < D::RecentDuration::kMinimumSamples; ++i) {
        gpuCost.observeGpuCompletion(1000, 1500, 5000);
    }
    expect(gpuCost.ready() && gpuCost.percentileUs() == 4000,
           "observed GPU completion must qualify the decode protection cost");
    for (size_t i = 0; i < D::RecentDuration::kWindow; ++i) {
        gpuCost.observeGpuCompletion(1000, 1500, 1500);
        gpuCost.observeGpuCompletion(1000, 1500, 1400);
    }
    expect(gpuCost.percentileUs() == 4000,
           "already-ready or invalid samples must not replace GPU cost with CPU submit cost");

    D::RecentDuration synchronousCost;
    for (size_t i = 0; i < D::RecentDuration::kMinimumSamples; ++i) {
        synchronousCost.observeGpuCompletion(1000, 5000, 5000, true);
    }
    expect(synchronousCost.ready() && synchronousCost.percentileUs() == 4000,
           "synchronous readback output is valid completion evidence");

    // Decode hold around the next Present: wait for the Present call, never
    // past the frame's own deadline or the safety bound.
    D::publishPresentWindow(nowUs - 500, nowUs + 1500);
    const uint64_t window = D::g_PresentWindow.load();
    const uint64_t roomy = D::pack(10, nowUs + 8000);
    const uint64_t tight = D::pack(10, nowUs + 1000);
    const auto held = D::decodeHold(window, roomy, 10, nowUs);
    expect(held.window == window && held.limitUs == nowUs + D::kMaximumDecodeHoldUs,
           "a decode inside the Present window must wait for the Present call");
    expect(!D::decodeHoldReleased(held, nowUs + 1000),
           "the hold must continue while the Present window is open");
    D::clearPresentWindow();
    expect(D::decodeHoldReleased(held, nowUs + 1000),
           "the Present call returning must release the hold at once");
    D::publishPresentWindow(nowUs + 7000, nowUs + 9500);
    expect(D::decodeHoldReleased(held, nowUs + 1000),
           "the next frame's window must not extend an earlier hold");
    D::publishPresentWindow(nowUs - 500, nowUs + 1500);
    expect(D::decodeHoldReleased(D::decodeHold(D::g_PresentWindow.load(), D::pack(10, nowUs + 3000), 10, nowUs),
                                 nowUs + 3000),
           "a hold must end at the frame's own deadline");
    D::clearPresentWindow();
    expect(D::decodeHold(window, tight, 10, nowUs).window == 0,
           "a hold must never be taken when the expected close misses the frame's deadline");
    expect(D::decodeHold(window, 0, 10, nowUs).window == 0,
           "without a known slot the decode must not be held");
    expect(D::decodeHold(window, roomy, 10, nowUs + 1600).window == 0 &&
               D::decodeHold(window, roomy, 10, nowUs - 600).window == 0,
           "a decode outside the window must go at once");
    expect(D::decodeHold(0, roomy, 10, nowUs).window == 0,
           "no published window means no hold");

    // The hold budget must leave room for preparation, not only decode:
    // a roomy reassembly deadline does not authorize a hold.
    D::publishPresentWindow(nowUs - 500, nowUs + 1500);
    D::publish(10, nowUs + 8000);
    D::publishHold(10, nowUs + 1000);
    expect(D::decodeHold(10, nowUs).window == 0,
           "a hold must use the decode-and-preparation bound, not the reassembly deadline");
    D::publishHold(10, nowUs + 8000);
    expect(D::decodeHold(10, nowUs).window != 0,
           "a hold within the decode-and-preparation bound is allowed");
    D::clear();
    expect(D::decodeHold(10, nowUs).window == 0,
           "clearing the deadlines also clears the hold bound");
    D::clearPresentWindow();
}

template<class Test>
void runNamed(const char* name, Test test)
{
    std::fprintf(stderr, "RUN: %s\n", name);
    std::fflush(stderr);
    test();
    std::fprintf(stderr, "DONE: %s\n", name);
    std::fflush(stderr);
}

// Each capture history owns a 2,560-sample ring. Keep the fixtures on
// the heap so the Vulkan cases can coexist on the Windows test stack.
void testDxgiCaptureTiming()
{
    static bool delayed;
    delayed = true;
    const auto clock = [](PCLOCK_SYNC_STATS stats) {
        stats->state = CLOCK_SYNC_STATE_SYNCED;
        stats->uncertaintyNs = 100000;
        return true;
    };
    const auto lookup = [](int frame, uint32_t rtp, uint64_t* capture) {
        if (rtp != uint32_t(frame * 750)) return FRAME_TIMING_NONE;
        *capture = uint64_t(frame) * 10000;
        return frame == 2 && delayed ? FRAME_TIMING_ESTIMATED : FRAME_TIMING_EXACT;
    };
    auto historyStorage = std::make_unique<CapturePresentationHistory>(nullptr, true);
    auto& history = *historyStorage;
    expect(history.enableSptp(VrrNativePresentationBackend::Dxgi, lookup, clock), "DXGI enables SPTP");
    VrrPresentFeedback f{};
    f.nativeBackendValid = true;
    f.nativeBackend = VrrNativePresentationBackend::Dxgi;
    const auto submit = [&](int frame, uint32_t id, uint64_t periodNs) {
        f.submissionIdValid = f.submissionTimeValid = f.presented = true;
        f.submissionId = id;
        f.submissionTimeUs = uint64_t(frame) * 10000 + 4000;
        f.captureFixedPeriodNs = periodNs;
        history.recordFeedback(f, 0, 0, f.submissionTimeUs + 2000, 0,
                               {frame, uint32_t(frame * 750), true});
        f.presented = false;
    };
    const auto report = [&](uint32_t id, uint64_t anchor, uint32_t present, uint32_t sync, uint64_t poll) {
        f.latchSampleValid = f.latchQpcCorrelationValid = true;
        f.latchRawSyncQpcFrequency = 10000000;
        f.latchTimeKind = Vrr13::PresentationTimeKind::RefreshReference;
        f.latchSubmissionId = id;
        f.latchTimeUs = anchor;
        f.latchPresentRefreshSequence = present;
        f.latchRefreshSequence = sync;
        f.captureDxgiObservedUs = poll;
    };

    // Both the present ID and the refresh counter wrap. The reported image
    // uses its own fixed period even though the next submission has none.
    submit(1, UINT32_MAX, 8333333);
    report(UINT32_MAX, 12000, 0, UINT32_MAX, 25000);
    submit(2, 0, 0);
    const auto first = history.sptpTotals(27000);
    expect(first.dxgiEstimateSamples == 1 && first.dxgiEstimateUs == 10333 && first.samples() == 1,
           "DXGI projects a delayed fixed-refresh ID rather than using raw QPC");

    report(0, 12000, 1, UINT32_MAX, 33000);
    submit(3, 1, 8333333);
    f.captureDxgiObservedUs = 39000;
    history.recordFeedback(f, 0, 0, 40000);
    expect(history.sptpTotals(41000).samples() == 1, "estimated capture must wait");
    delayed = false;
    const auto second = history.sptpTotals(60000);
    expect(second.dxgiRangeSamples == 1 && second.dxgiLowUs == 3859 && second.dxgiHighUs == 13141 &&
           second.samples() == 2, "VRR uses Present entry and first matching poll plus clock allowance");
    SptpLatencyTotals window{};
    window.add(second, first);
    expect(PerformanceStats::formatSptpLatency(window) ==
           "SPTP capture to display (DXGI): mean 3.85-13.15 ms (1 frame)\n",
           "window delta keeps outward-rounded DXGI bounds separate");

    report(1, 61000, 3, 2, 62000); // Projected refresh is after the poll.
    history.recordFeedback(f, 0, 0, 63000);
    expect(history.sptpTotals(64000).samples() == 2, "reject impossible DXGI projection");
    report(1, 43333, 1, 2, 65000);
    history.recordFeedback(f, 0, 0, 66000);
    const auto third = history.sptpTotals(67000);
    expect(third.dxgiEstimateSamples == 2 && third.dxgiEstimateUs == 15333 &&
           !third.displaySamples && !third.estimateSamples, "negative refresh distance is estimate only");
    window.add(third, second);
    expect(PerformanceStats::formatSptpLatency(window).find("display (DXGI est.): 5.00 ms") !=
           std::string::npos, "DXGI projection is labeled separately from Gamescope");

    f.latchSampleValid = false;
    submit(7, 2, 0);
    report(2, 80000, 3, 3, 82000);
    f.frameStatsDisjoint = true;
    history.recordFeedback(f, 0, 0, 83000);
    f.frameStatsDisjoint = false;
    history.recordFeedback(f, 0, 0, 84000);
    f.latchSampleValid = false;
    submit(9, 1, 0);
    report(1, 100000, 4, 4, 101000);
    f.latchQpcCorrelationValid = false;
    history.recordFeedback(f, 0, 0, 102000);
    report(1, 195000, 5, 5, 196000);
    history.recordFeedback(f, 0, 0, 197000);
    expect(history.sptpTotals(198000).samples() == 3,
           "disjoint history, invalid correlation and stale polls cannot contribute");
    f.latchSampleValid = false;
    submit(20, 2, 0);
    submit(21, 2, 0); // Stale GetLastPresentCount must not overwrite frame 20.
    report(2, 210000, 7, 7, 216000);
    history.recordFeedback(f, 0, 0, 217000);
    history.recordFeedback(f, 0, 0, 218000);
    const auto final = history.sptpTotals(219000);
    expect(final.dxgiRangeSamples == 2 && final.dxgiHighUs - third.dxgiHighUs == 16118,
           "repeated present IDs and reports count once against the original submission");
}

void testCompositionCaptureTiming()
{
    using Backend = VrrNativePresentationBackend;
    using Kind = Vrr13::PresentationTimeKind;
    static bool firstReady;
    firstReady = false;
    const auto clock = [](PCLOCK_SYNC_STATS stats) {
        stats->state = CLOCK_SYNC_STATE_SYNCED;
        return true;
    };
    const auto lookup = [](int frame, uint32_t rtp, uint64_t* us) {
        if (rtp != uint32_t(frame * 750) || (frame == 1 && !firstReady)) return FRAME_TIMING_NONE;
        *us = uint64_t(frame) * 10000;
        return FRAME_TIMING_EXACT;
    };
    // No legacy host clock is required for SPTP.
    auto historyStorage = std::make_unique<CapturePresentationHistory>(nullptr, true);
    auto& history = *historyStorage;
    expect(!history.enableSptp(Backend::Unknown, lookup, clock),
           "unsupported presenters leave SPTP disabled");
    expect(history.enableSptp(Backend::Composition, lookup, clock), "Composition enables SPTP");

    VrrPresentFeedback submit{};
    submit.nativeBackend = Backend::Composition;
    submit.nativeBackendValid = submit.presented = submit.submissionIdValid = submit.submissionTimeValid = true;
    const auto present = [&](int frame) {
        submit.submissionId = 100 + frame;
        submit.submissionTimeUs = frame * 10000 + 3000;
        history.recordFeedback(submit, 0, submit.submissionTimeUs - 1000,
                               submit.submissionTimeUs + 100, 0, {frame, uint32_t(frame * 750), true});
    };
    present(1);
    present(2);
    VrrPresentFeedback report{};
    report.nativeBackendValid = report.latchSampleValid = true;
    report.nativeBackend = Backend::Composition;
    report.latchTimeKind = Kind::DisplayEvent;
    report.latchSubmissionId = 101;
    report.latchTimeUs = 19000;
    history.recordFeedback(report, 0, 0, 24000);
    present(3);

    report.latchSubmissionId = 102;
    report.latchTimeUs = 29000;
    report.nativeBackend = Backend::Dxgi;
    report.latchTimeKind = Kind::RefreshReference;
    history.recordFeedback(report, 0, 0, 34000);
    report.nativeBackend = Backend::Vulkan;
    report.latchTimeKind = Kind::DisplayEvent;
    history.recordFeedback(report, 0, 0, 34000);
    report.nativeBackend = Backend::Composition;
    report.latchTimeKind = Kind::DisplayEstimate;
    history.recordFeedback(report, 0, 0, 34000);
    report.latchTimeKind = Kind::DisplayEvent;
    report.latchTimeUs = 40000;
    history.recordFeedback(report, 0, 0, 34000);
    auto totals = history.sptpTotals(41000);
    expect(!totals.displaySamples && !totals.estimateSamples,
           "refresh references, other presenters, predictions and future reports cannot count");

    // ID 102 was skipped. A failed new submission can still report ID 103.
    report.cancelled = true;
    report.latchSubmissionId = 103;
    report.latchTimeUs = 42000;
    history.recordFeedback(report, 0, 0, 43000);
    report.latchSubmissionId = 102;
    report.latchTimeUs = 29000;
    history.recordFeedback(report, 0, 0, 44000);
    totals = history.sptpTotals(45000);
    expect(totals.displaySamples == 1 && totals.displayUs == 12000,
           "Composition retires skipped IDs and accepts earlier flips on failed presents");
    firstReady = true;
    totals = history.sptpTotals(150000);
    expect(totals.displaySamples == 2 && totals.displayUs == 21000,
           "an earlier verified flip survives until its exact capture arrives");
    history.reset();
    present(1);
    report.latchSubmissionId = 101;
    report.latchTimeUs = 20000;
    history.recordFeedback(report, 0, 0, 25000, history.epoch());
    totals = history.sptpTotals(26000);
    expect(totals.displaySamples == 3 && totals.displayUs == 31000,
           "a fresh Composition epoch can reuse IDs without losing cumulative totals");
}

void testMetalCaptureTiming()
{
    using Backend = VrrNativePresentationBackend;
    using Kind = Vrr13::PresentationTimeKind;
    static bool ready;
    static uint32_t resets;
    ready = false;
    resets = 0;
    const auto clock = [](PCLOCK_SYNC_STATS stats) {
        stats->state = CLOCK_SYNC_STATE_SYNCED;
        stats->resets = resets;
        return true;
    };
    const auto lookup = [](int frame, uint32_t rtp, uint64_t* us) {
        if (!ready || rtp != uint32_t(frame * 750)) return FRAME_TIMING_NONE;
        *us = uint64_t(frame) * 10000;
        return FRAME_TIMING_EXACT;
    };
    auto historyStorage = std::make_unique<CapturePresentationHistory>(
        [](uint64_t, LI_CAPTURE_CLOCK_ESTIMATE*) { return false; });
    auto& history = *historyStorage;
    expect(!history.enableSptp(Backend::SampleLayer, lookup, clock), "sample layer stays separate");
    expect(history.enableSptp(Backend::Metal, lookup, clock), "Metal enables SPTP without a legacy clock");
    const auto submit = [](uint64_t id, uint64_t timeUs) {
        VrrPresentFeedback f{};
        f.nativeBackend = Backend::Metal;
        f.nativeBackendValid = f.presented = f.submissionIdValid = f.submissionTimeValid = true;
        f.submissionId = id;
        f.submissionTimeUs = timeUs;
        return f;
    };

    // Buffered Metal publishes a submission before commit and a standalone callback later.
    auto first = submit(41, 12000);
    first.captureNextRefreshUs = 15000;
    history.recordFeedback(first, 0, 0, 12000, 0, {1, 750, true});
    VrrPresentFeedback callback{};
    callback.nativeBackendValid = callback.latchSampleValid = true;
    callback.nativeBackend = Backend::Metal;
    callback.latchSubmissionId = 41;
    callback.latchTimeKind = Kind::DisplayEstimate;
    callback.latchTimeUs = 15000;
    history.recordFeedback(callback, 0, 0, 16000);
    ready = true;
    expect(!history.sptpTotals(16000).samples(), "DisplayLink targets and estimates cannot complete Metal");
    ready = false;
    callback.latchTimeKind = Kind::DisplayEvent;
    callback.latchTimeUs = 17000;
    history.recordFeedback(callback, 0, 0, 18000);
    expect(!history.sptpTotals(19000).samples(), "presented drawable waits for host capture");

    // Adaptive feedback pairs a new submission with a previous drawable's serial.
    history.recordFeedback(submit(42, 22000), 0, 0, 22000, 0, {2, 1500, true});
    auto adaptive = submit(43, 32000);
    adaptive.latchSampleValid = true;
    adaptive.latchTimeKind = Kind::DisplayEvent;
    adaptive.latchSubmissionId = 42;
    adaptive.latchTimeUs = 28000;
    history.recordFeedback(adaptive, 0, 0, 33000, 0, {3, 2250, true});
    ready = true;
    const auto totals = history.sptpTotals(160000);
    expect(totals.displaySamples == 2 && totals.displayUs == 15000 && !totals.estimateSamples,
           "both Metal paths resolve exact late metadata by drawable serial");
    history.recordFeedback(callback, 0, 0, 161000);
    ++resets;
    callback.latchSubmissionId = 43;
    callback.latchTimeUs = 38000;
    history.recordFeedback(callback, 0, 0, 162000);
    const auto oldEpoch = history.epoch();
    history.reset();
    history.recordFeedback(submit(44, 164000), 0, 0, 164000, 0, {4, 3000, true});
    callback.latchSubmissionId = 44;
    callback.latchTimeUs = 168000;
    history.recordFeedback(callback, 0, 0, 169000, oldEpoch);
    expect(history.sptpTotals(170000).samples() == 2, "duplicate and retired Metal callbacks are ignored");
}

void testVulkanCaptureTiming()
{
    using Vrr13::PresentationTimeKind;
    static uint32_t resets = 0;
    static bool exact = false;
    static bool synced = true;
    const auto clock = [](PCLOCK_SYNC_STATS stats) {
        stats->state = synced ? CLOCK_SYNC_STATE_SYNCED : CLOCK_SYNC_STATE_SYNCING;
        stats->resets = resets;
        return true;
    };
    const auto lookup = [](int frame, uint32_t rtp, uint64_t* us) {
        if (frame == 11 && rtp == 0) {
            *us = 8000;
            return exact ? FRAME_TIMING_EXACT : FRAME_TIMING_ESTIMATED;
        }
        if (frame == 12 && rtp == UINT32_MAX) {
            *us = 15000;
            return FRAME_TIMING_EXACT;
        }
        return FRAME_TIMING_NONE;
    };
    const auto legacy = [](uint64_t, LI_CAPTURE_CLOCK_ESTIMATE* value) {
        *value = {0, 100, 1};
        return true;
    };
    auto historyStorage = std::make_unique<CapturePresentationHistory>(legacy);
    auto& history = *historyStorage;
    expect(history.enableSptp(VrrNativePresentationBackend::Vulkan, lookup, clock),
           "Vulkan enables SPTP timing");
    VrrPresentFeedback feedback{};
    feedback.nativeBackend = VrrNativePresentationBackend::Vulkan;
    feedback.nativeBackendValid = feedback.presented = feedback.submissionIdValid = true;
    feedback.submissionTimeValid = true;
    feedback.submissionId = 1;
    feedback.submissionTimeUs = 10000;
    history.recordFeedback(feedback, 8000, 0, 11000, 0, {11, 0, true});

    // Current submission 2 reports the OS event for submission 1.
    feedback.submissionId = 2;
    feedback.submissionTimeUs = 18000;
    feedback.latchSampleValid = true;
    feedback.latchTimeKind = PresentationTimeKind::DisplayEvent;
    feedback.latchSubmissionId = 1;
    feedback.latchTimeUs = 17000;
    history.recordFeedback(feedback, 15000, 0, 19000, 0, {12, UINT32_MAX, true});
    expect(history.stats(19000).medianUs == 9000, "legacy latency still resolves independently");
    expect(!history.sptpTotals(19000).displaySamples, "RTP extrapolation waits for exact metadata");
    feedback.presented = false;
    feedback.latchSampleValid = false;
    feedback.capturePrediction = {2, 24000, 100};
    history.recordFeedback(feedback, 0, 0, 21000);
    expect(!history.sptpTotals(23999).estimateSamples, "future prediction waits for scanout time");
    auto totals = history.sptpTotals(24000);
    expect(totals.estimateSamples == 1 && totals.estimateUs == 9000 && !totals.displaySamples,
           "a later ID can complete before the delayed exact timestamp");
    exact = true;
    totals = history.sptpTotals(160000);
    expect(totals.displayUs == 9000 && totals.displaySamples == 1 && totals.estimateSamples == 1,
           "late exact capture is paired by ID and counted once");
    SptpLatencyTotals mixed{};
    mixed.displayUs = 9000;
    mixed.displaySamples = 1;
    mixed.estimateUs = 14000;
    mixed.estimateSamples = 2;
    expect(PerformanceStats::formatSptpLatency(mixed) ==
           "SPTP capture to OS display: 9.00 ms avg (1 frame)\n"
           "SPTP capture to display (Gamescope est.): 7.00 ms avg (2 frames)\n",
           "display events and estimates use separate denominators");

    // Buffered callbacks can arrive after a reset. Reject old epochs and
    // feedback from other renderers even if the ID is otherwise plausible.
    const auto oldEpoch = history.epoch();
    history.reset();
    feedback.presented = feedback.latchSampleValid = true;
    feedback.submissionId = feedback.latchSubmissionId = 3;
    feedback.submissionTimeUs = 20000;
    feedback.latchTimeUs = 21000;
    history.recordFeedback(feedback, 0, 0, 22000, oldEpoch, {11, 0, true});
    feedback.nativeBackend = VrrNativePresentationBackend::Metal;
    history.recordFeedback(feedback, 0, 0, 22000, history.epoch(), {11, 0, true});
    expect(history.sptpTotals(23000).displaySamples == 1, "only current Vulkan feedback is accepted");

    auto moltenStorage = std::make_unique<CapturePresentationHistory>(legacy);
    auto& molten = *moltenStorage;
    molten.enableSptp(VrrNativePresentationBackend::Vulkan, lookup, clock);
    feedback = {};
    feedback.nativeBackend = VrrNativePresentationBackend::Vulkan;
    feedback.nativeBackendValid = feedback.presented = feedback.submissionIdValid = true;
    feedback.submissionTimeValid = true;
    feedback.submissionId = 39;
    feedback.submissionTimeUs = 10000;
    exact = false;
    molten.recordFeedback(feedback, 8000, 0, 11000, 0, {11, 0, true});
    feedback.presented = feedback.submissionIdValid = false;
    feedback.capturePrediction = {39, 17000, 50, true};
    molten.recordFeedback(feedback, 0, 0, 19000);
    expect(!molten.sptpTotals(20000).samples(), "MoltenVK waits for exact frame metadata");
    exact = true;
    SptpLatencyTotals window{};
    window.add(molten.sptpTotals(160000));
    expect(window.samples() == 1 && molten.stats(160000).medianUs == 9000 &&
           PerformanceStats::formatSptpLatency(window) ==
           "SPTP capture to display (MoltenVK est.): 9.00 ms avg (1 frame)\n",
           "MoltenVK reports share the legacy endpoint and have a distinct SPTP average");

    auto windowsVulkanStorage = std::make_unique<CapturePresentationHistory>(legacy);
    auto& windowsVulkan = *windowsVulkanStorage;
    windowsVulkan.enableSptp(VrrNativePresentationBackend::Vulkan, lookup, clock);
    feedback = {};
    feedback.nativeBackend = VrrNativePresentationBackend::Vulkan;
    feedback.nativeBackendValid = feedback.presented = feedback.submissionIdValid = true;
    feedback.submissionTimeValid = true;
    feedback.submissionId = 40;
    feedback.submissionTimeUs = 10000;
    windowsVulkan.recordFeedback(feedback, 8000, 0, 11000, 0, {11, 0, true});
    feedback.presented = feedback.submissionIdValid = false;
    feedback.capturePixelOut = {40, 17000, 50};
    windowsVulkan.recordFeedback(feedback, 0, 0, 16000);
    expect(!windowsVulkan.sptpTotals(18000).displaySamples, "future pixel-out is never a prediction");
    windowsVulkan.recordFeedback(feedback, 0, 0, 19000);
    const auto pixel = windowsVulkan.sptpTotals(19000);
    expect(pixel.displaySamples == 1 && pixel.displayUs == 9000 && !pixel.estimateSamples &&
           windowsVulkan.stats(19000).medianUs == 9000, "both capture clocks use the same Vulkan pixel-out");

    PresentTracker tracker(lookup, clock);
    const FrameIdentity frame{11, 0, true};
    tracker.trackPresent(1, frame, 10000);
    tracker.processPending(12000, 1);
    tracker.notifyDisplayed(1, 13000);
    tracker.trackPresent(2, frame, 11000);
    tracker.notifyDisplayed(2, 10000);
    tracker.trackPresent(3, {}, 12000);
    tracker.notifyDisplayed(3, 13000);
    tracker.trackPresent(4, {12, UINT32_MAX, true}, 13000);
    tracker.notifyDisplayed(4, 16000);
    tracker.processPending(17000);
    expect(!tracker.totals().displaySamples, "reject discarded, invalid and impossible frame times");
    tracker.trackPresent(5, frame, 18000);
    tracker.notifyDisplayed(5, 19000);
    synced = false;
    tracker.processPending(20000);
    synced = true;
    ++resets;
    tracker.processPending(21000);
    tracker.processPending(22000);
    expect(!tracker.totals().displaySamples, "a clock reset invalidates unresolved frames");
    tracker.trackPresent(6, frame, 23000);
    tracker.notifyDisplayed(6, 24000);
    tracker.processPending(1023001);
    expect(!tracker.totals().displaySamples, "expired feedback is never counted");
    tracker.trackPresent(7, frame, 25000);
    tracker.trackPresent(519, frame, 26000);
    tracker.notifyDisplayed(7, 29000);
    tracker.notifyDisplayed(519, 30000);
    tracker.processPending(31000);
    tracker.notifyDisplayed(519, 30000);
    tracker.processPending(32000);
    expect(tracker.totals().displaySamples == 1 && tracker.totals().displayUs == 22000,
           "ring reuse and duplicate events cannot misattribute a display");
}

int main()
{
    runNamed("testVulkanCaptureTiming()", testVulkanCaptureTiming);
    runNamed("testMetalCaptureTiming()", testMetalCaptureTiming);
    runNamed("testCompositionCaptureTiming()", testCompositionCaptureTiming);
    runNamed("testDxgiCaptureTiming()", testDxgiCaptureTiming);
    runNamed("testReceiveDeadlineMath()", [&] { testReceiveDeadlineMath(); });
    auto averageWindowStorage = std::make_unique<Vrr13::ReadinessWindow>();
    auto& averageWindow = *averageWindowStorage;
    averageWindow.record(1000000, 500, false);
    averageWindow.record(1001000, 1500, false);
    averageWindow.record(1002000, 0, false);
    expect(Vrr13::ReadinessWindow::meanMissUs(averageWindow.snapshot()) == 1000.0 &&
        Vrr13::ReadinessWindow::meanMissScore(averageWindow.snapshot()) == 100.0,
        "the mean-miss score must remain exactly 100 through one millisecond");
    averageWindow.record(1003000, 2000, false);
    expect(Vrr13::ReadinessWindow::meanMissScore(averageWindow.snapshot()) < 100.0,
        "the mean-miss score must fall only when the average exceeds one millisecond");
    expect(Vrr13::ReadinessWindow::meanMissScore(averageWindow.snapshot(32000000)) == 100.0,
        "expired misses must not depress the current mean-miss score");
    runNamed("testTraceQueueConcurrency()", [&] { testTraceQueueConcurrency(); });
    runNamed("testReadinessWindow()", [&] { testReadinessWindow(); });
    SDL_SetMainReady();
    if (SDL_Init(SDL_INIT_TIMER) != 0) {
        std::fprintf(stderr, "FAIL: SDL_Init: %s\n", SDL_GetError());
        return 1;
    }

    if (qEnvironmentVariable("MOONLIGHT_VRR_TEST_FIXED_RESERVE_ONLY") == "1") {
        testFixedReserveReplacementRequiresReadySuccessor(); SDL_Quit(); return failures ? 1 : 0;
    }
    if(qEnvironmentVariable("MOONLIGHT_VRR_TEST_TRAJECTORY_RESERVATION_ONLY")=="1") {
        testTrajectoryReadySuccessorReservation();SDL_Quit();return failures?1:0;
    }
    if (qEnvironmentVariable("MOONLIGHT_VRR_TEST_RESUME_ONLY") == "1") {
        testResumePreparationKeepsWorkerPresenting();
        SDL_Quit();
        return failures ? 1 : 0;
    }
    runNamed("testResumePreparationKeepsWorkerPresenting()", [&] { testResumePreparationKeepsWorkerPresenting(); });
    runNamed("testPreparedFramesOverlapAndTrace()", [&] { testPreparedFramesOverlapAndTrace(); });
    runNamed("testSlowPreparedFramesKeepPresenting()", [&] { testSlowPreparedFramesKeepPresenting(); });
    runNamed("testPreparedFrameCancellationAndBound()", [&] { testPreparedFrameCancellationAndBound(); });
    runNamed("testPreparedFrameSuspendAndFallback()", [&] { testPreparedFrameSuspendAndFallback(); });
    runNamed("testCapabilityRejection()", [&] { testCapabilityRejection(); });
    runNamed("testPresentationRequestSelectedBeforePreparation()", [&] { testPresentationRequestSelectedBeforePreparation(); });
    runNamed("testEmptyQueueDoesNotRepeatFrames()", [&] { testEmptyQueueDoesNotRepeatFrames(); });
    // Every profile waits in the same queue
    runNamed("testQueueCapacityAndDrops(1, VrrLargestQueuedFrames)", [&] { testQueueCapacityAndDrops(1, VrrLargestQueuedFrames); });
    runNamed("testQueueCapacityAndDrops(2, VrrLargestQueuedFrames)", [&] { testQueueCapacityAndDrops(2, VrrLargestQueuedFrames); });
    runNamed("testQueueCapacityAndDrops(0, VrrLargestQueuedFrames)", [&] { testQueueCapacityAndDrops(0, VrrLargestQueuedFrames); });
    runNamed("testAdmissionWaitInterruption()", [&] { testAdmissionWaitInterruption(); });
    runNamed("testLatePreparedFramePresentsImmediately()", [&] { testLatePreparedFramePresentsImmediately(); });
    runNamed("testQueuedStaleFrameYieldsToFreshSuccessor()", [&] { testQueuedStaleFrameYieldsToFreshSuccessor(); });
    runNamed("testExpiredQueueSkipsBlockingDecode()", [&] { testExpiredQueueSkipsBlockingDecode(); });
    runNamed("testSinglePeriodQueueDelayPreservesFluidity()", [&] { testSinglePeriodQueueDelayPreservesFluidity(); });
    runNamed("testLatencyFixDropBoundaries()", [&] { testLatencyFixDropBoundaries(); });
    runNamed("testLatencyFixQueuedRecovery()", [&] { testLatencyFixQueuedRecovery(); });
    runNamed("testLatencyPresetsQueuedRecovery()", [&] { testLatencyPresetsQueuedRecovery(); });
    runNamed("testDecodeWaitDoesNotExpireReadyFrame()", [&] { testDecodeWaitDoesNotExpireReadyFrame(); });
    runNamed("testRepeatedDecodeContentionKeepsPresenting()", [&] { testRepeatedDecodeContentionKeepsPresenting(); });
    runNamed("testFirstFrameDecodeReadinessTrace()", [&] { testFirstFrameDecodeReadinessTrace(); });
    runNamed("testGapRefreshOnFrameStart()", [&] { testGapRefreshOnFrameStart(); });
    runNamed("testShortAndAlreadyCompleteDecodeReadiness()", [&] { testShortAndAlreadyCompleteDecodeReadiness(); });
    runNamed("testTimestampedDecodeCompletion()", [&] { testTimestampedDecodeCompletion(); });
    runNamed("testJudderRepairWorker()", [&] { testJudderRepairWorker(); });
    runNamed("testJudderRepairWorker(matched)", [&] { testJudderRepairWorker(true); });
    runNamed("testNativeScheduledEnqueueCadenceAndLifecycle()", [&] { testNativeScheduledEnqueueCadenceAndLifecycle(); });
    runNamed("testGamescopePacesEarlySubmissions(120)", [] { testGamescopePacesEarlySubmissions(120); });
    runNamed("testGamescopePacesEarlySubmissions(116)", [] { testGamescopePacesEarlySubmissions(116); });
    runNamed("testCompositorAdmissionKeepsDecodedFrameReplaceable()", testCompositorAdmissionKeepsDecodedFrameReplaceable);
    runNamed("testSoftwareSmoothingFollowsNativeCadenceOwnership()", [&] {
        testSoftwareSmoothingFollowsNativeCadenceOwnership();
    });
    runNamed("testTelemetrySnapshotsRemainCumulative()", [&] { testTelemetrySnapshotsRemainCumulative(); });
    runNamed("testSuspendDiscardAndFreshFrame()", [&] { testSuspendDiscardAndFreshFrame(); });
    runNamed("testCancelledPreparedFenceTrace()", [&] { testCancelledPreparedFenceTrace(); });
    runNamed("testDeferredSurfaceLifetime()", [&] { testDeferredSurfaceLifetime(); });
    runNamed("testReusableSurfaceReleasedWithoutSuccessor()", [&] { testReusableSurfaceReleasedWithoutSuccessor(); });
    runNamed("testDecodeBoundaryCapturedBeforeQueueAndPreparedExactly()", [&] { testDecodeBoundaryCapturedBeforeQueueAndPreparedExactly(); });
    runNamed("testCancelledPresentationCountsAsDroppedOutput()", [&] { testCancelledPresentationCountsAsDroppedOutput(); });
    runNamed("testPresentCallSpacingSetsDisplayFloor()", [&] { testPresentCallSpacingSetsDisplayFloor(); });
    runNamed("testBlockingPresentUsesWorkerCallBoundary()", [&] { testBlockingPresentUsesWorkerCallBoundary(); });
    runNamed("testSubmissionErrorCapturesPresentOverhead()", [&] { testSubmissionErrorCapturesPresentOverhead(); });
    runNamed("testFailedPreparationCancellationHonorsDisplayFloor()", [&] { testFailedPreparationCancellationHonorsDisplayFloor(); });
    runNamed("testSuspendedPreparedCancellationHonorsDisplayFloor()", [&] { testSuspendedPreparedCancellationHonorsDisplayFloor(); });
    runNamed("testImmutablePresentationContract()", [&] { testImmutablePresentationContract(); });
    runNamed("testTraceCapturesEveryDeliveredFrame()", [&] { testTraceCapturesEveryDeliveredFrame(); });
    runNamed("testSmoothnessTraceCapturesReadinessPolicy()", [&] { testSmoothnessTraceCapturesReadinessPolicy(); });
    runNamed("testFailedCancellationNativeEvidenceIsTraced()", [&] { testFailedCancellationNativeEvidenceIsTraced(); });
    runNamed("testMetalPresentationFeedback()", [&] { testMetalPresentationFeedback(); });
    runNamed("testD3D11ReadinessBeforeTarget()", [&] { testD3D11ReadinessBeforeTarget(); });
    runNamed("testSynchronizedCompositionFeedback()", [&] {
        testSynchronizedCompositionFeedback(false);
        testSynchronizedCompositionFeedback(true);
    });
    runNamed("testDxgiConfirmedRefreshFeedback()", [&] { testDxgiConfirmedRefreshFeedback(); });
    runNamed("testDxgiGuardWithoutAlignmentTrace()", [&] { testDxgiGuardWithoutAlignmentTrace(); });
    runNamed("testMetalFailedPreparationFeedback()", [&] { testMetalFailedPreparationFeedback(); });
    runNamed("testReconnectPreservesCompletedTraces()", [&] { testReconnectPreservesCompletedTraces(); });
    runNamed("testDeepTraceRequestsNativeObservationsWithoutChangingMode (warm start)", [&] {
        testDeepTraceRequestsNativeObservationsWithoutChangingMode(true);
    });
    runNamed("testDeepTraceRequestsNativeObservationsWithoutChangingMode (cold start)", [&] {
        testDeepTraceRequestsNativeObservationsWithoutChangingMode(false);
    });
    if(qEnvironmentVariable("MOONLIGHT_VRR_TEST_SKIP_RESERVATION")!="1")
        testTrajectoryReadySuccessorReservation();
    runNamed("testFixedReserveReplacementRequiresReadySuccessor()", [&] { testFixedReserveReplacementRequiresReadySuccessor(); });
    runNamed("testExperimentalInputPercentileActivationTrace()", [&] { testExperimentalInputPercentileActivationTrace(); });
    runNamed("testTraceCapturesAllowTearingWithoutChangingController()", [&] { testTraceCapturesAllowTearingWithoutChangingController(); });

    exportWarmHistoryReplayFixture();
    SDL_Quit();
    return failures == 0 ? 0 : 1;
}
