#pragma once

#include "Limelight.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <memory>

#include <QMutex>

#include "capturelatency.h"
#include "presenttracker.h"
#include "../ivrrframepresenter.h"
#include "vrr/readinesswindow.h"
#include "../../timinggraph.h"

// Pacer work can happen on the decoder, render, V-sync, and VRR worker
// threads. Keep its cumulative measurements separate from VIDEO_STATS, which
// is owned by the decoder thread and is periodically windowed/reset there.
// A snapshot is copied while holding this mutex, so its counters and latest
// state always describe one coherent publication.
struct PacerTelemetrySnapshot {
    uint64_t sequence = 0;
    PresentTracker::Totals sptp{};

    uint64_t renderedFrames = 0;
    uint64_t pacerDroppedFrames = 0;
    uint64_t totalClientProcessingTimeUs = 0;
    uint64_t totalQueuePacingTimeUs = 0;
    uint64_t totalRenderingTimeUs = 0;

    bool vrrActive = false;
    uint64_t vrrPacingDroppedFrames = 0;
    uint64_t vrrEligibleFrames = 0;
    uint64_t vrrPrepareLateFrames = 0;
    Vrr13::ReadinessWindow::Snapshot vrrReadiness;
    uint64_t vrrOnTimeTargetPerMillion = 0;
    bool vrrBufferAtLimit = false;
    uint64_t vrrQueueResidenceUs = 0;
    uint64_t vrrDecodeWaitUs = 0;
    uint64_t vrrBufferUs = 0;
    uint64_t vrrPreparationUs = 0, vrrPresentCallUs = 0, vrrGpuReadyWaitUs = 0;
    uint64_t vrrGpuReadyWaitFrames = 0;
    uint64_t vrrPresentedFrames = 0, vrrQueuePacingUs = 0;
    uint64_t vrrLatchedFrames = 0;
    uint64_t vrrMotionPairs = 0;
    uint64_t vrrMotionHitches = 0;
    uint64_t vrrCadenceIntervals = 0;
    uint64_t vrrCadenceHitches = 0;
    uint64_t vrrEstimatedCadenceIntervals = 0;
    uint64_t vrrEstimatedCadenceHitches = 0;
    uint64_t vrrTargetWaitEntryLateFrames = 0;
    uint64_t vrrPresentFailedFrames = 0;
    uint64_t vrrPresentCancelledFrames = 0;
    uint64_t vrrSpacingCorrections = 0;

    uint64_t vrrPrepareLatenessP50Us = 0;
    uint64_t vrrPrepareLatenessP95Us = 0;
    uint64_t vrrPrepareLatenessP99Us = 0;
    int64_t vrrSubmitErrorP50Us = 0;
    int64_t vrrSubmitErrorP95Us = 0;
    int64_t vrrSubmitErrorP99Us = 0;
    int64_t vrrSubmitErrorMaxUs = 0;

    // These are a decision-time sample, not an aggregate or a proxy for the
    // target used by a different frame.
    uint64_t vrrStateSequence = 0;
    uint64_t vrrStateSampleTimeUs = 0;
    int64_t vrrReadinessBudgetUs = 0;
    uint64_t vrrTimingBudgetUs = 0;
    uint64_t vrrRenderLeadUs = 0;
    uint64_t vrrRenderWakeLeadUs = 0;
    uint64_t vrrTargetWakeLeadUs = 0;
    uint64_t vrrGuardUs = 0;
    uint64_t vrrSourcePeriodUs = 0;
    uint64_t vrrAppliedBufferUs = 0, vrrBufferCapUs = 0, vrrGpuReadinessLeadUs = 0;
    // Requested positive phase beyond the input buffer: cadence retiming,
    // display floor and retained recovery. Independent of how much of this
    // frame's readiness wait has already elapsed; excludes a new input miss.
    uint64_t vrrAppliedSmoothingUs = 0;
};

struct VrrTelemetrySample {
    Overlay::TimingGraphInput graph;
    uint64_t queueResidenceUs = 0;
    uint64_t decodeWaitUs = 0;
    uint64_t bufferUs = 0;
    uint64_t smoothingUs = 0;
    uint64_t submissionUs = 0;
    // Reset only at a real presentation epoch boundary. Local drops and host
    // stalls affect motion and must not erase the following interval.
    bool motionDiscontinuity = false;
    uint64_t decisionTimeUs = 0;
    uint64_t clientProcessingTimeUs = 0;
    uint64_t renderingTimeUs = 0;
    uint64_t preparationUs = 0, presentCallUs = 0, gpuReadyWaitUs = 0;
    bool gpuReadyWaitValid = false;
    bool latched = false;
    uint64_t preparationLatenessUs = 0;
    // Cumulative verified display-interval counters from the controller.
    uint64_t cadenceIntervals = 0;
    uint64_t cadenceHitches = 0;
    uint64_t estimatedCadenceIntervals = 0;
    uint64_t estimatedCadenceHitches = 0;
    int64_t submitErrorUs = 0;

    bool prepareLate = false;
    bool targetWaitEntryLate = false;
    bool spacingCorrected = false;
    bool presented = false;
    bool cancelled = false;

    int64_t readinessBudgetUs = 0;
    uint64_t timingBudgetUs = 0;
    uint64_t renderLeadUs = 0;
    uint64_t renderWakeLeadUs = 0;
    uint64_t targetWakeLeadUs = 0;
    uint64_t guardUs = 0;
    uint64_t sourcePeriodUs = 0;
    uint64_t bufferCapUs = 0, gpuReadinessLeadUs = 0;
};

// Fixed-refresh renderers can deliver feedback after renderFrame() returns.
// Their callbacks hold a weak reference and carry the output epoch.
class CapturePresentationHistory {
public:
    using ClockReader = bool (*)(uint64_t, LI_CAPTURE_CLOCK_ESTIMATE*);
    explicit CapturePresentationHistory(ClockReader clock, bool fromDecoderOutput = false) :
        m_ReadClock(clock), m_FromDecoderOutput(fromDecoderOutput) {}

    // Configure once before starting the worker. Present IDs are local to the
    // selected presenter, so a fallback backend must never resolve them.
    bool enableSptp(VrrNativePresentationBackend backend, decltype(&LiGetFrameCaptureTimeUs) lookup,
                    decltype(&LiGetClockSyncStats) clock)
    {
        if (backend != VrrNativePresentationBackend::Vulkan &&
                backend != VrrNativePresentationBackend::Metal &&
                backend != VrrNativePresentationBackend::Composition &&
                backend != VrrNativePresentationBackend::Dxgi) return false;
        m_SptpBackend = backend;
        m_Tracker = std::make_unique<PresentTracker>(lookup, clock);
        return true;
    }

    PresentTracker::Totals sptpTotals(uint64_t nowUs)
    {
        if (!m_Tracker) return {};
        QMutexLocker lock(&m_Lock);
        // Resolve metadata received between the last present and this snapshot.
        if (!m_Closed) m_Tracker->processPending(nowUs);
        return m_Tracker->totals();
    }

    bool fromDecoderOutput() const { return m_FromDecoderOutput; }

    // Configured before the worker starts. Never infer a fixed cadence from
    // a VRR maximum or the requested stream FPS.
    void setFixedRefresh(int displayHz)
    {
        m_FixedPeriodUs = displayHz >= 10 && displayHz <= 1000 ? 1000000u / displayHz : 0;
    }

    uint64_t epoch() const
    {
        QMutexLocker lock(&m_Lock);
        return m_Epoch;
    }

    void reset()
    {
        QMutexLocker lock(&m_Lock);
        ++m_Epoch;
        if (m_Tracker) m_Tracker->reset();
        clearClockHistory();
    }

    void close()
    {
        QMutexLocker lock(&m_Lock);
        m_Closed = true;
    }

    CaptureLatencyStats stats(uint64_t nowUs)
    {
        QMutexLocker lock(&m_Lock);
        if (m_Closed) return {};
        if (m_FromDecoderOutput) {
            auto result = m_Latency.stats(nowUs);
            result.fromDecoderOutput = true;
            return result;
        }
        LI_CAPTURE_CLOCK_ESTIMATE clock;
        if (!m_ReadClock(0, &clock)) {
            clearClockHistory();
            return {};
        }
        if (m_ClockAtUs && clock.generation != m_ClockGeneration) {
            clearClockHistory();
        }
        return m_Latency.stats(nowUs);
    }

    // Shared by the native worker and buffered renderer callback. Keep DXGI
    // refresh evidence separate from the scheduler's display-event stream.
    void recordFeedback(const VrrPresentFeedback& feedback, uint64_t hostUs,
                        uint64_t decoderOutputUs, uint64_t observedUs, uint64_t epoch = 0,
                        FrameIdentity identity = {})
    {
        using Vrr13::PresentationTimeKind;
        Overlay::TimingGraphInput event;
        event.backend = feedback.nativeBackendValid ? uint32_t(feedback.nativeBackend) : 0;
        event.submitted = feedback.presented && !feedback.cancelled && feedback.submissionTimeValid;
        event.idValid = feedback.submissionIdValid;
        event.submissionId = feedback.submissionId;
        event.submissionUs = feedback.submissionTimeUs;
        event.decoderOutputUs = decoderOutputUs;
        auto kind = feedback.latchTimeKind;
        auto uncertaintyUs = feedback.presentationUncertaintyUs;
        const bool usable = feedback.latchSampleValid && !feedback.captureDisplayIsNested;
        if (feedback.nativeBackend == VrrNativePresentationBackend::Dxgi) {
            event.refreshDisjoint = feedback.frameStatsDisjoint;
            event.refreshValid = usable && kind == PresentationTimeKind::RefreshReference &&
                feedback.latchQpcCorrelationValid && feedback.latchRawSyncQpcFrequency;
            event.refreshReportedId = feedback.latchSubmissionId;
            event.refreshPresentSequence = feedback.latchPresentRefreshSequence;
            event.refreshSyncSequence = feedback.latchRefreshSequence;
            event.refreshTimeUs = feedback.latchTimeUs;
            event.refreshObservedUs = observedUs;
        }
        else if (feedback.nativeBackend == VrrNativePresentationBackend::Vulkan &&
                !feedback.captureTimingDiscontinuity && !feedback.captureDisplayIsNested &&
                feedback.capturePixelOut.timeUs && feedback.capturePixelOut.timeUs <= observedUs) {
            event.displayValid = true;
            event.displayId = feedback.capturePixelOut.submissionId;
            event.displayUs = feedback.capturePixelOut.timeUs;
            kind = PresentationTimeKind::DisplayEvent;
            uncertaintyUs = feedback.capturePixelOut.uncertaintyUs;
        }
        else if (feedback.nativeBackend == VrrNativePresentationBackend::Vulkan &&
                !usable && !feedback.captureTimingDiscontinuity && feedback.capturePrediction.timeUs) {
            // Keep WSI estimates out of the scheduler and graph.
            const auto& prediction = feedback.capturePrediction;
            event.displayValid = !prediction.moltenVk || prediction.timeUs <= observedUs;
            event.displayId = prediction.submissionId;
            event.displayUs = prediction.timeUs;
            kind = PresentationTimeKind::DisplayEstimate;
            uncertaintyUs = prediction.uncertaintyUs;
        }
        else {
            // Gamescope predictions may be ahead of the poll. stats() waits
            // for their timestamp before admitting them to the HUD.
            event.displayValid = usable && (kind == PresentationTimeKind::DisplayEstimate ||
                (kind == PresentationTimeKind::DisplayEvent && feedback.latchTimeUs <= observedUs));
            event.displayId = feedback.latchSubmissionId;
            event.displayUs = feedback.latchTimeUs;
        }
        // Consume the same validated native timestamps as the existing HUD.
        // A report can refer to a much earlier submission, even on a failed present.
        if (m_Tracker && feedback.nativeBackendValid && feedback.nativeBackend == m_SptpBackend) {
            QMutexLocker lock(&m_Lock);
            if (m_Closed || (epoch && epoch != m_Epoch)) return;
            if (feedback.captureTimingDiscontinuity) {
                m_Tracker->reset();
            }
            else if (m_SptpBackend == VrrNativePresentationBackend::Dxgi) {
                // Keep the legacy row's observation boundary unchanged.
                auto report = event;
                if (feedback.captureDxgiObservedUs && feedback.captureDxgiObservedUs <= observedUs)
                    report.refreshObservedUs = feedback.captureDxgiObservedUs;
                m_Tracker->recordDxgi(report, identity, feedback.captureFixedPeriodNs);
                m_Tracker->processPending(observedUs);
            }
            else {
                if (event.submitted && event.idValid)
                    m_Tracker->trackPresent(event.submissionId, identity, event.submissionUs);
                const bool composition = m_SptpBackend == VrrNativePresentationBackend::Composition;
                uint64_t discardThrough = feedback.captureDiscardThroughId;
                // Only Vulkan can supply a WSI estimate. Metal needs
                // presentedTime, even when the legacy HUD has a DisplayLink target.
                if (event.displayValid && event.displayId && !feedback.captureDisplayIsNested &&
                        (kind == PresentationTimeKind::DisplayEvent ||
                         m_SptpBackend == VrrNativePresentationBackend::Vulkan)) {
                    using Source = PresentTracker::DisplaySource;
                    const auto source = kind == PresentationTimeKind::DisplayEvent ? Source::Event :
                        feedback.capturePrediction.moltenVk ? Source::MoltenVK : Source::Gamescope;
                    m_Tracker->notifyDisplayed(event.displayId, event.displayUs, source);
                    // Composition emits strictly increasing independent-flip IDs.
                    // Retire skipped IDs but preserve earlier displayed frames
                    // still waiting for their host timestamp.
                    if (composition) discardThrough = event.displayId - 1;
                }
                m_Tracker->processPending(observedUs, discardThrough);
            }
        }
        CaptureDisplayHints hints;
        const bool dxgi = feedback.nativeBackend == VrrNativePresentationBackend::Dxgi;
        hints.periodUs = dxgi ? (feedback.captureFixedPeriodNs + 500) / 1000 : m_FixedPeriodUs;
        hints.fifo = dxgi ? hints.periodUs != 0 : feedback.captureFifo;
        hints.targetUs = feedback.nativeTargetValid ? feedback.nativeTargetUs : 0;
        hints.nextRefreshUs = feedback.captureNextRefreshUs;
        hints.layerEarliestUs = feedback.captureLayerEarliestUs;
        hints.discardThroughId = feedback.captureDiscardThroughId;
        if (feedback.nativeBackend == VrrNativePresentationBackend::SampleLayer) {
            // Only use a generic fixed-refresh scenario for a visible,
            // ready layer when the screen clock missed this enqueue.
            if (!feedback.captureLayerReady) hints.periodUs = 0;
            else if (hints.nextRefreshUs && feedback.captureFixedPeriodNs)
                hints.periodUs = feedback.captureFixedPeriodNs / 1000;
        }
        record(event, hostUs, uncertaintyUs, kind, epoch,
               feedback.captureTimingDiscontinuity, feedback.captureFixedPeriodNs, hints);
    }

    void record(const Overlay::TimingGraphInput& event, uint64_t captureStartHostUs,
                uint64_t displayUncertaintyUs, Vrr13::PresentationTimeKind displayKind,
                uint64_t epoch = 0, bool discontinuity = false, uint64_t fixedPeriodNs = 0,
                CaptureDisplayHints hints = {})
    {
        if (!(m_FromDecoderOutput ? event.decoderOutputUs : captureStartHostUs) &&
                !event.displayValid && !event.refreshValid && !event.refreshDisjoint &&
                !hints.discardThroughId && !discontinuity) return;

        QMutexLocker lock(&m_Lock);
        if (m_Closed || (epoch && epoch != m_Epoch)) return;
        if (discontinuity) clearClockHistory();

        LI_CAPTURE_CLOCK_ESTIMATE clock{};
        if (m_FromDecoderOutput) {
            // This history has one origin for its entire lifetime. A clock
            // outage on a negotiated session must never change that origin.
            m_Latency.record(event, event.decoderOutputUs, 0, 0, displayUncertaintyUs, displayKind, fixedPeriodNs, hints);
            return;
        }
        if (event.submitted && captureStartHostUs) {
            if (!m_ReadClock(captureStartHostUs, &clock)) {
                clearClockHistory();
                captureStartHostUs = 0;
            }
            else {
                // Clear old samples when offsets disagree beyond both
                // uncertainty bounds and common-c's 500 ppm drift allowance.
                const uint64_t captureDistance = captureStartHostUs < m_LastClockCaptureUs ?
                    m_LastClockCaptureUs - captureStartHostUs : captureStartHostUs - m_LastClockCaptureUs;
                if (m_ClockAtUs && (clock.generation != m_ClockGeneration ||
                        event.submissionUs < m_ClockAtUs ||
                        std::abs(static_cast<long double>(clock.offsetUs) - m_ClockOffsetUs) >
                            clock.uncertaintyUs + m_ClockUncertaintyUs + captureDistance / 2000.0L)) {
                    clearClockHistory();
                }
                m_ClockAtUs = event.submissionUs;
                m_ClockOffsetUs = clock.offsetUs;
                m_ClockUncertaintyUs = clock.uncertaintyUs;
                m_ClockGeneration = clock.generation;
                m_LastClockCaptureUs = captureStartHostUs;
            }
        }
        m_Latency.record(event, captureStartHostUs, clock.offsetUs, clock.uncertaintyUs,
                         displayUncertaintyUs, displayKind, fixedPeriodNs, hints);
    }

private:
    void clearClockHistory()
    {
        m_Latency.clear();
        m_ClockAtUs = 0;
    }

    ClockReader m_ReadClock;
    const bool m_FromDecoderOutput;
    uint64_t m_FixedPeriodUs = 0;
    mutable QMutex m_Lock;
    uint64_t m_Epoch = 1;
    bool m_Closed = false;
    uint64_t m_ClockAtUs = 0, m_ClockUncertaintyUs = 0;
    uint64_t m_ClockGeneration = 0, m_LastClockCaptureUs = 0;
    int64_t m_ClockOffsetUs = 0;
    CaptureLatency m_Latency;
    VrrNativePresentationBackend m_SptpBackend = VrrNativePresentationBackend::Unknown;
    std::unique_ptr<PresentTracker> m_Tracker;
};

class PacerTelemetry {
public:
    explicit PacerTelemetry(CapturePresentationHistory::ClockReader clock = nullptr, bool fromDecoderOutput = false)
        : m_CaptureHistory(clock ? std::make_shared<CapturePresentationHistory>(
              clock, fromDecoderOutput) : nullptr) {}

    Overlay::TimingGraphSnapshot timingGraphSnapshot(uint64_t atUs = 0) const
    {
        Overlay::TimingGraphSnapshot points;
        points.points.reserve(Overlay::TimingGraphHistory::Capacity); // Allocate before locking.
        QMutexLocker lock(&m_Lock);
        m_TimingGraph.copyTo(points, atUs);
        const auto& readiness = m_Snapshot.vrrReadiness;
        const auto& interval = readiness.interval;
        points.intervalPolicy = readiness.intervalPolicy;
        points.clientTimingValid = interval.clientEvaluatedUs != 0;
        points.clientTimingPercent = interval.clientQualityPercent();
        points.toleranceUs = interval.toleranceUs;
        points.nowUs = atUs;
        points.present = interval.present;
        return points;
    }
    PacerTelemetrySnapshot snapshot() const
    {
        QMutexLocker lock(&m_Lock);
        PacerTelemetrySnapshot snapshot = m_Snapshot;
        populatePrepareLatenessPercentilesLocked(snapshot);
        populateSubmitErrorPercentilesLocked(snapshot);
        return snapshot;
    }

    CaptureLatencyStats captureLatencyStats(uint64_t nowUs) const
    {
        return m_CaptureHistory ? m_CaptureHistory->stats(nowUs) : CaptureLatencyStats{};
    }

    std::weak_ptr<CapturePresentationHistory> captureHistory() const { return m_CaptureHistory; }

    bool localDisplayTiming() const { return m_CaptureHistory && m_CaptureHistory->fromDecoderOutput(); }

    void resetCaptureLatency()
    {
        if (m_CaptureHistory) m_CaptureHistory->reset();
    }

    void recordCapturePresentation(const VrrPresentFeedback& feedback, uint64_t hostUs,
                                   uint64_t decoderOutputUs, uint64_t observedUs, FrameIdentity identity = {})
    {
        if (m_CaptureHistory) m_CaptureHistory->recordFeedback(feedback, hostUs, decoderOutputUs, observedUs, 0, identity);
    }

    void beginVrrSession()
    {
        QMutexLocker lock(&m_Lock);
        m_Snapshot.vrrActive = true;
        touchLocked();
    }

    void recordLegacyDrop()
    {
        QMutexLocker lock(&m_Lock);
        ++m_Snapshot.pacerDroppedFrames;
        touchLocked();
    }

    void recordLegacyFrame(uint64_t clientProcessingTimeUs,
                           uint64_t renderingTimeUs)
    {
        QMutexLocker lock(&m_Lock);
        recordPresentedTimingLocked(clientProcessingTimeUs,
                                    renderingTimeUs);
        touchLocked();
    }

    void recordVrrDrop()
    {
        QMutexLocker lock(&m_Lock);
        ++m_Snapshot.pacerDroppedFrames;
        ++m_Snapshot.vrrPacingDroppedFrames;
        touchLocked();
    }

    void recordVrrReadiness(uint64_t atUs, uint64_t latenessUs, bool dropped,
                           uint64_t targetPerMillion, bool capacityLimited,
                           bool decisionValid, bool thresholdedMissPolicy,
                           bool meaningfulMissesOnly = false, bool intervalPolicy = false,
                           const Vrr13::IntervalBuffer::Stats* interval = nullptr)
    {
        QMutexLocker lock(&m_Lock);
        m_ReadinessWindow.record(atUs, latenessUs, dropped);
        const auto intervalStats = interval ? *interval : m_Snapshot.vrrReadiness.interval;
        m_Snapshot.vrrReadiness = m_ReadinessWindow.snapshot(
            0, thresholdedMissPolicy, meaningfulMissesOnly);
        m_Snapshot.vrrReadiness.intervalPolicy = intervalPolicy;
        m_Snapshot.vrrReadiness.interval = intervalStats;
        m_Snapshot.vrrOnTimeTargetPerMillion = targetPerMillion;
        if (decisionValid) m_Snapshot.vrrBufferAtLimit = capacityLimited;
        touchLocked();
    }

    void recordVrrOutcome(bool presented, bool cancelled)
    {
        QMutexLocker lock(&m_Lock);
        recordVrrOutcomeLocked(presented, cancelled);
        touchLocked();
    }

    void recordVrrFrame(const VrrTelemetrySample& sample)
    {
        QMutexLocker lock(&m_Lock);
        m_TimingGraph.record(sample.graph);

        if (sample.motionDiscontinuity) {
            m_LastMotionSubmissionUs = m_LastMotionIntervalUs = 0;
        }
        if (sample.presented && !sample.cancelled && sample.submissionUs) {
            if (m_LastMotionSubmissionUs && sample.submissionUs > m_LastMotionSubmissionUs) {
                const uint64_t interval = sample.submissionUs - m_LastMotionSubmissionUs;
                if (m_LastMotionIntervalUs) {
                    ++m_Snapshot.vrrMotionPairs;
                    const uint64_t jerk = std::max(interval, m_LastMotionIntervalUs) -
                        std::min(interval, m_LastMotionIntervalUs);
                    m_Snapshot.vrrMotionHitches += jerk > 2000;
                }
                m_LastMotionIntervalUs = interval;
            }
            else {
                m_LastMotionIntervalUs = 0;
            }
            m_LastMotionSubmissionUs = sample.submissionUs;
        }
        ++m_Snapshot.vrrEligibleFrames;
        m_Snapshot.vrrCadenceIntervals = sample.cadenceIntervals;
        m_Snapshot.vrrCadenceHitches = sample.cadenceHitches;
        m_Snapshot.vrrEstimatedCadenceIntervals = sample.estimatedCadenceIntervals;
        m_Snapshot.vrrEstimatedCadenceHitches = sample.estimatedCadenceHitches;
        if (sample.prepareLate) {
            ++m_Snapshot.vrrPrepareLateFrames;
            addPrepareLatenessLocked(sample.preparationLatenessUs);
        }
        if (sample.targetWaitEntryLate) {
            ++m_Snapshot.vrrTargetWaitEntryLateFrames;
        }
        // Submission error is meaningful only for output that was actually
        // presented. Cancelled submissions are reported separately.
        if (sample.presented && !sample.cancelled) {
            addSubmitErrorLocked(sample.submitErrorUs);
        }
        if (sample.spacingCorrected) {
            ++m_Snapshot.vrrSpacingCorrections;
        }
        recordVrrOutcomeLocked(sample.presented, sample.cancelled);
        if (sample.presented && !sample.cancelled) {
            m_Snapshot.vrrQueueResidenceUs += sample.queueResidenceUs;
            m_Snapshot.vrrDecodeWaitUs += sample.decodeWaitUs;
            m_Snapshot.vrrBufferUs += sample.bufferUs;
            m_Snapshot.vrrPreparationUs += sample.preparationUs;
            m_Snapshot.vrrPresentCallUs += sample.presentCallUs;
            if (sample.gpuReadyWaitValid) {
                m_Snapshot.vrrGpuReadyWaitUs += sample.gpuReadyWaitUs;
                ++m_Snapshot.vrrGpuReadyWaitFrames;
            }
            m_Snapshot.vrrLatchedFrames += sample.latched;
            const uint64_t priorQueueUs = m_Snapshot.totalQueuePacingTimeUs;
            recordPresentedTimingLocked(sample.clientProcessingTimeUs,
                                        sample.renderingTimeUs, sample.decodeWaitUs);
            m_Snapshot.vrrQueuePacingUs += m_Snapshot.totalQueuePacingTimeUs - priorQueueUs;
            ++m_Snapshot.vrrPresentedFrames;
        }

        touchLocked();
        m_Snapshot.vrrStateSequence = m_Snapshot.sequence;
        m_Snapshot.vrrStateSampleTimeUs = sample.decisionTimeUs;
        m_Snapshot.vrrReadinessBudgetUs = sample.readinessBudgetUs;
        m_Snapshot.vrrTimingBudgetUs = sample.timingBudgetUs;
        m_Snapshot.vrrRenderLeadUs = sample.renderLeadUs;
        m_Snapshot.vrrRenderWakeLeadUs = sample.renderWakeLeadUs;
        m_Snapshot.vrrTargetWakeLeadUs = sample.targetWakeLeadUs;
        m_Snapshot.vrrGuardUs = sample.guardUs;
        m_Snapshot.vrrSourcePeriodUs = sample.sourcePeriodUs;
        m_Snapshot.vrrAppliedBufferUs = sample.bufferUs;
        m_Snapshot.vrrAppliedSmoothingUs = sample.smoothingUs;
        m_Snapshot.vrrBufferCapUs = sample.bufferCapUs;
        m_Snapshot.vrrGpuReadinessLeadUs = sample.gpuReadinessLeadUs;
    }

private:
    Vrr13::ReadinessWindow m_ReadinessWindow;
    static constexpr size_t kPrepareLatenessSampleCount = 128;
    static constexpr size_t kSubmitErrorSampleCount = 128;

    static size_t percentileIndex(size_t count, size_t percentile)
    {
        // Use the nearest-rank definition. count is nonzero at each call.
        return ((count * percentile + 99) / 100) - 1;
    }

    void touchLocked()
    {
        ++m_Snapshot.sequence;
    }

    void recordVrrOutcomeLocked(bool presented, bool cancelled)
    {
        if (cancelled) {
            ++m_Snapshot.vrrPresentCancelledFrames;
        }
        else if (!presented) {
            ++m_Snapshot.vrrPresentFailedFrames;
        }
    }

    void recordPresentedTimingLocked(uint64_t clientProcessingTimeUs,
                                     uint64_t renderingTimeUs,
                                     uint64_t decodeWaitUs = 0)
    {
        // GPU decode synchronization remains in internal client timing, but
        // is neither rendering nor the queue delay shown in the overlay.
        const uint64_t boundedRenderingTimeUs = std::min(
            renderingTimeUs, clientProcessingTimeUs);
        m_Snapshot.totalClientProcessingTimeUs += clientProcessingTimeUs;
        m_Snapshot.totalRenderingTimeUs += boundedRenderingTimeUs;
        m_Snapshot.totalQueuePacingTimeUs +=
            clientProcessingTimeUs - boundedRenderingTimeUs -
            std::min(decodeWaitUs, clientProcessingTimeUs - boundedRenderingTimeUs);
        ++m_Snapshot.renderedFrames;
    }

    void addPrepareLatenessLocked(uint64_t latenessUs)
    {
        m_PrepareLatenessSamples[m_NextPrepareLatenessSample] = latenessUs;
        m_NextPrepareLatenessSample =
            (m_NextPrepareLatenessSample + 1) % kPrepareLatenessSampleCount;
        m_PrepareLatenessSampleSize = std::min(
            m_PrepareLatenessSampleSize + 1, kPrepareLatenessSampleCount);
    }

    void populatePrepareLatenessPercentilesLocked(
        PacerTelemetrySnapshot& snapshot) const
    {
        if (m_PrepareLatenessSampleSize == 0) {
            return;
        }

        std::array<uint64_t, kPrepareLatenessSampleCount> sortedSamples =
            m_PrepareLatenessSamples;
        std::sort(sortedSamples.begin(),
                  sortedSamples.begin() + m_PrepareLatenessSampleSize);
        snapshot.vrrPrepareLatenessP50Us = sortedSamples[
            percentileIndex(m_PrepareLatenessSampleSize, 50)];
        snapshot.vrrPrepareLatenessP95Us = sortedSamples[
            percentileIndex(m_PrepareLatenessSampleSize, 95)];
        snapshot.vrrPrepareLatenessP99Us = sortedSamples[
            percentileIndex(m_PrepareLatenessSampleSize, 99)];
    }

    void addSubmitErrorLocked(int64_t errorUs)
    {
        m_SubmitErrorSamples[m_NextSubmitErrorSample] = errorUs;
        m_NextSubmitErrorSample =
            (m_NextSubmitErrorSample + 1) % kSubmitErrorSampleCount;
        m_SubmitErrorSampleSize = std::min(
            m_SubmitErrorSampleSize + 1, kSubmitErrorSampleCount);
    }

    void populateSubmitErrorPercentilesLocked(
        PacerTelemetrySnapshot& snapshot) const
    {
        if (m_SubmitErrorSampleSize == 0) {
            return;
        }

        std::array<int64_t, kSubmitErrorSampleCount> sortedSamples =
            m_SubmitErrorSamples;
        std::sort(sortedSamples.begin(),
                  sortedSamples.begin() + m_SubmitErrorSampleSize);
        snapshot.vrrSubmitErrorP50Us = sortedSamples[
            percentileIndex(m_SubmitErrorSampleSize, 50)];
        snapshot.vrrSubmitErrorP95Us = sortedSamples[
            percentileIndex(m_SubmitErrorSampleSize, 95)];
        snapshot.vrrSubmitErrorP99Us = sortedSamples[
            percentileIndex(m_SubmitErrorSampleSize, 99)];
        snapshot.vrrSubmitErrorMaxUs = sortedSamples[
            m_SubmitErrorSampleSize - 1];
    }

    mutable QMutex m_Lock;
    PacerTelemetrySnapshot m_Snapshot;
    Overlay::TimingGraphHistory m_TimingGraph;
    std::shared_ptr<CapturePresentationHistory> m_CaptureHistory;
    uint64_t m_LastMotionSubmissionUs = 0;
    uint64_t m_LastMotionIntervalUs = 0;
    std::array<uint64_t, kPrepareLatenessSampleCount> m_PrepareLatenessSamples {};
    size_t m_NextPrepareLatenessSample = 0;
    size_t m_PrepareLatenessSampleSize = 0;
    std::array<int64_t, kSubmitErrorSampleCount> m_SubmitErrorSamples {};
    size_t m_NextSubmitErrorSample = 0;
    size_t m_SubmitErrorSampleSize = 0;
};
