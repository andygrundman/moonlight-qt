#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_set>

#include "../../timinggraph.h"
#include "../ivrrframepresenter.h"
#include "vrr/refreshslots.h"

// Model input is deliberately independent of scheduler deadlines, occupancy
// counters and the latency-mode setting. Only accepted targets count.
struct CaptureDisplayHints {
    uint64_t periodUs = 0, targetUs = 0, nextRefreshUs = 0;
    uint64_t layerEarliestUs = 0, discardThroughId = 0;
    bool fifo = false;
};

enum class CaptureModel { None, Refresh, RecentReports, DisplayLink, PairedTargets };

struct CaptureLatencyWindow {
    uint64_t medianLowUs = 0, medianHighUs = 0, p95LowUs = 0, p95HighUs = 0;
    bool valid = false;
    bool rangeOnly = false;
    double meanLowUs = 0, meanHighUs = 0;
};

struct CaptureLatencyStats {
    bool valid = false;
    Vrr13::PresentationTimeKind displayKind = Vrr13::PresentationTimeKind::Unavailable;
    uint64_t medianUs = 0;
    uint64_t p95Us = 0;
    uint64_t uncertaintyUs = 0;
    size_t eligible = 0;
    size_t displayed = 0;
    size_t predicted = 0;
    CaptureModel model = CaptureModel::None;
    CaptureLatencyWindow displayWindow;
    VrrNativePresentationBackend backend = VrrNativePresentationBackend::Unknown;
    // Without a negotiated clock only the local decoder-to-display span
    // can replace the decoder-to-Present term of the stage average.
    bool fromDecoderOutput = false;
    double meanUs = 0;
};

// PacerTelemetry serializes access. The present ID can arrive several frames
// later, so keep the submission and its display result in the same record.
class CaptureLatency {
public:
    void clear()
    {
        m_Next = m_Size = 0;
        m_LastId = m_DiscardThroughId = 0;
        m_HaveId = false;
        m_Captures.clear();
    }

    void record(const Overlay::TimingGraphInput& event, uint64_t hostStartUs,
                int64_t offsetUs, uint64_t uncertaintyUs, uint64_t displayUncertaintyUs,
                Vrr13::PresentationTimeKind displayKind = Vrr13::PresentationTimeKind::DisplayEvent,
                uint64_t fixedPeriodNs = 0, CaptureDisplayHints hints = {})
    {
        using Vrr13::PresentationTimeKind;
        if (event.refreshDisjoint || (event.backend && event.backend != m_Backend)) {
            clear();
            m_Backend = event.backend;
        }

        bool newSubmission = event.submitted && event.submissionUs;
        if (newSubmission && event.idValid) {
            if (m_HaveId && event.submissionId < m_LastId) {
                clear();
            }
            newSubmission = !m_HaveId || event.submissionId != m_LastId;
            m_LastId = event.submissionId;
            m_HaveId = true;
        }

        m_DiscardThroughId = (std::max)(m_DiscardThroughId, hints.discardThroughId);
        if (newSubmission && hostStartUs && m_Captures.count(hostStartUs) == 0) {
            uint64_t captureUs;
            if (mapCaptureTime(hostStartUs, offsetUs, captureUs) &&
                    captureUs <= event.submissionUs &&
                    event.submissionUs - captureUs < WindowUs) {
                if (m_Size == m_Samples.size()) {
                    m_Captures.erase(m_Samples[m_Next].hostStartUs);
                }
                m_Captures.insert(hostStartUs);
                m_Samples[m_Next] = {event.submissionUs, event.submissionId,
                                     hostStartUs, captureUs, uncertaintyUs, 0, 0, 0, fixedPeriodNs, event.idValid,
                                     PresentationTimeKind::Unavailable,
                                     hints.periodUs, hints.targetUs, hints.nextRefreshUs, hints.fifo};
                m_Next = (m_Next + 1) % m_Samples.size();
                m_Size = (std::min)(m_Size + 1, m_Samples.size());
            }
        }

        // A reference belongs to SyncRefreshCount, potentially many refreshes
        // away from the image. Match its PresentCount first, then project only
        // a synchronized fixed-refresh submission in this output epoch.
        const bool refresh = event.refreshValid && !event.refreshDisjoint &&
            displayKind == PresentationTimeKind::RefreshReference;
        if (!refresh && (!event.displayValid || !event.displayUs ||
                (displayKind != PresentationTimeKind::DisplayEvent &&
                 displayKind != PresentationTimeKind::DisplayEstimate))) return;

        const auto id = refresh ? event.refreshReportedId : event.displayId;
        for (size_t i = 0; i < m_Size; ++i) {
            auto& sample = m_Samples[(m_Next + m_Samples.size() - 1 - i) % m_Samples.size()];
            if (!sample.idValid) continue;
            if (sample.id < id) break;
            if (sample.id != id) continue;
            if (sample.evidenceTime() && !(displayKind == PresentationTimeKind::DisplayEvent &&
                    sample.displayKind == PresentationTimeKind::DisplayEstimate)) break;

            if (hints.layerEarliestUs && event.displayValid &&
                    event.backend == uint32_t(VrrNativePresentationBackend::SampleLayer)) {
                // The layer changed pixels sometime between these reads.
                // Neither boundary alone is a display timestamp.
                if (hints.layerEarliestUs >= sample.submissionUs &&
                        hints.layerEarliestUs <= event.displayUs &&
                        event.displayUs - sample.submissionUs <= MaxReportAgeUs) {
                    sample.layerEarliestUs = hints.layerEarliestUs;
                    sample.displayObservedUs = event.displayUs;
                    sample.displayKind = PresentationTimeKind::DisplayEstimate;
                }
                break;
            }

            if (refresh && !sample.fixedPeriodNs) {
                // With variable refresh or tearing the ID still proves the
                // image arrived between Present entry and this successful
                // poll. Store the first bound only, never a made-up midpoint.
                if (freshDxgiReport(event.refreshObservedUs, sample.submissionUs)) {
                    sample.displayObservedUs = event.refreshObservedUs;
                    sample.displayKind = PresentationTimeKind::DisplayEstimate;
                }
                break;
            }
            const auto endUs = refresh ? projectRefresh(event, sample.submissionUs, sample.fixedPeriodNs)
                                       : event.displayUs;
            if (endUs >= sample.submissionUs && endUs - sample.submissionUs < DisplayFreshnessUs) {
                sample.displayUs = endUs;
                sample.displayObservedUs = refresh ? event.refreshObservedUs : 0;
                sample.displayUncertaintyUs = refresh ?
                    (std::max)(endUs - sample.submissionUs, event.refreshObservedUs - endUs) :
                    displayUncertaintyUs;
                sample.displayKind = refresh ? PresentationTimeKind::DisplayEstimate : displayKind;
            }
            break;
        }
    }

    CaptureLatencyStats stats(uint64_t nowUs) const
    {
        using Vrr13::PresentationTimeKind;
        CaptureLatencyStats stats;
        stats.backend = VrrNativePresentationBackend(m_Backend);
        uint64_t latestEvidence = 0;
        for (size_t i = 0; i < m_Size; ++i) {
            const auto& sample = m_Samples[i];
            if (!inWindow(nowUs, sample.evidenceTime(), DisplayFreshnessUs)) continue;
            latestEvidence = (std::max)(latestEvidence, sample.evidenceTime());
            if (stats.displayKind != PresentationTimeKind::DisplayEvent)
                stats.displayKind = sample.displayKind;
        }
        // A paused scene doesn't become a feedback outage. Require new
        // submissions beyond the normal lag of delayed presentation reports.
        if (m_Size && (!latestEvidence || (recent(0).submissionUs > latestEvidence &&
                recent(0).submissionUs - latestEvidence > 250000))) {
            auto prediction = modelMissingReports(nowUs);
            if (prediction.valid) return prediction;
        }
        const bool useDisplay = stats.displayKind != PresentationTimeKind::Unavailable;
        const auto coverageKind = useDisplay ? stats.displayKind : PresentationTimeKind::DisplayEvent;

        const bool boundDisplay = stats.displayKind == PresentationTimeKind::DisplayEstimate;
        std::array<uint64_t, Capacity> sorted, earliest, latest;
        size_t count = 0, bounded = 0;
        uint64_t totalUs = 0;
        double totalLowUs = 0, totalHighUs = 0;
        for (size_t i = 0; i < m_Size; ++i) {
            const auto& sample = m_Samples[i];
            if (!inWindow(nowUs, sample.submissionUs, WindowUs)) {
                continue;
            }
            ++stats.eligible;
            const bool displayed = sample.displayKind == coverageKind &&
                inWindow(nowUs, sample.evidenceTime(), WindowUs);
            stats.displayed += displayed;
            if (useDisplay && !displayed) continue;

            const uint64_t endUs = useDisplay ? sample.displayUs : sample.submissionUs;
            if (endUs) {
                sorted[count++] = endUs - sample.captureUs;
                totalUs += endUs - sample.captureUs;
            }
            stats.uncertaintyUs = (std::max)(stats.uncertaintyUs, addSaturating(sample.clockUncertaintyUs,
                useDisplay ? sample.displayUncertaintyUs : 0));
            if (boundDisplay && sample.displayObservedUs && sample.displayObservedUs <= nowUs) {
                // The matched event cannot precede this frame's Present entry
                // or follow this poll. Expand only for clock/µs quantization;
                // never reflect late polling back across the point estimate.
                const uint64_t error = addSaturating(sample.clockUncertaintyUs, 1);
                const uint64_t submit = (std::max)(sample.layerEarliestUs, sample.submissionUs) - sample.captureUs;
                earliest[bounded] = submit - (std::min)(submit, error);
                latest[bounded] = addSaturating(sample.displayObservedUs - sample.captureUs, error);
                totalLowUs += earliest[bounded];
                totalHighUs += latest[bounded];
                ++bounded;
            }
        }

        if (count) {
            std::sort(sorted.begin(), sorted.begin() + count);
            stats.valid = true;
            stats.meanUs = double(totalUs) / count;
            const size_t median = (count - 1) / 2, p95 = (count * 95 + 99) / 100 - 1;
            stats.medianUs = sorted[median];
            stats.p95Us = sorted[p95];
        }
        if (bounded && bounded == stats.displayed) {
            // Quantile bounds use the same frames, but the order of the
            // lower, estimated and upper timestamps need not agree. If any
            // matched frame lacks a point estimate, show only the ranges.
            std::sort(earliest.begin(), earliest.begin() + bounded);
            std::sort(latest.begin(), latest.begin() + bounded);
            const size_t median = (bounded - 1) / 2, p95 = (bounded * 95 + 99) / 100 - 1;
            stats.displayWindow = {earliest[median], latest[median], earliest[p95], latest[p95],
                                   true, bounded != count, totalLowUs / bounded, totalHighUs / bounded};
            stats.valid = true;
        }
        return stats;
    }

private:
    static constexpr uint64_t MaxReportAgeUs = 100000;
    static constexpr uint64_t WindowUs = 5000000;
    static constexpr uint64_t DisplayFreshnessUs = 2000000;
    // Keep the full five seconds at the CLI's 480 FPS limit.
    static constexpr size_t Capacity = 2560;

public:
    // Both capture clocks use the same DXGI evidence and rejection rules.
    static bool freshDxgiReport(uint64_t observedUs, uint64_t submitUs)
    {
        return observedUs >= submitUs && observedUs - submitUs <= MaxReportAgeUs;
    }

    static uint64_t projectRefresh(const Overlay::TimingGraphInput& event,
                                   uint64_t submitUs, uint64_t periodNs)
    {
        const auto observed = event.refreshObservedUs;
        const auto anchor = event.refreshTimeUs;
        if (!periodNs || periodNs > MaxReportAgeUs * 1000 || !anchor ||
                observed < anchor || observed - anchor > MaxReportAgeUs ||
                !freshDxgiReport(observed, submitUs)) return 0;

        // Unwrap just the short signed 32-bit refresh distance. Reject a
        // stale or impossible projection rather than clamping it to the poll.
        const uint32_t ticks = uint32_t(event.refreshPresentSequence - event.refreshSyncSequence);
        const int64_t delta = ticks <= INT32_MAX ? int64_t(ticks) : int64_t(ticks) - (1LL << 32);
        const uint64_t offset = (uint64_t(delta < 0 ? -delta : delta) * periodNs + 500) / 1000;
        if (delta < 0 ? offset >= anchor : offset > observed - anchor) return 0;
        const auto refresh = delta < 0 ? anchor - offset : anchor + offset;
        return refresh >= submitUs ? refresh : 0;
    }

private:
    static uint64_t addSaturating(uint64_t a, uint64_t b)
    {
        return a + (std::min)(b, (std::numeric_limits<uint64_t>::max)() - a);
    }

    static bool inWindow(uint64_t nowUs, uint64_t sampleUs, uint64_t windowUs)
    {
        return sampleUs && nowUs >= sampleUs && nowUs - sampleUs < windowUs;
    }

    static bool mapCaptureTime(uint64_t hostUs, int64_t offsetUs, uint64_t& clientUs)
    {
        if (offsetUs < 0) {
            const auto magnitude = static_cast<uint64_t>(-(offsetUs + 1)) + 1;
            if (magnitude >= hostUs) {
                return false;
            }
            clientUs = hostUs - magnitude;
        }
        else {
            const auto offset = static_cast<uint64_t>(offsetUs);
            if (hostUs > (std::numeric_limits<uint64_t>::max)() - offset) {
                return false;
            }
            clientUs = hostUs + offset;
        }
        return true;
    }

    struct Sample {
        uint64_t submissionUs, id, hostStartUs, captureUs, clockUncertaintyUs;
        uint64_t displayUs, displayUncertaintyUs, displayObservedUs;
        uint64_t fixedPeriodNs;
        bool idValid;
        Vrr13::PresentationTimeKind displayKind;
        uint64_t periodUs, targetUs, nextRefreshUs;
        bool fifo;
        uint64_t layerEarliestUs = 0;

        uint64_t evidenceTime() const { return displayUs ? displayUs : displayObservedUs; }
    };

    const Sample& recent(size_t n) const
    {
        return m_Samples[(m_Next + Capacity - 1 - n) % Capacity];
    }

    // Run at HUD sampling time only. Forecast the unreported suffix, never
    // fill holes inside a measured population. A delayed real report can
    // supersede the entire forecast without having to undo a learned sample.
    CaptureLatencyStats modelMissingReports(uint64_t nowUs) const
    {
        CaptureLatencyStats result;
        const auto& last = recent(0);
        if (!inWindow(nowUs, last.submissionUs, DisplayFreshnessUs)) return {};
        const uint64_t period = last.periodUs;
        const bool fixed = period >= 1000 && period <= 100000;
        const bool layer = m_Backend == uint32_t(VrrNativePresentationBackend::SampleLayer);
        const bool metal = m_Backend == uint32_t(VrrNativePresentationBackend::Metal);
        uint64_t previousLow = 0, previousHigh = 0;
        size_t suffix = 0, trained = 0;
        std::array<int64_t, 32> delay;
        for (size_t i = 0; i < m_Size; ++i) {
            const auto& s = recent(i);
            if (s.periodUs != period || s.fifo != last.fifo ||
                    !inWindow(nowUs, s.submissionUs, WindowUs) ||
                    (i && (recent(i - 1).submissionUs < s.submissionUs ||
                           recent(i - 1).submissionUs - s.submissionUs > 250000)) ||
                    (s.idValid && m_DiscardThroughId && s.id <= m_DiscardThroughId)) break;
            if (!s.evidenceTime() && !previousLow) {
                ++suffix;
                continue;
            }
            // Never train on our own predictions, on an observation bracket
            // alone, or on an earlier mode. Learn the residual after any
            // accepted native target, so its wait isn't added twice.
            if (!s.displayUs || s.displayUs > nowUs) break;
            if (!previousLow) previousLow = previousHigh = s.displayUs;
            if (!inWindow(last.submissionUs, s.displayUs, DisplayFreshnessUs)) break;
            const auto base = (std::max)(s.submissionUs, s.targetUs);
            if (base - s.submissionUs <= MaxReportAgeUs && s.displayUs - s.submissionUs <= MaxReportAgeUs) {
                // A requested time can be later than the actual flip.
                // Filtering early flips would systematically inflate the lag.
                delay[trained++] = int64_t(s.displayUs - s.submissionUs) - int64_t(base - s.submissionUs);
            }
            if (trained == delay.size()) break;
        }
        if (!suffix) return {};
        const bool learned = trained >= 8;
        // With variable refresh, consecutive drawable or accepted native
        // targets can illustrate the cost of waiting until the next target.
        // Never extrapolate from the nominal maximum or CPU submission rate.
        const bool pairedTargets = !learned && !fixed;
        const auto target = [metal, layer](const Sample& sample) {
            return metal || layer ? sample.nextRefreshUs : sample.targetUs;
        };
        std::sort(delay.begin(), delay.begin() + trained);
        // These are scenarios, not confidence limits. With no reports use
        // the fixed pacer's initial cutoff, unknown refresh phase (0..T),
        // and show the effect of a possible additional compositor hold (0..T).
        // With reports reuse the recent residual distribution instead.
        const uint64_t cutoff = (std::min)(period / 2, Vrr13::RefreshSlots::DefaultCutoffLeadUs);
        const int64_t fast = learned ? delay[trained / 20] : int64_t(cutoff);
        const int64_t slow = learned ? delay[trained - 1 - trained / 20] : int64_t(cutoff + 2 * period);
        std::array<uint64_t, Capacity> lows, highs, centers;
        double totalLow = 0, totalHigh = 0;
        bool usedDisplayLink = false;
        for (size_t n = suffix; n; --n) {
            const auto& s = recent(n - 1);
            if (s.submissionUs > UINT64_MAX - 4 * MaxReportAgeUs ||
                    s.targetUs > s.submissionUs + MaxReportAgeUs) return {};
            const auto base = (std::max)(s.submissionUs, s.targetUs);
            const auto advance = int64_t(base - s.submissionUs);
            uint64_t low = s.submissionUs + (std::max<int64_t>)(0, advance + fast);
            uint64_t high = s.submissionUs + (std::max<int64_t>)(0, advance + slow);
            if (pairedTargets || (!learned && (layer || metal) && s.nextRefreshUs)) {
                low = target(s);
                if (low <= s.submissionUs || low - s.submissionUs > MaxReportAgeUs) continue;
                // Immediate layer images can be superseded before display.
                if (layer && n > 1 && recent(n - 2).submissionUs < low) continue;
                if (pairedTargets) {
                    if (n == 1) continue;
                    const auto& next = recent(n - 2);
                    high = target(next);
                    if (high <= low || high <= next.submissionUs ||
                            high - s.submissionUs > MaxReportAgeUs) continue;
                }
                else {
                    high = low + period;
                    usedDisplayLink = true;
                }
            }
            // Matched delays already include the queue. Applying a second
            // queue to that distribution would ratchet up the reported age.
            if (!learned && fixed && s.fifo && previousLow) {
                // Each accepted FIFO predecessor consumes a refresh. An idle
                // gap drains the backlog. Mailbox submissions can replace it.
                low = (std::max)(low, previousLow + period);
                high = (std::max)(high, previousHigh + period);
            }
            if (high - s.submissionUs > MaxReportAgeUs) return {};
            previousLow = low;
            previousHigh = high;
            if (high > nowUs) continue;
            const auto err = s.clockUncertaintyUs;
            const auto age = low - s.captureUs;
            if (learned) {
                centers[result.predicted] = s.submissionUs - s.captureUs +
                    (std::max<int64_t>)(0, advance + delay[(trained - 1) / 2]);
            }
            lows[result.predicted] = age - (std::min)(age, err);
            highs[result.predicted] = addSaturating(high - s.captureUs, err);
            totalLow += low - s.captureUs;
            totalHigh += high - s.captureUs;
            ++result.predicted;
        }
        const auto count = result.predicted;
        if (!count) return {};
        std::sort(lows.begin(), lows.begin() + count);
        std::sort(highs.begin(), highs.begin() + count);
        const size_t median = (count - 1) / 2;
        if (learned) {
            std::nth_element(centers.begin(), centers.begin() + median, centers.begin() + count);
            result.medianUs = centers[median];
        }
        result.valid = true;
        result.backend = VrrNativePresentationBackend(m_Backend);
        result.displayKind = Vrr13::PresentationTimeKind::DisplayEstimate;
        result.model = learned ? CaptureModel::RecentReports :
            (pairedTargets ? CaptureModel::PairedTargets :
             (usedDisplayLink ? CaptureModel::DisplayLink : CaptureModel::Refresh));
        // A tail percentile of hypothetical ages would imply observed stalls.
        result.displayWindow = {lows[median], highs[median], 0, 0,
                                true, true, totalLow / count, totalHigh / count};
        result.eligible = suffix;
        return result;
    }

    std::array<Sample, Capacity> m_Samples;
    std::unordered_set<uint64_t> m_Captures;
    size_t m_Next = 0, m_Size = 0;
    uint64_t m_LastId = 0, m_DiscardThroughId = 0;
    uint32_t m_Backend = 0;
    bool m_HaveId = false;
};
