#pragma once

#include "../../frameidentity.h"
#include "../../sptplatency.h"
#include "capturelatency.h"
#include <Limelight.h>
#include <array>
#include <cstddef>

// Serialized by CapturePresentationHistory. No AVFrame or GPU resources survive
// submission here. Only exact host entries count, even if RTP extrapolation is
// already possible when the display report arrives.
class PresentTracker {
public:
    using Totals = SptpLatencyTotals;

    PresentTracker(decltype(&LiGetFrameCaptureTimeUs) lookup, decltype(&LiGetClockSyncStats) clock)
        : m_Lookup(lookup), m_Clock(clock) {}

    void reset()
    {
        m_Pending = {};
        m_Count = 0;
        m_LastId = 0;
    }

    void trackPresent(uint64_t id, FrameIdentity frame, uint64_t submittedUs, uint64_t fixedPeriodNs = 0)
    {
        if (!submittedUs || !id) return;
        // IDs increase within a presenter epoch.
        if (id <= m_LastId) return;
        m_LastId = id;
        if (!frame.valid) return;
        auto& entry = m_Pending[id % Capacity];
        if (!entry.id) ++m_Count;
        entry = {id, frame, submittedUs, 0, Endpoint::Display, fixedPeriodNs};
    }

    enum class DisplaySource { Event, Gamescope, MoltenVK };

    void notifyDisplayed(uint64_t id, uint64_t timeUs, DisplaySource source = DisplaySource::Event)
    {
        auto& entry = m_Pending[id % Capacity];
        if (!id || entry.id != id || timeUs < entry.submittedUs ||
                (entry.endpointUs && (entry.endpoint != Endpoint::Gamescope || source != DisplaySource::Event))) return;
        entry.endpointUs = timeUs;
        entry.endpoint = source == DisplaySource::MoltenVK ? Endpoint::MoltenVK :
                         source == DisplaySource::Gamescope ? Endpoint::Gamescope : Endpoint::Display;
    }

    void recordDxgi(const Overlay::TimingGraphInput& event, FrameIdentity frame, uint64_t periodNs)
    {
        if (event.refreshDisjoint) reset();
        if (event.submitted && event.idValid && event.submissionUs) {
            // Extend DXGI's UINT counter across wrap. A zero before the first
            // accepted present and repeated GetLastPresentCount values are not
            // new frame identities. Advance even if decoder metadata is missing.
            const uint32_t advance = uint32_t(event.submissionId - m_LastId);
            if (advance && (!m_LastId || advance <= INT32_MAX)) {
                trackPresent(m_LastId + advance, frame, event.submissionUs, periodNs);
            }
        }
        if (event.refreshDisjoint || !event.refreshValid) return;
        auto& entry = m_Pending[event.refreshReportedId % Capacity];
        if (!entry.id || uint32_t(entry.id) != event.refreshReportedId || entry.endpointUs ||
                !CaptureLatency::freshDxgiReport(event.refreshObservedUs, entry.submittedUs)) return;

        // The report can describe an older submission with different flags.
        // Never apply the polling frame's period to that earlier frame.
        if (entry.fixedPeriodNs) {
            entry.endpointUs = CaptureLatency::projectRefresh(event, entry.submittedUs, entry.fixedPeriodNs);
            entry.endpoint = Endpoint::DxgiEstimate;
        }
        else {
            // Freeze the first matching poll even if capture metadata is late.
            entry.endpointUs = event.refreshObservedUs;
            entry.endpoint = Endpoint::DxgiRange;
        }
    }

    void processPending(uint64_t nowUs, uint64_t discardThrough = 0)
    {
        if (!m_Count) return;
        CLOCK_SYNC_STATS clock{};
        if (!m_Clock(&clock) || clock.resets != m_Resets) {
            m_Resets = clock.resets;
            reset();
            return;
        }
        for (auto& entry : m_Pending) {
            if (!entry.id) continue;
            // A stats snapshot can sample nowUs before acquiring the history lock.
            if (nowUs < entry.submittedUs) continue;
            if (nowUs - entry.submittedUs > MaxAgeUs ||
                    ((!entry.endpointUs || entry.endpoint == Endpoint::Gamescope) && entry.id <= discardThrough)) {
                retire(entry);
                continue;
            }
            if (!entry.endpointUs || entry.endpointUs > nowUs ||
                    clock.state != CLOCK_SYNC_STATE_SYNCED) continue;

            uint64_t captureUs;
            if (m_Lookup(entry.frame.frameNumber, entry.frame.rtpTimestamp, &captureUs) !=
                    FRAME_TIMING_EXACT) continue;
            if (captureUs && captureUs <= entry.submittedUs) {
                const auto latency = entry.endpointUs - captureUs;
                if (entry.endpoint == Endpoint::DxgiRange) {
                    // Include clock uncertainty, microsecond quantization and
                    // drift back to capture (500 ppm clock + 500 ppm fit).
                    const uint64_t age = nowUs - captureUs;
                    const uint64_t error = (uint64_t(clock.uncertaintyNs) + 999) / 1000 +
                                           (age + 999) / 1000 + 1;
                    const uint64_t low = entry.submittedUs - captureUs;
                    m_Totals.dxgiLowUs += low > error ? low - error : 0;
                    m_Totals.dxgiHighUs += latency + error;
                    ++m_Totals.dxgiRangeSamples;
                }
                else if (entry.endpoint == Endpoint::DxgiEstimate) {
                    m_Totals.dxgiEstimateUs += latency;
                    ++m_Totals.dxgiEstimateSamples;
                }
                else if (entry.endpoint == Endpoint::MoltenVK) {
                    m_Totals.moltenVkEstimateUs += latency;
                    ++m_Totals.moltenVkEstimateSamples;
                }
                else if (entry.endpoint == Endpoint::Gamescope) {
                    m_Totals.estimateUs += latency;
                    ++m_Totals.estimateSamples;
                }
                else {
                    m_Totals.displayUs += latency;
                    ++m_Totals.displaySamples;
                }
            }
            retire(entry);
        }
    }

    Totals totals() const { return m_Totals; }

private:
    enum class Endpoint { Display, Gamescope, MoltenVK, DxgiEstimate, DxgiRange };
    struct Entry {
        uint64_t id;
        FrameIdentity frame;
        uint64_t submittedUs, endpointUs;
        Endpoint endpoint;
        uint64_t fixedPeriodNs;
    };
    void retire(Entry& entry) { entry.id = 0; --m_Count; }

    // Host timing packets can follow video by ~150 ms. Leave room for
    // synchronization startup and reordering without retaining lost entries.
    static constexpr uint64_t MaxAgeUs = 1000000;
    static constexpr size_t Capacity = 512;
    std::array<Entry, Capacity> m_Pending{};
    size_t m_Count = 0;
    uint64_t m_LastId = 0;
    uint32_t m_Resets = 0;
    Totals m_Totals{};
    decltype(&LiGetFrameCaptureTimeUs) m_Lookup;
    decltype(&LiGetClockSyncStats) m_Clock;
};
