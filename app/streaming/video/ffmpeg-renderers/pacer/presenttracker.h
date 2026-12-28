#pragma once

#include "../../frameidentity.h"
#include <Limelight.h>
#include <array>
#include <cstddef>

// Serialized by CapturePresentationHistory. No AVFrame or GPU resources survive
// submission here. Only exact host entries count, even if RTP extrapolation is
// already possible when the display report arrives.
class PresentTracker {
public:
    struct Totals {
        uint64_t displayUs = 0, displaySamples = 0;
        uint64_t estimateUs = 0, estimateSamples = 0;
    };

    PresentTracker(decltype(&LiGetFrameCaptureTimeUs) lookup, decltype(&LiGetClockSyncStats) clock)
        : m_Lookup(lookup), m_Clock(clock) {}

    void reset()
    {
        m_Pending = {};
        m_Count = 0;
        m_LastId = 0;
    }

    void trackPresent(uint64_t id, FrameIdentity frame, uint64_t submittedUs)
    {
        if (!frame.valid || !submittedUs || !id) return;
        // Vulkan IDs increase throughout the renderer lifetime.
        if (id <= m_LastId) return;
        m_LastId = id;
        auto& entry = m_Pending[id % Capacity];
        if (!entry.id) ++m_Count;
        entry = {id, frame, submittedUs, 0, false};
    }

    void notifyDisplayed(uint64_t id, uint64_t timeUs, bool estimated)
    {
        auto& entry = m_Pending[id % Capacity];
        if (!id || entry.id != id || timeUs < entry.submittedUs ||
                (entry.displayedUs && (!entry.estimated || estimated))) return;
        entry.displayedUs = timeUs;
        entry.estimated = estimated;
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
                    ((!entry.displayedUs || entry.estimated) && entry.id <= discardThrough)) {
                retire(entry);
                continue;
            }
            if (!entry.displayedUs || entry.displayedUs > nowUs ||
                    clock.state != CLOCK_SYNC_STATE_SYNCED) continue;

            uint64_t captureUs;
            if (m_Lookup(entry.frame.frameNumber, entry.frame.rtpTimestamp, &captureUs) !=
                    FRAME_TIMING_EXACT) continue;
            if (captureUs && captureUs <= entry.submittedUs) {
                const auto latency = entry.displayedUs - captureUs;
                if (entry.estimated) {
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
    struct Entry {
        uint64_t id;
        FrameIdentity frame;
        uint64_t submittedUs, displayedUs;
        bool estimated;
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
    Totals m_Totals;
    decltype(&LiGetFrameCaptureTimeUs) m_Lookup;
    decltype(&LiGetClockSyncStats) m_Clock;
};
