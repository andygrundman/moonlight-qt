#pragma once

// These timestamps describe the decoder handoff on every playback path.
// FFmpeg owns the PTS/DTS fields on the underlying AVFrame.

#include "../../../../../settings/vrrtimingoptions.h"

#include "../../../frameidentity.h"
#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>

// Three waiting frames plus the one owned by preparation/presentation.
// Both admission and the delay budget use this same ownership contract.
constexpr size_t VrrMaximumQueuedFrames = 3;
// Largest waiting-frame capacity any timing profile may select (Smooth). The
// decoder surface pool reserves the difference beyond the classic pacer.
constexpr size_t VrrLargestQueuedFrames = 4;

extern "C" {
#include <libavutil/frame.h>
}

struct VrrSessionConfig {
    int displayRefreshHz = 0;
    int streamRateHz = 0;
    // A session preference resolved into the recorded controller parameters.
    // The selected timing profile controls adaptive buffering on every presenter.
    bool smoothFrameTiming = true;
    // Historical policy fixtures only. Live sessions use smoothFrameTiming.
    // Exact replay restores the recorded smoothing mode from its snapshot.
    bool absorbMicrostutter = false;
    // 0: Smooth, 1: Balanced Target, 2: Low Latency, across all VRR rates.
    // The IDs are persisted and therefore remain stable across label changes.
    int latencyMode = 0;
    VrrTimingOptions timingOptions;
    // Experimental activation marker; zero keeps normal policy. The effective
    // profile smoothness target supplies probability (never this marker value).
    bool experimentalBoundedCatchup = false;
    uint64_t experimentalInputPercentilePpm = 0;
    bool vrr18IntervalFeedback = false;
    bool presentAtSourceDeadline = false;
    // V-Sync on a display that is not in variable refresh. A synchronized
    // presenter then shows each frame on a whole refresh; see RefreshSlots.
    bool fixedRefresh = false;
    bool allowTearing = true;
    bool cacheStartupReserve = false;
    std::string calibrationKey;
    std::string calibrationPath;
};

// Resolve the production buffer policy before either calibration identity or
// the worker's controller parameters are constructed.
inline VrrSessionConfig vrrProductionSessionConfig(VrrSessionConfig config)
{
    const auto options = config.timingOptions.resolved(config.latencyMode);
    config.experimentalBoundedCatchup = true;
    config.experimentalInputPercentilePpm = uint64_t(options.targetHundredths) * 100;
    config.vrr18IntervalFeedback = true;
    return config;
}

// A move-only frame record.  Decoder completion is captured while the
// corresponding DECODE_UNIT is still available.  A raw RTP timestamp of zero
// is valid; timestampValid is intentionally separate to make that explicit.
class PacedFrame {
public:
    PacedFrame() = default;

    PacedFrame(AVFrame* frame,
               int frameNumber,
               uint32_t rtpTimestamp,
               bool timestampValid,
               uint64_t decoderOutputUs) :
        m_Frame(frame),
        m_FrameNumber(frameNumber),
        m_RtpTimestamp(rtpTimestamp),
        m_TimestampValid(timestampValid),
        m_DecoderOutputUs(decoderOutputUs),
        m_DecodeCompleteUs(decoderOutputUs)
    {
    }

    PacedFrame(PacedFrame&&) noexcept = default;
    PacedFrame& operator=(PacedFrame&&) noexcept = default;

    AVFrame* frame() const
    {
        return m_Frame.get();
    }

    AVFrame* release()
    {
        return m_Frame.release();
    }

    // Preserve the decode-complete boundary independently of decoder output.
    // Captured controller policy selects which boundary anchors source time.
    void noteGpuReadyUs(uint64_t gpuReadyUs)
    {
        if (!m_DecodeCompletionExact && gpuReadyUs > m_DecodeCompleteUs) {
            m_DecodeCompleteUs = gpuReadyUs;
        }
    }

    // Decode completion as the backend timestamped it when it happened. The
    // bound above is sampled when the pacing worker collects the frame, so it
    // moves with our own schedule: once the playout buffer exceeds one source
    // interval the worker reaches every fast frame after it finished, and the
    // bound reported the worker's arrival as that frame's completion.
    void noteDecodeCompletedUs(uint64_t completedUs)
    {
        m_DecodeCompleteUs = (std::max)(completedUs, m_DecoderOutputUs);
        m_DecodeCompletionExact = true;
    }

    bool decodeCompletionExact() const
    {
        return m_DecodeCompletionExact;
    }

    // The worker may have to block on a decoder/backend completion primitive
    // after this frame leaves the decoder. Keep that service time separate
    // from both immutable decoder output and the conservative completion
    // bound: the controller uses each for a different purpose.
    void noteDecodeSyncWaitUs(uint64_t waitUs)
    {
        m_DecodeSyncWaitUs = waitUs;
    }

    explicit operator bool() const
    {
        return m_Frame != nullptr;
    }

    int frameNumber() const
    {
        return m_FrameNumber;
    }

    uint32_t rtpTimestamp() const
    {
        return m_RtpTimestamp;
    }

    bool timestampValid() const
    {
        return m_TimestampValid;
    }

    uint64_t decodeCompleteUs() const
    {
        return m_DecodeCompleteUs;
    }

    uint64_t decoderOutputUs() const
    {
        return m_DecoderOutputUs;
    }

    void setDecoderOutputComplete(bool complete)
    {
        m_DecoderOutputComplete = complete;
    }

    bool decoderOutputComplete() const
    {
        return m_DecoderOutputComplete;
    }

    uint64_t decodeSyncWaitUs() const
    {
        return m_DecodeSyncWaitUs;
    }

    // Pre-decode timeline of the same frame, all on the LiGetMicroseconds()
    // clock: first packet received from the network, complete frame
    // reassembled (queued for the decoder), and packet handed to the decoder.
    // They exist so a late decode-complete can be attributed to the network,
    // the depacketizer, or the decoder instead of inferred. Zero means the
    // producer did not supply them.
    void setDeliveryTimeline(uint64_t receiveUs,
                             uint64_t reassembledUs,
                             uint64_t decodeSubmitUs)
    {
        m_ReceiveUs = receiveUs;
        m_ReassembledUs = reassembledUs;
        m_DecodeSubmitUs = decodeSubmitUs;
    }

    void setCaptureIdentity(FrameIdentity frame) { m_CaptureIdentity = frame; }
    FrameIdentity captureIdentity() const { return m_CaptureIdentity; }
    void setCaptureStartHostUs(uint64_t startUs) { m_CaptureStartHostUs = startUs; }
    uint64_t captureStartHostUs() const { return m_CaptureStartHostUs; }

    uint64_t receiveUs() const
    {
        return m_ReceiveUs;
    }

    uint64_t reassembledUs() const
    {
        return m_ReassembledUs;
    }

    uint64_t decodeSubmitUs() const
    {
        return m_DecodeSubmitUs;
    }

    // Time the decoder deliberately held this frame before decodeSubmitUs so
    // its GPU decode would not delay the previous frame's flip. It is part of
    // reassembled -> submit but is neither decoder backlog nor decode cost.
    void setDecodeHoldUs(uint64_t holdUs)
    {
        m_DecodeHoldUs = holdUs;
    }

    uint64_t decodeHoldUs() const
    {
        return m_DecodeHoldUs;
    }

    // PyroWave data packets that arrived as zero-filled holes. Loss costs this
    // frame detail, not timing: its lateness must not teach the pacer to buffer.
    void setLostPackets(uint32_t lostPackets)
    {
        m_LostPackets = lostPackets;
    }

    uint32_t lostPackets() const
    {
        return m_LostPackets;
    }

    // Reassembled -> decode submission, excluding a deliberate hold.
    uint64_t decoderQueueUs() const
    {
        if (!m_ReassembledUs || m_DecodeSubmitUs < m_ReassembledUs) {
            return 0;
        }
        const uint64_t queueUs = m_DecodeSubmitUs - m_ReassembledUs;
        return queueUs - (std::min)(queueUs, m_DecodeHoldUs);
    }

    void setDecodeBoundary(uint64_t decodeBoundary)
    {
        m_DecodeBoundary = decodeBoundary;
    }

    uint64_t decodeBoundary() const
    {
        return m_DecodeBoundary;
    }

private:
    struct FrameDeleter {
        void operator()(AVFrame* frame) const
        {
            av_frame_free(&frame);
        }
    };

    std::unique_ptr<AVFrame, FrameDeleter> m_Frame;
    int m_FrameNumber = -1;
    uint32_t m_RtpTimestamp = 0;
    bool m_TimestampValid = false;
    bool m_DecoderOutputComplete = true;
    bool m_DecodeCompletionExact = false;
    uint64_t m_DecoderOutputUs = 0;
    uint64_t m_DecodeCompleteUs = 0;
    uint64_t m_DecodeSyncWaitUs = 0;
    uint64_t m_ReceiveUs = 0;
    FrameIdentity m_CaptureIdentity;
    uint64_t m_CaptureStartHostUs = 0;
    uint64_t m_ReassembledUs = 0;
    uint64_t m_DecodeSubmitUs = 0;
    uint64_t m_DecodeHoldUs = 0;
    uint64_t m_DecodeBoundary = 0;
    uint32_t m_LostPackets = 0;
};
