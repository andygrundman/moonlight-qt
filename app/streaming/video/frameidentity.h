#pragma once
#include <cstdint>

// Packet identity for capture timing, independent of the pacing FIFO.
// Both zero and wrapped RTP timestamps are valid.
struct FrameIdentity {
    int frameNumber = 0;
    uint32_t rtpTimestamp = 0;
    bool valid = false;
};
