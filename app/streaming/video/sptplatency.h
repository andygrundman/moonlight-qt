#pragma once

#include <cstdint>

// Shared by the cumulative pacer snapshot and decoder-owned stats windows.
// Each endpoint has its own denominator. The DXGI bounds describe the same
// matched frames, so summing the endpoints preserves bounds on the mean.
struct SptpLatencyTotals {
    uint64_t displayUs, displaySamples;
    uint64_t estimateUs, estimateSamples;
    uint64_t moltenVkEstimateUs, moltenVkEstimateSamples;
    uint64_t dxgiEstimateUs, dxgiEstimateSamples;
    uint64_t dxgiLowUs, dxgiHighUs, dxgiRangeSamples;

    uint64_t samples() const
    {
        return displaySamples + estimateSamples + moltenVkEstimateSamples + dxgiEstimateSamples + dxgiRangeSamples;
    }

    void add(const SptpLatencyTotals& current, const SptpLatencyTotals& previous = {})
    {
        const auto delta = [](uint64_t now, uint64_t before) {
            return now >= before ? now - before : now;
        };
        displayUs += delta(current.displayUs, previous.displayUs);
        displaySamples += delta(current.displaySamples, previous.displaySamples);
        estimateUs += delta(current.estimateUs, previous.estimateUs);
        estimateSamples += delta(current.estimateSamples, previous.estimateSamples);
        moltenVkEstimateUs += delta(current.moltenVkEstimateUs, previous.moltenVkEstimateUs);
        moltenVkEstimateSamples += delta(current.moltenVkEstimateSamples, previous.moltenVkEstimateSamples);
        dxgiEstimateUs += delta(current.dxgiEstimateUs, previous.dxgiEstimateUs);
        dxgiEstimateSamples += delta(current.dxgiEstimateSamples, previous.dxgiEstimateSamples);
        dxgiLowUs += delta(current.dxgiLowUs, previous.dxgiLowUs);
        dxgiHighUs += delta(current.dxgiHighUs, previous.dxgiHighUs);
        dxgiRangeSamples += delta(current.dxgiRangeSamples, previous.dxgiRangeSamples);
    }
};
