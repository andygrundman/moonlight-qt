#pragma once

#include "ffmpeg-renderers/pacer/capturelatency.h"

#include "sptplatency.h"

#include <cmath>
#include <cstdio>
#include <optional>
#include <string>

namespace PerformanceStats {
inline std::string formatVrr(uint64_t bufferUs, uint64_t extraDelayUs,
                             std::optional<double> pacingScore, uint64_t goalPpm)
{
    char score[32] = "collecting";
    if (pacingScore) {
        std::snprintf(score, sizeof(score), "%.2f%%", *pacingScore);
    }

    char goal[32] = "N/A";
    if (goalPpm) {
        std::snprintf(goal, sizeof(goal), "%.2f%%", goalPpm / 10000.0);
    }

    char text[128];
    std::snprintf(text, sizeof(text), "Adaptive buffer: %.2f ms\nPacing score: %s | Goal: %s\n",
                  (bufferUs + extraDelayUs) / 1000.0, score, goal);
    return text;
}

inline bool hasLocalDisplaySpan(const CaptureLatencyStats& capture)
{
    using Vrr13::PresentationTimeKind;
    return capture.valid && capture.fromDecoderOutput &&
        (capture.displayKind == PresentationTimeKind::DisplayEvent ||
         capture.displayKind == PresentationTimeKind::DisplayEstimate);
}

struct PipelineLatency {
    double meanMs;
    std::optional<double> upperMs;
};

inline std::optional<PipelineLatency> estimatePipelineLatency(const CaptureLatencyStats& capture,
    double hostMs, uint32_t rttMs, double receiveMs, double decodeMs, double presentMs)
{
    if (hostMs <= 0 || rttMs == 0) return std::nullopt;

    // Both final spans start at decoder output. Replace the whole term so
    // blocking in Present, GPU waits and pacing each contribute only once.
    const double upstreamMs = hostMs + rttMs / 2.0 + receiveMs + decodeMs;
    if (!hasLocalDisplaySpan(capture)) return PipelineLatency{upstreamMs + presentMs, std::nullopt};
    const auto& w = capture.displayWindow;
    if (w.rangeOnly) {
        return PipelineLatency{upstreamMs + w.meanLowUs / 1000.0, upstreamMs + w.meanHighUs / 1000.0};
    }
    return PipelineLatency{upstreamMs + capture.meanUs / 1000.0, std::nullopt};
}

inline const char* captureEndpoint(const CaptureLatencyStats& capture)
{
    using Vrr13::PresentationTimeKind;
    if (capture.displayKind == PresentationTimeKind::DisplayEvent) return "OS display";
    if (capture.displayKind != PresentationTimeKind::DisplayEstimate) return "submit only";
    switch (capture.model) {
    case CaptureModel::Refresh: return "display (refresh model)";
    case CaptureModel::RecentReports: return "display (recent model)";
    case CaptureModel::DisplayLink: return "display (refresh model)";
    case CaptureModel::PairedTargets: return "display (target model)";
    default: break;
    }
    switch (capture.backend) {
    case VrrNativePresentationBackend::Dxgi:
        return capture.displayWindow.rangeOnly ? "display (DXGI)" : "display (DXGI est.)";
    case VrrNativePresentationBackend::Vulkan: return "display (Gamescope est.)";
    case VrrNativePresentationBackend::SampleLayer: return "video layer (est.)";
    default: return "display (est.)";
    }
}

inline std::string formatSptpLatency(const SptpLatencyTotals& totals)
{
    std::string result;
    const auto append = [&](const char* endpoint, uint64_t totalUs, uint64_t samples) {
        if (!samples) return;
        char line[128];
        std::snprintf(line, sizeof(line), "SPTP capture to %s: %.2f ms avg (%llu %s)\n",
                      endpoint, totalUs / (1000.0 * samples), static_cast<unsigned long long>(samples),
                      samples == 1 ? "frame" : "frames");
        result += line;
    };
    append("OS display", totals.displayUs, totals.displaySamples);
    append("display (Gamescope est.)", totals.estimateUs, totals.estimateSamples);
    append("display (MoltenVK est.)", totals.moltenVkEstimateUs, totals.moltenVkEstimateSamples);
    append("display (DXGI est.)", totals.dxgiEstimateUs, totals.dxgiEstimateSamples);
    if (const auto count = totals.dxgiRangeSamples) {
        // Round outwards. Neither endpoint is a point estimate.
        char line[128];
        std::snprintf(line, sizeof(line), "SPTP capture to display (DXGI): mean %.2f-%.2f ms (%llu %s)\n",
                      std::floor(totals.dxgiLowUs / (10.0 * count)) / 100.0,
                      std::ceil(totals.dxgiHighUs / (10.0 * count)) / 100.0,
                      static_cast<unsigned long long>(count), count == 1 ? "frame" : "frames");
        result += line;
    }
    return result.empty() ? "SPTP capture to display: N/A\n" : result;
}

inline std::string formatCaptureLatency(const CaptureLatencyStats& capture,
                                        std::optional<PipelineLatency> pipelineMs = std::nullopt,
                                        bool detailed = false)
{
    using Vrr13::PresentationTimeKind;
    char text[224];
    const char* endpoint = captureEndpoint(capture);
    if (!capture.valid || capture.fromDecoderOutput) {
        if (!pipelineMs) return "Capture to display: N/A\n";
        if (pipelineMs->upperMs) {
            std::snprintf(text, sizeof(text), "Estimated pipeline to %s: mean %.2f-%.2f ms\n",
                          endpoint,
                          pipelineMs->meanMs, *pipelineMs->upperMs);
        }
        else {
            const auto label = hasLocalDisplaySpan(capture) ? endpoint : "handoff only";
            std::snprintf(text, sizeof(text), "Pipeline to %s: estimated mean %.2f ms\n",
                          label, pipelineMs->meanMs);
        }
    }
    else if (capture.displayWindow.valid && capture.displayKind == PresentationTimeKind::DisplayEstimate) {
        // A late poll widens the range without moving the refresh estimate.
        const auto& w = capture.displayWindow;
        const auto low = [](uint64_t us) { return (us / 100) / 10.0; };
        const auto high = [](uint64_t us) { return (us / 100 + (us % 100 != 0)) / 10.0; };
        if (capture.model == CaptureModel::RecentReports) {
            std::snprintf(text, sizeof(text), "Capture to %s: median %.1f [%.1f-%.1f] ms\n",
                          endpoint, capture.medianUs / 1000.0, low(w.medianLowUs), high(w.medianHighUs));
        }
        else if (capture.model == CaptureModel::PairedTargets) {
            std::snprintf(text, sizeof(text), "Capture to %s: median %.1f-%.1f ms (est.)\n",
                          endpoint, low(w.medianLowUs), high(w.medianHighUs));
        }
        else if (capture.model != CaptureModel::None) {
            std::snprintf(text, sizeof(text), "Capture to %s: median %.1f-%.1f ms (0-1 extra refresh)\n",
                          endpoint, low(w.medianLowUs), high(w.medianHighUs));
        }
        else if (w.rangeOnly) {
            std::snprintf(text, sizeof(text),
                "Capture to %s: median %.1f-%.1f | p95 %.1f-%.1f ms\n", endpoint,
                low(w.medianLowUs), high(w.medianHighUs), low(w.p95LowUs), high(w.p95HighUs));
        }
        else if (detailed) {
            std::snprintf(text, sizeof(text),
                "Capture to %s: median %.1f [%.1f-%.1f] | p95 %.1f [%.1f-%.1f] ms (%zu/%zu matched)\n",
                endpoint, capture.medianUs / 1000.0, low(w.medianLowUs), high(w.medianHighUs),
                capture.p95Us / 1000.0, low(w.p95LowUs), high(w.p95HighUs), capture.displayed, capture.eligible);
        }
        else {
            std::snprintf(text, sizeof(text), "Capture to %s: median %.1f | p95 %.1f ms\n",
                          endpoint, capture.medianUs / 1000.0, capture.p95Us / 1000.0);
        }
    }
    else {
        // For a prediction the clock conversion error does not bound how
        // late an image may actually be shown, or whether it is shown at all.
        const double boundMs =
            (capture.uncertaintyUs / 100 + (capture.uncertaintyUs % 100 != 0)) / 10.0;
        std::snprintf(text, sizeof(text), "Capture to %s: median %.1f | p95 %.1f ms (clock \xC2\xB1%.1f ms)\n",
                      endpoint, capture.medianUs / 1000.0, capture.p95Us / 1000.0, boundMs);
    }
    return text;
}
}
