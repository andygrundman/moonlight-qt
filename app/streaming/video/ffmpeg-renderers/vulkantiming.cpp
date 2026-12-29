#include "vulkantiming.h"
#include "presentationclock.h"
#include <Limelight.h>
#include <algorithm>
#include <atomic>
#include <cstring>
#include <cstdlib>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>
#include <time.h>

namespace {
std::atomic<PFN_vkGetInstanceProcAddr> loader{nullptr};
std::atomic<PFN_vkGetDeviceProcAddr> deviceLoader{nullptr};
std::mutex dispatchLock;
std::unordered_map<VkQueue, VkDevice> queueDevices;
std::unordered_map<VkDevice, VulkanTiming*> observers;
bool accepted(VkResult r) { return r == VK_SUCCESS || r == VK_SUBOPTIMAL_KHR; }

#ifdef VK_EXT_present_timing
VulkanTiming* timingForDevice(VkDevice device)
{
    std::lock_guard<std::mutex> lock(dispatchLock);
    const auto observer = observers.find(device);
    return observer != observers.end() ? observer->second : nullptr;
}

#endif
}

PFN_vkGetInstanceProcAddr VulkanTiming::bridge(PFN_vkGetInstanceProcAddr source)
{
    auto expected = static_cast<PFN_vkGetInstanceProcAddr>(nullptr);
    if (!source || (!loader.compare_exchange_strong(expected, source) && expected != source)) return source;
    return instanceProc;
}

PFN_vkVoidFunction VulkanTiming::intercept(const char* name, PFN_vkVoidFunction next)
{
    if (!next) return nullptr;
#define HOOK(n, f) if (!std::strcmp(name, n)) return reinterpret_cast<PFN_vkVoidFunction>(f)
    HOOK("vkGetDeviceProcAddr", deviceProc);
    HOOK("vkGetDeviceQueue", getQueue);
    HOOK("vkGetDeviceQueue2", getQueue2);
    HOOK("vkQueuePresentKHR", present);
    HOOK("vkDestroyDevice", destroyDevice);
#ifdef VK_EXT_present_timing
    HOOK("vkCreateSwapchainKHR", createSwapchain);
    HOOK("vkDestroySwapchainKHR", destroySwapchain);
#endif
#undef HOOK
    return next;
}

VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL VulkanTiming::instanceProc(VkInstance instance, const char* name)
{
    auto source = loader.load();
    if (instance) deviceLoader.store(reinterpret_cast<PFN_vkGetDeviceProcAddr>(source(instance, "vkGetDeviceProcAddr")));
    return intercept(name, source(instance, name));
}

VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL VulkanTiming::deviceProc(VkDevice device, const char* name)
{
    return intercept(name, deviceLoader.load()(device, name));
}

VKAPI_ATTR void VKAPI_CALL VulkanTiming::getQueue(VkDevice device, uint32_t family, uint32_t index, VkQueue* queue)
{
    auto fn = reinterpret_cast<PFN_vkGetDeviceQueue>(deviceLoader.load()(device, "vkGetDeviceQueue"));
    fn(device, family, index, queue);
    std::lock_guard<std::mutex> lock(dispatchLock);
    if (*queue) queueDevices[*queue] = device;
}

VKAPI_ATTR void VKAPI_CALL VulkanTiming::getQueue2(VkDevice device, const VkDeviceQueueInfo2* info, VkQueue* queue)
{
    auto fn = reinterpret_cast<PFN_vkGetDeviceQueue2>(deviceLoader.load()(device, "vkGetDeviceQueue2"));
    fn(device, info, queue);
    std::lock_guard<std::mutex> lock(dispatchLock);
    if (*queue) queueDevices[*queue] = device;
}

VKAPI_ATTR void VKAPI_CALL VulkanTiming::destroyDevice(VkDevice device, const VkAllocationCallbacks* allocator)
{
    auto fn = reinterpret_cast<PFN_vkDestroyDevice>(deviceLoader.load()(device, "vkDestroyDevice"));
    {
        std::lock_guard<std::mutex> lock(dispatchLock);
        observers.erase(device);
        for (auto it = queueDevices.begin(); it != queueDevices.end();) {
            if (it->second == device) it = queueDevices.erase(it);
            else ++it;
        }
    }
    fn(device, allocator);
}

bool VulkanTiming::initialize(VkDevice device, CoreAnimationClock coreAnimationTimeNs)
{
    m_CoreAnimationTimeNs = coreAnimationTimeNs;
    auto source = deviceLoader.load();
    if (!source) return false;
    m_GetTimings = reinterpret_cast<PFN_vkGetPastPresentationTimingGOOGLE>(source(device, "vkGetPastPresentationTimingGOOGLE"));
    if (!m_GetTimings) return false;
    return registerDevice(device);
}

bool VulkanTiming::registerDevice(VkDevice device)
{
    m_Device = device;
    std::lock_guard<std::mutex> lock(dispatchLock);
    observers[device] = this;
    return true;
}

void VulkanTiming::begin(uint64_t id, uint64_t targetUs)
{
    m_ArmedId = id;
    m_AcceptedId = 0;
#ifdef VK_EXT_present_timing
    m_RequestedTargetUs = targetUs;
    m_AcceptedTargetUs = 0;
    m_LastPresentResult = VK_ERROR_INITIALIZATION_FAILED;
#else
    (void) targetUs;
#endif
}

VulkanTiming::~VulkanTiming()
{
    // The renderer stops its worker before destroying this observer.
    std::lock_guard<std::mutex> lock(dispatchLock);
    auto it = observers.find(m_Device);
    if (it != observers.end() && it->second == this) observers.erase(it);
}

VKAPI_ATTR VkResult VKAPI_CALL VulkanTiming::present(VkQueue queue, const VkPresentInfoKHR* info)
{
    VkDevice device;
    VulkanTiming* observer = nullptr;
    {
        std::lock_guard<std::mutex> lock(dispatchLock);
        auto it = queueDevices.find(queue);
        if (it == queueDevices.end()) return VK_ERROR_INITIALIZATION_FAILED;
        device = it->second;
        auto found = observers.find(device);
        if (found != observers.end()) observer = found->second;
    }
    auto next = reinterpret_cast<PFN_vkQueuePresentKHR>(deviceLoader.load()(device, "vkQueuePresentKHR"));
    return observer ? observer->presentFrame(next, queue, info) : next(queue, info);
}

void VulkanTiming::reset()
{
#ifdef VK_EXT_present_timing
    // A pause or output epoch does not retire a Vulkan present. The next
    // acquire must still observe completion, or destroy the old swapchain.
    if (m_GetScheduledTimings) {
        m_Completed.clear();
        m_WaylandPaintedId = 0;
        m_ScheduledEstimate = {};
        m_EstimateAfterToken = m_ScheduledToken;
        return;
    }
#endif
    m_Pending = {};
    m_Completed.clear();
    m_Predictions.clear();
    m_SkipFirstPrediction = true;
    m_Swapchain = VK_NULL_HANDLE;
    m_Next = 0;
    m_SkipFirst = true;
}

VkResult VulkanTiming::presentFrame(PFN_vkQueuePresentKHR next, VkQueue queue, const VkPresentInfoKHR* info)
{
    const uint64_t id = m_ArmedId;
    m_ArmedId = 0;
#ifdef VK_EXT_present_timing
    if (m_GetScheduledTimings) return presentScheduled(next, queue, info, id);
#endif
    if (!id || info->swapchainCount != 1) return next(queue, info);
    // Preserve extensions already owned by libplacebo or another caller.
    for (auto* p = static_cast<const VkBaseInStructure*>(info->pNext); p; p = p->pNext)
        if (p->sType == VK_STRUCTURE_TYPE_PRESENT_TIMES_INFO_GOOGLE) return next(queue, info);
    if (m_Swapchain != info->pSwapchains[0]) {
        reset();
        m_Swapchain = info->pSwapchains[0];
    }
    if (!++m_Token) ++m_Token;
    VkPresentTimeGOOGLE time{m_Token, 0};
    VkPresentTimesInfoGOOGLE times{VK_STRUCTURE_TYPE_PRESENT_TIMES_INFO_GOOGLE, info->pNext, 1, &time};
    VkPresentInfoKHR copy = *info;
    copy.pNext = &times;
    const uint64_t submitted = LiGetMicroseconds();
    const VkResult result = next(queue, &copy);
    if (accepted(result) && (!info->pResults || accepted(info->pResults[0]))) {
        ++m_Statistics.submissions;
        m_Pending[m_Next++ % m_Pending.size()] = {m_Token, id, submitted};
        m_AcceptedId = id;
    }
    else reset();
    return result;
}

void VulkanTiming::collect()
{
#ifndef _WIN32
    if (!m_Swapchain) return;
    // Gamescope consumes returned records. Query the count with zero input,
    // then request exactly that count, never an oversized capacity.
    uint32_t count = 0;
    if (m_GetTimings(m_Device, m_Swapchain, &count, nullptr) != VK_SUCCESS || count > 256) {
        ++m_Statistics.queryErrors;
        return;
    }
    if (!count) { ++m_Statistics.emptyQueries; return; }
    std::array<VkPastPresentationTimingGOOGLE, 256> times{};
    const auto result = m_GetTimings(m_Device, m_Swapchain, &count, times.data());
    if (result != VK_SUCCESS && result != VK_INCOMPLETE) {
        ++m_Statistics.queryErrors;
        return;
    }
    count = std::min<uint32_t>(count, times.size());
    m_Statistics.returned += count;
    const auto takePending = [this](uint32_t token) -> Pending {
        for (auto& entry : m_Pending) {
            if (token && entry.token == token) return std::exchange(entry, {});
        }
        ++m_Statistics.unmatched;
        return {};
    };
    const uint64_t before = LiGetMicroseconds();
    if (m_CoreAnimationTimeNs) {
        // MoltenVK stores MTLDrawable.presentedTime in nanoseconds. A zero
        // drawable time can be replaced with its runtime clock, with no flag.
        const uint64_t reference = m_CoreAnimationTimeNs();
        const uint64_t after = LiGetMicroseconds();
        for (uint32_t i = 0; i < count; ++i) {
            const auto& report = times[i];
            const auto pending = takePending(report.presentID);
            if (!pending.id) continue;
            const auto sample = PresentationClockSample::translate(
                report.actualPresentTime / 100, reference / 100, before, after);
            if (!sample.timeUs) { ++m_Statistics.clockRejected; continue; }
            if (sample.timeUs < pending.submitted) { ++m_Statistics.beforeSubmission; continue; }
            if (m_Predictions.size() == 64) m_Predictions.pop_front();
            m_Predictions.push_back({pending.id, sample.timeUs, sample.uncertaintyUs, true});
        }
        return;
    }
    timespec clock{};
    if (clock_gettime(CLOCK_MONOTONIC, &clock) != 0) {
        m_Statistics.clockRejected += count;
        return;
    }
    const uint64_t observed = LiGetMicroseconds();
    if (observed < before || observed - before > 998) {
        m_Statistics.clockRejected += count;
        return;
    }
    const int64_t offset = int64_t(before + (observed - before) / 2) -
        (int64_t(clock.tv_sec) * 1000000 + clock.tv_nsec / 1000);
    const bool clockJump = m_HaveOffset && std::abs(offset - m_Offset) > 1000;
    m_Offset = offset;
    m_HaveOffset = true;
    if (clockJump) { m_Statistics.clockRejected += count; reset(); return; }
    std::sort(times.begin(), times.begin() + count, [](const auto& a, const auto& b) {
        return a.actualPresentTime < b.actualPresentTime;
    });
    for (uint32_t i = 0; i < count; ++i) {
        const auto& t = times[i];
        const auto pending = takePending(t.presentID);
        if (!pending.id) continue;
        const int64_t converted = int64_t(t.actualPresentTime / 1000) + offset;
        if (!t.actualPresentTime || converted <= 0) { ++m_Statistics.invalid; continue; }
        if (uint64_t(converted) < pending.submitted) { ++m_Statistics.beforeSubmission; continue; }
        if (uint64_t(converted) > observed) {
            ++m_Statistics.future;
            // Gamescope sometimes returns its prediction before scanout.
            // Bound its horizon from submission, skip startup, and leave
            // the regular latch queue and its warmup policy unchanged.
            if (uint64_t(converted) - pending.submitted > 100000) continue;
            if (!std::exchange(m_SkipFirstPrediction, false)) {
                if (m_Predictions.size() == 64) m_Predictions.pop_front();
                m_Predictions.push_back({pending.id, uint64_t(converted), (observed - before + 1) / 2 + 1});
            }
            continue;
        }
        if (observed - uint64_t(converted) > 100000) { ++m_Statistics.stale; continue; }
        m_SkipFirstPrediction = false;
        if (m_SkipFirst) { m_SkipFirst = false; ++m_Statistics.warmupSkipped; continue; }
        if (m_Completed.size() == 64) m_Completed.pop_front();
        m_Completed.push_back({pending.id, uint64_t(converted), (observed - before + 1) / 2 + 1});
    }
#endif
}

void VulkanTiming::finish(VrrPresentFeedback& feedback)
{
    m_ArmedId = 0;
#ifdef VK_EXT_present_timing
    m_RequestedTargetUs = 0;
    if (m_ObserveOnly) {
        feedback.submissionIdValid = m_AcceptedId && feedback.presented && !feedback.cancelled;
        feedback.submissionId = std::exchange(m_AcceptedId, 0);
        // Drain even on untagged frames. Never gate swapchain acquisition.
        slotAvailable();
        if (!m_Completed.empty()) {
            const auto sample = m_Completed.front();
            m_Completed.pop_front();
            feedback.capturePixelOut = {sample.id, sample.time, sample.uncertainty};
            ++m_Statistics.emitted;
        }
        return;
    }
    if (scheduled()) {
        feedback.nativePresentResult = m_LastPresentResult;
        feedback.presented = m_AcceptedId != 0;
        feedback.submissionIdValid = feedback.presented;
        feedback.submissionId = m_AcceptedId;
        feedback.nativeTargetValid = feedback.presented && m_AcceptedTargetUs != 0;
        feedback.nativeTargetUs = m_AcceptedTargetUs;
        feedback.nativeOutstandingPresents = m_ScheduledPresents.size();
        m_AcceptedId = 0;
        return;
    }
#endif
    if (m_CoreAnimationTimeNs)
        feedback.submissionIdValid = false;
    if (m_AcceptedId && feedback.presented && !feedback.cancelled) {
        feedback.submissionIdValid = true;
        feedback.submissionId = m_AcceptedId;
        collect();
    }
    m_AcceptedId = 0;
    if (m_Completed.empty()) {
        if (!m_Predictions.empty()) {
            feedback.capturePrediction = m_Predictions.front();
            if (m_CoreAnimationTimeNs) ++m_Statistics.emitted;
            m_Predictions.pop_front();
        }
        return;
    }
    const auto sample = m_Completed.front();
    m_Completed.pop_front();
    ++m_Statistics.emitted;
    feedback.latchSampleValid = true;
    // Gamescope's GOOGLE report puts its predicted refresh in actualPresentTime.
    // Keep the matched estimate in the trace without scoring a display event.
    feedback.latchTimeKind = Vrr13::PresentationTimeKind::DisplayEstimate;
    feedback.latchSubmissionId = sample.id;
    feedback.latchTimeUs = sample.time;
    feedback.presentationUncertaintyUs = sample.uncertainty;
}

#ifdef VK_EXT_present_timing
bool VulkanTiming::supportsPresentTiming(PFN_vkGetInstanceProcAddr proc, VkInstance instance,
                                     VkPhysicalDevice device, VkSurfaceKHR surface, Mode mode)
{
    auto query = reinterpret_cast<PFN_vkGetPhysicalDeviceSurfaceCapabilities2KHR>(
        proc(instance, "vkGetPhysicalDeviceSurfaceCapabilities2KHR"));
    if (!query) return false;
    VkSurfaceCapabilitiesPresentId2KHR ids{};
    ids.sType = VK_STRUCTURE_TYPE_SURFACE_CAPABILITIES_PRESENT_ID_2_KHR;
    VkPresentTimingSurfaceCapabilitiesEXT timing{};
    const bool observeOnly = mode == Mode::ObserveOnly;
    if (observeOnly) timing.pNext = &ids;
    timing.sType = VK_STRUCTURE_TYPE_PRESENT_TIMING_SURFACE_CAPABILITIES_EXT;
    VkSurfaceCapabilities2KHR caps{VK_STRUCTURE_TYPE_SURFACE_CAPABILITIES_2_KHR, &timing, {}};
    const VkPhysicalDeviceSurfaceInfo2KHR info{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SURFACE_INFO_2_KHR, nullptr, surface};
    return query(device, &info, &caps) == VK_SUCCESS &&
        timing.presentTimingSupported && (observeOnly ? ids.presentId2Supported : timing.presentAtAbsoluteTimeSupported) &&
        (timing.presentStageQueries & VK_PRESENT_STAGE_IMAGE_FIRST_PIXEL_OUT_BIT_EXT);
}

bool VulkanTiming::initializeObserver(VkDevice device)
{
    m_ObserveOnly = true;
    return initializeScheduled(device);
}

bool VulkanTiming::initializeScheduled(VkDevice device, bool waylandFramePacing,
                                       bool gamescopePrediction)
{
    auto source = deviceLoader.load();
    if (!source) return false;
    m_GetTimeDomains = reinterpret_cast<PFN_vkGetSwapchainTimeDomainPropertiesEXT>(
        source(device, "vkGetSwapchainTimeDomainPropertiesEXT"));
    m_SetTimingQueueSize = reinterpret_cast<PFN_vkSetSwapchainPresentTimingQueueSizeEXT>(
        source(device, "vkSetSwapchainPresentTimingQueueSizeEXT"));
    m_GetScheduledTimings = reinterpret_cast<PFN_vkGetPastPresentationTimingEXT>(
        source(device, "vkGetPastPresentationTimingEXT"));
    m_GetCalibratedTimestamps = reinterpret_cast<PFN_vkGetCalibratedTimestampsKHR>(
        source(device, "vkGetCalibratedTimestampsKHR"));
    m_WaylandFramePacing = waylandFramePacing;
    m_GamescopePrediction = gamescopePrediction && !waylandFramePacing;
    return m_GetTimeDomains && m_SetTimingQueueSize && m_GetScheduledTimings &&
        (!m_ObserveOnly || m_GetCalibratedTimestamps) &&
        registerDevice(device);
}

VKAPI_ATTR VkResult VKAPI_CALL VulkanTiming::createSwapchain(
    VkDevice device, const VkSwapchainCreateInfoKHR* info,
    const VkAllocationCallbacks* allocator, VkSwapchainKHR* swapchain)
{
    auto create = reinterpret_cast<PFN_vkCreateSwapchainKHR>(
        deviceLoader.load()(device, "vkCreateSwapchainKHR"));
    auto observer = timingForDevice(device);
    if (!observer || !observer->m_GetScheduledTimings) return create(device, info, allocator, swapchain);

    VkSwapchainCreateInfoKHR copy = *info;
    copy.flags |= VK_SWAPCHAIN_CREATE_PRESENT_TIMING_BIT_EXT |
                  VK_SWAPCHAIN_CREATE_PRESENT_ID_2_BIT_KHR;
    const auto result = create(device, &copy, allocator, swapchain);
    if (result != VK_SUCCESS) {
        // A non-null oldSwapchain was retired by the first create call.
        if (observer->m_ObserveOnly && !info->oldSwapchain && result == VK_ERROR_INITIALIZATION_FAILED)
            return create(device, info, allocator, swapchain);
        return result;
    }
    const bool configured = observer->configureSwapchain(*swapchain);
    if (!configured && !observer->m_ObserveOnly) {
        auto destroy = reinterpret_cast<PFN_vkDestroySwapchainKHR>(
            deviceLoader.load()(device, "vkDestroySwapchainKHR"));
        destroy(device, *swapchain, allocator);
        *swapchain = VK_NULL_HANDLE;
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    observer->m_Swapchain = *swapchain;
    observer->m_ScheduledPresents.clear();
    observer->m_ScheduledEstimate = {};
    observer->m_WaylandPaintedId = 0;
    observer->m_Completed.clear();
    observer->m_TimingConfigured = configured;
    return result;
}

VKAPI_ATTR void VKAPI_CALL VulkanTiming::destroySwapchain(
    VkDevice device, VkSwapchainKHR swapchain, const VkAllocationCallbacks* allocator)
{
    if (auto observer = timingForDevice(device);
        observer && observer->m_GetScheduledTimings && observer->m_Swapchain == swapchain) {
        observer->m_Swapchain = VK_NULL_HANDLE;
        observer->m_Completed.clear();
        observer->m_ScheduledPresents.clear();
        observer->m_ScheduledEstimate = {};
        observer->m_WaylandPaintedId = 0;
        observer->m_TimingConfigured = false;
    }
    auto destroy = reinterpret_cast<PFN_vkDestroySwapchainKHR>(
        deviceLoader.load()(device, "vkDestroySwapchainKHR"));
    destroy(device, swapchain, allocator);
}

bool VulkanTiming::configureSwapchain(VkSwapchainKHR swapchain)
{
    VkSwapchainTimeDomainPropertiesEXT properties{};
    properties.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_TIME_DOMAIN_PROPERTIES_EXT;
    uint64_t counter = 0;
    if (m_GetTimeDomains(m_Device, swapchain, &properties, &counter) != VK_SUCCESS ||
        !properties.timeDomainCount || properties.timeDomainCount > 32) return false;
    std::array<VkTimeDomainKHR, 32> clocks{};
    std::array<uint64_t, 32> ids{};
    properties.pTimeDomains = clocks.data();
    properties.pTimeDomainIds = ids.data();
    if (m_GetTimeDomains(m_Device, swapchain, &properties, &counter) != VK_SUCCESS) return false;
    for (uint32_t i = 0; i < properties.timeDomainCount; ++i) {
        // Stage-local is mandatory for EXT and always in nanoseconds.
        // Calibrate this exact swapchain/stage instead of assuming a QPC epoch.
        if (m_ObserveOnly && clocks[i] != VK_TIME_DOMAIN_PRESENT_STAGE_LOCAL_EXT) continue;
        if (clocks[i] != VK_TIME_DOMAIN_CLOCK_MONOTONIC_KHR &&
            clocks[i] != VK_TIME_DOMAIN_CLOCK_MONOTONIC_RAW_KHR &&
            !(clocks[i] == VK_TIME_DOMAIN_PRESENT_STAGE_LOCAL_EXT && m_GetCalibratedTimestamps))
            continue;
        m_TimeDomainId = ids[i];
        m_TimeDomain = clocks[i];
        m_TimeDomainsCounter = counter;
        const uint32_t capacity = (m_ObserveOnly || m_WaylandFramePacing) ? kTimingCapacity : 1;
        return m_SetTimingQueueSize(m_Device, swapchain, capacity) == VK_SUCCESS;
    }
    return false;
}

bool VulkanTiming::sampleSwapchainClock(uint64_t& nativeNs, uint64_t& deviationNs) const
{
    if (m_TimeDomain != VK_TIME_DOMAIN_PRESENT_STAGE_LOCAL_EXT) {
#ifdef _WIN32
        return false;
#else
        if (m_TimeDomain != VK_TIME_DOMAIN_CLOCK_MONOTONIC_KHR &&
                m_TimeDomain != VK_TIME_DOMAIN_CLOCK_MONOTONIC_RAW_KHR) return false;
        const auto clockId = m_TimeDomain == VK_TIME_DOMAIN_CLOCK_MONOTONIC_KHR ?
            CLOCK_MONOTONIC : CLOCK_MONOTONIC_RAW;
        timespec clock{};
        if (clock_gettime(clockId, &clock) != 0) return false;
        nativeNs = uint64_t(clock.tv_sec) * 1000000000 + clock.tv_nsec;
        deviationNs = 0;
        return true;
#endif
    }
    const VkSwapchainCalibratedTimestampInfoEXT swapchainClock{
        VK_STRUCTURE_TYPE_SWAPCHAIN_CALIBRATED_TIMESTAMP_INFO_EXT, nullptr,
        m_Swapchain, VK_PRESENT_STAGE_IMAGE_FIRST_PIXEL_OUT_BIT_EXT, m_TimeDomainId};
    const VkCalibratedTimestampInfoKHR clock{
        VK_STRUCTURE_TYPE_CALIBRATED_TIMESTAMP_INFO_KHR, &swapchainClock, m_TimeDomain};
    return m_GetCalibratedTimestamps(m_Device, 1, &clock, &nativeNs, &deviationNs) == VK_SUCCESS &&
        deviationNs <= 500000;
}

void VulkanTiming::collectScheduledEstimate(VrrPresentFeedback& feedback)
{
    const auto estimate = std::exchange(m_ScheduledEstimate, {});
    if (!estimate.pixelOutNs) return;

    const auto sample = correlatePixelOut(estimate);
    if (!sample.time) return;
    if (m_TimeDomain != VK_TIME_DOMAIN_PRESENT_STAGE_LOCAL_EXT) {
        feedback.capturePrediction = {sample.id, sample.time, sample.uncertainty};
        return;
    }
    feedback.latchSampleValid = true;
    feedback.latchTimeKind = Vrr13::PresentationTimeKind::DisplayEstimate;
    feedback.captureDisplayIsNested = false;
    feedback.latchSubmissionId = sample.id;
    feedback.latchTimeUs = sample.time;
    feedback.presentationUncertaintyUs = sample.uncertainty;
    ++m_Statistics.emitted;
}

VulkanTiming::Completed VulkanTiming::correlatePixelOut(const ScheduledEstimate& estimate)
{
    // Bracket a sample of the exact clock used for this pixel-out report.
    const uint64_t beforeUs = LiGetMicroseconds();
    uint64_t nativeNs = 0, deviationNs = 0;
    if (!sampleSwapchainClock(nativeNs, deviationNs) || !nativeNs) return {};
    const uint64_t afterUs = LiGetMicroseconds();
    if (afterUs < beforeUs || afterUs - beforeUs > 500) return {};

    constexpr uint64_t maxAgeUs = 100000;
    const uint64_t nativeUs = nativeNs / 1000;
    const uint64_t pixelOutUs = estimate.pixelOutNs / 1000;
    const uint64_t localUs = beforeUs + (afterUs - beforeUs) / 2;
    const uint64_t distanceUs = std::max(nativeUs, pixelOutUs) - std::min(nativeUs, pixelOutUs);
    if (distanceUs > maxAgeUs || (pixelOutUs < nativeUs && distanceUs >= localUs)) return {};

    const uint64_t pixelUs = pixelOutUs >= nativeUs ? localUs + distanceUs : localUs - distanceUs;
    if (pixelUs < estimate.submittedUs || pixelUs - estimate.submittedUs > maxAgeUs) return {};

    const uint64_t uncertaintyUs = (afterUs - beforeUs + 1) / 2 +
        (deviationNs + 999) / 1000 + 1;
    if (uncertaintyUs > 500) return {};

    if (m_ObserveOnly && pixelUs > afterUs) { ++m_Statistics.future; return {}; }
    return {estimate.id, pixelUs, uncertaintyUs};
}

uint64_t VulkanTiming::targetInSwapchainClock(uint64_t targetUs)
{
    const uint64_t beforeUs = LiGetMicroseconds();
    if (!m_WaylandFramePacing && targetUs <= beforeUs) return 0;

    uint64_t nativeNs = 0, deviationNs = 0;
    if (!sampleSwapchainClock(nativeNs, deviationNs)) return 0;

    const uint64_t afterUs = LiGetMicroseconds();
    if (afterUs < beforeUs || afterUs - beforeUs > 500 ||
            (!m_WaylandFramePacing && targetUs <= afterUs)) return 0;
    const uint64_t midpointUs = beforeUs + (afterUs - beforeUs) / 2;
    // On Mesa Wayland, a zero target selects WSI's automatic phase prediction.
    // A late frame should be eligible for the next repaint immediately.
    if (targetUs <= midpointUs) return nativeNs;
    return nativeNs + (targetUs - midpointUs) * 1000;
}

bool VulkanTiming::canSubmitScheduled() const
{
    // The frame callback arrives after KWin has consumed the commit for a
    // repaint. Let the next commit reach FIFO while that repaint is scanning
    // out. KWin can have two painted frames in flight, but only one commit
    // can be waiting to be picked up for a repaint.
    return m_ScheduledPresents.empty() ||
        (m_WaylandFramePacing && m_ScheduledPresents.size() < kTimingCapacity &&
         m_WaylandPaintedId != 0 && m_ScheduledPresents.back().id == m_WaylandPaintedId);
}

bool VulkanTiming::slotAvailable(uint64_t paintedId)
{
    if (paintedId) m_WaylandPaintedId = paintedId;
    if (m_ScheduledPresents.empty()) return true;

    // Read all possible completions in one call. Mesa can consume completed
    // entries even when the supplied result array is too small to return them.
    std::array<VkPresentStageTimeEXT, kTimingCapacity> stages{};
    std::array<VkPastPresentationTimingEXT, kTimingCapacity> timings{};
    for (size_t i = 0; i < m_ScheduledPresents.size(); ++i) {
        timings[i].sType = VK_STRUCTURE_TYPE_PAST_PRESENTATION_TIMING_EXT;
        timings[i].presentStageCount = 1;
        timings[i].pPresentStages = &stages[i];
    }
    VkPastPresentationTimingPropertiesEXT properties{};
    properties.sType = VK_STRUCTURE_TYPE_PAST_PRESENTATION_TIMING_PROPERTIES_EXT;
    properties.presentationTimingCount = static_cast<uint32_t>(m_ScheduledPresents.size());
    properties.pPresentationTimings = timings.data();
    const VkPastPresentationTimingInfoEXT info{
        VK_STRUCTURE_TYPE_PAST_PRESENTATION_TIMING_INFO_EXT, nullptr, 0, m_Swapchain};
    const auto result = m_GetScheduledTimings(m_Device, &info, &properties);
    if (result != VK_SUCCESS && result != VK_INCOMPLETE) {
        ++m_Statistics.queryErrors;
        return canSubmitScheduled();
    }
    for (size_t i = 0; i < std::min<size_t>(properties.presentationTimingCount, timings.size()); ++i) {
        const auto& timing = timings[i];
        // A completed zero timestamp can be a discard. A Gamescope timestamp
        // can be a prediction. Only the matching terminal ID retires a record.
        if (!timing.reportComplete) continue;
        const auto completed = std::find_if(m_ScheduledPresents.begin(), m_ScheduledPresents.end(),
            [&](const ScheduledPresent& pending) { return pending.token == timing.presentId; });
        if (completed != m_ScheduledPresents.end()) {
            if ((m_ObserveOnly || m_GamescopePrediction) && completed->token > m_EstimateAfterToken &&
                    properties.timeDomainsCounter == m_TimeDomainsCounter &&
                    timing.timeDomain == m_TimeDomain && timing.timeDomainId == m_TimeDomainId &&
                    timing.presentStageCount == 1 &&
                    stages[i].stage == VK_PRESENT_STAGE_IMAGE_FIRST_PIXEL_OUT_BIT_EXT && stages[i].time) {
                const ScheduledEstimate report{completed->id, completed->submitted, stages[i].time};
                if (m_ObserveOnly) {
                    const auto sample = correlatePixelOut(report);
                    if (sample.time) m_Completed.push_back(sample);
                }
                else m_ScheduledEstimate = report;
            }
            m_ScheduledPresents.erase(completed);
            ++m_Statistics.returned;
        }
    }
    if (m_ObserveOnly && properties.timeDomainsCounter != m_TimeDomainsCounter) {
        // Moving between outputs can replace the stage clock without recreating
        // the swapchain. Drain the old tokens before requesting a new domain.
        reset();
        m_TimingConfigured = m_ScheduledPresents.empty() && configureSwapchain(m_Swapchain);
    }
    return canSubmitScheduled();
}

VkResult VulkanTiming::presentScheduled(PFN_vkQueuePresentKHR next, VkQueue queue,
                                        const VkPresentInfoKHR* info, uint64_t id)
{
    const auto targetUs = std::exchange(m_RequestedTargetUs, 0);
    const bool eligible = info->swapchainCount == 1 && info->pSwapchains[0] == m_Swapchain &&
        m_TimingConfigured;
    if (m_ObserveOnly) {
        if (!id || !eligible || m_ScheduledPresents.size() >= kTimingCapacity)
            return next(queue, info);
        for (auto* p = static_cast<const VkBaseInStructure*>(info->pNext); p; p = p->pNext) {
            if (p->sType == VK_STRUCTURE_TYPE_PRESENT_ID_2_KHR ||
                p->sType == VK_STRUCTURE_TYPE_PRESENT_ID_KHR ||
                p->sType == VK_STRUCTURE_TYPE_PRESENT_TIMINGS_INFO_EXT ||
                p->sType == VK_STRUCTURE_TYPE_PRESENT_TIMES_INFO_GOOGLE)
                return next(queue, info);
        }
    }
    else if (!eligible || !canSubmitScheduled()) {
        if (info->pResults && info->swapchainCount == 1)
            info->pResults[0] = VK_ERROR_OUT_OF_DATE_KHR;
        return m_LastPresentResult = VK_ERROR_OUT_OF_DATE_KHR;
    }
    const uint64_t token = ++m_ScheduledToken;
    const VkPresentId2KHR presentId{VK_STRUCTURE_TYPE_PRESENT_ID_2_KHR, info->pNext, 1, &token};
    const uint64_t targetNs = m_ObserveOnly ? 0 : targetInSwapchainClock(targetUs);
    const auto targetStage = m_TimeDomain == VK_TIME_DOMAIN_PRESENT_STAGE_LOCAL_EXT ?
        VK_PRESENT_STAGE_IMAGE_FIRST_PIXEL_OUT_BIT_EXT : VkPresentStageFlagBitsEXT{};
    const VkPresentTimingInfoEXT timing{VK_STRUCTURE_TYPE_PRESENT_TIMING_INFO_EXT, nullptr,
        !m_WaylandFramePacing || targetStage ? VkPresentTimingInfoFlagsEXT{} :
            VkPresentTimingInfoFlagsEXT{VK_PRESENT_TIMING_INFO_PRESENT_AT_NEAREST_REFRESH_CYCLE_BIT_EXT},
        targetNs, m_TimeDomainId, VK_PRESENT_STAGE_IMAGE_FIRST_PIXEL_OUT_BIT_EXT,
        static_cast<VkPresentStageFlagsEXT>(targetStage)};
    const VkPresentTimingsInfoEXT timings{
        VK_STRUCTURE_TYPE_PRESENT_TIMINGS_INFO_EXT, &presentId, 1, &timing};
    VkPresentInfoKHR copy = *info;
    copy.pNext = &timings;
    const uint64_t submittedUs = LiGetMicroseconds();
    const VkResult result = next(queue, &copy);
    m_LastPresentResult = accepted(result) && info->pResults ? info->pResults[0] : result;
    if (accepted(m_LastPresentResult)) {
        ++m_Statistics.submissions;
        m_ScheduledPresents.push_back({token, id, submittedUs});
        m_AcceptedId = id;
        m_AcceptedTargetUs = targetNs ? targetUs : 0;
    }
    return result;
}
#endif
