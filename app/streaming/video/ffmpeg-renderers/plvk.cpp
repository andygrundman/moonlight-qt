#include "plvk.h"
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
#include "fsr/vulkanrepair.h"
#endif
#include "plvkpresentation.h"
#include "plvkswapchain.h"
#include "../videothreadpriority.h"

#include "streaming/session.h"
#include "streaming/streamutils.h"
#include "streaming/video/vrrrenderpolicy.h"

#include <Limelight.h>
#include <CaptureClock.h>

// Implementation in plvk_c.c
#define PL_LIBAV_IMPLEMENTATION 0
#include <libplacebo/utils/libav.h>
#include <libplacebo/dispatch.h>
#include <libplacebo/shaders.h>

#include <SDL_vulkan.h>

extern "C" {
#include <libavutil/hwcontext_drm.h>
#include <libavutil/hwcontext_vulkan.h>
#ifdef HAVE_LIBVA
#include <libavutil/hwcontext_vaapi.h>
#include <va/va.h>
#endif
}

#include <chrono>
#include <vector>
#include <set>
#include <thread>

#ifndef VK_KHR_video_decode_av1
#define VK_KHR_VIDEO_DECODE_AV1_EXTENSION_NAME "VK_KHR_video_decode_av1"
#define VK_VIDEO_CODEC_OPERATION_DECODE_AV1_BIT_KHR ((VkVideoCodecOperationFlagBitsKHR)0x00000004)
#endif

static_assert(COLOR_RANGE_LIMITED == kNegotiatedColorRangeLimited,
              "vrrrenderpolicy limited range must match Limelight.h");
static_assert(COLOR_RANGE_FULL == kNegotiatedColorRangeFull,
              "vrrrenderpolicy full range must match Limelight.h");

#ifdef HAVE_DRM_MASTER_HOOKS
extern "C" {
void lockDrmMaster();
void unlockDrmMaster();
}
#endif

// Many operations like setting a display mode or creating a swapchain
// may require the Vulkan implementation to have DRM master in a KMSDRM
// environment. Since this will not necessarily be the case during decoder
// probing (when the Qt UI is still rendering), we need to grab the DRM
// master lock to prevent Qt from taking it out from under us.
class DrmMasterLocker {
public:
    DrmMasterLocker() {
#ifdef HAVE_DRM_MASTER_HOOKS
        lockDrmMaster();
#endif
    }

    ~DrmMasterLocker() {
#ifdef HAVE_DRM_MASTER_HOOKS
        unlockDrmMaster();
#endif
    }

    // Disallow copies and moves
    DrmMasterLocker(const DrmMasterLocker&) = delete;
    DrmMasterLocker& operator=(const DrmMasterLocker&) = delete;
    DrmMasterLocker(DrmMasterLocker&&) noexcept = delete;
    DrmMasterLocker& operator=(DrmMasterLocker&&) noexcept = delete;
};

namespace {

#ifdef Q_OS_LINUX
// Bound both the synchronous software-frame completion fallback and
// backpressure on the asynchronous hardware-source retirement queue. A frame
// that cannot retire inside this interval is a renderer/device fault, not an
// invitation to hold the pacer indefinitely.
constexpr uint64_t kVulkanGpuReadyTimeoutUs = 50000;
constexpr unsigned int kVulkanGpuReadyPollLimit = 100000;
// Allow up to four retained source frames in flight on the GPU to prevent
// capacity stalls during high frame rates, while bounding memory usage.
constexpr size_t kVulkanRetainedSourceFrameLimit = 4;
#endif

const char* vulkanPresentModeName(VkPresentModeKHR mode)
{
    switch (mode) {
    case VK_PRESENT_MODE_IMMEDIATE_KHR:
        return "Immediate";
    case VK_PRESENT_MODE_MAILBOX_KHR:
        return "Mailbox";
    case VK_PRESENT_MODE_FIFO_KHR:
        return "FIFO";
    case VK_PRESENT_MODE_FIFO_RELAXED_KHR:
        return "FIFO Relaxed";
    default:
        return "Unknown";
    }
}

bool hasEnvironmentValue(const char* name)
{
    const char* value = SDL_getenv(name);
    return value != nullptr && value[0] != '\0';
}

bool isGamescopePresentation(const char* videoDriver)
{
    // Gamescope commonly exposes an X11 or Wayland SDL backend, so the SDL
    // driver alone cannot distinguish it from a desktop compositor. These
    // environment values are Gamescope's platform identity, not user-facing
    // VRR knobs or experimental overrides.
    return (videoDriver != nullptr && SDL_strcmp(videoDriver, "gamescope") == 0) ||
           hasEnvironmentValue("GAMESCOPE_WAYLAND_DISPLAY") ||
           hasEnvironmentValue("GAMESCOPE_XWAYLAND_DISPLAY");
}

bool isGamescopeWsiPresentation(const char* videoDriver)
{
    // Retain the vrr8 FIFO compatibility path only with an explicitly enabled
    // Gamescope WSI layer. The layer's Mailbox driver swapchain does not bypass
    // Gamescope's scheduling of the application's original FIFO requests.
    // Prefer an exposed adaptive mode before using this exception.
    const char* enabled = SDL_getenv("ENABLE_GAMESCOPE_WSI");
    const char* disabled = SDL_getenv("DISABLE_GAMESCOPE_WSI");
    return isGamescopePresentation(videoDriver) && enabled != nullptr &&
           (disabled == nullptr || SDL_strcmp(disabled, "1") != 0) &&
           SDL_strcmp(enabled, "1") == 0;
}

bool isWaylandPresentation(const char* videoDriver)
{
    return videoDriver != nullptr && SDL_strcmp(videoDriver, "wayland") == 0 &&
           !isGamescopePresentation(videoDriver);
}

bool isImmediatePresentation(const char* videoDriver)
{
    if (isGamescopePresentation(videoDriver)) {
        return true;
    }

    return videoDriver != nullptr &&
           (SDL_strcmp(videoDriver, "x11") == 0 ||
            SDL_strcmp(videoDriver, "X11") == 0 ||
            SDL_strcmp(videoDriver, "kmsdrm") == 0 ||
            SDL_strcmp(videoDriver, "KMSDRM") == 0);
}

PlVkVrrSurface classifyPresentationSurface(const char* videoDriver)
{
    PlVkVrrSurface surface = PlVkVrrSurface::Unsupported;
    if (isGamescopePresentation(videoDriver)) {
        surface = PlVkVrrSurface::Gamescope;
    }
    else if (isWaylandPresentation(videoDriver)) {
        surface = PlVkVrrSurface::Wayland;
    }
    else if (isImmediatePresentation(videoDriver)) {
        surface = PlVkVrrSurface::Immediate;
    }
    return surface;
}


} // namespace

#if LIBAVUTIL_VERSION_INT < AV_VERSION_INT(60, 26, 100)
static const char *k_OptionalDeviceExtensions[] = {
    /* Misc or required by other extensions */
    //VK_KHR_PORTABILITY_SUBSET_EXTENSION_NAME,
    VK_KHR_PUSH_DESCRIPTOR_EXTENSION_NAME,
    VK_KHR_SAMPLER_YCBCR_CONVERSION_EXTENSION_NAME,
    VK_EXT_DESCRIPTOR_BUFFER_EXTENSION_NAME,
    VK_EXT_PHYSICAL_DEVICE_DRM_EXTENSION_NAME,
    VK_EXT_SHADER_ATOMIC_FLOAT_EXTENSION_NAME,
    VK_KHR_COOPERATIVE_MATRIX_EXTENSION_NAME,

    /* Imports/exports */
    VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
    VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME,
    VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME,
    VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME,
    VK_EXT_EXTERNAL_MEMORY_HOST_EXTENSION_NAME,
#ifdef Q_OS_WIN32
    VK_KHR_EXTERNAL_MEMORY_WIN32_EXTENSION_NAME,
    VK_KHR_EXTERNAL_SEMAPHORE_WIN32_EXTENSION_NAME,
#endif

    /* Video encoding/decoding */
    VK_KHR_VIDEO_QUEUE_EXTENSION_NAME,
    VK_KHR_VIDEO_DECODE_QUEUE_EXTENSION_NAME,
    VK_KHR_VIDEO_DECODE_H264_EXTENSION_NAME,
    VK_KHR_VIDEO_DECODE_H265_EXTENSION_NAME,
#if LIBAVCODEC_VERSION_MAJOR >= 61
    VK_KHR_VIDEO_DECODE_AV1_EXTENSION_NAME, // FFmpeg 7.0 uses the official Khronos AV1 extension
#else
    "VK_MESA_video_decode_av1", // FFmpeg 6.1 uses the Mesa AV1 extension
#endif
};
#endif

static void pl_log_cb(void*, enum pl_log_level level, const char *msg)
{
    switch (level) {
    case PL_LOG_FATAL:
        SDL_LogCritical(SDL_LOG_CATEGORY_APPLICATION, "libplacebo: %s", msg);
        break;
    case PL_LOG_ERR:
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION, "libplacebo: %s", msg);
        break;
    case PL_LOG_WARN:
        if (strncmp(msg, "Masking `", 9) == 0) {
            return;
        }
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "libplacebo: %s", msg);
        break;
    case PL_LOG_INFO:
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "libplacebo: %s", msg);
        break;
    case PL_LOG_DEBUG:
        SDL_LogDebug(SDL_LOG_CATEGORY_APPLICATION, "libplacebo: %s", msg);
        break;
    case PL_LOG_NONE:
    case PL_LOG_TRACE:
        SDL_LogVerbose(SDL_LOG_CATEGORY_APPLICATION, "libplacebo: %s", msg);
        break;
    }
}

void PlVkRenderer::lockQueue(struct AVHWDeviceContext *dev_ctx, uint32_t queue_family, uint32_t index)
{
    auto me = (PlVkRenderer*)dev_ctx->user_opaque;
    me->m_Vulkan->lock_queue(me->m_Vulkan, queue_family, index);
}

void PlVkRenderer::unlockQueue(struct AVHWDeviceContext *dev_ctx, uint32_t queue_family, uint32_t index)
{
    auto me = (PlVkRenderer*)dev_ctx->user_opaque;
    me->m_Vulkan->unlock_queue(me->m_Vulkan, queue_family, index);
}

void PlVkRenderer::overlayUploadComplete(void* opaque)
{
    SDL_FreeSurface((SDL_Surface*)opaque);
}

PlVkRenderer::PlVkRenderer(AVHWDeviceType hwDeviceType, IFFmpegRenderer *backendRenderer) :
    IFFmpegRenderer(RendererType::Vulkan),
    m_Backend(backendRenderer),
    m_HwDeviceType(hwDeviceType)
{
    bool ok;

    pl_log_params logParams = pl_log_default_params;
    logParams.log_cb = pl_log_cb;
    logParams.log_level = (pl_log_level)qEnvironmentVariableIntValue("PLVK_LOG_LEVEL", &ok);
    if (!ok) {
#ifdef QT_DEBUG
        logParams.log_level = PL_LOG_DEBUG;
#else
        logParams.log_level = PL_LOG_WARN;
#endif
    }

    m_Log = pl_log_create(PL_API_VER, &logParams);
    m_GpuTrace = GpuTrace::create();
}

PlVkRenderer::~PlVkRenderer()
{
    stopFramePreparation();
    // A VRR worker can be stopped between preparation and presentation. A
    // started libplacebo frame owns an internal swapchain mutex, so release it
    // before any of the Vulkan objects below are destroyed.
    cancelVrrFrame();
#ifdef Q_OS_LINUX
    releaseAllVrrSourceFrames();
    if (m_VrrRetainedSourceFrameTotal != 0) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan VRR source retirement summary: retained=%llu capacity_waits=%llu wait_us=%llu high_water=%zu",
                    static_cast<unsigned long long>(m_VrrRetainedSourceFrameTotal),
                    static_cast<unsigned long long>(m_VrrSourceRetirementWaits),
                    static_cast<unsigned long long>(m_VrrSourceRetirementWaitUs),
                    m_VrrSourceRetentionHighWater);
    }
#endif
#if defined(HAS_WAYLAND) && defined(Q_OS_LINUX)
    m_GamescopeRepaint.reset();
#endif
#if defined(Q_OS_LINUX) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
    if (m_VulkanTiming && m_VulkanTiming->statistics().submissions) {
        const auto& stats = m_VulkanTiming->statistics();
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan timing summary: submissions=%llu returned=%llu emitted=%llu "
                    "unmatched=%llu before_submission=%llu future=%llu stale=%llu "
                    "invalid=%llu clock_rejected=%llu warmup_skipped=%llu "
                    "empty_queries=%llu query_errors=%llu",
                    static_cast<unsigned long long>(stats.submissions),
                    static_cast<unsigned long long>(stats.returned),
                    static_cast<unsigned long long>(stats.emitted),
                    static_cast<unsigned long long>(stats.unmatched),
                    static_cast<unsigned long long>(stats.beforeSubmission),
                    static_cast<unsigned long long>(stats.future),
                    static_cast<unsigned long long>(stats.stale),
                    static_cast<unsigned long long>(stats.invalid),
                    static_cast<unsigned long long>(stats.clockRejected),
                    static_cast<unsigned long long>(stats.warmupSkipped),
                    static_cast<unsigned long long>(stats.emptyQueries),
                    static_cast<unsigned long long>(stats.queryErrors));
    }
    m_VulkanTiming.reset();
#endif

#ifdef HAS_WAYLAND
    m_PresentationFeedback.reset();
#endif

    // The render context must have been cleaned up by now.
    SDL_assert(!m_HasPendingSwapchainFrame);

    if (m_Vulkan != nullptr) {
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
        if (m_Repair) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Vulkan FSR Frame Smoothing: %u reconstructed pictures",
                        m_RepairPasses);
            m_Repair.reset();
        }
        m_PyroWavePool.reset();
#endif
#ifdef PLVK_USE_EARLY_RENDER_TO_WAIT
        pl_tex_destroy(m_Vulkan->gpu, &m_EmptyOverlay.tex);
#endif

        for (int i = 0; i < (int)SDL_arraysize(m_Overlays); i++) {
            pl_tex_destroy(m_Vulkan->gpu, &m_Overlays[i].overlay.tex);
            pl_tex_destroy(m_Vulkan->gpu, &m_Overlays[i].stagingOverlay.tex);
        }

        for (int i = 0; i < (int)SDL_arraysize(m_Textures); i++) {
            pl_tex_destroy(m_Vulkan->gpu, &m_Textures[i]);
        }
    }

    {
        // Hold DRM master in case the Vulkan implmentation wants to restore DRM state
        DrmMasterLocker locker;

#ifdef Q_OS_LINUX
        pl_renderer_destroy(&m_PreparationRenderer);
        if (m_Vulkan) {
            for (auto& texture : m_PreparationTextures) pl_tex_destroy(m_Vulkan->gpu, &texture);
            for (auto& texture : m_PreparationFreeTextures) pl_tex_destroy(m_Vulkan->gpu, &texture);
            for (auto& texture : m_DeferredTextures) pl_tex_destroy(m_Vulkan->gpu, &texture);
        }
#endif
        pl_renderer_destroy(&m_Renderer);
        pl_swapchain_destroy(&m_Swapchain);
#ifdef Q_OS_DARWIN
        m_MetalTextureFactory.reset();
#endif
        m_OverlayCompletion.reset();
        pl_vulkan_destroy(&m_Vulkan);

        // This surface was created by SDL, so there's no libplacebo API to destroy it
        if (fn_vkDestroySurfaceKHR && m_VkSurface) {
            fn_vkDestroySurfaceKHR(m_PlVkInstance->instance, m_VkSurface, nullptr);
        }

        av_buffer_unref(&m_HwDeviceCtx);
        pl_vk_inst_destroy(&m_PlVkInstance);
    }

    // m_Log must always be the last object destroyed
    pl_log_destroy(&m_Log);
}

bool PlVkRenderer::chooseVulkanDevice(PDECODER_PARAMETERS params, bool hdrOutputRequired)
{
    uint32_t physicalDeviceCount = 0;
    fn_vkEnumeratePhysicalDevices(m_PlVkInstance->instance, &physicalDeviceCount, nullptr);
    std::vector<VkPhysicalDevice> physicalDevices(physicalDeviceCount);
    fn_vkEnumeratePhysicalDevices(m_PlVkInstance->instance, &physicalDeviceCount, physicalDevices.data());

    std::set<uint32_t> devicesTried;
    VkPhysicalDeviceProperties deviceProps;

    if (physicalDeviceCount == 0) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "No Vulkan devices found!");
        m_InitFailureReason = InitFailureReason::NoSoftwareSupport;
        return false;
    }

    // First, try the first device in the list to support device selection layers
    // that put the user's preferred GPU in the first slot.
    fn_vkGetPhysicalDeviceProperties(physicalDevices[0], &deviceProps);
    if (tryInitializeDevice(physicalDevices[0], &deviceProps, params, hdrOutputRequired)) {
        return true;
    }
    devicesTried.emplace(0);

    // Next, we'll try to match an integrated GPU, since we want to minimize
    // power consumption and inter-GPU copies.
    for (uint32_t i = 0; i < physicalDeviceCount; i++) {
        // Skip devices we've already tried
        if (devicesTried.find(i) != devicesTried.end()) {
            continue;
        }

        VkPhysicalDeviceProperties deviceProps;
        fn_vkGetPhysicalDeviceProperties(physicalDevices[i], &deviceProps);
        if (deviceProps.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) {
            if (tryInitializeDevice(physicalDevices[i], &deviceProps, params, hdrOutputRequired)) {
                return true;
            }
            devicesTried.emplace(i);
        }
    }

    // Next, we'll try to match a discrete GPU.
    for (uint32_t i = 0; i < physicalDeviceCount; i++) {
        // Skip devices we've already tried
        if (devicesTried.find(i) != devicesTried.end()) {
            continue;
        }

        VkPhysicalDeviceProperties deviceProps;
        fn_vkGetPhysicalDeviceProperties(physicalDevices[i], &deviceProps);
        if (deviceProps.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
            if (tryInitializeDevice(physicalDevices[i], &deviceProps, params, hdrOutputRequired)) {
                return true;
            }
            devicesTried.emplace(i);
        }
    }

    // Finally, we'll try matching any non-software device.
    for (uint32_t i = 0; i < physicalDeviceCount; i++) {
        // Skip devices we've already tried
        if (devicesTried.find(i) != devicesTried.end()) {
            continue;
        }

        VkPhysicalDeviceProperties deviceProps;
        fn_vkGetPhysicalDeviceProperties(physicalDevices[i], &deviceProps);
        if (tryInitializeDevice(physicalDevices[i], &deviceProps, params, hdrOutputRequired)) {
            return true;
        }
        devicesTried.emplace(i);
    }

    SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                 "No suitable %sVulkan devices found!",
                 hdrOutputRequired ? "HDR-capable " : "");
    return false;
}

bool PlVkRenderer::tryInitializeDevice(VkPhysicalDevice device, VkPhysicalDeviceProperties* deviceProps,
                                       PDECODER_PARAMETERS decoderParams, bool hdrOutputRequired)
{
    // Check the Vulkan API version first to ensure it meets libplacebo's minimum
    if (deviceProps->apiVersion < PL_VK_MIN_VERSION) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan device '%s' does not meet minimum Vulkan version",
                    deviceProps->deviceName);
        return false;
    }

    // If we're acting as the decoder backend, we need a physical device with Vulkan video support
    if (m_HwDeviceType == AV_HWDEVICE_TYPE_VULKAN) {
        const char* videoDecodeExtension;

        if (decoderParams->videoFormat & VIDEO_FORMAT_MASK_H264) {
            videoDecodeExtension = VK_KHR_VIDEO_DECODE_H264_EXTENSION_NAME;
        }
        else if (decoderParams->videoFormat & VIDEO_FORMAT_MASK_H265) {
            videoDecodeExtension = VK_KHR_VIDEO_DECODE_H265_EXTENSION_NAME;
        }
        else if (decoderParams->videoFormat & VIDEO_FORMAT_MASK_AV1) {
            // FFmpeg 6.1 implemented an early Mesa extension for Vulkan AV1 decoding.
            // FFmpeg 7.0 replaced that implementation with one based on the official extension.
#if LIBAVCODEC_VERSION_MAJOR >= 61
            videoDecodeExtension = VK_KHR_VIDEO_DECODE_AV1_EXTENSION_NAME;
#else
            videoDecodeExtension = "VK_MESA_video_decode_av1";
#endif
        }
        else {
            SDL_assert(false);
            return false;
        }

        if (!isExtensionSupportedByPhysicalDevice(device, videoDecodeExtension)) {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan device '%s' does not support %s",
                        deviceProps->deviceName,
                        videoDecodeExtension);
            return false;
        }

#ifdef Q_OS_WIN32
        // Intel's Windows drivers seem to have interoperability issues as of FFmpeg 7.0.1
        // when using Vulkan Video decoding. Since they also expose HEVC REXT profiles using
        // D3D11VA, let's reject them here so we can select a different Vulkan device or
        // just allow D3D11VA to take over.
        if (deviceProps->vendorID == 0x8086 && !qEnvironmentVariableIntValue("PLVK_ALLOW_INTEL")) {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "Skipping Intel GPU for Vulkan Video due to broken drivers");
            return false;
        }
#endif
    }

    if (!isSurfacePresentationSupportedByPhysicalDevice(device)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan device '%s' does not support presenting on window surface",
                    deviceProps->deviceName);
        return false;
    }

    if (hdrOutputRequired && !isColorSpaceSupportedByPhysicalDevice(device, VK_COLOR_SPACE_HDR10_ST2084_EXT)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan device '%s' does not support HDR10 (ST.2084 PQ)",
                    deviceProps->deviceName);
        return false;
    }

    // Avoid software GPUs
    if (deviceProps->deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU && qgetenv("PLVK_ALLOW_SOFTWARE") != "1") {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan device '%s' is a (probably slow) software renderer. Set PLVK_ALLOW_SOFTWARE=1 to allow using this device.",
                    deviceProps->deviceName);
        return false;
    }

    pl_vulkan_params vkParams = pl_vulkan_default_params;
    vkParams.instance = m_PlVkInstance->instance;
    vkParams.get_proc_addr = m_PlVkInstance->get_proc_addr;
    vkParams.surface = m_VkSurface;
    vkParams.device = device;

    if (m_HwDeviceType == AV_HWDEVICE_TYPE_VULKAN) {
#if LIBAVUTIL_VERSION_INT >= AV_VERSION_INT(60, 26, 100)
        vkParams.opt_extensions = av_vk_get_optional_device_extensions(&vkParams.num_opt_extensions);
#else
        vkParams.opt_extensions = k_OptionalDeviceExtensions;
        vkParams.num_opt_extensions = SDL_arraysize(k_OptionalDeviceExtensions);
#endif
        vkParams.extra_queues = VK_QUEUE_FLAG_BITS_MAX_ENUM;
    }

    std::vector<const char*> optionalExtensions;
    for (int i = 0; i < vkParams.num_opt_extensions; ++i)
        optionalExtensions.push_back(vkParams.opt_extensions[i]);
#if LIBAVUTIL_VERSION_INT >= AV_VERSION_INT(60, 26, 100)
    if (m_HwDeviceType == AV_HWDEVICE_TYPE_VULKAN)
        av_free((void*)vkParams.opt_extensions);
#endif
#if defined(Q_OS_LINUX) || defined(Q_OS_WIN)
#ifdef Q_OS_LINUX
    const char* videoDriver = SDL_GetCurrentVideoDriver();
    const bool gamescopeWsi = isGamescopeWsiPresentation(videoDriver);
    const bool gamescopeTiming = gamescopeWsi &&
        (decoderParams->enableVrr || (!decoderParams->testOnly && captureTimingRequested())) &&
        isExtensionSupportedByPhysicalDevice(device, VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME);
    if (gamescopeTiming) optionalExtensions.push_back(VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME);
#ifdef VK_EXT_present_timing
    const bool schedulingRequested = plVkRequestsScheduledPresentation(
        decoderParams->enableVrr, decoderParams->ultraLowLatencyVrr, decoderParams->testOnly,
        qgetenv("MOONLIGHT_VRR_VULKAN_SCHEDULED") == "1") &&
        (isWaylandPresentation(videoDriver) || (gamescopeWsi && videoDriver &&
                                               !strcmp(videoDriver, "x11"))) &&
        !SDL_GetWindowData(m_Window, "moonlight.vulkan-scheduled-failed");
    const bool usePresentTiming = schedulingRequested &&
        (decoderParams->enableVsync ||
         (!isPresentModeSupportedByPhysicalDevice(device, VK_PRESENT_MODE_IMMEDIATE_KHR) &&
          !isPresentModeSupportedByPhysicalDevice(device, VK_PRESENT_MODE_FIFO_RELAXED_KHR))) &&
        isExtensionSupportedByPhysicalDevice(device, VK_EXT_PRESENT_TIMING_EXTENSION_NAME) &&
        VulkanTiming::supportsPresentTiming(vkParams.get_proc_addr, vkParams.instance, device, m_VkSurface) &&
        isPresentModeSupportedByPhysicalDevice(device, VK_PRESENT_MODE_FIFO_KHR);
#endif
#else
    constexpr bool gamescopeTiming = false;
    const bool observe = !decoderParams->testOnly && Session::get() && Session::get()->frameTimingRequested();
#ifdef VK_EXT_present_timing
    const bool usePresentTiming = observe && probeWindowsTiming(device, *deviceProps);
#else
    if (observe) SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Vulkan SPTP: build lacks EXT_present_timing headers");
#endif
#endif
#ifdef VK_EXT_present_timing
    VkPhysicalDevicePresentTimingFeaturesEXT timingFeatures{};
    VkPhysicalDevicePresentId2FeaturesKHR presentIdFeatures{};
    VkPhysicalDeviceFeatures2 features{};
    const size_t normalExtensionCount = optionalExtensions.size();
    if (usePresentTiming) {
        for (const char* name : {VK_EXT_PRESENT_TIMING_EXTENSION_NAME,
                                VK_KHR_PRESENT_ID_2_EXTENSION_NAME,
                                VK_KHR_CALIBRATED_TIMESTAMPS_EXTENSION_NAME}) {
            if (std::none_of(optionalExtensions.begin(), optionalExtensions.end(),
                    [name](const char* enabled) { return !strcmp(name, enabled); }))
                optionalExtensions.push_back(name);
        }
    }
    if (usePresentTiming || gamescopeTiming)
#else
    if (gamescopeTiming)
#endif
        vkParams.get_proc_addr = VulkanTiming::bridge(vkParams.get_proc_addr);
#elif defined(Q_OS_MACOS)
    const bool observe = !decoderParams->testOnly && Session::get() && Session::get()->frameTimingRequested();
    const bool moltenTiming = observe &&
        isExtensionSupportedByPhysicalDevice(device, VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME);
    if (moltenTiming) {
        if (std::none_of(optionalExtensions.begin(), optionalExtensions.end(), [](const char* name) {
                return !strcmp(name, VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME);
            }))
            optionalExtensions.push_back(VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME);
        vkParams.get_proc_addr = VulkanTiming::bridge(vkParams.get_proc_addr);
    }
#endif
    vkParams.opt_extensions = optionalExtensions.data();
    vkParams.num_opt_extensions = int(optionalExtensions.size());
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    const bool pyroWave = (decoderParams->videoFormat & VIDEO_FORMAT_MASK_PYROWAVE) != 0;
    if (pyroWave) {
        vkParams.features = PyroWavePlaceboPool::requestedFeatures();
    }
#endif

#if (defined(Q_OS_LINUX) || defined(Q_OS_WIN)) && defined(VK_EXT_present_timing)
    const auto* normalFeatures = vkParams.features;
    if (usePresentTiming) {
        if (vkParams.features) features = *vkParams.features;
        features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        timingFeatures.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PRESENT_TIMING_FEATURES_EXT;
        timingFeatures.presentTiming = VK_TRUE;
#ifdef Q_OS_LINUX
        timingFeatures.presentAtAbsoluteTime = VK_TRUE;
#endif
        timingFeatures.pNext = features.pNext;
        presentIdFeatures.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PRESENT_ID_2_FEATURES_KHR;
        presentIdFeatures.presentId2 = VK_TRUE;
        presentIdFeatures.pNext = &timingFeatures;
        features.pNext = &presentIdFeatures;
        vkParams.features = &features;
    }
#endif

    {
        // Don't let Qt take DRM master from us during pl_vulkan_create()
        DrmMasterLocker locker;

        m_Vulkan = pl_vulkan_create(m_Log, &vkParams);
#if (defined(Q_OS_LINUX) || defined(Q_OS_WIN)) && defined(VK_EXT_present_timing)
        if (!m_Vulkan && usePresentTiming) {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan: retrying device creation without present timing");
            vkParams.features = normalFeatures;
            vkParams.num_opt_extensions = int(normalExtensionCount);
            m_Vulkan = pl_vulkan_create(m_Log, &vkParams);
        }
#endif
    }

    if (m_Vulkan == nullptr) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_vulkan_create() failed for '%s'",
                     deviceProps->deviceName);
        return false;
    }

#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (pyroWave) {
        if (PyroWavePlaceboPool::supported(m_Vulkan)) {
            m_PyroWavePool = std::make_unique<PyroWavePlaceboPool>(m_PlVkInstance, m_Vulkan, m_CommandLock);
        }
        else {
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan device '%s' lacks features to decode PyroWave into renderer surfaces",
                        deviceProps->deviceName);
        }
    }
#endif

#if defined(Q_OS_LINUX) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
    const auto deviceExtensionEnabled = [this](const char* name) {
        for (int i = 0; i < m_Vulkan->num_extensions; ++i)
            if (!SDL_strcmp(m_Vulkan->extensions[i], name)) return true;
        return false;
    };
#ifdef Q_OS_MACOS
    if (moltenTiming && deviceExtensionEnabled(VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME)) {
        auto timing = std::make_unique<VulkanTiming>();
        if (timing->initialize(m_Vulkan->device, coreAnimationTimeNs))
            m_VulkanTiming = std::move(timing);
    }
    if (observe) SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "MoltenVK SPTP: VK_GOOGLE_display_timing %s",
                             m_VulkanTiming ? "enabled" : "unavailable");
#elif defined(VK_EXT_present_timing)
    if (usePresentTiming && deviceExtensionEnabled(VK_EXT_PRESENT_TIMING_EXTENSION_NAME) &&
            deviceExtensionEnabled(VK_KHR_PRESENT_ID_2_EXTENSION_NAME) &&
            deviceExtensionEnabled(VK_KHR_CALIBRATED_TIMESTAMPS_EXTENSION_NAME)) {
        bool timed = false;
        bool id = false;
        for (auto p = reinterpret_cast<const VkBaseInStructure*>(m_Vulkan->features);
             p; p = p->pNext) {
            if (p->sType == VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2)
                continue;
            if (p->sType == VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PRESENT_TIMING_FEATURES_EXT) {
                const auto& enabled = *reinterpret_cast<const VkPhysicalDevicePresentTimingFeaturesEXT*>(p);
                timed = enabled.presentTiming && (!timingFeatures.presentAtAbsoluteTime || enabled.presentAtAbsoluteTime);
            }
            if (p->sType == VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PRESENT_ID_2_FEATURES_KHR)
                id = reinterpret_cast<const VkPhysicalDevicePresentId2FeaturesKHR*>(p)->presentId2;
        }
        auto timing = std::make_unique<VulkanTiming>();
#ifdef Q_OS_WIN
        if (timed && id && timing->initializeObserver(m_Vulkan->device))
#else
        if (timed && id && timing->initializeScheduled(m_Vulkan->device,
                isWaylandPresentation(videoDriver), captureTimingRequested() &&
                    gamescopeWsi && videoDriver && !strcmp(videoDriver, "x11")))
#endif
            m_VulkanTiming = std::move(timing);
    }
#ifdef Q_OS_WIN
    if (observe) SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Vulkan SPTP: first-pixel-out observer %s",
                             m_VulkanTiming ? "enabled" : "unavailable");
#else
    if (schedulingRequested && !m_VulkanTiming) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan VRR: absolute present timing unavailable for this surface or device");
    }
#endif
#endif
#ifdef Q_OS_LINUX
    if (!m_VulkanTiming && gamescopeTiming) {
        auto timing = std::make_unique<VulkanTiming>();
        if (deviceExtensionEnabled(VK_GOOGLE_DISPLAY_TIMING_EXTENSION_NAME) &&
                timing->initialize(m_Vulkan->device)) {
            m_VulkanTiming = std::move(timing);
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR: Gamescope WSI presentation timing enabled for diagnostics");
        }
    }
#endif
#endif

    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Vulkan rendering device chosen: %s",
                deviceProps->deviceName);
    return true;
}

#if defined(Q_OS_WIN) && defined(VK_EXT_present_timing)
bool PlVkRenderer::probeWindowsTiming(VkPhysicalDevice device, const VkPhysicalDeviceProperties& props)
{
    uint32_t count = 0;
    if (fn_vkEnumerateDeviceExtensionProperties(device, nullptr, &count, nullptr) != VK_SUCCESS || !count)
        return false;
    std::vector<VkExtensionProperties> extensions(count);
    if (fn_vkEnumerateDeviceExtensionProperties(device, nullptr, &count, extensions.data()) != VK_SUCCESS)
        count = 0;
    const auto revision = [&](const char* name) -> uint32_t {
        for (uint32_t i = 0; i < count; ++i)
            if (!strcmp(name, extensions[i].extensionName)) return extensions[i].specVersion;
        return 0;
    };
    bool surfaceQuery = false;
    for (int i = 0; i < m_PlVkInstance->num_extensions; ++i)
        if (!strcmp(m_PlVkInstance->extensions[i], VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME))
            surfaceQuery = true;
    // Require the published revision of the timing API.
    const auto timingRevision = revision(VK_EXT_PRESENT_TIMING_EXTENSION_NAME);
    const bool usePresentTiming = surfaceQuery && timingRevision >= 3 &&
        revision(VK_KHR_PRESENT_ID_2_EXTENSION_NAME) && revision(VK_KHR_CALIBRATED_TIMESTAMPS_EXTENSION_NAME) &&
        VulkanTiming::supportsPresentTiming(m_PlVkInstance->get_proc_addr, m_PlVkInstance->instance,
                                            device, m_VkSurface, VulkanTiming::Mode::ObserveOnly);
    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Vulkan SPTP: %s driver=0x%x EXT_present_timing=%u KHR_present_id=%u "
                "wait=%u id2=%u wait2=%u GOOGLE_display_timing=%u calibrated=%u pixel_out=%d",
                props.deviceName, props.driverVersion, timingRevision,
                revision("VK_KHR_present_id"), revision("VK_KHR_present_wait"),
                revision("VK_KHR_present_id2"), revision("VK_KHR_present_wait2"),
                revision("VK_GOOGLE_display_timing"), revision("VK_KHR_calibrated_timestamps"),
                usePresentTiming);
    return usePresentTiming;
}
#endif

bool PlVkRenderer::isExtensionSupportedByPhysicalDevice(VkPhysicalDevice device, const char *extensionName)
{
    uint32_t extensionCount = 0;
    fn_vkEnumerateDeviceExtensionProperties(device, nullptr, &extensionCount, nullptr);
    std::vector<VkExtensionProperties> extensions(extensionCount);
    fn_vkEnumerateDeviceExtensionProperties(device, nullptr, &extensionCount, extensions.data());

    for (const VkExtensionProperties& extension : extensions) {
        if (strcmp(extension.extensionName, extensionName) == 0) {
            return true;
        }
    }

    return false;
}

#define POPULATE_FUNCTION(name) \
    fn_##name = (PFN_##name)m_PlVkInstance->get_proc_addr(m_PlVkInstance->instance, #name); \
    if (fn_##name == nullptr) { \
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION, \
                     "Missing required Vulkan function: " #name); \
        return false; \
    }

#ifdef Q_OS_LINUX
bool PlVkRenderer::supportsUltraLowLatencyOnWindow(SDL_Window* window, int refreshHz, bool hdr)
{
    const char* driver = SDL_GetCurrentVideoDriver();
    if (!isGamescopeWsiPresentation(driver) && !isWaylandPresentation(driver)) return false;

    DECODER_PARAMETERS params = {};
    params.window = window;
    SDL_GetWindowSize(window, &params.width, &params.height);
    params.frameRate = refreshHz;
    params.videoFormat = hdr ? VIDEO_FORMAT_H265_MAIN10 : VIDEO_FORMAT_H264;
    params.testOnly = true;
    params.enableVsync = true;
    params.enableVrr = true;
    params.ultraLowLatencyVrr = true;
    params.vrrDisplayRefreshHz = refreshHz;
    PlVkRenderer probe;
    return probe.initialize(&params) && probe.supportsUltraLowLatencyVrr();
}
#endif

bool PlVkRenderer::initialize(PDECODER_PARAMETERS params)
{
    m_Window = params->window;
    m_MaxVideoFps = params->frameRate;

    unsigned int instanceExtensionCount = 0;
    if (!SDL_Vulkan_GetInstanceExtensions(params->window, &instanceExtensionCount, nullptr)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "SDL_Vulkan_GetInstanceExtensions() #1 failed: %s",
                     SDL_GetError());
        m_InitFailureReason = InitFailureReason::NoSoftwareSupport;
        return false;
    }

    std::vector<const char*> instanceExtensions(instanceExtensionCount);
    if (!SDL_Vulkan_GetInstanceExtensions(params->window, &instanceExtensionCount, instanceExtensions.data())) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "SDL_Vulkan_GetInstanceExtensions() #2 failed: %s",
                     SDL_GetError());
        m_InitFailureReason = InitFailureReason::NoSoftwareSupport;
        return false;
    }

    pl_vk_inst_params vkInstParams = pl_vk_inst_default_params;
    {
        vkInstParams.debug_extra = !!qEnvironmentVariableIntValue("PLVK_DEBUG_EXTRA");
        vkInstParams.debug = vkInstParams.debug_extra || !!qEnvironmentVariableIntValue("PLVK_DEBUG");
    }
    vkInstParams.get_proc_addr = (PFN_vkGetInstanceProcAddr)SDL_Vulkan_GetVkGetInstanceProcAddr();
    vkInstParams.extensions = instanceExtensions.data();
    vkInstParams.num_extensions = (int)instanceExtensions.size();
#if (defined(Q_OS_LINUX) || defined(Q_OS_WIN)) && defined(VK_EXT_present_timing)
    const char* timingInstanceExtension = VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME;
#ifdef Q_OS_WIN
    const bool needTiming = !params->testOnly && Session::get() && Session::get()->frameTimingRequested();
#else
    const bool needTiming = plVkRequestsScheduledPresentation(params->enableVrr, params->ultraLowLatencyVrr,
        params->testOnly, qgetenv("MOONLIGHT_VRR_VULKAN_SCHEDULED") == "1");
#endif
    if (needTiming &&
        std::none_of(instanceExtensions.begin(), instanceExtensions.end(), [](const char* name) {
            return !strcmp(name, VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME);
        })) {
        vkInstParams.opt_extensions = &timingInstanceExtension;
        vkInstParams.num_opt_extensions = 1;
    }
#endif
    m_PlVkInstance = pl_vk_inst_create(m_Log, &vkInstParams);
    if (m_PlVkInstance == nullptr) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_vk_inst_create() failed");
        m_InitFailureReason = InitFailureReason::NoSoftwareSupport;
        return false;
    }

    // Lookup all Vulkan functions we require
    POPULATE_FUNCTION(vkDestroySurfaceKHR);
    POPULATE_FUNCTION(vkGetPhysicalDeviceQueueFamilyProperties2);
    POPULATE_FUNCTION(vkGetPhysicalDeviceSurfacePresentModesKHR);
    POPULATE_FUNCTION(vkGetPhysicalDeviceSurfaceFormatsKHR);
    POPULATE_FUNCTION(vkEnumeratePhysicalDevices);
    POPULATE_FUNCTION(vkGetPhysicalDeviceProperties);
    POPULATE_FUNCTION(vkGetPhysicalDeviceSurfaceSupportKHR);
    POPULATE_FUNCTION(vkEnumerateDeviceExtensionProperties);

    {
        // Don't let Qt take DRM master from us during SDL_Vulkan_CreateSurface()
        DrmMasterLocker locker;

        if (!SDL_Vulkan_CreateSurface(params->window, m_PlVkInstance->instance, &m_VkSurface)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "SDL_Vulkan_CreateSurface() failed: %s",
                         SDL_GetError());
            m_InitFailureReason = InitFailureReason::NoSoftwareSupport;
            return false;
        }
    }

    // Enumerate physical devices and choose one that is suitable for our needs.
    //
    // For HDR streaming, we try to find an HDR-capable Vulkan device first then
    // try another search without the HDR requirement if the first attempt fails.
    if (!chooseVulkanDevice(params, params->videoFormat & VIDEO_FORMAT_MASK_10BIT) &&
        (!(params->videoFormat & VIDEO_FORMAT_MASK_10BIT) || !chooseVulkanDevice(params, false))) {
        return false;
    }

    // Retain the platform's adaptive mode for the lifetime of the swapchain.
    selectPresentationMode(params);
    m_VrrAdaptivePresentMode = m_VkPresentMode;

    if (const Session* session = Session::get()) {
        const int negotiatedRange = session->streamColorRange();
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan mapped-frame color range: negotiated %s, AMF full-range override %s",
                    negotiatedRange == COLOR_RANGE_FULL ? "full" : "limited",
                    vulkanShouldForceMappedFullRange(negotiatedRange) ? "enabled" : "disabled");
    }

    // Keep one spare image available while the compositor owns the displayed
    // and queued images. At rates close to the panel ceiling, a double-buffered
    // swapchain can otherwise block preparation until after the presentation
    // target has passed.
    bool swapchainCreated = createSwapchain(2);
#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    if (supportsScheduledPresentation()) {
        int width, height;
        SDL_Vulkan_GetDrawableSize(m_Window, &width, &height);
        if (swapchainCreated && pl_swapchain_resize(m_Swapchain, &width, &height) &&
                m_VulkanTiming->swapchainTimed()) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Vulkan VRR: scheduled FIFO (%s)",
                        isWaylandPresentation(SDL_GetCurrentVideoDriver()) ?
                            "one commit waiting for compositor paint" : "one pending present");
        }
        else {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR: timed swapchain unavailable, using worker pacing");
            pl_swapchain_destroy(&m_Swapchain);
            m_VulkanTiming.reset();
            selectPresentationMode(params);
            m_VrrAdaptivePresentMode = m_VkPresentMode;
            swapchainCreated = createSwapchain(2);
        }
    }
#endif
    if (!swapchainCreated) {
        return false;
    }

    if (m_VrrRequested) {
        if (m_VrrFallbackReason == VrrFallbackReason::NoFallback) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR backend selected %s swapchain presentation (depth %d)",
                        vulkanPresentModeName(m_VkPresentMode), m_SwapchainDepth);
        }
        else {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR backend unavailable: %s; using immutable %s fallback",
                        vrrFallbackReasonName(m_VrrFallbackReason),
                        vulkanPresentModeName(m_VkPresentMode));
        }
    }

#if defined(HAS_WAYLAND) && defined(Q_OS_LINUX)
    const QString gamescopeDisplay = qEnvironmentVariable("GAMESCOPE_WAYLAND_DISPLAY");
    if (params->gamescopeRepaint && !params->testOnly && !gamescopeDisplay.isEmpty()) {
        m_GamescopeRepaint = std::make_unique<GamescopeRepaint>(gamescopeDisplay);
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Gamescope per-frame repaint test requested");
    }
    else if (params->gamescopeRepaint && !params->testOnly) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Gamescope repaint test inactive outside Gamescope");
    }
#endif
    m_Renderer = pl_renderer_create(m_Log, m_Vulkan->gpu);
#ifdef HAS_WAYLAND
    const bool desktopWayland = isWaylandPresentation(SDL_GetCurrentVideoDriver());
    const bool vrrFeedback = m_VrrRequested && m_VrrFallbackReason == VrrFallbackReason::NoFallback;
    if (vrrFeedback || (desktopWayland && !params->testOnly && captureTimingRequested())) {
        auto feedback = std::make_unique<Vrr13::WaylandFeedback>();
#ifdef Q_OS_LINUX
        if (m_VulkanTiming && !supportsScheduledPresentation()) feedback.reset();
#endif
        if (feedback && feedback->initialize(m_Window)) {
            m_PresentationFeedback = std::move(feedback);
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Vulkan: Wayland presentation feedback enabled");
        }
        else if (feedback) SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                         "Vulkan: Wayland presentation feedback unavailable");
    }
#endif
    if (m_Renderer == nullptr) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_renderer_create() failed");
        return false;
    }

#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    const char* driver = SDL_GetCurrentVideoDriver();
    bool desktopWaylandFeedback = false;
#ifdef HAS_WAYLAND
    desktopWaylandFeedback = isWaylandPresentation(driver) && m_PresentationFeedback != nullptr;
#endif
    // Qualify the initialized swapchain. Mailbox also supplies Wayland
    // feedback, so feedback alone does not establish scheduled presentation.
    const bool gamescopeWsi = isGamescopeWsiPresentation(driver);
    m_UltraLowLatencyVrr = params->ultraLowLatencyVrr && plVkQualifiesUltraLowLatency(
        supportsScheduledPresentation() && m_VulkanTiming->swapchainTimed(),
        gamescopeWsi, desktopWaylandFeedback);
#ifdef HAVE_PYROWAVE
    m_PrepareDuringGamescopePresent = gamescopeWsi && m_UltraLowLatencyVrr && m_PyroWavePool &&
        params->smoothVrrFrameTiming && params->frameRate > 0 &&
        params->frameRate < params->vrrDisplayRefreshHz;
    // At matched FIFO the worker has already acquired compositor admission.
    // Render directly into the swapchain and save a full-resolution blit.
    // Keep the deferred target when preparing before admission is intentional.
    if (m_PyroWavePool && params->frameRate >= params->vrrDisplayRefreshHz &&
            compositorCadence() != VrrCompositorCadence::Disabled &&
            !(m_UltraLowLatencyVrr && !m_VrrDisplay &&
              compositorCadence() == VrrCompositorCadence::WaylandFrameCallback)) {
        m_DeferredAcquireEnabled = false;
    }
    if (m_PyroWavePool && !params->testOnly && params->fsrJudderRepair &&
            params->enableVsync && checkSupport() == VrrFallbackReason::NoFallback) {
        m_Repair = std::make_unique<VulkanJudderRepair>();
        m_RepairMarginUs = params->width > 1920 || params->height > 1080 ? 4000 : 2000;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "FSR Frame Smoothing enabled for Vulkan PyroWave");
    }
#endif
#endif

#ifdef PLVK_USE_EARLY_RENDER_TO_WAIT
    SDL_Surface *emptySurface = SDL_CreateRGBSurfaceWithFormat(0, 1, 1, 0, SDL_PIXELFORMAT_ARGB8888);
    if (emptySurface == nullptr) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "SDL_CreateRGBSurfaceWithFormat() failed: %s", SDL_GetError());
        return false;
    }

    // emptySurface is owned now by the overlay upload code (even on failure)
    if (!createOverlay(&m_EmptyOverlay, emptySurface)) {
        return false;
    }

    m_EmptyOverlayPart.src = { 0.0f, 0.0f, 1.0f, 1.0f };
    m_EmptyOverlayPart.dst = { 0.0f, 0.0f, 1.0f, 1.0f };
    m_EmptyOverlay.num_parts = 1;
    m_EmptyOverlay.parts = &m_EmptyOverlayPart;
#endif

    // We only need an hwaccel device context if we're going to act as the backend renderer too
    if (m_HwDeviceType == AV_HWDEVICE_TYPE_VULKAN) {
        m_HwDeviceCtx = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_VULKAN);
        if (m_HwDeviceCtx == nullptr) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_VULKAN) failed");
            return false;
        }

        auto hwDeviceContext = ((AVHWDeviceContext *)m_HwDeviceCtx->data);
        hwDeviceContext->user_opaque = this; // Used by lockQueue()/unlockQueue()

        auto vkDeviceContext = (AVVulkanDeviceContext*)((AVHWDeviceContext *)m_HwDeviceCtx->data)->hwctx;
        vkDeviceContext->get_proc_addr = m_PlVkInstance->get_proc_addr;
        vkDeviceContext->inst = m_PlVkInstance->instance;
        vkDeviceContext->phys_dev = m_Vulkan->phys_device;
        vkDeviceContext->act_dev = m_Vulkan->device;
        vkDeviceContext->device_features = *m_Vulkan->features;
        vkDeviceContext->enabled_inst_extensions = m_PlVkInstance->extensions;
        vkDeviceContext->nb_enabled_inst_extensions = m_PlVkInstance->num_extensions;
        vkDeviceContext->enabled_dev_extensions = m_Vulkan->extensions;
        vkDeviceContext->nb_enabled_dev_extensions = m_Vulkan->num_extensions;
#if LIBAVUTIL_VERSION_INT > AV_VERSION_INT(58, 9, 100) && LIBAVUTIL_VERSION_MAJOR < 62
        vkDeviceContext->lock_queue = lockQueue;
        vkDeviceContext->unlock_queue = unlockQueue;
#endif

        // Populate the device queues for decoding this video format
        populateQueues(params->videoFormat);

        int err = av_hwdevice_ctx_init(m_HwDeviceCtx);
        if (err < 0) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "av_hwdevice_ctx_init() failed: %d",
                         err);
            return false;
        }
    }
    else if (m_HwDeviceType != AV_HWDEVICE_TYPE_NONE) {
        int err = av_hwdevice_ctx_create(&m_HwDeviceCtx,
                                         m_HwDeviceType,
                                         nullptr,
                                         nullptr,
                                         0);
        if (err < 0) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "av_hwdevice_ctx_create() failed: %d",
                         err);
            return false;
        }
    }

#ifdef Q_OS_DARWIN
    m_MetalTextureFactory = std::make_unique<MetalVulkanTextureFactory>(m_Vulkan);

    // Set an initial wide colorspace hint to ensure that MoltenVK sets wantsExtendedDynamicRangeContent
    // before we request the first drawable. If we don't do this, our Metal layer ends up stuck in SDR
    // mode even if we later change the colorspace to VK_COLOR_SPACE_HDR10_ST2084_EXT.
    if (params->videoFormat & VIDEO_FORMAT_MASK_10BIT) {
        pl_color_space wideColorspace = {};
        wideColorspace.primaries = PL_COLOR_PRIM_BT_709;
        wideColorspace.transfer = PL_COLOR_TRC_SCRGB;
        pl_swapchain_colorspace_hint(m_Swapchain, &wideColorspace);
    }
#endif

    return true;
}


void PlVkRenderer::selectLegacyPresentMode(PDECODER_PARAMETERS params)
{
    if (params->enableVsync) {
        // FIFO synchronizes the buffered renderer to the display.
        m_VkPresentMode = VK_PRESENT_MODE_FIFO_KHR;
        return;
    }

    // We want immediate mode for V-Sync disabled if possible.
    if (isPresentModeSupportedByPhysicalDevice(m_Vulkan->phys_device,
                                               VK_PRESENT_MODE_IMMEDIATE_KHR)) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Using Immediate present mode with V-Sync disabled");
        m_VkPresentMode = VK_PRESENT_MODE_IMMEDIATE_KHR;
    }
    else {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Immediate present mode is not supported by the Vulkan driver. Latency may be higher than normal with V-Sync disabled.");

        // FIFO Relaxed can tear if the frame is running late.
        if (isPresentModeSupportedByPhysicalDevice(m_Vulkan->phys_device,
                                                   VK_PRESENT_MODE_FIFO_RELAXED_KHR)) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Using FIFO Relaxed present mode with V-Sync disabled");
            m_VkPresentMode = VK_PRESENT_MODE_FIFO_RELAXED_KHR;
        }
        // Mailbox at least provides non-blocking behavior.
        else if (isPresentModeSupportedByPhysicalDevice(m_Vulkan->phys_device,
                                                        VK_PRESENT_MODE_MAILBOX_KHR)) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Using Mailbox present mode with V-Sync disabled");
            m_VkPresentMode = VK_PRESENT_MODE_MAILBOX_KHR;
        }
        // FIFO is always supported.
        else {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Using FIFO present mode with V-Sync disabled");
            m_VkPresentMode = VK_PRESENT_MODE_FIFO_KHR;
        }
    }
}

void PlVkRenderer::selectPresentationMode(PDECODER_PARAMETERS params)
{
    m_AllowTearing = !params->enableVsync;
    m_VrrDisplay = params->vrrDisplay && params->enableVsync;
    m_VrrRequested = params->enableVrr;
    m_UltraLowLatencyVrr = false;
    m_VrrSuspended = false;
    m_VrrWindowChangePending.store(false);
    m_VrrFramePrepared = false;
    m_VrrPreparingFrame = false;
    m_VrrRenderSucceeded = false;
    m_VrrRenderTimingActive = false;
#ifdef Q_OS_LINUX
    m_WaylandFullRefreshPresent = false;
    m_GamescopeRefreshPeriodUs = 0;
    m_PrepareDuringGamescopePresent = false;
    m_LastGamescopeRetirementUs = 0;
#endif

    if (!m_VrrRequested) {
#ifdef Q_OS_WIN32
        // Keep this explicit for direct backend queries on Windows while
        // leaving the normal, non-VRR Vulkan selection untouched.
        m_VrrFallbackReason = VrrFallbackReason::WindowsVulkan;
#else
        m_VrrFallbackReason = VrrFallbackReason::UnsupportedRenderer;
#endif
        selectLegacyPresentMode(params);
        return;
    }

#ifdef Q_OS_WIN32
    // The buffered presenter uses the selected Windows Vulkan swapchain mode.
    selectLegacyPresentMode(params);
    m_VrrFallbackReason = VrrFallbackReason::WindowsVulkan;
    return;
#else

    // The session owns this strict qualification snapshot. Do not query the
    // display again here: the adapter must make the same decision as session
    // setup for its entire lifetime.
    if (params->vrrDisplayRefreshHz <= 0) {
        m_VkPresentMode = VK_PRESENT_MODE_FIFO_KHR;
        m_VrrFallbackReason = VrrFallbackReason::InvalidRefresh;
        return;
    }

    if (m_Vulkan == nullptr || m_Vulkan->phys_device == VK_NULL_HANDLE) {
        m_VkPresentMode = VK_PRESENT_MODE_FIFO_KHR;
        m_VrrFallbackReason = VrrFallbackReason::InitializationFailed;
        return;
    }

    if (!isRenderThreadSupported()) {
        m_VkPresentMode = VK_PRESENT_MODE_FIFO_KHR;
        m_VrrFallbackReason = VrrFallbackReason::MainThreadRenderer;
        return;
    }

    const char* videoDriver = SDL_GetCurrentVideoDriver();
    const bool gamescopeWsi = isGamescopeWsiPresentation(videoDriver);
    const auto surface = classifyPresentationSurface(videoDriver);
#ifdef Q_OS_LINUX
    if (supportsScheduledPresentation()) {
        m_VkPresentMode = VK_PRESENT_MODE_FIFO_KHR;
        m_VrrFallbackReason = VrrFallbackReason::NoFallback;
        m_DeferredAcquireEnabled = true;
        const bool fullRefresh = params->frameRate >= params->vrrDisplayRefreshHz;
        m_WaylandFullRefreshPresent = surface == PlVkVrrSurface::Wayland && fullRefresh;
        if (gamescopeWsi && (fullRefresh || params->ultraLowLatencyVrr))
            m_GamescopeRefreshPeriodUs = 1000000 / params->vrrDisplayRefreshHz;
        return;
    }
#endif
    const auto supportsMode = [this](VkPresentModeKHR candidate) {
        return isPresentModeSupportedByPhysicalDevice(m_Vulkan->phys_device, candidate);
    };
    const auto mode = selectPlVkVrrPresentMode(surface, gamescopeWsi, params->gamescopeMailbox,
        m_AllowTearing, m_VrrDisplay, supportsMode);
    if (mode) {
        m_VkPresentMode = *mode;
        m_VrrFallbackReason = VrrFallbackReason::NoFallback;
#ifdef Q_OS_LINUX
        // Render offscreen and acquire only at the target: a swapchain image
        // held across the target wait lets the next decode delay its flip.
        m_DeferredAcquireEnabled = *mode == VK_PRESENT_MODE_MAILBOX_KHR;
#endif
        if (surface == PlVkVrrSurface::Gamescope) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Gamescope VRR selected %s application presentation (WSI requested: %s; Mailbox experiment: %s); "
                        "display timing remains compositor-controlled",
                        vulkanPresentModeName(*mode), gamescopeWsi ? "yes" : "no",
                        params->gamescopeMailbox ? "on" : "off");
        }
        return;
    }

    selectLegacyPresentMode(params);
    m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
#endif
}


bool PlVkRenderer::createSwapchain(int depth)
{
#if defined(Q_OS_LINUX) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
    if (m_VulkanTiming) m_VulkanTiming->reset();
#endif
#ifdef HAS_WAYLAND
    if (m_PresentationFeedback) m_PresentationFeedback->clear();
#endif
    // libplacebo requires every successful start_frame() to be balanced by a
    // submit before replacing its swapchain. Normally this is already false;
    // retaining the guard makes resize and device-reset paths safe too.
    if (m_HasPendingSwapchainFrame) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Discarding pending Vulkan swapchain frame before recreation");
        cancelVrrFrame();
    }

    pl_swapchain_destroy(&m_Swapchain);

    pl_vulkan_swapchain_params vkSwapchainParams = {};
    vkSwapchainParams.surface = m_VkSurface;
    vkSwapchainParams.present_mode = m_VkPresentMode;
    vkSwapchainParams.swapchain_depth = depth;
#if PL_API_VER >= 338
    vkSwapchainParams.disable_10bit_sdr = true; // Some drivers don't dither 10-bit SDR output correctly
#endif

    {
        // Don't let Qt take DRM master from us during pl_vulkan_create_swapchain()
        DrmMasterLocker locker;

        const pl_color_space* colorspace = &m_LastColorspace;
#ifdef Q_OS_DARWIN
        if (pl_color_space_equal(colorspace, &pl_color_space_bt709)) {
            colorspace = &pl_color_space_srgb;
        }
#endif
        m_Swapchain = pl_vulkan_create_swapchain(m_Vulkan, &vkSwapchainParams);
        if (m_Swapchain == nullptr) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "pl_vulkan_create_swapchain() failed");
            return false;
        }
        // Restore before resize/start_frame chooses the new surface format.
        // The next frame may have unchanged HDR metadata and skip re-hinting.
        pl_swapchain_colorspace_hint(m_Swapchain, colorspace);
    }

    m_SwapchainDepth = depth;
    return true;
}

bool PlVkRenderer::canLatchAdaptivePresent() const
{
#ifdef Q_OS_LINUX
    // FIFO latches every present on fixed refresh. On a VRR display the
    // Gamescope FIFO path is paced by Moonlight and is not a latch.
    return m_VrrRequested && m_VrrFallbackReason == VrrFallbackReason::NoFallback &&
        (supportsScheduledPresentation() ||
         (!m_VrrDisplay && m_VrrAdaptivePresentMode == VK_PRESENT_MODE_FIFO_KHR) ||
         plVkPersistentPresentModeProvidesLatchProtection(m_VrrAdaptivePresentMode));
#else
    return false;
#endif
}

bool PlVkRenderer::supportsScheduledPresentation() const
{
#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    return m_VrrRequested && m_VulkanTiming && m_VulkanTiming->scheduled();
#else
    return false;
#endif
}

VrrCompositorCadence PlVkRenderer::compositorCadence() const
{
#ifdef Q_OS_LINUX
    if (m_GamescopeRefreshPeriodUs) return VrrCompositorCadence::GamescopeFifo;
#ifdef HAS_WAYLAND
    if (m_WaylandFullRefreshPresent && m_PresentationFeedback)
        return VrrCompositorCadence::WaylandFrameCallback;
#endif
#endif
    return VrrCompositorCadence::Disabled;
}

bool PlVkRenderer::canPrepareBeforeFrameAdmission() const
{
#ifdef Q_OS_LINUX
    // Desktop Wayland can render into the deferred target while the preceding
    // FIFO commit waits for paint. Swapchain acquire still requires admission.
    const bool waylandFifo = m_UltraLowLatencyVrr && !m_VrrDisplay &&
        compositorCadence() == VrrCompositorCadence::WaylandFrameCallback;
    return (waylandFifo || m_PrepareDuringGamescopePresent) && m_DeferredTemplateValid &&
        !m_VrrWindowChangePending.load();
#else
    return false;
#endif
}

bool PlVkRenderer::waitForFrameAdmission()
{
    return m_VrrFallbackReason != VrrFallbackReason::NoFallback ||
        m_VrrWindowChangePending.load() || waitForScheduledPresentSlot();
}

bool PlVkRenderer::prepareDecoderContext(AVCodecContext *context, AVDictionary **)
{
    if (m_HwDeviceCtx) {
        context->hw_device_ctx = av_buffer_ref(m_HwDeviceCtx);
    }

    if (m_HwDeviceType == AV_HWDEVICE_TYPE_VULKAN) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Using Vulkan video decoding");
    }
    else {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "Using Vulkan renderer");
    }

    return true;
}

bool PlVkRenderer::mapAvFrameToPlacebo(const AVFrame *frame, pl_frame* mappedFrame, pl_tex* textures)
{
#ifdef Q_OS_DARWIN
    if (frame->format == AV_PIX_FMT_VIDEOTOOLBOX) {
        if (!m_MetalTextureFactory->mapVideoToolboxToPlacebo(frame, mappedFrame)) {
            return false;
        }
    }
    else
#endif
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (m_PyroWavePool && m_PyroWavePool->ownsFrame(frame)) {
        m_PyroWavePool->mapFrame(frame, mappedFrame);
    }
    else
#endif
    {
        pl_avframe_params mapParams = {};
        mapParams.frame = frame;
        mapParams.tex = textures ? textures : m_Textures;
        if (!pl_map_avframe_ex(m_Vulkan->gpu, mappedFrame, &mapParams)) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "pl_map_avframe_ex() failed");
            return false;
        }
    }

    // libplacebo assumes a minimum luminance value of 0 means the actual value was unknown.
    // Since we assume the host values are correct, we use the PL_COLOR_HDR_BLACK constant to
    // indicate infinite contrast.
    //
    // NB: We also have to check that the AVFrame actually had metadata in the first place,
    // because libplacebo may infer metadata if the frame didn't have any.
    if (av_frame_get_side_data(frame, AV_FRAME_DATA_MASTERING_DISPLAY_METADATA) && !mappedFrame->color.hdr.min_luma) {
        mappedFrame->color.hdr.min_luma = PL_COLOR_HDR_BLACK;
    }

    // HACK: AMF AV1 encoding on the host PC does not set full color range properly
    // in the bitstream data, so libplacebo incorrectly renders that content as
    // limited range. Force full range only when the host was asked for full-range
    // video. An EGL probe can still request limited range; blindly overriding
    // here would wash out that stream if playback later selects Vulkan.
    if (const Session* session = Session::get()) {
        if (vulkanShouldForceMappedFullRange(session->streamColorRange())) {
            mappedFrame->repr.levels = PL_COLOR_LEVELS_FULL;
        }
    }

    return true;
}

void PlVkRenderer::unmapAvFrameFromPlacebo(const AVFrame *frame, pl_frame* mappedFrame)
{
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    // Its planes stay owned by the pool; there is no mapping to undo
    if (m_PyroWavePool && m_PyroWavePool->ownsFrame(frame)) {
        return;
    }
#endif
#ifdef Q_OS_DARWIN
    if (frame->format == AV_PIX_FMT_VIDEOTOOLBOX) {
        m_MetalTextureFactory->unmapVideoToolboxFromPlacebo(mappedFrame);
    }
    else
#else
    Q_UNUSED(frame)
#endif
    {
        pl_unmap_avframe(m_Vulkan->gpu, mappedFrame);
    }
}

bool PlVkRenderer::populateQueues(int videoFormat)
{
    auto vkDeviceContext = (AVVulkanDeviceContext*)((AVHWDeviceContext *)m_HwDeviceCtx->data)->hwctx;

    uint32_t queueFamilyCount = 0;
    fn_vkGetPhysicalDeviceQueueFamilyProperties2(m_Vulkan->phys_device, &queueFamilyCount, nullptr);

    std::vector<VkQueueFamilyProperties2> queueFamilies(queueFamilyCount);
    std::vector<VkQueueFamilyVideoPropertiesKHR> queueFamilyVideoProps(queueFamilyCount);
    for (uint32_t i = 0; i < queueFamilyCount; i++) {
        queueFamilyVideoProps[i].sType = VK_STRUCTURE_TYPE_QUEUE_FAMILY_VIDEO_PROPERTIES_KHR;
        queueFamilies[i].sType = VK_STRUCTURE_TYPE_QUEUE_FAMILY_PROPERTIES_2;
        queueFamilies[i].pNext = &queueFamilyVideoProps[i];
    }

    fn_vkGetPhysicalDeviceQueueFamilyProperties2(m_Vulkan->phys_device, &queueFamilyCount, queueFamilies.data());

#if LIBAVUTIL_VERSION_INT >= AV_VERSION_INT(59, 34, 100)
    Q_UNUSED(videoFormat);

    for (uint32_t i = 0; i < queueFamilyCount; i++) {
        vkDeviceContext->qf[i].idx = i;
        vkDeviceContext->qf[i].num = queueFamilies[i].queueFamilyProperties.queueCount;
        vkDeviceContext->qf[i].flags = (VkQueueFlagBits)queueFamilies[i].queueFamilyProperties.queueFlags;
        vkDeviceContext->qf[i].video_caps = (VkVideoCodecOperationFlagBitsKHR)queueFamilyVideoProps[i].videoCodecOperations;
    }
    vkDeviceContext->nb_qf = queueFamilyCount;
#else
    vkDeviceContext->queue_family_index = m_Vulkan->queue_graphics.index;
    vkDeviceContext->nb_graphics_queues = m_Vulkan->queue_graphics.count;
    vkDeviceContext->queue_family_tx_index = m_Vulkan->queue_transfer.index;
    vkDeviceContext->nb_tx_queues = m_Vulkan->queue_transfer.count;
    vkDeviceContext->queue_family_comp_index = m_Vulkan->queue_compute.index;
    vkDeviceContext->nb_comp_queues = m_Vulkan->queue_compute.count;

    // Select a video decode queue that is capable of decoding our chosen format
    for (uint32_t i = 0; i < queueFamilyCount; i++) {
        if (queueFamilies[i].queueFamilyProperties.queueFlags & VK_QUEUE_VIDEO_DECODE_BIT_KHR) {
            if (videoFormat & VIDEO_FORMAT_MASK_H264) {
                if (queueFamilyVideoProps[i].videoCodecOperations & VK_VIDEO_CODEC_OPERATION_DECODE_H264_BIT_KHR) {
                    vkDeviceContext->queue_family_decode_index = i;
                    vkDeviceContext->nb_decode_queues = queueFamilies[i].queueFamilyProperties.queueCount;
                    break;
                }
            }
            else if (videoFormat & VIDEO_FORMAT_MASK_H265) {
                if (queueFamilyVideoProps[i].videoCodecOperations & VK_VIDEO_CODEC_OPERATION_DECODE_H265_BIT_KHR) {
                    vkDeviceContext->queue_family_decode_index = i;
                    vkDeviceContext->nb_decode_queues = queueFamilies[i].queueFamilyProperties.queueCount;
                    break;
                }
            }
            else if (videoFormat & VIDEO_FORMAT_MASK_AV1) {
#if LIBAVCODEC_VERSION_MAJOR >= 61
                // VK_KHR_video_decode_av1 added VK_VIDEO_CODEC_OPERATION_DECODE_AV1_BIT_KHR to check for AV1
                // decoding support on this queue. Since FFmpeg 6.1 used the older Mesa-specific AV1 extension,
                // we'll just assume all video decode queues on this device support AV1 (since we checked that
                // the physical device supports it earlier.
                if (queueFamilyVideoProps[i].videoCodecOperations & VK_VIDEO_CODEC_OPERATION_DECODE_AV1_BIT_KHR)
#endif
                {
                    vkDeviceContext->queue_family_decode_index = i;
                    vkDeviceContext->nb_decode_queues = queueFamilies[i].queueFamilyProperties.queueCount;
                    break;
                }
            }
            else {
                SDL_assert(false);
            }
        }
    }

    if (vkDeviceContext->queue_family_decode_index < 0) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "Unable to find compatible video decode queue!");
        return false;
    }
#endif

    return true;
}

bool PlVkRenderer::isPresentModeSupportedByPhysicalDevice(VkPhysicalDevice device, VkPresentModeKHR presentMode)
{
    uint32_t presentModeCount = 0;
    fn_vkGetPhysicalDeviceSurfacePresentModesKHR(device, m_VkSurface, &presentModeCount, nullptr);

    std::vector<VkPresentModeKHR> presentModes(presentModeCount);
    fn_vkGetPhysicalDeviceSurfacePresentModesKHR(device, m_VkSurface, &presentModeCount, presentModes.data());

    for (uint32_t i = 0; i < presentModeCount; i++) {
        if (presentModes[i] == presentMode) {
            return true;
        }
    }

    return false;
}

bool PlVkRenderer::isColorSpaceSupportedByPhysicalDevice(VkPhysicalDevice device, VkColorSpaceKHR colorSpace)
{
    uint32_t formatCount = 0;
    fn_vkGetPhysicalDeviceSurfaceFormatsKHR(device, m_VkSurface, &formatCount, nullptr);

    std::vector<VkSurfaceFormatKHR> formats(formatCount);
    fn_vkGetPhysicalDeviceSurfaceFormatsKHR(device, m_VkSurface, &formatCount, formats.data());

    for (uint32_t i = 0; i < formatCount; i++) {
        if (formats[i].colorSpace == colorSpace) {
            return true;
        }
    }

    return false;
}

bool PlVkRenderer::isSurfacePresentationSupportedByPhysicalDevice(VkPhysicalDevice device)
{
    uint32_t queueFamilyCount = 0;
    fn_vkGetPhysicalDeviceQueueFamilyProperties2(device, &queueFamilyCount, nullptr);

    for (uint32_t i = 0; i < queueFamilyCount; i++) {
        VkBool32 supported = VK_FALSE;
        if (fn_vkGetPhysicalDeviceSurfaceSupportKHR(device, i, m_VkSurface, &supported) == VK_SUCCESS && supported == VK_TRUE) {
            return true;
        }
    }

    return false;
}

void PlVkRenderer::beginRenderTiming()
{
#ifdef PLVK_USE_DYNAMIC_SWAPCHAIN_DEPTH
    m_RenderStartTime = SDL_GetTicks();
#endif
}

void PlVkRenderer::endRenderTiming()
{
#ifdef PLVK_USE_DYNAMIC_SWAPCHAIN_DEPTH
    // Trigger a switch to triple-buffered mode if our frame presentation time
    // exceeds 110% of the frame interval for half a second of frames.
    if (SDL_GetTicks() - m_RenderStartTime > (1100U / m_MaxVideoFps)) {
        m_DelayedPresents++;
    }
    else if (m_DelayedPresents > 0) {
        m_DelayedPresents--;
    }
#endif
}

void PlVkRenderer::queueRenderDeviceReset()
{
    SDL_Event event = {};
    event.type = SDL_RENDER_DEVICE_RESET;
    SDL_PushEvent(&event);
}

void PlVkRenderer::recoverFromScheduledPresentationFailure(const char* reason)
{
    SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "Vulkan VRR: %s; restoring worker pacing", reason);
    // The renderer will be constructed again for this window, so remember
    // the failure until the stream window is destroyed.
    SDL_SetWindowData(m_Window, "moonlight.vulkan-scheduled-failed", m_Window);
    m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
    queueRenderDeviceReset();
}

void PlVkRenderer::finishVrrRenderTiming()
{
    if (!m_VrrRenderTimingActive) {
        return;
    }

#ifndef PLVK_USE_EARLY_RENDER_TO_WAIT
    endRenderTiming();
#endif
    m_VrrRenderTimingActive = false;
}

bool PlVkRenderer::submitSwapchainFrame(uint64_t* submissionUs)
{
    std::lock_guard<std::mutex> lock(m_CommandLock);
    if (submissionUs) *submissionUs = LiGetMicroseconds();
    return pl_swapchain_submit_frame(m_Swapchain);
}

bool PlVkRenderer::submitPendingSwapchainFrame()
{
    if (!m_HasPendingSwapchainFrame) {
        finishVrrRenderTiming();
        return true;
    }

    // A frame is consumed even if submit reports failure. Never retry it:
    // libplacebo's start_frame()/submit_frame() pairing is exactly once.
    m_HasPendingSwapchainFrame = false;
    const bool submitted = m_Swapchain != nullptr && submitSwapchainFrame();
    SDL_zero(m_SwapchainFrame);
    finishVrrRenderTiming();
    return submitted;
}

bool PlVkRenderer::acquireVrrSwapchainFrame()
{
    if (m_Vulkan == nullptr || m_Vulkan->gpu == nullptr ||
        m_Swapchain == nullptr || m_Window == nullptr) {
        return false;
    }

    if (pl_gpu_is_failed(m_Vulkan->gpu)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "GPU is in failed state during Vulkan VRR preparation. Recreating renderer.");
        queueRenderDeviceReset();
        return false;
    }

    // This should only happen after cancellation interrupted the worker. Do
    // not resize or start another image until the old one was submitted.
    if (m_HasPendingSwapchainFrame) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan VRR replacing an unpresented swapchain frame");
        cancelVrrFrame();
    }

    if (!waitForScheduledPresentSlot()) return false;
    const bool acquired = acquirePendingSwapchainFrame(
        "pl_render_image() failed during Vulkan VRR render wait");
#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    if (!acquired && supportsScheduledPresentation() && !m_VulkanTiming->swapchainTimed() &&
            !m_VrrWindowChangePending.load() && !m_VrrSuspended)
        recoverFromScheduledPresentationFailure("timed swapchain stopped accepting frames");
#endif
    return acquired;
}

void PlVkRenderer::collectCaptureEstimate(VrrPresentFeedback& feedback)
{
#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    if (m_VulkanTiming && m_VulkanTiming->scheduled()) {
        m_VulkanTiming->collectScheduledEstimate(feedback);
        if (feedback.latchTimeKind == Vrr13::PresentationTimeKind::DisplayEstimate &&
                !m_LoggedPresentationFeedback) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR: received Gamescope scheduled scanout prediction (clock uncertainty %llu us)",
                        static_cast<unsigned long long>(feedback.presentationUncertaintyUs));
            m_LoggedPresentationFeedback = true;
        }
    }
#else
    (void) feedback;
#endif
}

bool PlVkRenderer::waitForScheduledPresentSlot()
{
#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    if (!supportsScheduledPresentation()) return true;

    const uint64_t giveUpUs = LiGetMicroseconds() + 8000;
    for (;;) {
        uint64_t paintedId = 0;
#ifdef HAS_WAYLAND
        Vrr13::Ns observed = 0;
        if (m_PresentationFeedback && m_PresentationFeedback->pollPainted(paintedId, observed) && m_GpuTrace) {
            const auto timeUs = uint64_t(observed / 1000);
            m_GpuTrace->record({"wayland_frame_done", -1, 0, timeUs, timeUs, paintedId});
        }
#endif
        const uint64_t pendingSinceUs = m_VulkanTiming->pendingSinceUs();
        if (m_VulkanTiming->slotAvailable(paintedId)) {
            if (m_GamescopeRefreshPeriodUs && pendingSinceUs)
                m_LastGamescopeRetirementUs = LiGetMicroseconds();
            return true;
        }
        const uint64_t nowUs = LiGetMicroseconds();
        if (pendingSinceUs && nowUs >= pendingSinceUs && nowUs - pendingSinceUs > 250000) {
            recoverFromScheduledPresentationFailure("timed present did not retire");
            return false;
        }
        if (nowUs >= giveUpUs || m_VrrWindowChangePending.load()) return false;
        if (m_GamescopeRefreshPeriodUs) {
            const uint64_t sleepUs = gamescopeRetirementPollUs(nowUs,
                m_LastGamescopeRetirementUs, m_GamescopeRefreshPeriodUs);
            std::this_thread::sleep_for(std::chrono::microseconds(std::min(sleepUs, giveUpUs - nowUs)));
        }
        else {
#ifdef HAS_WAYLAND
            const auto waitUs = std::min<uint64_t>(1000, giveUpUs - nowUs);
            if (m_WaylandFullRefreshPresent && !m_VrrDisplay && m_PresentationFeedback &&
                    m_PresentationFeedback->waitForEvents(unsigned(waitUs))) {
                continue;
            }
#endif
            SDL_Delay(1);
        }
    }
#else
    return true;
#endif
}

bool PlVkRenderer::acquirePendingSwapchainFrame(
    const char* earlyRenderFailureMessage)
{
#ifndef PLVK_USE_EARLY_RENDER_TO_WAIT
    (void) earlyRenderFailureMessage;
#endif

#ifndef Q_OS_WIN32
    // With libplacebo's Vulkan backend, swap_buffers() waits for queued
    // presents. Both the legacy and VRR paths need that before acquiring an
    // image so their final submit can remain non-blocking.
    pl_swapchain_swap_buffers(m_Swapchain);
#endif

    int vkDrawableW;
    int vkDrawableH;
    SDL_Vulkan_GetDrawableSize(m_Window, &vkDrawableW, &vkDrawableH);
    if (!pl_swapchain_resize(m_Swapchain, &vkDrawableW, &vkDrawableH)) {
        // Swapchain (re)creation can fail while the window is occluded.
        return false;
    }

    if (!pl_swapchain_start_frame(m_Swapchain, &m_SwapchainFrame)) {
        return false;
    }

    m_HasPendingSwapchainFrame = true;
#ifdef Q_OS_LINUX
    updatePreparationTarget();
    if (m_DeferredAcquireEnabled) {
        const auto fbo = m_SwapchainFrame.fbo;
        m_DeferredTemplateValid = fbo && fbo->params.format && fbo->params.blit_dst &&
            (fbo->params.format->caps & PL_FMT_CAP_BLITTABLE) &&
            (fbo->params.format->caps & PL_FMT_CAP_RENDERABLE);
        if (m_DeferredTemplateValid) {
            m_DeferredTemplate = m_SwapchainFrame;
            m_DeferredTemplate.fbo = nullptr;
            m_DeferredTextureParams = plVkOffscreenRenderTargetParams(fbo);
        }
    }
#endif

#ifdef PLVK_USE_EARLY_RENDER_TO_WAIT
    // Preserve the MoltenVK drawable-acquisition workaround for the rare
    // non-Windows platform where this path is enabled. It does not present.
    pl_frame targetFrame;
    pl_frame_from_swapchain(&targetFrame, &m_SwapchainFrame);
    targetFrame.num_overlays = 1;
    targetFrame.overlays = &m_EmptyOverlay;

    beginRenderTiming();
    if (!pl_render_image(m_Renderer, nullptr, &targetFrame, &pl_render_fast_params)) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "%s",
                    earlyRenderFailureMessage);
    }
    endRenderTiming();
#endif

    return true;
}

void PlVkRenderer::waitToRender()
{
    // Check if the GPU has failed before doing anything else
    if (pl_gpu_is_failed(m_Vulkan->gpu)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "GPU is in failed state. Recreating renderer.");
        queueRenderDeviceReset();
        return;
    }

    acquirePendingSwapchainFrame("pl_render_image() failed during render wait");
}

void PlVkRenderer::cleanupRenderContext()
{
    // We have to submit a pending swapchain frame before shutting down in
    // order to release a mutex that pl_swapchain_start_frame() acquires.
    cancelVrrFrame();
#ifdef Q_OS_LINUX
    // The render context is about to stop servicing retirement polls. Finish
    // outstanding commands before dropping the AVFrame references they own.
    releaseAllVrrSourceFrames();
#endif
}

bool PlVkRenderer::probeNativePresentation(bool allowTearing, bool)
{
#ifdef Q_OS_WIN32
    Q_UNUSED(allowTearing);
    return false;
#else
    if (!m_Vulkan || !m_VkSurface) return false;
    const char* driver = SDL_GetCurrentVideoDriver();
    const auto supported = [this](VkPresentModeKHR mode) {
        return isPresentModeSupportedByPhysicalDevice(m_Vulkan->phys_device, mode);
    };
    const auto surface = classifyPresentationSurface(driver);
    const bool wsi = isGamescopeWsiPresentation(driver);
    // The probe precedes the session's refresh decision; either policy qualifies.
    return selectPlVkVrrPresentMode(surface, wsi, false, allowTearing, false, supported).has_value() ||
        selectPlVkVrrPresentMode(surface, wsi, false, allowTearing, true, supported).has_value();
#endif
}

IVrrFramePresenter* PlVkRenderer::getVrrFramePresenter()
{
    // Return the presenter on every platform so a direct capability query gets
    // the concrete Windows Vulkan rejection rather than an opaque null.
    return this;
}

VrrFallbackReason PlVkRenderer::checkSupport() const
{
    const char* videoDriver = SDL_GetCurrentVideoDriver();
    const bool adaptiveMode = supportsScheduledPresentation() ||
                              m_VrrAdaptivePresentMode == VK_PRESENT_MODE_MAILBOX_KHR ||
                              m_VrrAdaptivePresentMode == VK_PRESENT_MODE_IMMEDIATE_KHR ||
                              m_VrrAdaptivePresentMode == VK_PRESENT_MODE_FIFO_RELAXED_KHR ||
                              (m_VrrAdaptivePresentMode == VK_PRESENT_MODE_FIFO_KHR &&
                               isGamescopeWsiPresentation(videoDriver));
    if (m_VrrFallbackReason != VrrFallbackReason::NoFallback) {
        return m_VrrFallbackReason;
    }

    return m_VrrRequested && m_Vulkan != nullptr && m_Swapchain != nullptr &&
        m_Renderer != nullptr && adaptiveMode ? VrrFallbackReason::NoFallback :
        VrrFallbackReason::InitializationFailed;
}

void PlVkRenderer::gpuRenderInfo(void* opaque, const pl_render_info* info)
{
    auto self = static_cast<PlVkRenderer*>(opaque);
    if (!self->m_GpuTrace || !info || !info->pass) return;
    // libplacebo owns asynchronous timer queries. These are historical samples
    // for this shader signature, NOT execution times of the identifying frame.
    const auto pass = info->pass;
    const auto now = LiGetMicroseconds();
    GpuTrace::Row row{"shader_history", self->m_GpuTracePts,
        self->m_GpuTraceOutputUs, now, now, pass->signature,
        info->stage, info->index, pass->num_samples,
        static_cast<int64_t>(pass->last), static_cast<int64_t>(pass->average)};
    if (pass->shader && pass->shader->description) {
        SDL_strlcpy(row.detail, pass->shader->description, sizeof(row.detail));
    }
    self->m_GpuTrace->record(row);
}

uint64_t PlVkRenderer::waitForDecode(AVFrame* frame)
{
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (frame != nullptr && m_PyroWavePool && m_PyroWavePool->ownsFrame(frame)) {
        // These AVFrames use planar software format descriptors, but their
        // pixels are still being decoded on Vulkan. Establish completion
        // before the worker maps source time and learns decode/flip overlap.
        const uint64_t startUs = LiGetMicroseconds();
        const VkResult status = m_PyroWavePool->waitForFrame(
            frame, kVulkanGpuReadyTimeoutUs * 1000);
        const uint64_t endUs = LiGetMicroseconds();
        if (m_GpuTrace) m_GpuTrace->record({"pyrowave_decode_sync", frame->pts,
            uint64_t(frame->pkt_dts), startUs, endUs, 0, status});
        if (status != VK_SUCCESS) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "PyroWave GPU decode completion wait failed: %d", int(status));
            m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
            queueRenderDeviceReset();
            // Failed waits are not completion observations. checkSupport()
            // rejects this frame before it can be prepared or presented.
            return 0;
        }
        return endUs >= startUs ? endUs - startUs : 0;
    }
#endif
#ifdef HAVE_LIBVA
    if (frame == nullptr || frame->format != AV_PIX_FMT_VAAPI ||
            frame->hw_frames_ctx == nullptr) {
        return 0;
    }
    auto hwFrameCtx = (AVHWFramesContext*)frame->hw_frames_ctx->data;
    if (hwFrameCtx->device_ctx == nullptr ||
            hwFrameCtx->device_ctx->type != AV_HWDEVICE_TYPE_VAAPI) {
        return 0;
    }
    auto vaDeviceContext = (AVVAAPIDeviceContext*)hwFrameCtx->device_ctx->hwctx;
    const auto surface = static_cast<VASurfaceID>(reinterpret_cast<uintptr_t>(frame->data[3]));
    // Do not probe VA status for diagnostics here. On the Deck this query
    // can block for milliseconds behind driver work, before the required
    // synchronization even begins. Time the existing sync without adding
    // another driver call to the frame-delivery path.
    const auto cpuBeforeSync = m_GpuTrace ? GpuTrace::ThreadSample::capture() : GpuTrace::ThreadSample{};
    if (m_GpuTrace) {
        const auto now = LiGetMicroseconds();
        m_GpuTrace->record({"decode_sync_enter", frame->pts, uint64_t(frame->pkt_dts),
            now, now, surface});
    }
    const uint64_t startUs = LiGetMicroseconds();
    // libplacebo syncs the surface again when it imports the frame; that
    // second sync returns at once because this one already waited.
    const VAStatus status = vaSyncSurface(
        vaDeviceContext->display,
        (VASurfaceID)(uintptr_t)frame->data[3]);
    const uint64_t endUs = LiGetMicroseconds();
    if (m_GpuTrace) m_GpuTrace->recordThreadSpan({"decode_sync", frame->pts, uint64_t(frame->pkt_dts),
        startUs, endUs, surface, status}, cpuBeforeSync);
    if (status != VA_STATUS_SUCCESS) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "vaSyncSurface() failed before Vulkan VRR preparation: %d (%s)",
                     status, vaErrorStr(status));
        // This is the hardware path's explicit decode-readiness barrier.
        // Do not rely on a later mapping call to reject an unsynchronized VA
        // surface: make prepareFrame() fail its support check and enter the
        // normal renderer recovery path before any Vulkan read is recorded.
        m_VrrFallbackReason =
            VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
    }
    return endUs >= startUs ? endUs - startUs : 0;
#else
    (void) frame;
    return 0;
#endif
}

#ifdef Q_OS_LINUX
bool PlVkRenderer::vrrSourceFrameBusy(const pl_frame& frame) const
{
    if (m_Vulkan == nullptr || m_Vulkan->gpu == nullptr) {
        return true;
    }

    for (int plane = 0; plane < frame.num_planes; ++plane) {
        const pl_tex texture = frame.planes[plane].texture;
        if (texture != nullptr && pl_tex_poll(m_Vulkan->gpu, texture, 0)) {
            return true;
        }
    }
    return false;
}

void PlVkRenderer::retireCompletedVrrSourceFrames()
{
    if (m_Vulkan == nullptr || m_Vulkan->gpu == nullptr) {
        return;
    }

    for (auto frame = m_VrrRetainedSourceFrames.begin();
         frame != m_VrrRetainedSourceFrames.end();) {
        const auto pollStartUs = m_GpuTrace ? LiGetMicroseconds() : 0;
        if (vrrSourceFrameBusy(frame->frame)) {
            if (m_GpuTrace) frame->lastBusyUs = pollStartUs;
            ++frame;
            continue;
        }

        if (m_GpuTrace) {
            const auto now = LiGetMicroseconds();
            m_GpuTrace->record({"source_retired", frame->pts, frame->outputUs, frame->lastBusyUs, now});
        }
        if (frame->poolOwner) {
            av_frame_free(&frame->poolOwner);
        } else {
            pl_unmap_avframe(m_Vulkan->gpu, &frame->frame);
        }
        frame = m_VrrRetainedSourceFrames.erase(frame);
    }
}

bool PlVkRenderer::ensureVrrSourceRetentionSlot()
{
    retireCompletedVrrSourceFrames();
    if (m_VrrRetainedSourceFrames.size() <
            kVulkanRetainedSourceFrameLimit) {
        return true;
    }

    // A two-entry bound accounts for the pacer's current/deferred surface
    // allowance. Backpressure here is exceptional: normally the previous
    // source read retires while the worker waits for its presentation target.
    // Keep the same fault bound as the former output-completion wait.
    ++m_VrrSourceRetirementWaits;
    const uint64_t waitStartUs = LiGetMicroseconds();
    uint64_t nowUs = waitStartUs;
    unsigned int pollCount = 0;
    while (m_VrrRetainedSourceFrames.size() >=
           kVulkanRetainedSourceFrameLimit) {
        if (m_VrrWindowChangePending.load() || m_VrrSuspended) {
            m_VrrSourceRetirementWaitUs += nowUs >= waitStartUs ?
                nowUs - waitStartUs : 0;
            return false;
        }
        if (m_Vulkan == nullptr || m_Vulkan->gpu == nullptr ||
                pl_gpu_is_failed(m_Vulkan->gpu)) {
            m_VrrSourceRetirementWaitUs += nowUs >= waitStartUs ?
                nowUs - waitStartUs : 0;
            queueRenderDeviceReset();
            return false;
        }
        if ((nowUs >= waitStartUs &&
             nowUs - waitStartUs >= kVulkanGpuReadyTimeoutUs) ||
                ++pollCount >= kVulkanGpuReadyPollLimit) {
            const uint64_t waitedUs = nowUs >= waitStartUs ?
                nowUs - waitStartUs : 0;
            m_VrrSourceRetirementWaitUs += waitedUs;
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "Vulkan VRR source retirement timed out after %llu us with %zu mappings retained",
                         static_cast<unsigned long long>(waitedUs),
                         m_VrrRetainedSourceFrames.size());
            m_VrrFallbackReason =
                VrrFallbackReason::AdaptivePresentationUnavailable;
            queueRenderDeviceReset();
            return false;
        }

        std::this_thread::yield();
        retireCompletedVrrSourceFrames();
        nowUs = LiGetMicroseconds();
    }

    m_VrrSourceRetirementWaitUs += nowUs >= waitStartUs ?
        nowUs - waitStartUs : 0;
    return true;
}

void PlVkRenderer::retainVrrSourceFrame(pl_frame& frame, AVFrame* owner)
{
    SDL_assert(m_VrrRetainedSourceFrames.size() <
               kVulkanRetainedSourceFrameLimit);
    m_VrrRetainedSourceFrames.push_back({frame, m_GpuTracePts, m_GpuTraceOutputUs, 0, owner});
    if (m_GpuTrace) {
        const auto now = LiGetMicroseconds();
        m_GpuTrace->record({"source_retained", m_GpuTracePts, m_GpuTraceOutputUs,
            now, now, 0, int64_t(m_VrrRetainedSourceFrames.size())});
    }
    SDL_zero(frame);
    ++m_VrrRetainedSourceFrameTotal;
    m_VrrSourceRetentionHighWater = std::max(
        m_VrrSourceRetentionHighWater,
        m_VrrRetainedSourceFrames.size());
}

void PlVkRenderer::releaseAllVrrSourceFrames()
{
    if (m_VrrRetainedSourceFrames.empty() || m_Vulkan == nullptr ||
            m_Vulkan->gpu == nullptr) {
        return;
    }

    // Teardown is the intended use for pl_gpu_finish(). Once it returns, all
    // retained source mappings can be unreferenced without recycling external
    // decoder memory while Vulkan still reads it. A failed device has no
    // useful completion to wait for; libplacebo teardown handles that state.
    if (!pl_gpu_is_failed(m_Vulkan->gpu)) {
        pl_gpu_finish(m_Vulkan->gpu);
    }
    for (auto& frame : m_VrrRetainedSourceFrames) {
        if (m_GpuTrace) {
            const auto now = LiGetMicroseconds();
            m_GpuTrace->record({"source_teardown", frame.pts, frame.outputUs, now, now});
        }
        if (frame.poolOwner) {
            av_frame_free(&frame.poolOwner);
        } else {
            pl_unmap_avframe(m_Vulkan->gpu, &frame.frame);
        }
    }
    m_VrrRetainedSourceFrames.clear();
}
#endif

bool PlVkRenderer::waitForVrrGpuReady(VrrPresentFeedback& feedback)
{
#ifdef Q_OS_LINUX
    if (m_Vulkan == nullptr || m_Vulkan->gpu == nullptr ||
            m_SwapchainFrame.fbo == nullptr ||
            m_VrrWindowChangePending.load() || m_VrrSuspended) {
        return false;
    }

    // pl_tex_poll() is libplacebo's image-local completion primitive. It
    // returns true while the texture still has outstanding GPU references and
    // false once those references have completed. It does not provide a GPU
    // timestamp, so the CPU timestamps below deliberately describe an
    // observation bracket rather than pretending to be an exact completion
    // instant.
    feedback.gpuReadyAttempted = true;
    const uint64_t waitStartUs = LiGetMicroseconds();
    feedback.gpuReadyPollStartUs = waitStartUs;
    feedback.gpuReadyWaitStartUs = waitStartUs;

    bool pending = pl_tex_poll(m_Vulkan->gpu, m_SwapchainFrame.fbo, 0);
    uint64_t nowUs = LiGetMicroseconds();
    unsigned int pollCount = 1;
    while (pending) {
        if (m_VrrWindowChangePending.load() || m_VrrSuspended ||
                pl_gpu_is_failed(m_Vulkan->gpu)) {
            feedback.gpuReadyWaitResultValid = true;
            // Result 2 is the shared diagnostic value for an interrupted or
            // failed observation. It is intentionally distinct from the
            // timeout value (1) and from successful completion (0).
            feedback.gpuReadyWaitResult = 2;
            feedback.gpuReadyPollEndUs = nowUs;
            feedback.gpuReadyTimeUs = nowUs;
            // The timestamps are retained for failure diagnosis, but the
            // timing-valid bit means a completed readiness sample, matching
            // the D3D11 presenter contract and keeping failed waits out of
            // the training distribution.
            feedback.gpuReadyTimingValid = false;
            return false;
        }

        if (nowUs >= waitStartUs &&
                nowUs - waitStartUs >= kVulkanGpuReadyTimeoutUs) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "Vulkan VRR GPU readiness poll timed out after %llu us",
                         static_cast<unsigned long long>(nowUs - waitStartUs));
            feedback.gpuReadyWaitResultValid = true;
            feedback.gpuReadyWaitResult = 1;
            feedback.gpuReadyPollEndUs = nowUs;
            feedback.gpuReadyTimeUs = nowUs;
            feedback.gpuReadyTimingValid = false;
            return false;
        }

        // A zero-time poll never blocks in libplacebo. Yield between polls so
        // the decoder and compositor can make progress while retaining a
        // short completion-observation interval for the readiness predictor.
        std::this_thread::yield();
        pending = pl_tex_poll(m_Vulkan->gpu, m_SwapchainFrame.fbo, 0);
        nowUs = LiGetMicroseconds();
        // A completion observed on the final allowed poll is still a valid
        // success. Only reject a live texture that remains pending after the
        // bound, otherwise the limit would turn an exact boundary completion
        // into a false renderer failure.
        if (!pending) {
            break;
        }
        if (++pollCount >= kVulkanGpuReadyPollLimit) {
            SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                         "Vulkan VRR GPU readiness poll exceeded %u iterations",
                         kVulkanGpuReadyPollLimit);
            feedback.gpuReadyWaitResultValid = true;
            // Treat the iteration guard as the same bounded timeout outcome
            // as the elapsed-time limit. Result 2 remains reserved for a
            // lifecycle interruption or an actual failed GPU observation.
            feedback.gpuReadyWaitResult = 1;
            feedback.gpuReadyPollEndUs = nowUs;
            feedback.gpuReadyTimeUs = nowUs;
            feedback.gpuReadyTimingValid = false;
            return false;
        }
    }

    if (pl_gpu_is_failed(m_Vulkan->gpu)) {
        feedback.gpuReadyWaitResultValid = true;
        feedback.gpuReadyWaitResult = 2;
        feedback.gpuReadyPollEndUs = nowUs;
        feedback.gpuReadyTimeUs = nowUs;
        feedback.gpuReadyTimingValid = false;
        return false;
    }

    feedback.gpuReadyPollEndUs = nowUs;
    feedback.gpuReadyTimeUs = nowUs;
    feedback.gpuReadyWaitResultValid = true;
    feedback.gpuReadyWaitResult = 0;
    feedback.gpuReadyTimingValid = nowUs >= waitStartUs;
    return feedback.gpuReadyTimingValid;
#else
    (void) feedback;
    return false;
#endif
}

#ifdef Q_OS_LINUX
struct PlVkRenderer::PreparedImage : VrrPreparedFrame {
    explicit PreparedImage(PlVkRenderer* renderer) : owner(renderer) {}
    ~PreparedImage() override
    {
        av_frame_free(&source);
        if (texture) {
            QMutexLocker lock(&owner->m_PreparationLock);
            owner->m_PreparationFreeTextures.push_back(texture);
        }
    }
    PlVkRenderer* owner;
    AVFrame* source = nullptr;
    pl_tex texture = nullptr;
    pl_tex_params params = {};
    pl_swapchain_frame target = {};
    pl_color_space sourceColor = {};
    std::atomic_bool handedOff { false };
};

void PlVkRenderer::updatePreparationTarget()
{
    QMutexLocker lock(&m_PreparationLock);
    // Only VAAPI and PyroWave frames on the Mailbox path opt into offscreen staging.
    // Other backends retain their existing synchronization and native policy.
    const auto texture = m_SwapchainFrame.fbo;
    // Experimental: the extra render/copy completion waits regress 4K
    // throughput. Keep the direct asynchronous retained-source path as the
    // default until staged preparation demonstrates a live benefit.
    m_PreparationTargetValid = qEnvironmentVariableIntValue("MOONLIGHT_VRR_OFFSCREEN_PREPARATION") == 1 &&
        m_VrrRequested && !m_PreparationStopping &&
        m_VrrAdaptivePresentMode == VK_PRESENT_MODE_MAILBOX_KHR &&
        m_Vulkan->gpu->limits.thread_safe && texture && texture->params.format &&
        (texture->params.format->caps & PL_FMT_CAP_BLITTABLE);
    if (!m_PreparationTargetValid) return;
    m_PreparationTarget = m_SwapchainFrame;
    m_PreparationTarget.fbo = nullptr; // Never hand a swapchain texture across threads.
    m_PreparationTextureParams = plVkOffscreenRenderTargetParams(texture);
}

int PlVkRenderer::preparationThreadProc(void* opaque)
{
    auto self = static_cast<PlVkRenderer*>(opaque);
    const VideoThreadPriority priority("VRRPrepare");
    for (;;) {
        std::shared_ptr<PreparedImage> image;
        {
            QMutexLocker lock(&self->m_PreparationLock);
            while (!self->m_PreparationStopping && self->m_PreparationQueue.empty())
                self->m_PreparationChanged.wait(&self->m_PreparationLock);
            if (self->m_PreparationStopping) break;
            image = std::move(self->m_PreparationQueue.front());
            self->m_PreparationQueue.pop_front();
            self->m_PreparingImage = image;
        }
        if (!image->cancelled()) self->prepareImage(image);
        else image->complete(false);
        {
            QMutexLocker lock(&self->m_PreparationLock);
            // Do not put the next expensive render ahead of the current
            // image's final swapchain copy on the shared GPU queue.
            while (!self->m_PreparationStopping && !image->cancelled() &&
                    image->timing.readyUs && !image->handedOff.load())
                self->m_PreparationChanged.wait(&self->m_PreparationLock, 1);
            self->m_PreparingImage.reset();
        }
    }
    return 0;
}

void PlVkRenderer::prepareImage(const std::shared_ptr<PreparedImage>& image)
{
    image->timing.startUs = LiGetMicroseconds();
    image->timing.decodeWaitUs = waitForDecode(image->source);
    image->timing.decodeReadyUs = image->timing.decodeWaitUs > 200 ?
        LiGetMicroseconds() : uint64_t(image->source->pkt_dts);
    if (image->cancelled() ||
            m_VrrFallbackReason.load() != VrrFallbackReason::NoFallback) {
        image->complete(false);
        return;
    }
    image->timing.renderStartUs = LiGetMicroseconds();
    if (!m_PreparationRenderer)
        m_PreparationRenderer = pl_renderer_create(m_Log, m_Vulkan->gpu);
    {
        QMutexLocker lock(&m_PreparationLock);
        if (!m_PreparationFreeTextures.empty()) {
            image->texture = m_PreparationFreeTextures.back();
            m_PreparationFreeTextures.pop_back();
        }
    }
    if (!m_PreparationRenderer ||
            !pl_tex_recreate(m_Vulkan->gpu, &image->texture, &image->params)) {
        image->complete(false);
        return;
    }
    image->target.fbo = image->texture;
    pl_frame source = {}, target = {};
    bool rendered;
    {
        std::lock_guard<std::mutex> commandLock(m_CommandLock);
        if (!mapAvFrameToPlacebo(image->source, &source, m_PreparationTextures)) {
            image->complete(false);
            return;
        }
        image->sourceColor = source.color;
        pl_frame_from_swapchain(&target, &image->target);
        rendered = renderMappedImage(m_PreparationRenderer, source, target,
                                     pl_render_fast_params);
        pl_gpu_flush(m_Vulkan->gpu);
    }
    image->timing.renderEndUs = LiGetMicroseconds();
    bool pending = true;
    while ((pending = pl_tex_poll(m_Vulkan->gpu, image->texture, 1000000))) {
        if (pl_gpu_is_failed(m_Vulkan->gpu) ||
                LiGetMicroseconds() - image->timing.renderEndUs >= kVulkanGpuReadyTimeoutUs)
            break;
    }
    if (pending || !rendered) {
        // Even an abandoned output owns GPU reads of the decoder mapping.
        // Drain those reads on this preparation thread before unmapping it.
        pl_gpu_finish(m_Vulkan->gpu);
    }
    if (pending) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "Vulkan VRR offscreen preparation exceeded its GPU completion bound");
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
    }
    image->timing.readyUs = LiGetMicroseconds();
    unmapAvFrameFromPlacebo(image->source, &source);
    if (m_GpuTrace) {
        m_GpuTrace->record({"stage_render", image->source->pts,
            uint64_t(image->source->pkt_dts), image->timing.renderStartUs,
            image->timing.renderEndUs, 0, rendered});
        m_GpuTrace->record({"stage_output_ready", image->source->pts,
            uint64_t(image->source->pkt_dts), image->timing.renderEndUs,
            image->timing.readyUs, 0, !pending});
    }
    // The output is independent of its decoder surface now. Keeping this
    // clone through the pacing hold would unnecessarily pin the decoder pool.
    av_frame_free(&image->source);
    image->complete(rendered && !pending && !image->cancelled() &&
                    !pl_gpu_is_failed(m_Vulkan->gpu));
}
#endif

std::shared_ptr<VrrPreparedFrame> PlVkRenderer::queueFramePreparation(AVFrame* frame, uint64_t)
{
#ifdef Q_OS_LINUX
    if (!frame || frame->pkt_dts <= 0) return {};
    bool preparable = frame->format == AV_PIX_FMT_VAAPI;
#ifdef HAVE_PYROWAVE
    // The repair phase is known only after the worker schedules this frame.
    preparable = preparable || (!m_Repair && m_PyroWavePool && m_PyroWavePool->ownsFrame(frame));
#endif
    if (!preparable) return {};
    std::shared_ptr<PreparedImage> evicted;
    auto image = std::make_shared<PreparedImage>(this);
    {
        QMutexLocker lock(&m_PreparationLock);
        if (!m_PreparationTargetValid || m_PreparationStopping) return {};
        image->params = m_PreparationTextureParams;
        image->target = m_PreparationTarget;
        image->source = av_frame_clone(frame);
        if (!image->source) return {};
        if (!m_PreparationThread) {
            m_PreparationThread = SDL_CreateThread(preparationThreadProc, "VRRPrepare", this);
            if (!m_PreparationThread) return {};
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Vulkan VRR: bounded offscreen preparation enabled (three admitted waiting frames)");
        }
        if (m_PreparationQueue.size() >= 3) {
            evicted = std::move(m_PreparationQueue.front());
            m_PreparationQueue.pop_front();
            evicted->cancel();
            evicted->complete(false);
        }
        m_PreparationQueue.push_back(image);
        m_PreparationChanged.wakeOne();
    }
    return image;
#else
    (void) frame;
    return {};
#endif
}

void PlVkRenderer::stopFramePreparation()
{
#ifdef Q_OS_LINUX
    std::deque<std::shared_ptr<PreparedImage>> discarded;
    {
        QMutexLocker lock(&m_PreparationLock);
        m_PreparationStopping = true;
        if (m_PreparingImage) m_PreparingImage->cancel();
        discarded.swap(m_PreparationQueue);
        for (auto& image : discarded) {
            image->cancel();
            image->complete(false);
        }
        m_PreparationChanged.wakeAll();
    }
    if (m_PreparationThread) {
        SDL_WaitThread(m_PreparationThread, nullptr);
        m_PreparationThread = nullptr;
    }
#endif
}

VrrPrepareResult PlVkRenderer::activatePreparedFrame(
    const std::shared_ptr<VrrPreparedFrame>& prepared, AVFrame* frame,
    uint64_t decodeBoundary, [[maybe_unused]] const VrrPresentRequest& request)
{
#ifdef Q_OS_LINUX
    (void) decodeBoundary;
    const auto image = std::static_pointer_cast<PreparedImage>(prepared);
    VrrPrepareResult result;
    if (image->cancelled() || m_VrrSuspended ||
            checkSupport() != VrrFallbackReason::NoFallback) return result;
    m_GpuTracePts = frame->pts;
    m_GpuTraceOutputUs = uint64_t(frame->pkt_dts);
    // The preparation thread never touches the swapchain or its lock pair.
    if (!pl_color_space_equal(&image->sourceColor, &m_LastColorspace)) {
        m_LastColorspace = image->sourceColor;
        pl_swapchain_colorspace_hint(m_Swapchain, &m_LastColorspace);
    }
    const bool windowChanged = m_VrrWindowChangePending.exchange(false);
    if (windowChanged && m_VulkanTiming) m_VulkanTiming->reset();
#ifdef HAS_WAYLAND
    if (windowChanged && m_PresentationFeedback) m_PresentationFeedback->clear();
#endif
    const uint64_t acquireStart = LiGetMicroseconds();
    if (!acquireVrrSwapchainFrame()) return result;
    const uint64_t acquireEnd = LiGetMicroseconds();
    const auto actual = m_SwapchainFrame.fbo;
    if (actual->params.w != image->params.w || actual->params.h != image->params.h ||
            actual->params.format != image->params.format ||
            m_SwapchainFrame.flipped != image->target.flipped ||
            !pl_color_space_equal(&m_SwapchainFrame.color_space, &image->target.color_space) ||
            !pl_color_repr_equal(&m_SwapchainFrame.color_repr, &image->target.color_repr)) {
        // The output epoch changed. Render the same source into the newly
        // acquired target; never show an image encoded for the old output.
        m_VrrPreparingFrame = true;
        m_VrrRenderSucceeded = false;
        renderFrame(frame);
        m_VrrPreparingFrame = false;
        pl_gpu_flush(m_Vulkan->gpu);
    }
    else {
        pl_tex_blit_params blit = {};
        blit.src = image->texture;
        blit.dst = actual;
        pl_tex_blit(m_Vulkan->gpu, &blit);
        pl_gpu_flush(m_Vulkan->gpu);
        m_VrrRenderSucceeded = true;
    }
    // Only the short final copy is left on the pacing thread. The expensive
    // decode/render/completion stage overlaps the preceding frame's cadence hold.
    m_VrrGpuReadyFeedback = {};
    m_GpuTracePts = frame->pts;
    m_GpuTraceOutputUs = uint64_t(frame->pkt_dts);
    result.cancellationMaySubmit = true;
    result.acquireUs = acquireEnd - acquireStart;
    result.renderUs = LiGetMicroseconds() - acquireEnd;
    result.timingValid = true;
    result.prepared = m_VrrRenderSucceeded && waitForVrrGpuReady(m_VrrGpuReadyFeedback);
    if (!result.prepared &&
            ((m_VrrGpuReadyFeedback.gpuReadyWaitResultValid &&
              m_VrrGpuReadyFeedback.gpuReadyWaitResult == 1) ||
             pl_gpu_is_failed(m_Vulkan->gpu))) {
        m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
        queueRenderDeviceReset();
    }
    if (m_GpuTrace) m_GpuTrace->record({"stage_copy", m_GpuTracePts,
        m_GpuTraceOutputUs, acquireEnd, LiGetMicroseconds(), 0, result.prepared});
    result.feedback = m_VrrGpuReadyFeedback;
    result.sourceFrameReusable = result.prepared;
    m_VrrFramePrepared = result.prepared;
    image->handedOff.store(true);
    m_PreparationChanged.wakeAll();
    return result;
#else
    (void) prepared;
    return prepareFrame(frame, decodeBoundary, request);
#endif
}

VrrPrepareResult PlVkRenderer::prepareFrame(AVFrame* frame,
                                            uint64_t decodeBoundary)
{
    return prepareFrame(frame, decodeBoundary, VrrPresentRequest{});
}

VrrPrepareResult PlVkRenderer::prepareFrame(AVFrame* frame,
                                            uint64_t decodeBoundary,
                                            const VrrPresentRequest& request)
{
    (void) request;
    (void) decodeBoundary;
    VrrPrepareResult result;
    if (frame == nullptr || checkSupport() != VrrFallbackReason::NoFallback ||
            m_VrrSuspended) {
        return result;
    }

    // The contract has one worker, but make a duplicate preparation safe.
    if (m_VrrFramePrepared || m_HasPendingSwapchainFrame) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Vulkan VRR discarded an unpresented prepared frame");
        result.cancellationMaySubmit = m_HasPendingSwapchainFrame;
        return result;
    }

#ifdef Q_OS_LINUX
    // Retained source mappings are the completion authority for the
    // asynchronous hardware path. Reserve space before acquiring a swapchain
    // image so a retirement timeout never leaves an image mutex held.
    const auto retentionStartUs = m_GpuTrace ? LiGetMicroseconds() : 0;
    const bool retentionReady = ensureVrrSourceRetentionSlot();
    if (m_GpuTrace) m_GpuTrace->record({"source_capacity", frame->pts, uint64_t(frame->pkt_dts),
        retentionStartUs, LiGetMicroseconds(), 0, retentionReady, int64_t(m_VrrRetainedSourceFrames.size())});
    if (!retentionReady) {
        return result;
    }
#endif

    // Clear readiness evidence only after the duplicate-frame guard above;
    // an already-acquired frame keeps its telemetry until present/cancel.
    m_VrrGpuReadyFeedback = {};
    m_GpuTracePts = frame->pts;
    m_GpuTraceOutputUs = uint64_t(frame->pkt_dts);

    // A size/display callback arrives on the main thread. Clear the current
    // generation before acquisition; a concurrent new callback remains set
    // and makes presentFrame() safely abandon this image.
    const bool windowChanged = m_VrrWindowChangePending.exchange(false);
#ifdef Q_OS_LINUX
    if (windowChanged && m_VulkanTiming) m_VulkanTiming->reset();
#endif
#ifdef HAS_WAYLAND
    if (windowChanged && m_PresentationFeedback) m_PresentationFeedback->clear();
#else
    (void) windowChanged;
#endif
    // VrrPacingWorker already waited at the immutable decoder-output boundary.
    // libplacebo's AV_HWFRAME_MAP_READ import validates that dependency again;
    // another explicit vaSyncSurface() here only re-synchronizes the same VA
    // surface and cannot make it ready sooner.
    bool deferred = false;
#ifdef Q_OS_LINUX
    m_DeferredPreparedTexture = nullptr;
    if (m_DeferredAcquireEnabled && m_DeferredTemplateValid && !windowChanged &&
            m_Vulkan != nullptr && !pl_gpu_is_failed(m_Vulkan->gpu)) {
        int drawableW, drawableH;
        SDL_Vulkan_GetDrawableSize(m_Window, &drawableW, &drawableH);
        pl_tex& texture = m_DeferredTextures[m_DeferredIndex];
        deferred = drawableW == m_DeferredTextureParams.w &&
            drawableH == m_DeferredTextureParams.h &&
            pl_tex_recreate(m_Vulkan->gpu, &texture, &m_DeferredTextureParams);
        if (deferred) {
            m_SwapchainFrame = m_DeferredTemplate;
            m_SwapchainFrame.fbo = texture;
            m_VrrRenderIntoDeferred = true;
        }
    }
#endif
    const uint64_t acquireStartUs = LiGetMicroseconds();
    if (!deferred && !acquireVrrSwapchainFrame()) {
        return result;
    }
    const uint64_t acquireEndUs = LiGetMicroseconds();
    result.acquireUs = acquireEndUs >= acquireStartUs ?
        acquireEndUs - acquireStartUs : 0;
    if (m_GpuTrace && !deferred) m_GpuTrace->record({"acquire", m_GpuTracePts, m_GpuTraceOutputUs,
        acquireStartUs, acquireEndUs});
    // Leaves the deferred target on every early return below.
    const auto leaveDeferred = [this, deferred]() {
        if (!deferred) return;
        m_VrrRenderIntoDeferred = false;
        SDL_zero(m_SwapchainFrame);
    };

    if (m_VrrWindowChangePending.load()) {
        leaveDeferred();
        result.cancellationMaySubmit = m_HasPendingSwapchainFrame;
        return result;
    }

    m_VrrPreparingFrame = true;
    m_VrrRenderSucceeded = false;
    m_VrrRenderTimingActive = false;
#ifdef Q_OS_LINUX
    m_VrrCurrentSourceRetained = false;
#endif
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (windowChanged && m_Repair) m_Repair->reset();
    m_RepairRequest = &request;
    m_Reconstructed = false;
#endif
    renderFrame(frame);
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    m_RepairRequest = nullptr;
    result.reconstructed = m_Reconstructed;
#endif
    const uint64_t renderEndUs = LiGetMicroseconds();
    result.renderUs = renderEndUs >= acquireEndUs ? renderEndUs - acquireEndUs : 0;

    // pl_render_image() records work for the acquired image. Flush it now so
    // GPU rendering can overlap the worker's target wait, but retain the
    // swapchain frame: only presentFrame() is allowed to submit its
    // display transition/present.
    if (m_VrrRenderSucceeded && m_Vulkan != nullptr && m_Vulkan->gpu != nullptr) {
        pl_gpu_flush(m_Vulkan->gpu);
    }
    const uint64_t flushEndUs = LiGetMicroseconds();
    if (m_GpuTrace) m_GpuTrace->record({"render_flush", m_GpuTracePts, m_GpuTraceOutputUs,
        renderEndUs, flushEndUs, 0, m_VrrRenderSucceeded});
    result.flushUs = flushEndUs >= renderEndUs ? flushEndUs - renderEndUs : 0;
    result.timingValid = true;

    m_VrrPreparingFrame = false;

    if (!m_VrrRenderSucceeded || m_VrrWindowChangePending.load()) {
        leaveDeferred();
        if (m_Vulkan != nullptr && m_Vulkan->gpu != nullptr &&
            pl_gpu_is_failed(m_Vulkan->gpu)) {
            queueRenderDeviceReset();
        }
        result.cancellationMaySubmit = m_HasPendingSwapchainFrame;
        return result;
    }

#ifdef Q_OS_LINUX
    // Restore VRR14's asynchronous hardware-render handoff. Decode readiness
    // is established by the import path, and a retained mapped source remains
    // owned until its Vulkan reads retire. libplacebo's swapchain
    // submission signals a render-complete semaphore that vkQueuePresentKHR
    // waits on; a CPU output wait is not needed for this handoff. Avoid
    // serializing that wait with the next frame's vaSyncSurface(). Rendering
    // executes during the remaining target hold, using VRR14's render-start
    // scheduling and the current controller's preserved preparation lead.
    // The render-complete semaphore applies to every presentation mode, not
    // just Mailbox. As in VRR14, CPU submission spacing is not proof of GPU
    // completion or physical flip spacing. Keep the software/import fallback
    // when no mapped source was retained; it must not release backing storage
    // while GPU reads are outstanding.
    const bool asynchronousHardwareSource = m_VrrCurrentSourceRetained;
    if (m_GpuTrace) m_GpuTrace->record({"output_wait_mode", m_GpuTracePts, m_GpuTraceOutputUs,
        flushEndUs, flushEndUs, 0, asynchronousHardwareSource});
    if (!asynchronousHardwareSource && !waitForVrrGpuReady(result.feedback)) {
        leaveDeferred();
        m_VrrGpuReadyFeedback = result.feedback;
        result.cancellationMaySubmit = m_HasPendingSwapchainFrame;
        const bool gpuReadinessTimedOut =
            result.feedback.gpuReadyWaitResultValid &&
            result.feedback.gpuReadyWaitResult == 1;
        const bool gpuFailed =
            m_Vulkan != nullptr && m_Vulkan->gpu != nullptr &&
            pl_gpu_is_failed(m_Vulkan->gpu);
        if (gpuReadinessTimedOut || gpuFailed) {
            m_VrrFallbackReason = VrrFallbackReason::AdaptivePresentationUnavailable;
            queueRenderDeviceReset();
        }
        return result;
    }
    retireCompletedVrrSourceFrames();
    if (deferred) {
        m_DeferredPreparedTexture = m_SwapchainFrame.fbo;
        m_DeferredIndex ^= 1;
        leaveDeferred();
    }
#endif

    m_VrrFramePrepared = true;
    result.prepared = true;
    result.cancellationMaySubmit = true;
#ifdef Q_OS_LINUX
    result.sourceFrameReusable = m_VrrRetainedSourceFrames.empty();
    m_VrrCurrentSourceRetained = false;
#else
    result.sourceFrameReusable = true;
#endif
    m_VrrGpuReadyFeedback = result.feedback;
    return result;
}

VrrPresentFeedback PlVkRenderer::presentAdaptive(const VrrPresentRequest& request)
{
#ifndef Q_OS_LINUX
    (void) request;
#endif
#ifdef Q_OS_LINUX
    const pl_tex deferredTexture = m_DeferredPreparedTexture;
    m_DeferredPreparedTexture = nullptr;
    if (deferredTexture && m_VrrFramePrepared && !m_HasPendingSwapchainFrame &&
            !m_VrrSuspended && !m_VrrWindowChangePending.load()) {
        // Acquire only now, so no swapchain image is held across the target
        // wait, then copy the prepared image into it on the GPU.
        const uint64_t acquireStartUs = LiGetMicroseconds();
        bool copied = acquireVrrSwapchainFrame();
        const uint64_t acquireEndUs = LiGetMicroseconds();
        if (m_GpuTrace) m_GpuTrace->record({"acquire", m_GpuTracePts, m_GpuTraceOutputUs,
            acquireStartUs, acquireEndUs, 1});
        if (copied) {
            // An abandoned started frame is still submitted, so always fill
            // it; the blit scales if the window size changed meanwhile.
            const auto fbo = m_SwapchainFrame.fbo;
            copied = fbo && fbo->params.blit_dst &&
                fbo->params.format == deferredTexture->params.format;
            if (copied) {
                std::lock_guard<std::mutex> lock(m_CommandLock);
                pl_tex_blit_params blit = {};
                blit.src = deferredTexture;
                blit.dst = fbo;
                pl_tex_blit(m_Vulkan->gpu, &blit);
            }
        }
        if (!copied) {
            return cancelFrame();
        }
    }
#endif
    if (!m_VrrFramePrepared || !m_HasPendingSwapchainFrame ||
        m_VrrSuspended ||
        m_VrrWindowChangePending.load()) {
        return cancelFrame();
    }

    if (m_Vulkan == nullptr || m_Vulkan->gpu == nullptr ||
        pl_gpu_is_failed(m_Vulkan->gpu)) {
        VrrPresentFeedback feedback = cancelFrame();
        queueRenderDeviceReset();
        return feedback;
    }

    m_VrrFramePrepared = false;
    const uint64_t presentationId = ++m_PresentationId;
#ifdef Q_OS_LINUX
    // At full refresh the compositor's FIFO orders commits. An additional
    // clock target can make a frame miss the next repaint.
    if (m_VulkanTiming) m_VulkanTiming->begin(presentationId,
        compositorCadence() != VrrCompositorCadence::Disabled ? 0 : request.displayTargetUs);
#endif
#ifdef HAS_WAYLAND
    // Attach the request to the next native surface commit, never an empty
    // commit or a CPU completion event. Only this worker presents this surface.
    if (m_PresentationFeedback) m_PresentationFeedback->request(presentationId, supportsScheduledPresentation());
#endif
    if (m_GpuTrace && m_SwapchainFrame.fbo) {
        const auto begin = LiGetMicroseconds();
        const bool busy = pl_tex_poll(m_Vulkan->gpu, m_SwapchainFrame.fbo, 0);
        m_GpuTrace->record({"output_status_before_present", m_GpuTracePts, m_GpuTraceOutputUs,
            begin, LiGetMicroseconds(), presentationId, busy});
    }
    const uint64_t submissionTimeUs = LiGetMicroseconds();
    const bool submitted = submitPendingSwapchainFrame();
    if (m_GpuTrace) m_GpuTrace->record({"present", m_GpuTracePts, m_GpuTraceOutputUs,
        submissionTimeUs, LiGetMicroseconds(), presentationId, submitted});
#ifdef Q_OS_LINUX
    // The target wait often gives the source reads enough time to finish.
    // Reclaim completed mappings promptly; an incomplete one remains owned by
    // the bounded queue and is checked again before the next preparation.
    retireCompletedVrrSourceFrames();
#endif

    VrrPresentFeedback feedback = m_VrrGpuReadyFeedback;
    m_VrrGpuReadyFeedback = {};
    feedback.nativeBackendValid = true;
    feedback.nativeBackend = VrrNativePresentationBackend::Vulkan;
    feedback.nativePresentResultValid = true;
    // libplacebo exposes a boolean submit result here rather than VkResult.
    feedback.nativePresentResult = submitted ? 0 : -1;
    if (!submitted) {
#ifdef Q_OS_LINUX
        if (m_VulkanTiming) m_VulkanTiming->finish(feedback);
#endif
#ifdef HAS_WAYLAND
        if (m_PresentationFeedback) m_PresentationFeedback->clear();
#endif
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_swapchain_submit_frame() failed on Vulkan VRR path");
        queueRenderDeviceReset();
        feedback.cancelled = true;
        return feedback;
    }

#if defined(HAS_WAYLAND) && defined(Q_OS_LINUX)
    if (m_GamescopeRepaint) m_GamescopeRepaint->request();
#endif
    feedback.presented = true;
    feedback.submissionTimeValid = true;
    feedback.submissionTimeUs = submissionTimeUs;
    feedback.captureFifo = m_VkPresentMode == VK_PRESENT_MODE_FIFO_KHR;
#ifdef Q_OS_LINUX
    if (m_VulkanTiming) {
        m_VulkanTiming->finish(feedback);
        if (supportsScheduledPresentation() && !feedback.presented) {
            feedback.submissionTimeValid = false;
            feedback.cancelled = true;
        }
        if (feedback.latchSampleValid && !m_LoggedPresentationFeedback) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR: received Gamescope WSI presentation estimate (clock uncertainty %llu us)",
                        static_cast<unsigned long long>(feedback.presentationUncertaintyUs));
            m_LoggedPresentationFeedback = true;
        }
    }
#endif
#ifdef HAS_WAYLAND
    if (m_PresentationFeedback) {
        feedback.submissionIdValid = true;
        feedback.submissionId = presentationId;
        pollWaylandPresentation(feedback);
    }
#else
    (void) presentationId;
#endif
    return feedback;
}

#ifdef HAS_WAYLAND
void PlVkRenderer::pollWaylandPresentation(VrrPresentFeedback& feedback)
{
    Vrr13::Feedback sample;
    // Return the oldest usable completion; subsequent submissions drain
    // delayed feedback in order without collapsing intervals.
    while (m_PresentationFeedback->poll(sample)) {
        // Keep every native outcome in the independent GPU trace before
        // filtering it for controller use. Otherwise missing identities
        // cannot distinguish discarded images from rejected timestamps.
        if (m_GpuTrace) {
            const char* event = "wayland_unavailable";
            const char* reason = "unavailable";
            switch (sample.outcome) {
            case Vrr13::Outcome::Presented:
                event = "wayland_presented";
                reason = sample.presented <= 0 || sample.presented > sample.observed ?
                    "invalid_timestamp" :
                    sample.observed - sample.presented > 100 * Vrr13::Millisecond ?
                    "stale" : sample.uncertainty > 500000 ? "uncertain" : "accepted";
                break;
            case Vrr13::Outcome::Discarded:
                event = "wayland_discarded"; reason = "discarded"; break;
            case Vrr13::Outcome::Reset:
                event = "wayland_reset"; reason = "clock_or_output_reset"; break;
            case Vrr13::Outcome::Unavailable:
                break;
            }
            GpuTrace::Row row{event, -1, 0,
                sample.presented > 0 ? uint64_t(sample.presented / 1000) : 0,
                sample.observed > 0 ? uint64_t(sample.observed / 1000) : 0,
                sample.id, int64_t(sample.sequence), int64_t(sample.flags),
                int64_t(sample.refresh), sample.uncertainty, int64_t(sample.quality)};
            SDL_strlcpy(row.detail, reason, sizeof(row.detail));
            m_GpuTrace->record(row);
        }
        if (!Vrr13::applyWaylandFeedback(sample, feedback)) continue;
        if (feedback.captureTimingDiscontinuity) break;
        feedback.captureDisplayIsNested = !isWaylandPresentation(SDL_GetCurrentVideoDriver());
        if (!m_LoggedPresentationFeedback) {
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "Vulkan VRR: received Wayland presentation timestamp (clock uncertainty %llu us)",
                        static_cast<unsigned long long>(feedback.presentationUncertaintyUs));
            m_LoggedPresentationFeedback = true;
        }
        break;
    }
}
#endif

bool PlVkRenderer::cancelVrrFrame()
{
    const bool hadPendingFrame = m_HasPendingSwapchainFrame;
#ifdef Q_OS_LINUX
    m_DeferredPreparedTexture = nullptr;
    m_VrrRenderIntoDeferred = false;
#endif
    m_VrrPreparingFrame = false;
    m_VrrFramePrepared = false;
    m_VrrRenderSucceeded = false;
#ifdef Q_OS_LINUX
    m_VrrCurrentSourceRetained = false;
    retireCompletedVrrSourceFrames();
#endif

    const bool submitted = submitPendingSwapchainFrame();
#ifdef Q_OS_LINUX
    retireCompletedVrrSourceFrames();
#endif
    if (!submitted && hadPendingFrame) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_swapchain_submit_frame() failed while abandoning Vulkan VRR frame");
        if (m_VrrRequested) {
            queueRenderDeviceReset();
        }
    }
    // Direct cleanup/replacement callers do not consume a VrrPresentFeedback;
    // never let readiness evidence from the abandoned image leak into a later
    // frame. cancelFrame() copies this member before reaching here.
    m_VrrGpuReadyFeedback = {};
    return hadPendingFrame && submitted;
}

VrrPresentFeedback PlVkRenderer::cancelFrame()
{
    VrrPresentFeedback feedback = m_VrrGpuReadyFeedback;
    m_VrrGpuReadyFeedback = {};
    feedback.cancelled = true;
    const bool nativeSubmitAttempted = m_HasPendingSwapchainFrame;
    const uint64_t submissionTimeUs = LiGetMicroseconds();
    feedback.presented = cancelVrrFrame();
    if (nativeSubmitAttempted) {
        feedback.nativeBackendValid = true;
        feedback.nativeBackend = VrrNativePresentationBackend::Vulkan;
        feedback.nativePresentResultValid = true;
        feedback.nativePresentResult = feedback.presented ? 0 : -1;
    }
    if (feedback.presented) {
        feedback.submissionTimeValid = true;
        feedback.submissionTimeUs = submissionTimeUs;
    }
    return feedback;
}

void PlVkRenderer::setSuspended(bool suspended)
{
#if defined(Q_OS_LINUX) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
    if (m_VulkanTiming) m_VulkanTiming->reset();
#endif
#ifdef HAS_WAYLAND
    if (m_PresentationFeedback) m_PresentationFeedback->clear();
#endif
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (m_Repair) m_Repair->reset();
#endif
    m_VrrSuspended = suspended;
    if (!suspended) {
        // Re-run resize/start-frame after restoration without replacing the
        // persistent swapchain.
        m_VrrWindowChangePending.store(true);
    }
}

bool PlVkRenderer::restoreFixedPresentation(VrrFallbackReason reason)
{
    // Keep a usable fallback swapchain or leave scheduled mode before the worker starts.
    if (m_VrrFallbackReason != VrrFallbackReason::NoFallback && !supportsScheduledPresentation()) {
        m_VrrRequested = false;
        return true;
    }
    cancelVrrFrame();
    m_VrrRequested = false;
#if defined(Q_OS_LINUX) && defined(VK_EXT_present_timing)
    if (m_VulkanTiming && m_VulkanTiming->scheduled()) {
        pl_swapchain_destroy(&m_Swapchain);
        m_VulkanTiming.reset();
    }
#endif
    m_VrrSuspended = false;
    m_VrrWindowChangePending.store(false);
    m_VrrFallbackReason = reason == VrrFallbackReason::NoFallback ?
        VrrFallbackReason::InitializationFailed : reason;
    DECODER_PARAMETERS fixed{};
    fixed.enableVsync = !m_AllowTearing;
    selectLegacyPresentMode(&fixed);

    if (!createSwapchain(1)) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "Failed to recreate Vulkan FIFO swapchain after VRR worker startup failure");
        return false;
    }

    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                "Vulkan VRR worker startup fallback selected immutable %s swapchain presentation",
                vulkanPresentModeName(m_VkPresentMode));
    return true;
}

bool PlVkRenderer::renderMappedImage(pl_renderer renderer, const pl_frame& source,
                                     pl_frame targetFrame, const pl_render_params& params)
{
#ifdef Q_OS_LINUX
    QMutexLocker renderLock(&m_ImageRenderLock);
#endif
    // Reserve enough space to avoid allocating under the overlay lock
    pl_overlay_part overlayParts[Overlay::OverlayMax] = {};
    std::vector<pl_overlay> overlays;
    overlays.reserve(Overlay::OverlayMax);


    // We perform minimal processing under the overlay lock to avoid blocking threads updating the overlay
    SDL_AtomicLock(&m_OverlayLock);
    for (int i = 0; i < Overlay::OverlayMax; i++) {
        // If we have a staging overlay, we need to transfer ownership to us
        if (m_Overlays[i].hasStagingOverlay) {
            // The background upload has completed. Reuse the previous texture
            // as the next staging image instead of allocating on every refresh.
            std::swap(m_Overlays[i].overlay, m_Overlays[i].stagingOverlay);
            m_Overlays[i].hasStagingOverlay = false;
            m_Overlays[i].hasOverlay = true;
        }

        if (m_Overlays[i].hasOverlay &&
            Session::get()->getOverlayManager().isOverlayEnabled((Overlay::OverlayType)i)) {
            // Position the overlay
            overlayParts[i].src = { 0, 0, (float)m_Overlays[i].overlay.tex->params.w, (float)m_Overlays[i].overlay.tex->params.h };
            if (i == Overlay::OverlayStatusUpdate) {
                // Bottom Left
                overlayParts[i].dst.x0 = 0;
                overlayParts[i].dst.y0 = SDL_max(0, targetFrame.crop.y1 - overlayParts[i].src.y1);
            }
            else if (i == Overlay::OverlayDebug) {
                // Top left
                overlayParts[i].dst.x0 = 0;
                overlayParts[i].dst.y0 = 0;
            }
            overlayParts[i].dst.x1 = overlayParts[i].dst.x0 + overlayParts[i].src.x1;
            overlayParts[i].dst.y1 = overlayParts[i].dst.y0 + overlayParts[i].src.y1;

            m_Overlays[i].overlay.parts = &overlayParts[i];
            m_Overlays[i].overlay.num_parts = 1;

            overlays.push_back(m_Overlays[i].overlay);
        }
    }
    SDL_AtomicUnlock(&m_OverlayLock);

    SDL_Rect src;
    src.x = source.crop.x0;
    src.y = source.crop.y0;
    src.w = source.crop.x1 - source.crop.x0;
    src.h = source.crop.y1 - source.crop.y0;

    SDL_Rect dst;
    dst.x = targetFrame.crop.x0;
    dst.y = targetFrame.crop.y0;
    dst.w = targetFrame.crop.x1 - targetFrame.crop.x0;
    dst.h = targetFrame.crop.y1 - targetFrame.crop.y0;

    // Scale the video to the surface size while preserving the aspect ratio
    StreamUtils::scaleSourceToDestinationSurface(&src, &dst);

    targetFrame.crop.x0 = dst.x;
    targetFrame.crop.y0 = dst.y;
    targetFrame.crop.x1 = dst.x + dst.w;
    targetFrame.crop.y1 = dst.y + dst.h;

    targetFrame.num_overlays = int(overlays.size());
    targetFrame.overlays = overlays.data();
    return pl_render_image(renderer, &source, &targetFrame, &params);
}

void PlVkRenderer::renderFrame(AVFrame *frame)
{
    renderFrameWithCaptureTiming(frame, {});
}

void PlVkRenderer::renderFrameWithCaptureTiming(AVFrame *frame, const CapturePresentObserver& observer)
{
    pl_frame mappedFrame = {}, targetFrame = {};
    VrrPresentFeedback capture;
    bool submitted;

    // If waitToRender() failed to get the next swapchain frame, skip
    // rendering this frame. It probably means the window is occluded.
    if (!m_HasPendingSwapchainFrame && !m_VrrRenderIntoDeferred) {
        return;
    }

    const auto mapStartUs = m_GpuTrace ? LiGetMicroseconds() : 0;
    const bool mapped = mapAvFrameToPlacebo(frame, &mappedFrame);
    if (m_GpuTrace && m_VrrPreparingFrame) m_GpuTrace->record({"surface_import",
        m_GpuTracePts, m_GpuTraceOutputUs, mapStartUs, LiGetMicroseconds(), 0, mapped});
    if (!mapped) {
        // This function logs internally
        return;
    }

    // Adjust the swapchain if the colorspace of incoming frames has changed
    if (!pl_color_space_equal(&mappedFrame.color, &m_LastColorspace)) {
        m_LastColorspace = mappedFrame.color;
        SDL_assert(pl_color_space_equal(&mappedFrame.color, &m_LastColorspace));

#ifdef Q_OS_DARWIN
        // There is a gamma mismatch on macOS between what libplacebo thinks BT.709
        // should use and what the Metal layer actually displays. Use sRGB for the
        // swapchain when the incoming frames are BT.709 as a workaround.
        if (pl_color_space_equal(&mappedFrame.color, &pl_color_space_bt709)) {
            pl_swapchain_colorspace_hint(m_Swapchain, &pl_color_space_srgb);
        }
        else
#endif
        {
            pl_swapchain_colorspace_hint(m_Swapchain, &mappedFrame.color);
        }
    }

    pl_frame_from_swapchain(&targetFrame, &m_SwapchainFrame);

#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (!m_LoggedPyroWaveRenderFormat && m_PyroWavePool &&
            m_PyroWavePool->ownsFrame(frame) && m_SwapchainFrame.fbo) {
        const auto& output = m_SwapchainFrame.fbo->params;
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                    "PyroWave render formats: source %s %dx%d primaries=%d transfer=%d; "
                    "output %s %dx%d depth=%d primaries=%d transfer=%d",
                    av_get_pix_fmt_name(static_cast<AVPixelFormat>(frame->format)),
                    frame->width, frame->height, int(mappedFrame.color.primaries),
                    int(mappedFrame.color.transfer), output.format->name, output.w, output.h,
                    targetFrame.repr.bits.color_depth, int(targetFrame.color.primaries),
                    int(targetFrame.color.transfer));
        m_LoggedPyroWaveRenderFormat = true;
    }
#endif

#ifndef PLVK_USE_EARLY_RENDER_TO_WAIT
    // For PLVK_USE_EARLY_RENDER_TO_WAIT, we already timed our early render in waitToRender()
    beginRenderTiming();
    if (m_VrrPreparingFrame) {
        // VRR leaves this timing span open until its final submit, matching
        // the legacy render-to-present measurement without submitting here.
        m_VrrRenderTimingActive = true;
    }
#endif

    // Render the video image and overlays into the swapchain buffer
    auto renderParams = pl_render_fast_params;
    if (m_GpuTrace && m_VrrPreparingFrame) {
        renderParams.info_callback = gpuRenderInfo;
        renderParams.info_priv = this;
    }
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    const bool repair = m_Repair && m_RepairRequest && m_PyroWavePool->ownsFrame(frame);
    if (repair) {
        m_Repair->prepare(mappedFrame, frame->buf[0], m_RepairRequest->repairSequence,
                          m_RepairRequest->repairPhase, m_RepairRequest->retainOriginal, renderParams);
    }
#endif
    const auto renderCpu = m_GpuTrace ? GpuTrace::ThreadSample::capture() : GpuTrace::ThreadSample{};
    const auto renderStartUs = m_GpuTrace ? LiGetMicroseconds() : 0;
    const bool renderSucceeded = renderMappedImage(m_Renderer, mappedFrame,
                                                    targetFrame, renderParams);
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (repair) {
        m_Reconstructed = m_Repair->finish(renderSucceeded);
        if (m_Reconstructed) ++m_RepairPasses;
    }
#endif
    if (m_GpuTrace && m_VrrPreparingFrame) m_GpuTrace->recordThreadSpan({"render_commands",
        m_GpuTracePts, m_GpuTraceOutputUs, renderStartUs, LiGetMicroseconds(), 0, renderSucceeded}, renderCpu);
    if (!renderSucceeded) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_render_image() failed");
        // NB: We must fallthrough to call pl_swapchain_submit_frame()
    }

    if (m_VrrPreparingFrame) {
        // The VRR worker owns the target wait. It calls presentFrame()
        // later, so retain the acquired image instead of submitting here.
        // Overlay lifetime can end now because libplacebo retains the recorded
        // work. On Linux hardware mappings, retain the mapped AVFrame and its
        // imported source textures until their GPU reads actually retire.
        m_VrrRenderSucceeded = renderSucceeded;
#ifdef Q_OS_LINUX
        const AVPixFmtDescriptor* pixelFormat =
            frame != nullptr ? av_pix_fmt_desc_get(
                static_cast<AVPixelFormat>(frame->format)) : nullptr;
        if (pixelFormat != nullptr &&
                (pixelFormat->flags & AV_PIX_FMT_FLAG_HWACCEL)) {
            retainVrrSourceFrame(mappedFrame);
            m_VrrCurrentSourceRetained = true;
        }
#ifdef HAVE_PYROWAVE
        else if (frame && m_PyroWavePool && m_PyroWavePool->ownsFrame(frame)) {
            // PyroWave uses planar software descriptors for GPU-owned planes.
            // Retain its pool reference until the recorded reads retire, just
            // as libplacebo's hardware mapping retains an imported VA surface.
            // Presentation still waits on Vulkan's render-complete semaphore.
            // Allocation failure keeps the synchronous completion fallback.
            if (AVFrame* owner = av_frame_clone(frame)) {
                retainVrrSourceFrame(mappedFrame, owner);
                m_VrrCurrentSourceRetained = true;
            }
        }
#endif
#endif
        goto UnmapExit;
    }

    // Submit the frame for display and swap buffers
    if (observer && renderSucceeded) {
        capture.nativeBackendValid = true;
        capture.nativeBackend = VrrNativePresentationBackend::Vulkan;
        capture.submissionIdValid = true;
        capture.submissionId = ++m_PresentationId;
#if defined(Q_OS_WIN) || defined(Q_OS_MACOS)
        if (m_VulkanTiming && m_CaptureOutputChanged.exchange(false)) {
            m_VulkanTiming->reset();
            capture.captureTimingDiscontinuity = true;
        }
#endif
#ifdef HAS_WAYLAND
        if (m_PresentationFeedback) {
            if (m_CaptureOutputChanged.exchange(false)) {
                m_PresentationFeedback->clear();
                capture.captureTimingDiscontinuity = true;
            }
            m_PresentationFeedback->request(capture.submissionId, false);
        }
#endif
#if defined(Q_OS_LINUX) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
        if (m_VulkanTiming) m_VulkanTiming->begin(capture.submissionId, 0);
#endif
    }
    m_HasPendingSwapchainFrame = false;
    submitted = submitSwapchainFrame(capture.submissionIdValid ? &capture.submissionTimeUs : nullptr);
    if (capture.submissionIdValid) {
        capture.presented = capture.submissionTimeValid = submitted;
        capture.captureFifo = m_VkPresentMode == VK_PRESENT_MODE_FIFO_KHR;
#if defined(Q_OS_LINUX) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
        if (m_VulkanTiming) {
            m_VulkanTiming->finish(capture);
#ifdef Q_OS_MACOS
            if (capture.capturePrediction.timeUs && !m_LoggedPresentationFeedback) {
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "MoltenVK SPTP: received matched display timing");
                m_LoggedPresentationFeedback = true;
            }
#elif defined(Q_OS_WIN)
            if (capture.capturePixelOut.timeUs && !m_LoggedPresentationFeedback) {
                SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "Vulkan SPTP: received matched first-pixel-out timestamp");
                m_LoggedPresentationFeedback = true;
            }
#endif
        }
#endif
#ifdef HAS_WAYLAND
        if (m_PresentationFeedback) {
            if (submitted) pollWaylandPresentation(capture);
            else m_PresentationFeedback->clear();
        }
#endif
        observer(capture);
    }
    if (!submitted) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_swapchain_submit_frame() failed");

        // Recreate the renderer
        SDL_Event event;
        event.type = SDL_RENDER_DEVICE_RESET;
        SDL_PushEvent(&event);
        goto UnmapExit;
    }
#if defined(HAS_WAYLAND) && defined(Q_OS_LINUX)
    if (m_GamescopeRepaint && frame && renderSucceeded) m_GamescopeRepaint->request();
#endif

#ifndef PLVK_USE_EARLY_RENDER_TO_WAIT
    endRenderTiming();
#endif

#ifdef PLVK_USE_DYNAMIC_SWAPCHAIN_DEPTH
    if (m_DelayedPresents == m_MaxVideoFps / 2 && m_SwapchainDepth < 2) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "Switching to triple-buffered swapchain after delayed presentations");
        if (!createSwapchain(2)) {
            // Recreate the renderer
            SDL_Event event;
            event.type = SDL_RENDER_DEVICE_RESET;
            SDL_PushEvent(&event);
            goto UnmapExit;
        }

        // Restore the swapchain's colorspace from the previous swapchain frame
        pl_swapchain_colorspace_hint(m_Swapchain, &targetFrame.color);
    }
#endif

#ifdef Q_OS_WIN32
    // On Windows, we swap buffers here instead of waitToRender()
    // to avoid some performance problems on Nvidia GPUs.
    pl_swapchain_swap_buffers(m_Swapchain);
#endif

UnmapExit:

    unmapAvFrameFromPlacebo(frame, &mappedFrame);
}

bool PlVkRenderer::testRenderFrame(AVFrame *frame)
{
#if PL_API_VER < 360
    {
        // Add a check for unrecognized pixel formats on older libplacebo
        // versions which will dereference a null pointer in this case.
        // See #1409 for details.
        pl_frame out;
        pl_frame_from_avframe(&out, frame);
        if (out.num_planes == 0) {
            return false;
        }
    }
#endif

    if (frame->format == AV_PIX_FMT_DRM_PRIME) {
        auto drmFrame = (AVDRMFrameDescriptor*)frame->data[0];

        // This can happen with out-of-tree FFmpeg patches if the V4L2
        // format lacks a mapping to a DRM format.
        if (drmFrame->nb_layers == 0) {
            return false;
        }

        // Current versions of libplacebo only support one plane per layer
        // and will assert if provided a frame that violates this constraint.
        for (int i = 0; i < drmFrame->nb_layers; i++) {
            if (drmFrame->layers[i].nb_planes != 1) {
                return false;
            }
        }
    }

    // Test if the frame can be mapped to libplacebo
    pl_frame mappedFrame;
    if (!mapAvFrameToPlacebo(frame, &mappedFrame)) {
        return false;
    }

    unmapAvFrameFromPlacebo(frame, &mappedFrame);
    return true;
}

// Takes ownership of surface in all cases!
bool PlVkRenderer::createOverlay(pl_overlay* overlay, SDL_Surface* surface)
{
    // Find a compatible texture format
    SDL_assert(surface->format->format == SDL_PIXELFORMAT_ARGB8888);
    pl_fmt texFormat = pl_find_named_fmt(m_Vulkan->gpu, "bgra8");
    if (!texFormat) {
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_find_named_fmt(bgra8) failed");
        SDL_FreeSurface(surface);
        return false;
    }

    // Create a new texture for this overlay if necessary, otherwise reuse the existing texture.
    // NB: We're guaranteed that the render thread won't be reading this concurrently because
    // we set hasStagingOverlay to false above.
    pl_tex_params texParams = {};
    texParams.w = surface->w;
    texParams.h = surface->h;
    texParams.format = texFormat;
    texParams.sampleable = true;
    texParams.host_writable = true;
    texParams.blit_src = !!(texFormat->caps & PL_FMT_CAP_BLITTABLE);
    texParams.debug_tag = PL_DEBUG_TAG;
    if (!pl_tex_recreate(m_Vulkan->gpu, &overlay->tex, &texParams)) {
        pl_tex_destroy(m_Vulkan->gpu, &overlay->tex);
        SDL_zerop(overlay);
        SDL_FreeSurface(surface);
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_tex_recreate() failed");
        return false;
    }

    // Upload the surface data to the new texture
    SDL_assert(!SDL_MUSTLOCK(surface));
    pl_tex_transfer_params xferParams = {};
    xferParams.tex = overlay->tex;
    xferParams.row_pitch = (size_t)surface->pitch;
    xferParams.ptr = surface->pixels;
    xferParams.callback = overlayUploadComplete;
    xferParams.priv = surface;
    std::lock_guard<std::mutex> commandLock(m_CommandLock);
    if (!pl_tex_upload(m_Vulkan->gpu, &xferParams)) {
        pl_tex_destroy(m_Vulkan->gpu, &overlay->tex);
        SDL_zerop(overlay);
        SDL_FreeSurface(surface);
        SDL_LogError(SDL_LOG_CATEGORY_APPLICATION,
                     "pl_tex_upload() failed");
        return false;
    }

    // surface is now owned by the texture upload process. It will be freed in overlayUploadComplete()

    // Initialize the rest of the overlay params
    overlay->mode = PL_OVERLAY_NORMAL;
    overlay->coords = PL_OVERLAY_COORDS_DST_FRAME;
    overlay->repr = pl_color_repr_rgb;
    overlay->color = pl_color_space_srgb;
    overlay->parts = nullptr;
    overlay->num_parts = 0;
    return true;
}

void PlVkRenderer::notifyOverlayUpdated(Overlay::OverlayType type)
{
    SDL_Surface* newSurface = Session::get()->getOverlayManager().getUpdatedOverlaySurface(type);
    if (newSurface == nullptr && Session::get()->getOverlayManager().isOverlayEnabled(type)) {
        // The overlay is enabled and there is no new surface. Leave the old texture alone.
        return;
    }

    SDL_AtomicLock(&m_OverlayLock);
    // We want to clear the staging overlay flag even if a staging overlay is still present,
    // since this ensures the render thread will not read from a partially initialized pl_tex
    // as we modify or recreate the staging overlay texture outside the overlay lock.
    m_Overlays[type].hasStagingOverlay = false;
    SDL_AtomicUnlock(&m_OverlayLock);

    // If there's no new staging overlay, free the old staging overlay texture.
    // NB: This is safe to do outside the overlay lock because we're guaranteed
    // to not have racing readers/writers if hasStagingOverlay is false.
    if (newSurface == nullptr) {
        pl_tex_destroy(m_Vulkan->gpu, &m_Overlays[type].stagingOverlay.tex);
        SDL_zero(m_Overlays[type].stagingOverlay);
        return;
    }

    // newSurface is now owned by the texture upload process
    if (!createOverlay(&m_Overlays[type].stagingOverlay, newSurface)) {
        return;
    }

    if (!m_OverlayCompletion) m_OverlayCompletion = std::make_unique<OverlayCompletion>(m_Vulkan);
    if (!m_OverlayCompletion->wait(m_Overlays[type].stagingOverlay.tex)) return;

    // Make this staging overlay visible to the render thread
    SDL_AtomicLock(&m_OverlayLock);
    SDL_assert(!m_Overlays[type].hasStagingOverlay);
    m_Overlays[type].hasStagingOverlay = true;
    SDL_AtomicUnlock(&m_OverlayLock);
}

bool PlVkRenderer::notifyWindowChanged(PWINDOW_STATE_CHANGE_INFO info)
{
    if (info == nullptr) {
        return false;
    }

    if (m_VrrRequested &&
        (info->stateChangeFlags &
         (WINDOW_STATE_CHANGE_SIZE | WINDOW_STATE_CHANGE_DISPLAY))) {
        // This callback runs outside the pacing worker. Do not touch
        // libplacebo here; the worker observes this flag before final submit
        // and balances any acquired frame before resizing on its next prepare.
        m_VrrWindowChangePending.store(true);
    }
#if defined(HAS_WAYLAND) || defined(Q_OS_WIN) || defined(Q_OS_MACOS)
    if (info->stateChangeFlags & (WINDOW_STATE_CHANGE_SIZE | WINDOW_STATE_CHANGE_DISPLAY |
                                  WINDOW_STATE_CHANGE_SUSPENDED | WINDOW_STATE_CHANGE_RESTORED)) {
        m_CaptureOutputChanged.store(true);
    }
#endif

    // We can transparently handle size and display changes
    return !(info->stateChangeFlags & ~(WINDOW_STATE_CHANGE_SIZE | WINDOW_STATE_CHANGE_DISPLAY));
}

int PlVkRenderer::getRendererAttributes()
{
    // This renderer supports HDR (including tone mapping to SDR displays)
    return RENDERER_ATTRIBUTE_HDR_SUPPORT;
}

int PlVkRenderer::getDecoderColorspace()
{
    // We rely on libplacebo for color conversion, pick colorspace with the same primaries as sRGB
    return COLORSPACE_REC_709;
}

int PlVkRenderer::getDecoderColorRange()
{
    // Explicitly set the color range to full to fix raised black levels on OLED displays,
    // should also reduce banding artifacts in all situations
    return COLOR_RANGE_FULL;
}

int PlVkRenderer::getDecoderCapabilities()
{
    return CAPABILITY_REFERENCE_FRAME_INVALIDATION_HEVC |
           CAPABILITY_REFERENCE_FRAME_INVALIDATION_AV1;
}

bool PlVkRenderer::isPixelFormatSupported(int videoFormat, AVPixelFormat pixelFormat)
{
    if (m_HwDeviceType == AV_HWDEVICE_TYPE_VULKAN) {
        return pixelFormat == AV_PIX_FMT_VULKAN;
    }
    else if (m_Backend) {
        return m_Backend->isPixelFormatSupported(videoFormat, pixelFormat);
    }
    else {
        if (pixelFormat == AV_PIX_FMT_VULKAN) {
            // Vulkan frames are always supported
            return true;
        }
        else if (videoFormat & VIDEO_FORMAT_MASK_YUV444) {
            if (videoFormat & VIDEO_FORMAT_MASK_10BIT) {
                switch (pixelFormat) {
                case AV_PIX_FMT_P410:
                case AV_PIX_FMT_YUV444P10:
                    return true;
                default:
                    return false;
                }
            }
            else {
                switch (pixelFormat) {
                case AV_PIX_FMT_NV24:
                case AV_PIX_FMT_NV42:
                case AV_PIX_FMT_YUV444P:
                case AV_PIX_FMT_YUVJ444P:
                    return true;
                default:
                    return false;
                }
            }
        }
        else if (videoFormat & VIDEO_FORMAT_MASK_10BIT) {
            switch (pixelFormat) {
            case AV_PIX_FMT_P010:
            case AV_PIX_FMT_YUV420P10:
                return true;
            default:
                return false;
            }
        }
        else {
            switch (pixelFormat) {
            case AV_PIX_FMT_NV12:
            case AV_PIX_FMT_NV21:
            case AV_PIX_FMT_YUV420P:
            case AV_PIX_FMT_YUVJ420P:
                return true;
            default:
                return false;
            }
        }
    }
}

AVPixelFormat PlVkRenderer::getPreferredPixelFormat(int videoFormat)
{
    if (m_Backend) {
        return m_Backend->getPreferredPixelFormat(videoFormat);
    }
    else {
        return AV_PIX_FMT_VULKAN;
    }
}

QString PlVkRenderer::getCalibrationIdentity()
{
    if (!m_Vulkan) return {};
    VkPhysicalDeviceProperties properties{};
    fn_vkGetPhysicalDeviceProperties(m_Vulkan->phys_device, &properties);
    // Persistent presentation mode changes acquisition/native service, so
    // Immediate and nontearing Mailbox must not seed each other's readiness.
    QString identity = QString("Vulkan|%1|%2|%3|%4|present-mode=%5")
        .arg(properties.vendorID).arg(properties.deviceID).arg(properties.driverVersion)
        .arg(QString::fromLatin1(QByteArray(reinterpret_cast<const char*>(properties.pipelineCacheUUID),
                                          VK_UUID_SIZE).toHex()))
        .arg(static_cast<int>(m_VkPresentMode));
#if defined(HAVE_PYROWAVE) && defined(Q_OS_LINUX)
    if (m_Repair) identity += "|fsr=pyrowave";
#endif
    if (supportsScheduledPresentation()) {
        const bool gamescope = isGamescopeWsiPresentation(SDL_GetCurrentVideoDriver());
        if (compositorCadence() != VrrCompositorCadence::Disabled) {
            identity += gamescope ? "|scheduled=gamescope-source-paced" : "|scheduled=wayland-refresh";
        }
        else {
            identity += "|scheduled=timed";
        }
    }
    return identity;
}
