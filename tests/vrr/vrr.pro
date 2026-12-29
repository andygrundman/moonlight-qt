# Keep the platform-neutral timing test separate from the Qt policy test: the
# former deliberately has no Qt event-loop/runtime dependency.
TEMPLATE = subdirs
CONFIG += ordered

macx {
    macdisplaytiming.file = $$PWD/macdisplaytiming.pro
    SUBDIRS += macdisplaytiming
}

dxgipresent.file = $$PWD/dxgipresent.pro
SUBDIRS += dxgipresent

presentationclock.file = $$PWD/presentationclock.pro
SUBDIRS += presentationclock
captureclock.file = $$PWD/captureclock.pro
SUBDIRS += captureclock
tracemetrics.file = $$PWD/tracemetrics.pro
SUBDIRS += tracemetrics
compositionpresentpolicy.file = $$PWD/compositionpresentpolicy.pro
SUBDIRS += compositionpresentpolicy

win32 {
    fsr.file = $$PWD/fsr.pro
    SUBDIRS += fsr
    compositionprobe.file = $$PWD/compositionprobe.pro
    SUBDIRS += compositionprobe
}

unix:!macx:packagesExist(libplacebo) {
    plvkpresentation.file = $$PWD/plvkpresentation.pro
    SUBDIRS += plvkpresentation
    plvkswapchain.file = $$PWD/plvkswapchain.pro
    SUBDIRS += plvkswapchain
}

unix:!macx:packagesExist(sdl2) {
    gputrace.file = $$PWD/gputrace.pro
    SUBDIRS += gputrace
}

incomingtiming.file = $$PWD/incomingtiming.pro
SUBDIRS += incomingtiming
amddecodepolicy.file = $$PWD/amddecodepolicy.pro
SUBDIRS += amddecodepolicy
vrrrenderpolicy.file = $$PWD/vrrrenderpolicy.pro
SUBDIRS += vrrrenderpolicy
d3d11bindpolicy.file = $$PWD/d3d11bindpolicy.pro
SUBDIRS += d3d11bindpolicy
gamescopecomposition.file = $$PWD/gamescopecomposition.pro
SUBDIRS += gamescopecomposition
linux:packagesExist(sdl2) {
    gpuperformancehold.file = $$PWD/gpuperformancehold.pro
    SUBDIRS += gpuperformancehold
}
linux:packagesExist(vulkan): CONFIG += test_vulkan_timing
macx|test_vulkan_timing {
    vulkantiming.file = $$PWD/vulkantiming.pro
    SUBDIRS += vulkantiming
}
unix:!macx:packagesExist(wayland-server sdl2) {
    waylandfeedback.file = $$PWD/waylandfeedback.pro
    SUBDIRS += waylandfeedback
}

receivedriftclock.file = $$PWD/receivedriftclock.pro
rollingquantile.file = $$PWD/rollingquantile.pro
vrrcacheidentity.file = $$PWD/vrrcacheidentity.pro
SUBDIRS += receivedriftclock rollingquantile vrrcacheidentity

preferences.file = $$PWD/preferences.pro
SUBDIRS += preferences

timingcontroller.file = $$PWD/timingcontroller.pro
productionpolicybaseline.file = $$PWD/productionpolicybaseline.pro
SUBDIRS += productionpolicybaseline
intervalpolicybaseline.file = $$PWD/intervalpolicybaseline.pro
SUBDIRS += intervalpolicybaseline
sourcegapsmoothing.file = $$PWD/sourcegapsmoothing.pro
SUBDIRS += sourcegapsmoothing
framelimitercapabilities.file = $$PWD/framelimitercapabilities.pro
ratepolicy.file = $$PWD/ratepolicy.pro
diagnostics.file = $$PWD/diagnostics.pro
pacingworker.file = $$PWD/pacingworker.pro
replay.file = $$PWD/replay.pro
replayconfig.file = $$PWD/replayconfig.pro
queuesim.file = $$PWD/queuesim.pro

SUBDIRS += \
    timingcontroller \
    ratepolicy \
    diagnostics \
    framelimitercapabilities \
    pacingworker \
    replay \
    replayconfig \
    queuesim

overlay.file = $$PWD/overlay.pro
SUBDIRS += overlay
profile.file = $$PWD/profile.pro
SUBDIRS += profile

linux:packagesExist(wayland-client wayland-server) {
    gamescoperepaint.file = $$PWD/gamescoperepaint.pro
    SUBDIRS += gamescoperepaint
    kwinscanoutguard.file = $$PWD/kwinscanoutguard.pro
    SUBDIRS += kwinscanoutguard
}

phasetrajectory.file = $$PWD/phasetrajectory.pro
SUBDIRS += phasetrajectory
schedulednearrefresh.file = $$PWD/schedulednearrefresh.pro
SUBDIRS += schedulednearrefresh
inputgoalintegration.file = $$PWD/inputgoalintegration.pro
SUBDIRS += inputgoalintegration
# Synthetic buffer development gate and extended historical regression contracts.
buffersim.file = $$PWD/buffersim.pro
bufferregressions.file = $$PWD/bufferregressions.pro
SUBDIRS += buffersim bufferregressions
# Fixed-refresh presentation through the shared adaptive buffer.
fixedrefresh.file = $$PWD/fixedrefresh.pro
SUBDIRS += fixedrefresh

performancestats.file = $$PWD/performancestats.pro
SUBDIRS += performancestats

# Clock-relative history and bounded recovery credit regression.
SUBDIRS += inputaccounting
inputaccounting.file = $$PWD/inputaccounting.pro
