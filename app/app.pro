QT += core quick network quickcontrols2 svg
win32:greaterThan(QT_MAJOR_VERSION, 5): QT += gui-private
CONFIG += c++17

unix:!macx {
    TARGET = moonlight
} else {
    # On macOS, this is the name displayed in the global menu bar
    TARGET = Moonlight
}

include(../globaldefs.pri)

# Precompile QML files to avoid writing qmlcache on portable versions.
# Since this binds the app against the Qt runtime version, we will only
# do this for Windows and Mac (when disable-prebuilts is not defined),
# since they always ship with the matching build of the Qt runtime.
!disable-prebuilts {
    win32|macx {
        CONFIG(release, debug|release) {
            CONFIG += qtquickcompiler
        }
    }
}

TEMPLATE = app
HEADERS += streaming/video/ffmpeg-renderers/pacer/vrr/judderclock.h

# The following define makes your compiler emit warnings if you use
# any feature of Qt which has been marked as deprecated (the exact warnings
# depend on your compiler). Please consult the documentation of the
# deprecated API in order to know how to port your code away from it.
DEFINES += QT_DEPRECATED_WARNINGS

# You can also make your code fail to compile if you use deprecated APIs.
# In order to do so, uncomment the following line.
# You can also select to disable deprecated APIs only up to a certain version of Qt.
DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

!isEmpty(MOONLIGHT_PACKAGE_SOURCE) {
    DEFINES += MOONLIGHT_PACKAGE_SOURCE=\\\"$$MOONLIGHT_PACKAGE_SOURCE\\\"
}

BASE_VERSION = $$cat(version.txt)
MOONLIGHT_VERSION = $$(CI_VERSION)
isEmpty(MOONLIGHT_VERSION) {
    MOONLIGHT_VERSION = $$BASE_VERSION
}

win32 {
    !exists($$PWD/../libs/windows) {
        error("Missing dependencies. Please run 'powershell .\setup-deps.ps1' to fetch prebuilt libraries.")
    }

    contains(QT_ARCH, x86_64) {
        LIBS += -L$$PWD/../libs/windows/lib/x64
        INCLUDEPATH += $$PWD/../libs/windows/include/x64 $$PWD/../libs/windows/include/x64/SDL2
    }
    contains(QT_ARCH, arm64) {
        LIBS += -L$$PWD/../libs/windows/lib/arm64
        INCLUDEPATH += $$PWD/../libs/windows/include/arm64 $$PWD/../libs/windows/include/arm64/SDL2
    }

    INCLUDEPATH += $$PWD/../libs/windows/include
    LIBS += dcomp.lib advapi32.lib cfgmgr32.lib ws2_32.lib iphlpapi.lib shell32.lib winmm.lib dxva2.lib ole32.lib gdi32.lib user32.lib d3d9.lib dwmapi.lib dbghelp.lib hid.lib
}
macx:!disable-prebuilts {
    !exists($$PWD/../libs/mac) {
        error("Missing dependencies. Please run 'python3 setup-deps.py' to fetch prebuilt libraries.")
    }

    INCLUDEPATH += $$PWD/../libs/mac/include $$PWD/../libs/mac/include/SDL2
    LIBS += -L$$PWD/../libs/mac/lib
}

unix:if(!macx|disable-prebuilts) {
    CONFIG += link_pkgconfig
    PKGCONFIG += openssl sdl2 SDL2_ttf
    linux:packagesExist(alsa) {
        PKGCONFIG += alsa
        DEFINES += HAVE_DUALSENSE_ALSA
    }

    # We have our own optimized libopus.a for Steam Link
    if(!config_SL|disable-prebuilts) {
        PKGCONFIG += opus
    }

    !disable-ffmpeg {
        packagesExist(libavcodec) {
            PKGCONFIG += libavcodec libavutil libswscale
            CONFIG += ffmpeg

            !disable-libva {
                packagesExist(libva) {
                    !disable-x11 {
                        packagesExist(libva-x11) {
                            CONFIG += libva-x11
                        }
                    }
                    !disable-wayland {
                        packagesExist(libva-wayland) {
                            CONFIG += libva-wayland
                        }
                    }
                    !disable-libdrm {
                        packagesExist(libva-drm) {
                            CONFIG += libva-drm
                        }
                    }
                    CONFIG += libva
                }
            }

            !disable-libvdpau {
                packagesExist(vdpau) {
                    CONFIG += libvdpau
                }
            }

            !disable-mmal {
                packagesExist(mmal) {
                    PKGCONFIG += mmal
                    CONFIG += mmal
                }
            }

            !disable-libdrm {
                packagesExist(libdrm) {
                    PKGCONFIG += libdrm
                    CONFIG += libdrm
                }
            }

            # Disabled by default due to reliability issues. See #1314.
            # CUDA interop is superseded by VDPAU and Vulkan Video.
            enable-cuda {
                packagesExist(ffnvcodec) {
                    PKGCONFIG += ffnvcodec
                    CONFIG += cuda
                }
            }

            !disable-libplacebo {
                packagesExist(libplacebo) {
                    PKGCONFIG += libplacebo
                    CONFIG += libplacebo
                }
            }
        }

        !disable-wayland {
            packagesExist(wayland-client) {
                CONFIG += wayland
                PKGCONFIG += wayland-client
            }
        }

        !disable-x11 {
            packagesExist(x11) {
                DEFINES += HAS_X11
                PKGCONFIG += x11
            }
        }
    }
}
win32 {
    LIBS += -llibssl -llibcrypto -lSDL2 -lSDL2_ttf -lavcodec -lavutil -lswscale -lopus -ldxgi -ld3d11 -llibplacebo
    CONFIG += ffmpeg libplacebo
}
win32:!winrt {
    CONFIG += discord-rpc
}
macx {
    !disable-prebuilts {
        LIBS += -lssl.3 -lcrypto.3 -lavcodec.62 -lavutil.60 -lswscale.9 -lopus.0 -lSDL2 -lSDL2_ttf -lplacebo
        CONFIG += discord-rpc libplacebo
    }

    LIBS += -lobjc -framework VideoToolbox -framework AVFoundation -framework CoreVideo -framework CoreGraphics -framework CoreMedia -framework AppKit -framework Metal -framework QuartzCore
    CONFIG += ffmpeg
}

SOURCES += \
    backend/nvaddress.cpp \
    backend/nvapp.cpp \
    cli/pair.cpp \
    main.cpp \
    backend/computerseeker.cpp \
    backend/identitymanager.cpp \
    backend/nvcomputer.cpp \
    backend/nvhttp.cpp \
    backend/pyrowaveudpprobe.cpp \
    backend/nvpairingmanager.cpp \
    backend/computermanager.cpp \
    backend/boxartmanager.cpp \
    backend/richpresencemanager.cpp \
    cli/commandlineparser.cpp \
    cli/listapps.cpp \
    cli/quitstream.cpp \
    cli/startstream.cpp \
    settings/compatfetcher.cpp \
    settings/mappingfetcher.cpp \
    settings/streamingpreferences.cpp \
    diagnostics/diagnosticcapture.cpp \
    diagnostics/gputrace.cpp \
    diagnostics/diagnosticzip.cpp \
    streaming/input/abstouch.cpp \
    streaming/input/gamepad.cpp \
    streaming/input/dualsensehaptics.cpp \
    streaming/input/dualsensehid.cpp \
    streaming/input/steamcontroller/steamcontrollerattributes.cpp \
    streaming/input/steamcontroller/steamcontrollercore.cpp \
    streaming/input/steamcontroller/steamcontrollerlink.cpp \
    streaming/input/steamcontroller/steamcontrollerhost.cpp \
    streaming/input/steamcontroller/steamcontrollersdl.cpp \
    streaming/input/input.cpp \
    streaming/input/keyboard.cpp \
    streaming/input/mouse.cpp \
    streaming/input/reltouch.cpp \
    streaming/session.cpp \
    streaming/gpuperformancehold.cpp \
    streaming/gamescopecomposition.cpp \
    streaming/audio/audio.cpp \
    streaming/audio/renderers/sdlaud.cpp \
    gui/computermodel.cpp \
    gui/appmodel.cpp \
    gui/recentappsmodel.cpp \
    streaming/bandwidth.cpp \
    streaming/streamutils.cpp \
    backend/autoupdatechecker.cpp \
    path.cpp \
    settings/mappingmanager.cpp \
    gui/sdlgamepadkeynavigation.cpp \
    streaming/video/overlaymanager.cpp \
    streaming/vrrratepolicy.cpp \
    streaming/video/pyrowave/pyrowavecalibrator.cpp \
    backend/systemproperties.cpp \
    backend/networkbuffers.cpp \
    wm.cpp

HEADERS += \
    streaming/video/videothreadpriority.h \
    streaming/video/timinggraph.h \
    streaming/input/dualsensehid.h \
    streaming/input/dualsensebtaudio.h \
    streaming/input/steamcontroller/steamcontrollerprotocol.h \
    streaming/input/steamcontroller/steamcontrollerattributes.h \
    streaming/input/steamcontroller/steamcontrollercore.h \
    streaming/input/steamcontroller/steamcontrollerlink.h \
    streaming/input/rumbleroute.h \
    streaming/input/steamcontroller/steamcontrollerhost.h \
    streaming/input/steamcontroller/steamcontrollersdl.h \
    streaming/input/gamepadstickmerge.h \
    streaming/input/dualsensetriggers.h \
    ../third-party/saxense/packet.h \
    SDL_compat.h \
    backend/nvaddress.h \
    backend/nvapp.h \
    cli/pair.h \
    settings/compatfetcher.h \
    settings/mappingfetcher.h \
    utils.h \
    backend/computerseeker.h \
    backend/identitymanager.h \
    backend/nvcomputer.h \
    backend/framelimitercapabilities.h \
    backend/nvhttp.h \
    backend/poweractions.h \
    backend/launchwarning.h \
    backend/pyrowaveudpprobe.h \
    backend/nvpairingmanager.h \
    backend/computermanager.h \
    backend/boxartmanager.h \
    backend/richpresencemanager.h \
    cli/commandlineparser.h \
    cli/listapps.h \
    cli/quitstream.h \
    cli/startstream.h \
    settings/streamingpreferences.h \
    settings/vrrtimingoptions.h \
    diagnostics/asynclogwriter.h \
    diagnostics/diagnosticcapture.h \
    diagnostics/gputrace.h \
    diagnostics/diagnosticzip.h \
    streaming/input/dualsensehaptics.h \
    streaming/input/input.h \
    streaming/session.h \
    streaming/gpuperformancehold.h \
    streaming/video/amddecodepolicy.h \
    streaming/video/pyrowave/pyrowavecalibrator.h \
    streaming/video/pyrowave/pyrowavecalibrationpolicy.h \
    streaming/video/pyrowave/pyrowavebandwidth.h \
    streaming/video/pyrowave/pyrowavelinkpolicy.h \
    streaming/video/pyrowave/pyrowavebitrate.h \
    streaming/gamescopecomposition.h \
    streaming/audio/renderers/renderer.h \
    streaming/audio/renderers/sdl.h \
    gui/computermodel.h \
    gui/onlinecomputerentries.h \
    gui/appmodel.h \
    gui/recentappsmodel.h \
    streaming/video/decoder.h \
    streaming/vrrratepolicy.h \
    streaming/bandwidth.h \
    streaming/streamutils.h \
    backend/autoupdatechecker.h \
    path.h \
    settings/mappingmanager.h \
    gui/sdlgamepadkeynavigation.h \
    streaming/video/overlaymanager.h \
    streaming/video/clientpacingwarning.h \
    streaming/video/pyrowave/pyrowavepacketlosswarning.h \
    backend/systemproperties.h \
    backend/networkbuffers.h \
    windowsvblankvirtualization.h

# Platform-specific renderers and decoders
ffmpeg {
    message(FFmpeg decoder selected)

    DEFINES += HAVE_FFMPEG
    SOURCES += \
        streaming/video/ffmpeg.cpp \
        streaming/video/ffmpeg-renderers/genhwaccel.cpp \
        streaming/video/ffmpeg-renderers/sdlvid.cpp \
        streaming/video/ffmpeg-renderers/swframemapper.cpp \
        streaming/video/ffmpeg-renderers/pacer/pacer.cpp \
        streaming/video/ffmpeg-renderers/pacer/vrrpacingworker.cpp \
        streaming/video/ffmpeg-renderers/pacer/vrrpacingtrace.cpp \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrtimingcontroller.cpp \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrtargetwaiter.cpp

    HEADERS += \
        streaming/video/ffmpeg.h \
        streaming/video/incomingframetiming.h \
        streaming/video/ffmpeg-renderers/renderer.h \
        streaming/video/ffmpeg-renderers/genhwaccel.h \
        streaming/video/ffmpeg-renderers/sdlvid.h \
        streaming/video/ffmpeg-renderers/swframemapper.h \
        streaming/video/ffmpeg-renderers/pacer/pacer.h \
        streaming/video/sptplatency.h \
        streaming/video/frameidentity.h \
        streaming/video/ffmpeg-renderers/pacer/presenttracker.h \
        streaming/video/ffmpeg-renderers/pacer/pacertelemetry.h \
        streaming/video/ffmpeg-renderers/pacer/vrrpacingworker.h \
        streaming/video/ffmpeg-renderers/ivrrframepresenter.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrtypes.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/inputbuffer.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/inputgoalbuffer.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/intervalscore.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/phasetrajectory.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/presentationtiming.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/prediction.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/readinesswindow.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/smoothnessfeedback.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrtimingcontroller.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/inputlayercadence.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/receivedriftclock.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/inputcoveragehistory.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/extrabufferslew.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/scheduledhandoff.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/sourcegapsmoothing.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrframedroppolicy.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrcatchup.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/receivedeadline.h \
        streaming/video/ffmpeg-renderers/pacer/vrr/vrrtargetwaiter.h
}
libva {
    message(VAAPI renderer selected)

    PKGCONFIG += libva
    DEFINES += HAVE_LIBVA
    SOURCES += streaming/video/ffmpeg-renderers/vaapi.cpp
    HEADERS += streaming/video/ffmpeg-renderers/vaapi.h
}
libva-x11 {
    message(VAAPI X11 support enabled)

    PKGCONFIG += libva-x11
    DEFINES += HAVE_LIBVA_X11
}
libva-wayland {
    message(VAAPI Wayland support enabled)

    PKGCONFIG += libva-wayland
    DEFINES += HAVE_LIBVA_WAYLAND
}
libva-drm {
    message(VAAPI DRM support enabled)

    PKGCONFIG += libva-drm
    DEFINES += HAVE_LIBVA_DRM
}
libvdpau {
    message(VDPAU renderer selected)

    DEFINES += HAVE_LIBVDPAU
    SOURCES += streaming/video/ffmpeg-renderers/vdpau.cpp
    HEADERS += streaming/video/ffmpeg-renderers/vdpau.h
}
mmal {
    message(MMAL renderer selected)

    DEFINES += HAVE_MMAL
    SOURCES += streaming/video/ffmpeg-renderers/mmal.cpp
    HEADERS += streaming/video/ffmpeg-renderers/mmal.h

    # We suppress EGL usage when MMAL is available because MMAL has
    # significantly better performance than EGL on the Pi. Setting
    # this option allows EGL usage even if built with MMAL support.
    #
    # It is highly recommended to also build with 'gpuslow' to avoid
    # EGL being preferred if direct DRM rendering is available.
    allow-egl-with-mmal {
        message(Allowing EGL usage with MMAL enabled)

        DEFINES += ALLOW_EGL_WITH_MMAL
    }
}
libdrm {
    message(DRM renderer selected)

    DEFINES += HAVE_DRM
    SOURCES += streaming/video/ffmpeg-renderers/drm.cpp
    HEADERS += streaming/video/ffmpeg-renderers/drm.h

    linux {
        !disable-masterhooks {
            message(Master hooks enabled)
            DEFINES += HAVE_DRM_MASTER_HOOKS
            SOURCES += masterhook.c masterhook_internal.c
            LIBS += -ldl -pthread
        }
    }
}
cuda {
    message(CUDA support enabled)

    DEFINES += HAVE_CUDA
    SOURCES += streaming/video/ffmpeg-renderers/cuda.cpp
    HEADERS += streaming/video/ffmpeg-renderers/cuda.h

    # ffnvcodec uses libdl in cuda_load_functions()/cuda_free_functions()
    LIBS += -ldl
}
libplacebo {
    message(Vulkan support enabled via libplacebo)

    DEFINES += HAVE_LIBPLACEBO_VULKAN
    SOURCES += \
        streaming/video/ffmpeg-renderers/plvk.cpp \
        streaming/video/ffmpeg-renderers/plvk_c.c
    HEADERS += \
        streaming/video/ffmpeg-renderers/plvk.h \
        streaming/video/ffmpeg-renderers/vrrpreparedframe.h \
        streaming/video/ffmpeg-renderers/plvkpresentation.h \
        streaming/video/ffmpeg-renderers/plvkswapchain.h
    linux {
        # Granite builds against its own Vulkan headers in the PyroWave
        # subproject. Use the package's libplacebo headers only here.
        !isEmpty(MOONLIGHT_VULKAN_INCLUDE): INCLUDEPATH += $$MOONLIGHT_VULKAN_INCLUDE
    }
    win32 {
        # Use the vendored Khronos headers (1.4.363) even with older Windows dependencies.
        INCLUDEPATH = $$PWD/../pyrowave/pyrowave/Granite/third_party/khronos/vulkan-headers/include $$INCLUDEPATH
    }
    linux|win32|macx {
        SOURCES += streaming/video/ffmpeg-renderers/vulkantiming.cpp
        HEADERS += streaming/video/ffmpeg-renderers/vulkantiming.h
    }

    macx {
        SOURCES += streaming/video/ffmpeg-renderers/plvk_objc.mm
    }
}
config_EGL {
    message(EGL renderer selected)

    CONFIG += egl
    DEFINES += HAVE_EGL
    SOURCES += \
        streaming/video/ffmpeg-renderers/eglvid.cpp \
        streaming/video/ffmpeg-renderers/egl_extensions.cpp \
        streaming/video/ffmpeg-renderers/eglimagefactory.cpp
    HEADERS += \
        streaming/video/ffmpeg-renderers/eglvid.h \
        streaming/video/ffmpeg-renderers/eglimagefactory.h
}
config_SL {
    message(Steam Link build configuration selected)

    !disable-prebuilts {
        # Link against our NEON-optimized libopus build
        LIBS += -L$$PWD/../libs/steamlink/lib
        INCLUDEPATH += $$PWD/../libs/steamlink/include
        LIBS += -lopus -larmasm -lNE10
    }

    DEFINES += EMBEDDED_BUILD STEAM_LINK HAVE_SLVIDEO HAVE_SLAUDIO
    LIBS += -lSLVideo -lSLAudio

    SOURCES += \
        streaming/video/slvid.cpp \
        streaming/audio/renderers/slaud.cpp
    HEADERS += \
        streaming/video/slvid.h \
        streaming/audio/renderers/slaud.h
}
win32 {
    HEADERS += streaming/video/ffmpeg-renderers/dxutil.h
}
win32:!winrt {
    message(DXVA2 and D3D11VA renderers selected)

    LIBS += -ld3dcompiler
    SOURCES += streaming/video/ffmpeg-renderers/fsr/d3d11repair.cpp
    HEADERS += streaming/video/ffmpeg-renderers/fsr/d3d11repair.h
    RESOURCES += streaming/video/ffmpeg-renderers/fsr/repair.qrc

    SOURCES += \
        streaming/video/ffmpeg-renderers/dxva2.cpp \
        streaming/video/ffmpeg-renderers/d3d11va.cpp \
        streaming/video/ffmpeg-renderers/d3d11composition.cpp \
        streaming/video/ffmpeg-renderers/d3d11pyrowave.cpp

    HEADERS += \
        streaming/video/ffmpeg-renderers/dxva2.h \
        streaming/video/ffmpeg-renderers/d3d11va.h \
        streaming/video/ffmpeg-renderers/d3d11composition.h \
        streaming/video/ffmpeg-renderers/compositionpresentpolicy.h \
        streaming/video/ffmpeg-renderers/d3d11pyrowave.h \
        streaming/video/pyrowave/pyrowavesurfaces.h \
        streaming/video/ffmpeg-renderers/presentationclock.h \
        streaming/video/ffmpeg-renderers/dxgipresent.h \
        streaming/video/ffmpeg-renderers/dxgiwaitable.h \
        streaming/video/ffmpeg-renderers/d3d11decodecompletion.h \
        streaming/video/ffmpeg-renderers/d3d11fencewait.h \
        streaming/video/ffmpeg-renderers/d3d11presentpolicy.h
}
macx {
    message(VideoToolbox renderer selected)

    SOURCES += \
        streaming/video/ffmpeg-renderers/vt_base.mm \
        streaming/video/ffmpeg-renderers/vt_avsamplelayer.mm \
        streaming/video/ffmpeg-renderers/vt_metal.mm \
        streaming/video/ffmpeg-renderers/macdisplaytiming.mm

    HEADERS += \
        streaming/video/ffmpeg-renderers/vt.h \
        streaming/video/ffmpeg-renderers/macdisplaytiming.h
}
discord-rpc {
    message(Discord integration enabled)

    LIBS += -ldiscord-rpc
    DEFINES += HAVE_DISCORD
}
embedded {
    message(Embedded build)

    DEFINES += EMBEDDED_BUILD
}
glslow {
    message(GL slow build)

    DEFINES += GL_IS_SLOW
}
vkslow {
    message(Vulkan slow build)

    DEFINES += VULKAN_IS_SLOW
}
gpuslow {
    message(GPU slow build)

    DEFINES += GL_IS_SLOW VULKAN_IS_SLOW
}
wayland {
    linux {
        SOURCES += streaming/video/ffmpeg-renderers/gamescoperepaint.cpp \
                   streaming/video/ffmpeg-renderers/protocols/gamescope-private-protocol.c
        HEADERS += streaming/video/ffmpeg-renderers/gamescoperepaint.h \
                   streaming/video/ffmpeg-renderers/protocols/gamescope-private-client-protocol.h
    }
    message(Wayland extensions enabled)

    DEFINES += HAS_WAYLAND
    SOURCES += streaming/video/ffmpeg-renderers/waylandfeedback/wayland.cpp \
               streaming/video/ffmpeg-renderers/protocols/presentation-time-protocol.c
    HEADERS += streaming/video/ffmpeg-renderers/waylandfeedback/wayland.h
}
# Keeps KWin able to scan a fullscreen stream out directly. It loads
# libwayland-client at runtime and reads KMS state with ioctls, so it is also
# built where Wayland and libdrm linking are disabled (the AppImage).
linux:!disable-kwin-scanout-guard:packagesExist(wayland-client) {
    message(KWin scanout guard enabled)

    DEFINES += HAVE_KWIN_SCANOUT_GUARD
    SOURCES += streaming/kwinscanoutguard.cpp \
               streaming/video/ffmpeg-renderers/protocols/kde-output-device-v2-protocol.c \
               streaming/video/ffmpeg-renderers/protocols/kde-output-management-v2-protocol.c
    HEADERS += streaming/kwinscanoutguard.h \
               streaming/video/ffmpeg-renderers/protocols/kde-output-device-v2-client-protocol.h \
               streaming/video/ffmpeg-renderers/protocols/kde-output-management-v2-client-protocol.h
    QMAKE_CFLAGS += $$system(pkg-config --cflags wayland-client)
    QMAKE_CXXFLAGS += $$system(pkg-config --cflags wayland-client)
    LIBS += -ldl
    qtHaveModule(dbus) {
        QT += dbus
        DEFINES += HAVE_QTDBUS
    }
}
!disable-h264bitstream {
    DEFINES += HAVE_H264BITSTREAM
}

# PyroWave decoding runs on Vulkan. Windows shares D3D11 surfaces; Linux
# presents the decoded planes through libplacebo. macOS exports MoltenVK images
# as Metal textures so decoding and presentation share the same GPU planes.
win32:!winrt:contains(QT_ARCH, x86_64):!disable-pyrowave {
    message(PyroWave decoder enabled)
    CONFIG += pyrowave
}
linux:contains(QT_ARCH, x86_64):!disable-pyrowave:contains(CONFIG, libplacebo) {
    message(PyroWave decoder enabled)
    CONFIG += pyrowave
}
macx:!disable-prebuilts:!disable-pyrowave {
    message(PyroWave decoder enabled via MoltenVK and Metal)
    CONFIG += pyrowave
}
pyrowave {
    include($$PWD/../pyrowave/compression/compression.pri)
    DEFINES += HAVE_PYROWAVE

    SOURCES += \
        streaming/video/pyrowave/pyrowavedecoder.cpp \
        streaming/video/pyrowave/pyrowaveframing.cpp
    HEADERS += \
        streaming/video/pyrowave/pyrowavedecoder.h \
        streaming/video/pyrowave/pyrowaveframing.h \
        streaming/video/pyrowave/pyrowavesurfaces.h
    linux {
        SOURCES += streaming/video/ffmpeg-renderers/fsr/vulkanrepair.cpp
        HEADERS += streaming/video/ffmpeg-renderers/fsr/vulkanrepair.h
        RESOURCES += streaming/video/ffmpeg-renderers/fsr/vulkan.qrc
        SOURCES += streaming/video/pyrowave/pyrowaveplacebo.cpp
        HEADERS += streaming/video/pyrowave/pyrowaveplacebo.h
    }
    macx {
        SOURCES += streaming/video/pyrowave/pyrowavemetal.mm \
                   streaming/video/pyrowave/pyrowavemetalcalibrator.mm
        HEADERS += streaming/video/pyrowave/pyrowavemetal.h \
                   streaming/video/pyrowave/pyrowavemetalcalibrator.h
    }

    # Only pyrowave.h is included from the vendored tree
    INCLUDEPATH += $$PWD/../pyrowave/pyrowave

    win32:CONFIG(release, debug|release): LIBS += -L$$OUT_PWD/../pyrowave/release/ -lpyrowave
    else:win32:CONFIG(debug, debug|release): LIBS += -L$$OUT_PWD/../pyrowave/debug/ -lpyrowave
    else:unix: LIBS += -L$$OUT_PWD/../pyrowave/ -lpyrowave
    win32: LIBS += -luser32
}

RESOURCES += \
    resources.qrc \
    qml.qrc

TRANSLATIONS += \
    languages/qml_zh_CN.ts \
    languages/qml_de.ts \
    languages/qml_fr.ts \
    languages/qml_nb_NO.ts \
    languages/qml_ru.ts \
    languages/qml_es.ts \
    languages/qml_ja.ts \
    languages/qml_vi.ts \
    languages/qml_th.ts \
    languages/qml_ko.ts \
    languages/qml_hu.ts \
    languages/qml_nl.ts \
    languages/qml_sv.ts \
    languages/qml_tr.ts \
    languages/qml_uk.ts \
    languages/qml_zh_TW.ts \
    languages/qml_el.ts \
    languages/qml_hi.ts \
    languages/qml_it.ts \
    languages/qml_pt.ts \
    languages/qml_pt_BR.ts \
    languages/qml_pl.ts \
    languages/qml_cs.ts \
    languages/qml_he.ts \
    languages/qml_ckb.ts \
    languages/qml_lt.ts \
    languages/qml_et.ts \
    languages/qml_bg.ts \
    languages/qml_eo.ts \
    languages/qml_ta.ts

# Additional import path used to resolve QML modules in Qt Creator's code model
QML_IMPORT_PATH =

# Additional import path used to resolve QML modules just for Qt Quick Designer
QML_DESIGNER_IMPORT_PATH =

win32:CONFIG(release, debug|release): LIBS += -L$$OUT_PWD/../moonlight-common-c/release/ -lmoonlight-common-c
else:win32:CONFIG(debug, debug|release): LIBS += -L$$OUT_PWD/../moonlight-common-c/debug/ -lmoonlight-common-c
else:unix: LIBS += -L$$OUT_PWD/../moonlight-common-c/ -lmoonlight-common-c

INCLUDEPATH += $$PWD/../moonlight-common-c/moonlight-common-c/src
DEPENDPATH += $$PWD/../moonlight-common-c/moonlight-common-c/src

win32:CONFIG(release, debug|release): LIBS += -L$$OUT_PWD/../qmdnsengine/release/ -lqmdnsengine
else:win32:CONFIG(debug, debug|release): LIBS += -L$$OUT_PWD/../qmdnsengine/debug/ -lqmdnsengine
else:unix: LIBS += -L$$OUT_PWD/../qmdnsengine/ -lqmdnsengine

INCLUDEPATH += $$PWD/../qmdnsengine/qmdnsengine/src/include $$PWD/../qmdnsengine
DEPENDPATH += $$PWD/../qmdnsengine/qmdnsengine/src/include $$PWD/../qmdnsengine

win32:CONFIG(release, debug|release): LIBS += -L$$OUT_PWD/../h264bitstream/release/ -lh264bitstream
else:win32:CONFIG(debug, debug|release): LIBS += -L$$OUT_PWD/../h264bitstream/debug/ -lh264bitstream
else:unix: LIBS += -L$$OUT_PWD/../h264bitstream/ -lh264bitstream

INCLUDEPATH += $$PWD/../h264bitstream/h264bitstream
DEPENDPATH += $$PWD/../h264bitstream/h264bitstream

!winrt {
    win32:CONFIG(release, debug|release): LIBS += -L$$OUT_PWD/../AntiHooking/release/ -lAntiHooking
    else:win32:CONFIG(debug, debug|release): LIBS += -L$$OUT_PWD/../AntiHooking/debug/ -lAntiHooking

    INCLUDEPATH += $$PWD/../AntiHooking
    DEPENDPATH += $$PWD/../AntiHooking
}

unix:!macx: {
    isEmpty(PREFIX) {
        PREFIX = /usr/local
    }
    isEmpty(BINDIR) {
        BINDIR = bin
    }
    isEmpty(DATADIR) {
        DATADIR = share
    }

    target.path = $$PREFIX/$$BINDIR/

    desktop.files = deploy/linux/com.moonlight_stream.Moonlight.desktop
    desktop.path = $$PREFIX/$$DATADIR/applications/

    icons.files = res/moonlight.svg
    icons.path = $$PREFIX/$$DATADIR/icons/hicolor/scalable/apps/

    appstream.files = deploy/linux/com.moonlight_stream.Moonlight.appdata.xml
    appstream.path = $$PREFIX/$$DATADIR/metainfo/

    INSTALLS += target desktop icons appstream
}
win32 {
    RC_ICONS = moonlight.ico
    QMAKE_TARGET_COMPANY = Moonlight Game Streaming Project
    QMAKE_TARGET_DESCRIPTION = Moonlight Game Streaming Client
    QMAKE_TARGET_PRODUCT = Moonlight

    CONFIG -= embed_manifest_exe
    QMAKE_LFLAGS += /MANIFEST:embed /MANIFESTINPUT:$${PWD}/Moonlight.exe.manifest
}
macx {
    # Create Info.plist in object dir with the correct version string
    system(cp $$PWD/Info.plist $$OUT_PWD/Info.plist)
    system(sed -i -e 's/VERSION/$$BASE_VERSION/g' $$OUT_PWD/Info.plist)

    QMAKE_INFO_PLIST = $$OUT_PWD/Info.plist

    APP_BUNDLE_RESOURCES.files = moonlight.icns
    APP_BUNDLE_RESOURCES.path = Contents/Resources

    APP_BUNDLE_PLIST.files = $$OUT_PWD/Info.plist
    APP_BUNDLE_PLIST.path = Contents

    QMAKE_BUNDLE_DATA += APP_BUNDLE_RESOURCES APP_BUNDLE_PLIST

    !disable-prebuilts {
        APP_BUNDLE_FRAMEWORKS.files = $$files(../libs/mac/Frameworks/*.framework, true) $$files(../libs/mac/lib/*.dylib, true)
        APP_BUNDLE_FRAMEWORKS.path = Contents/Frameworks

        QMAKE_BUNDLE_DATA += APP_BUNDLE_FRAMEWORKS

        QMAKE_RPATHDIR += @executable_path/../Frameworks
    }
}

# Displayed version stays CI_VERSION (e.g. 6.2.0-daily.183). Windows PE/MSI
# ProductVersion can only use three numeric fields and must increase past
# stock Moonlight 6.1.0, so VRR builds map 6.1.0-vrrN to 6.2.N and
# 6.1.0-vrrN.P to 6.2.(N*10+P).
# Both 6.1.0-daily.B and 6.2.0-daily.B retain Windows 6.2.B; never reset B.
VERSION = "$$BASE_VERSION"
PE_VERSION = $$(MOONLIGHT_PE_VERSION)
!isEmpty(PE_VERSION) {
    VERSION = "$$PE_VERSION"
}
DEFINES += VERSION_STR=\\\"$$MOONLIGHT_VERSION\\\"

SOURCES += $$PWD/streaming/video/ffmpeg-renderers/pacer/vrr/profile.cpp

# Compact presentation-only stats formatter.
HEADERS += streaming/video/performancestats.h

linux {
    SOURCES += streaming/gr10recovery.cpp
    HEADERS += streaming/gr10recovery.h
}
