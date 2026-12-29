TEMPLATE = app
TARGET = tst_vulkantiming
CONFIG -= qt app_bundle
CONFIG += console c++17
macx {
    INCLUDEPATH += $$PWD/../../pyrowave/pyrowave/Granite/third_party/khronos/vulkan-headers/include
} else {
    CONFIG += link_pkgconfig
    PKGCONFIG += vulkan
}
INCLUDEPATH += $$PWD/../../moonlight-common-c/moonlight-common-c/src
SOURCES += $$PWD/tst_vulkantiming.cpp $$PWD/../../app/streaming/video/ffmpeg-renderers/vulkantiming.cpp
