# libloomo_aec.so: WebRTC's acoustic echo canceller (AEC3) for the microphone array, behind a small
# JNI wrapper (echo_canceller_jni.cc, used by com.autom8ed.lr2.audio.EchoCanceller).
#
# The canceller comes from webrtc-audio-processing 2.1 (BSD-3-Clause), the PulseAudio project's
# standalone build of WebRTC's audio processing module. It is downloaded as the release tarball,
# checked against its SHA-256, and built with meson for Android x86_64 as static libraries (abseil
# comes in through the tarball's meson wrap, which pins its own SHA-256s). The result is linked into
# one shared library with the NDK's static libc++; nothing of it is exported but the JNI functions.
#
# CPU: the Loomo's Atom x7-Z8750 has SSE4.2 and POPCNT but no AVX, so the library is built with
# -mno-avx -mno-avx2, and its AVX2 run-time dispatch is patched out (webrtc-apm/drop-avx2-dispatch.cmake).
#
# Needs meson (>= 0.63) and ninja on PATH: `pip install meson ninja`.
cmake_minimum_required(VERSION 3.22.1)
project(loomo_aec C CXX)

include(ExternalProject)

if(NOT ANDROID_ABI STREQUAL "x86_64")
  message(FATAL_ERROR "libloomo_aec is built for x86_64 only (the Loomo), not ${ANDROID_ABI}; "
    "set externalNativeBuild.cmake.abiFilters to x86_64")
endif()

find_program(MESON_EXECUTABLE meson)
find_program(NINJA_EXECUTABLE ninja)
if(NOT MESON_EXECUTABLE OR NOT NINJA_EXECUTABLE)
  message(FATAL_ERROR "building webrtc-audio-processing needs meson and ninja on PATH "
    "(pip install meson ninja); found meson='${MESON_EXECUTABLE}' ninja='${NINJA_EXECUTABLE}'")
endif()

set(APM_VERSION 2.1)
set(APM_URL "https://freedesktop.org/software/pulseaudio/webrtc-audio-processing/webrtc-audio-processing-${APM_VERSION}.tar.xz")
set(APM_SHA256 ae9302824b2038d394f10213cab05312c564a038434269f11dbf68f511f9f9fe)
# The abseil version in the tarball's subprojects/abseil-cpp.wrap.
set(APM_ABSEIL_DIR abseil-cpp-20240722.0)

set(APM_PREFIX "${CMAKE_CURRENT_BINARY_DIR}/webrtc-apm")
set(APM_SRC "${APM_PREFIX}/webrtc-audio-processing")
set(APM_BUILD "${APM_PREFIX}/build")
set(APM_LIB "${APM_BUILD}/webrtc/modules/audio_processing/libwebrtc-audio-processing-2.a")

# The flags the robot's CPU was measured with (2026-12-19): x86-64 with SSE4.2 and POPCNT, no AVX.
set(APM_CFLAGS "'-march=x86-64', '-msse4.2', '-mpopcnt', '-mno-avx', '-mno-avx2', '-O2', '-ffunction-sections', '-fdata-sections'")
set(APM_TARGET "--target=x86_64-linux-android${ANDROID_PLATFORM_LEVEL}")
set(APM_CROSS "${APM_PREFIX}/android-x86_64.cross")
file(WRITE "${APM_CROSS}" "\
[binaries]
c = ['${ANDROID_TOOLCHAIN_ROOT}/bin/clang', '${APM_TARGET}']
cpp = ['${ANDROID_TOOLCHAIN_ROOT}/bin/clang++', '${APM_TARGET}']
ar = '${ANDROID_TOOLCHAIN_ROOT}/bin/llvm-ar'
strip = '${ANDROID_TOOLCHAIN_ROOT}/bin/llvm-strip'
ranlib = '${ANDROID_TOOLCHAIN_ROOT}/bin/llvm-ranlib'

[built-in options]
c_args = [${APM_CFLAGS}]
cpp_args = [${APM_CFLAGS}]

[host_machine]
system = 'android'
cpu_family = 'x86_64'
cpu = 'x86_64'
endian = 'little'
")

ExternalProject_Add(webrtc_apm
  PREFIX "${APM_PREFIX}"
  SOURCE_DIR "${APM_SRC}"
  BINARY_DIR "${APM_BUILD}"
  URL "${APM_URL}"
  URL_HASH SHA256=${APM_SHA256}
  PATCH_COMMAND "${CMAKE_COMMAND}" "-DMESON_BUILD=${APM_SRC}/meson.build"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/webrtc-apm/drop-avx2-dispatch.cmake"
  CONFIGURE_COMMAND "${MESON_EXECUTABLE}" setup "${APM_BUILD}" "${APM_SRC}"
    --cross-file "${APM_CROSS}"
    --buildtype=release
    -Ddefault_library=static
    -Db_staticpic=true
    -Dabseil-cpp:default_library=static
  # The library only: it bundles its internal archives and abseil (not the examples).
  BUILD_COMMAND "${NINJA_EXECUTABLE}" -C "${APM_BUILD}" webrtc/modules/audio_processing/libwebrtc-audio-processing-2.a
  INSTALL_COMMAND ""
  BUILD_BYPRODUCTS "${APM_LIB}"
)

add_library(webrtc_apm_static STATIC IMPORTED)
set_target_properties(webrtc_apm_static PROPERTIES IMPORTED_LOCATION "${APM_LIB}")
add_dependencies(webrtc_apm_static webrtc_apm)

add_library(loomo_aec SHARED echo_canceller_jni.cc)
set_target_properties(loomo_aec PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
add_dependencies(loomo_aec webrtc_apm)
# The same defines the library was compiled with on Android (its pkg-config file and meson.build).
target_compile_definitions(loomo_aec PRIVATE WEBRTC_POSIX WEBRTC_LINUX WEBRTC_ANDROID WEBRTC_LIBRARY_IMPL)
target_compile_options(loomo_aec PRIVATE -march=x86-64 -msse4.2 -mpopcnt -mno-avx -mno-avx2
  -fvisibility=hidden -fvisibility-inlines-hidden -Wall -Wextra)
# SYSTEM: their own warnings are not ours.
target_include_directories(loomo_aec SYSTEM PRIVATE
  "${APM_SRC}/webrtc"
  "${APM_SRC}/subprojects/${APM_ABSEIL_DIR}"
)
target_link_libraries(loomo_aec PRIVATE webrtc_apm_static log)
# Export nothing from the static libraries, and drop what the wrapper does not reach.
target_link_options(loomo_aec PRIVATE -Wl,--exclude-libs,ALL -Wl,--gc-sections)
