# Patches webrtc-audio-processing 2.1's meson.build so the x86 build does not define
# WEBRTC_ENABLE_AVX2. Without it the library never dispatches to its AVX2 code paths at run time;
# the robot's Atom x7-Z8750 has no AVX at all. The *_avx2.cc files are still compiled (with
# -mavx2) into a private archive, but nothing calls them.
#
#   cmake -DMESON_BUILD=<source>/meson.build -P drop-avx2-dispatch.cmake
#
# Fails if the line is missing, so a new upstream version cannot silently skip the patch.
if(NOT MESON_BUILD)
  message(FATAL_ERROR "set MESON_BUILD to webrtc-audio-processing's top-level meson.build")
endif()
file(READ "${MESON_BUILD}" text)
set(line "  arch_cflags += ['-DWEBRTC_ENABLE_AVX2']")
string(FIND "${text}" "${line}" at)
if(at EQUAL -1)
  string(FIND "${text}" "# loomo: no AVX2 dispatch" done)
  if(done EQUAL -1)
    message(FATAL_ERROR "${MESON_BUILD}: the WEBRTC_ENABLE_AVX2 line is not there; check the patch")
  endif()
  return()
endif()
string(REPLACE "${line}" "  # loomo: no AVX2 dispatch (the target CPU has no AVX)" text "${text}")
file(WRITE "${MESON_BUILD}" "${text}")
message(STATUS "patched ${MESON_BUILD}: WEBRTC_ENABLE_AVX2 dropped")
