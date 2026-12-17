# Builds wifi-sdr's receive core (wsdrcore) and devourer as static libraries and installs them with the headers a
# C++ program that includes receiver.h needs, and a pkg-config file (wsdr.pc) with the flags it must use.
# Used by nix/wsdr.nix: WIFI_SDR_DIR and DEVOURER_DIR are the patched sources, MIPS_* the mipsel binutils.
cmake_minimum_required(VERSION 3.21)
project(wsdr_nix C CXX)

# wifi-sdr as a subproject: only its libraries (wsdrcore, iqdsp), none of its tools, tests or Soapy module.
# Its CMakeLists forces the 8822B / 8822C / 8822E dies on in devourer and the others off.
add_subdirectory(${WIFI_SDR_DIR} wifi-sdr)

include(GNUInstallDirs)
install(TARGETS wsdrcore devourer ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})

set(inc ${CMAKE_INSTALL_INCLUDEDIR}/wsdr)
set(full_inc ${CMAKE_INSTALL_FULL_INCLUDEDIR}/wsdr)
# wifi-sdr's headers (receiver.h, session.h, usbmode.h, stream88xx.h, ...) and the generated on-chip programs
install(DIRECTORY ${WIFI_SDR_DIR}/src/ DESTINATION ${inc}/wifi-sdr FILES_MATCHING PATTERN "*.h"
        PATTERN "mt76sdr" EXCLUDE PATTERN "soapy" EXCLUDE)
install(DIRECTORY ${CMAKE_BINARY_DIR}/wifi-sdr/fw/ DESTINATION ${inc}/fw FILES_MATCHING PATTERN "*.h")
# devourer's library headers (session.h reaches DeviceSession.h in examples/common, and IRadio.h, logger.h, ...
# in src/) and the HAL headers its include path has
install(DIRECTORY ${DEVOURER_DIR}/src/ DESTINATION ${inc}/devourer/src FILES_MATCHING PATTERN "*.h")
install(DIRECTORY ${DEVOURER_DIR}/examples/common/ DESTINATION ${inc}/devourer/examples/common
        FILES_MATCHING PATTERN "*.h")

# The flags a consumer compiles with. The DEVOURER_HAVE_* defines are devourer's PUBLIC compile definitions (they
# change what its headers declare); NDEBUG because logger.h is header-only and takes its compile-time log floor from
# it, and this build is Release.
# Only static archives here, so Libs (not Libs.private) has what they need, and `pkg-config --libs wsdr` is the whole
# link line: --static would also pull libusb's own private -ludev, though libusb is linked as a shared library.
set(defs "$<TARGET_PROPERTY:wsdrcore,INTERFACE_COMPILE_DEFINITIONS>")
set(cflags "-std=c++20 -DNDEBUG $<$<BOOL:${defs}>:-D$<JOIN:${defs}, -D>>")
foreach(d wifi-sdr fw devourer/src devourer/examples/common)
  string(APPEND cflags " -I\${includedir}/${d}")
endforeach()
file(GENERATE OUTPUT ${CMAKE_BINARY_DIR}/wsdr.pc CONTENT "prefix=${CMAKE_INSTALL_PREFIX}
libdir=${CMAKE_INSTALL_FULL_LIBDIR}
includedir=${full_inc}

Name: wsdr
Description: wifi-sdr receive core (wsdrcore) with devourer, static
Version: 0
Requires: libusb-1.0
Cflags: ${cflags}
Libs: -L\${libdir} -lwsdrcore -ldevourer -lstdc++ -lpthread
")
install(FILES ${CMAKE_BINARY_DIR}/wsdr.pc DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)
