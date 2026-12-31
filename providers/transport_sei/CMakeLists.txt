set(AR_FPV_TRANSPORT_SOURCES
  udp_link_emulator.cpp
)

set(AR_FPV_HAS_FFMPEG_LIBS FALSE)
if(FFMPEG_FOUND)
  set(AR_FPV_HAS_FFMPEG_LIBS TRUE)
else()
  find_path(AR_FPV_AVCODEC_INCLUDE_DIR NAMES libavcodec/avcodec.h)
  find_library(AR_FPV_AVCODEC_LIBRARY NAMES avcodec)
  find_library(AR_FPV_AVUTIL_LIBRARY NAMES avutil)
  if(AR_FPV_AVCODEC_INCLUDE_DIR AND AR_FPV_AVCODEC_LIBRARY AND AR_FPV_AVUTIL_LIBRARY)
    set(AR_FPV_HAS_FFMPEG_LIBS TRUE)
  endif()
endif()

if(AR_FPV_ENABLE_VULKAN AND AR_FPV_HAS_FFMPEG_LIBS)
  list(APPEND AR_FPV_TRANSPORT_SOURCES in_band_sei_vulkan_transport.cpp)
endif()

if(APPLE AND AR_FPV_ENABLE_VULKAN)
  enable_language(OBJCXX)
  set_source_files_properties(in_band_sei_videotoolbox_transport.mm PROPERTIES
    COMPILE_OPTIONS "-fobjc-arc"
  )
  list(APPEND AR_FPV_TRANSPORT_SOURCES in_band_sei_videotoolbox_transport.mm)
endif()

add_library(ar_fpv_transport_sei ${AR_FPV_TRANSPORT_SOURCES})

target_include_directories(ar_fpv_transport_sei PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_transport_sei PUBLIC
  ar_fpv_interfaces
  ar_fpv_sei_codec
  ar_fpv_compositor
)

if(WIN32)
  target_link_libraries(ar_fpv_transport_sei PUBLIC ws2_32)
endif()

if(AR_FPV_HAS_FFMPEG_LIBS)
  target_compile_definitions(ar_fpv_transport_sei PUBLIC AR_FPV_HAS_FFMPEG=1)
  if(FFMPEG_FOUND)
    target_link_libraries(ar_fpv_transport_sei PUBLIC PkgConfig::FFMPEG)
  else()
    target_include_directories(ar_fpv_transport_sei PUBLIC ${AR_FPV_AVCODEC_INCLUDE_DIR})
    target_link_libraries(ar_fpv_transport_sei PUBLIC
      ${AR_FPV_AVCODEC_LIBRARY}
      ${AR_FPV_AVUTIL_LIBRARY}
    )
  endif()
endif()

if(APPLE AND AR_FPV_ENABLE_VULKAN)
  target_compile_definitions(ar_fpv_transport_sei PUBLIC AR_FPV_HAS_VIDEOTOOLBOX=1)
  target_link_libraries(ar_fpv_transport_sei PUBLIC
    "-framework VideoToolbox"
    "-framework CoreMedia"
    "-framework CoreVideo"
    "-framework Metal"
    "-framework IOSurface"
    "-framework Foundation"
  )
endif()
