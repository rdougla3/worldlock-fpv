add_library(ar_fpv_transport_sei
  udp_link_emulator.cpp
  $<$<AND:$<BOOL:${AR_FPV_ENABLE_VULKAN}>,$<BOOL:${FFMPEG_FOUND}>>:in_band_sei_vulkan_transport.cpp>
)
target_include_directories(ar_fpv_transport_sei PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_transport_sei PUBLIC
  ar_fpv_interfaces
  ar_fpv_sei_codec
  ar_fpv_compositor
)
if(FFMPEG_FOUND)
  target_link_libraries(ar_fpv_transport_sei PUBLIC PkgConfig::FFMPEG)
  target_compile_definitions(ar_fpv_transport_sei PUBLIC AR_FPV_HAS_FFMPEG=1)
endif()
