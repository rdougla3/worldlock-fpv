add_library(ar_fpv_capture_stamper
  capture_stamper.cpp
  $<$<BOOL:${FFMPEG_FOUND}>:nvenc_hevc_encoder.cpp>
)
target_include_directories(ar_fpv_capture_stamper PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_capture_stamper PUBLIC
  ar_fpv_interfaces
  ar_fpv_sei_codec
)
if(FFMPEG_FOUND)
  target_link_libraries(ar_fpv_capture_stamper PUBLIC PkgConfig::FFMPEG)
  target_compile_definitions(ar_fpv_capture_stamper PUBLIC AR_FPV_HAS_FFMPEG=1)
endif()
