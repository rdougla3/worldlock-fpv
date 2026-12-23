if(AR_FPV_ENABLE_VULKAN AND FFMPEG_FOUND)
  add_executable(ar_fpv_loopback_profiler
    loopback_profiler_main.cpp
  )
  target_link_libraries(ar_fpv_loopback_profiler PRIVATE
    ar_fpv_interfaces
    ar_fpv_pose_buffer
    ar_fpv_camera_models
    ar_fpv_sei_codec
    ar_fpv_compositor
    ar_fpv_occlusion_static
    ar_fpv_presenter_window
    ar_fpv_presenter_drm
    ar_fpv_capture_stamper
    ar_fpv_transport_sei
  )
endif()
