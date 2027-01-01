if(AR_FPV_ENABLE_VULKAN)
  find_package(ZLIB QUIET)
  add_executable(ar_fpv_visual_showcase
    showcase_environment.cpp
    visual_showcase_main.cpp
  )
  target_link_libraries(ar_fpv_visual_showcase PRIVATE
    ar_fpv_visual_design
    ar_fpv_compositor
    ar_fpv_peer_tracker
    ar_fpv_pose_buffer
    ar_fpv_camera_models
    ar_fpv_occlusion_static
    ar_fpv_presenter_window
    ar_fpv_interfaces
  )
  if(ZLIB_FOUND)
    target_link_libraries(ar_fpv_visual_showcase PRIVATE ZLIB::ZLIB)
    target_compile_definitions(ar_fpv_visual_showcase PRIVATE AR_FPV_HAS_ZLIB=1)
  endif()
endif()
