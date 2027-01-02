add_executable(test_sei_codec test_sei_codec.cpp)
target_link_libraries(test_sei_codec PRIVATE ar_fpv_sei_codec ar_fpv_interfaces)
add_test(NAME test_sei_codec COMMAND test_sei_codec)

add_executable(test_camera_and_pyramid test_camera_and_pyramid.cpp)
target_link_libraries(test_camera_and_pyramid PRIVATE
  ar_fpv_camera_models
  ar_fpv_occlusion_static
  ar_fpv_pad_calibrator
  ar_fpv_interfaces
)
add_test(NAME test_camera_and_pyramid COMMAND test_camera_and_pyramid)

add_executable(test_pose_spline test_pose_spline.cpp)
target_link_libraries(test_pose_spline PRIVATE
  ar_fpv_pose_buffer
  ar_fpv_compositor
  ar_fpv_interfaces
)
add_test(NAME test_pose_spline COMMAND test_pose_spline)

if(NOT AR_FPV_GSS_RELEASE_ONLY)
  add_test(NAME milestone1_replay_benchmark COMMAND ar_fpv_replay_runner)
endif()

if(AR_FPV_ENABLE_VULKAN)
  add_executable(test_vulkan_multiview_gpu test_vulkan_multiview_gpu.cpp)
  target_link_libraries(test_vulkan_multiview_gpu PRIVATE
    ar_fpv_compositor
    ar_fpv_camera_models
    ar_fpv_presenter_drm
    ar_fpv_presenter_window
    ar_fpv_interfaces
  )
  add_test(NAME test_vulkan_multiview_gpu COMMAND test_vulkan_multiview_gpu)

  add_executable(test_peer_drone_roi_and_trails test_peer_drone_roi_and_trails.cpp)
  target_link_libraries(test_peer_drone_roi_and_trails PRIVATE
    ar_fpv_peer_tracker
    ar_fpv_compositor
    ar_fpv_pose_buffer
    ar_fpv_camera_models
    ar_fpv_interfaces
  )
  add_test(NAME test_peer_drone_roi_and_trails COMMAND test_peer_drone_roi_and_trails)

  add_executable(test_visual_design_system test_visual_design_system.cpp)
  target_link_libraries(test_visual_design_system PRIVATE
    ar_fpv_visual_design
    ar_fpv_peer_tracker
    ar_fpv_compositor
    ar_fpv_pose_buffer
    ar_fpv_camera_models
    ar_fpv_interfaces
  )
  add_test(NAME test_visual_design_system COMMAND test_visual_design_system)

  if(NOT AR_FPV_GSS_RELEASE_ONLY AND FFMPEG_FOUND)
    add_executable(test_milestone2_nvenc_vulkan_loopback test_milestone2_nvenc_vulkan_loopback.cpp)
    target_link_libraries(test_milestone2_nvenc_vulkan_loopback PRIVATE
      ar_fpv_interfaces
      ar_fpv_pose_buffer
      ar_fpv_camera_models
      ar_fpv_sei_codec
      ar_fpv_compositor
      ar_fpv_capture_stamper
      ar_fpv_transport_sei
    )
    add_test(NAME test_milestone2_nvenc_vulkan_loopback COMMAND test_milestone2_nvenc_vulkan_loopback)
    add_test(NAME milestone2_loopback_720p120 COMMAND ar_fpv_loopback_profiler)

    add_executable(test_milestone3_pad_and_injector test_milestone3_pad_and_injector.cpp)
    target_compile_definitions(test_milestone3_pad_and_injector PRIVATE
      AR_FPV_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(test_milestone3_pad_and_injector PRIVATE
      ar_fpv_interfaces
      ar_fpv_camera_models
      ar_fpv_pose_buffer
      ar_fpv_occlusion_static
      ar_fpv_pad_calibrator
      ar_fpv_sensor_injector
      PkgConfig::FFMPEG
    )
    add_test(NAME test_milestone3_pad_and_injector COMMAND test_milestone3_pad_and_injector)
  endif()

  if(NOT AR_FPV_GSS_RELEASE_ONLY)
    add_executable(test_milestone4_drm_elrs_and_tiers test_milestone4_drm_elrs_and_tiers.cpp)
    target_link_libraries(test_milestone4_drm_elrs_and_tiers PRIVATE
      ar_fpv_interfaces
      ar_fpv_camera_models
      ar_fpv_compositor
      ar_fpv_presenter_drm
      ar_fpv_elrs_controller
      ar_fpv_tier_benchmark
    )
    add_test(NAME test_milestone4_drm_elrs_and_tiers COMMAND test_milestone4_drm_elrs_and_tiers)
  endif()
endif()

if(TARGET ar_fpv_perf_analyzer_lib)
  add_executable(test_milestone5_perf_analyzer test_milestone5_perf_analyzer.cpp)
  target_link_libraries(test_milestone5_perf_analyzer PRIVATE
    ar_fpv_perf_analyzer_lib
    ar_fpv_interfaces
  )
  add_test(NAME test_milestone5_perf_analyzer COMMAND test_milestone5_perf_analyzer)

  if(NOT AR_FPV_GSS_RELEASE_ONLY AND AR_FPV_ENABLE_VULKAN AND FFMPEG_FOUND)
    add_executable(test_milestone5_hardening_audit_gaps test_milestone5_hardening_audit_gaps.cpp)
    target_compile_definitions(test_milestone5_hardening_audit_gaps PRIVATE
      AR_FPV_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(test_milestone5_hardening_audit_gaps PRIVATE
      ar_fpv_perf_analyzer_lib
      ar_fpv_interfaces
      ar_fpv_camera_models
      ar_fpv_pose_buffer
      ar_fpv_sei_codec
      ar_fpv_compositor
      ar_fpv_occlusion_static
      ar_fpv_pad_calibrator
      ar_fpv_sensor_injector
      PkgConfig::FFMPEG
    )
    add_test(NAME test_milestone5_hardening_audit_gaps COMMAND test_milestone5_hardening_audit_gaps)
  endif()
endif()

if(TARGET ar_fpv_arena_mapper_lib)
  add_executable(test_mapping_collision_avoidance test_mapping_collision_avoidance.cpp)
  target_link_libraries(test_mapping_collision_avoidance PRIVATE
    ar_fpv_arena_mapper_lib
    ar_fpv_camera_models
    ar_fpv_interfaces
  )
  add_test(NAME test_mapping_collision_avoidance COMMAND test_mapping_collision_avoidance)
endif()

if(TARGET ar_fpv_arena_mapper_lib AND AR_FPV_ENABLE_VULKAN)
  add_executable(test_arena_mapper test_arena_mapper.cpp)
  target_link_libraries(test_arena_mapper PRIVATE
    ar_fpv_arena_mapper_lib
    ar_fpv_compositor
    ar_fpv_occlusion_static
    ar_fpv_camera_models
    ar_fpv_interfaces
  )
  add_test(NAME test_arena_mapper COMMAND test_arena_mapper)
endif()

if(TARGET ar_fpv_gsd_lib)
  add_executable(test_groundstation_daemon test_groundstation_daemon.cpp)
  target_link_libraries(test_groundstation_daemon PRIVATE
    ar_fpv_gsd_lib
  )
  add_test(NAME test_groundstation_daemon COMMAND test_groundstation_daemon)
endif()
