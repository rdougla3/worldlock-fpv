add_executable(ar_fpv_replay_runner
  replay_runner_main.cpp
)
target_link_libraries(ar_fpv_replay_runner PRIVATE
  ar_fpv_interfaces
  ar_fpv_pose_buffer
  ar_fpv_camera_models
  ar_fpv_sei_codec
  ar_fpv_compositor
  ar_fpv_occlusion_static
  ar_fpv_presenter_window
  ar_fpv_capture_stamper
)
