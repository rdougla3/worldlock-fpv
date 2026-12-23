add_library(ar_fpv_tier_benchmark
  tier_b1_b2_benchmark.cpp
)
target_include_directories(ar_fpv_tier_benchmark PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_tier_benchmark PUBLIC
  ar_fpv_interfaces
  ar_fpv_camera_models
  ar_fpv_pose_buffer
  ar_fpv_sensor_injector
)

add_executable(ar_fpv_tier_b1_b2_benchmark
  tier_b1_b2_benchmark_main.cpp
)
target_link_libraries(ar_fpv_tier_b1_b2_benchmark PRIVATE
  ar_fpv_tier_benchmark
)
