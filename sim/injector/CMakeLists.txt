add_library(ar_fpv_sensor_injector
  no_cheat_sensor_injector.cpp
)
target_include_directories(ar_fpv_sensor_injector PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_sensor_injector PUBLIC
  ar_fpv_interfaces
  ar_fpv_pose_buffer
)
