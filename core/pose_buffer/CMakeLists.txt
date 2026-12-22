add_library(ar_fpv_pose_buffer
  pose_ring_buffer.cpp
)
target_include_directories(ar_fpv_pose_buffer PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_pose_buffer PUBLIC ar_fpv_interfaces)
