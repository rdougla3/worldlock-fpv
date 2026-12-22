add_library(ar_fpv_occlusion_depth
  live_depth_occlusion_provider.cpp
)
target_include_directories(ar_fpv_occlusion_depth PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_occlusion_depth PUBLIC ar_fpv_interfaces)
