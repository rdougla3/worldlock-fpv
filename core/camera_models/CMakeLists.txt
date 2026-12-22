add_library(ar_fpv_camera_models
  kannala_brandt.cpp
)
target_include_directories(ar_fpv_camera_models PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_camera_models PUBLIC ar_fpv_interfaces)
