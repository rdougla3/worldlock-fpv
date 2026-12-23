add_library(ar_fpv_elrs_controller
  elrs_hid_controller.cpp
)
target_include_directories(ar_fpv_elrs_controller PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_elrs_controller PUBLIC
  ar_fpv_interfaces
)
