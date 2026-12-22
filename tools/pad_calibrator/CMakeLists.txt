add_library(ar_fpv_pad_calibrator
  pad_calibrator.cpp
)
target_include_directories(ar_fpv_pad_calibrator PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_pad_calibrator PUBLIC ar_fpv_interfaces)
