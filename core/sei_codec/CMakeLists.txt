add_library(ar_fpv_sei_codec
  sei_codec.cpp
)
target_include_directories(ar_fpv_sei_codec PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_sei_codec PUBLIC ar_fpv_interfaces)
