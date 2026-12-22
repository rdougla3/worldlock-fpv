find_package(nlohmann_json REQUIRED)

add_library(ar_fpv_sitl_grader_lib
  sitl_acro_grader.cpp
)
target_include_directories(ar_fpv_sitl_grader_lib PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_sitl_grader_lib PUBLIC
  ar_fpv_interfaces
  ar_fpv_camera_models
  nlohmann_json::nlohmann_json
)

add_executable(ar_fpv_sitl_grader
  sitl_grader_main.cpp
)
target_link_libraries(ar_fpv_sitl_grader PRIVATE
  ar_fpv_sitl_grader_lib
)
