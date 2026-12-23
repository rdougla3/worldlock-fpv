find_package(nlohmann_json QUIET)

if(nlohmann_json_FOUND)
  add_library(ar_fpv_perf_analyzer_lib
    perf_analyzer.cpp
  )
  target_include_directories(ar_fpv_perf_analyzer_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
  )
  target_link_libraries(ar_fpv_perf_analyzer_lib PUBLIC
    ar_fpv_interfaces
    ar_fpv_camera_models
    ar_fpv_sitl_grader_lib
    nlohmann_json::nlohmann_json
  )

  add_executable(ar_fpv_perf_analyzer
    perf_analyzer_main.cpp
  )
  target_link_libraries(ar_fpv_perf_analyzer PRIVATE
    ar_fpv_perf_analyzer_lib
  )
endif()
