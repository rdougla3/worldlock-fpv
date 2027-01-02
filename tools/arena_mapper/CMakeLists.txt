find_package(nlohmann_json QUIET)
find_package(Threads REQUIRED)

if(nlohmann_json_FOUND)
  add_library(ar_fpv_arena_mapper_lib
    geofence_planner.cpp
    rtk_fisheye_sfm.cpp
    mesh_reconstructor_decimator.cpp
    compound_arena_simulator.cpp
    scout_and_avoidance.cpp
    mesh_accuracy_evaluator.cpp
  )
  target_include_directories(ar_fpv_arena_mapper_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
  )
  target_link_libraries(ar_fpv_arena_mapper_lib PUBLIC
    ar_fpv_interfaces
    ar_fpv_camera_models
    ar_fpv_occlusion_static
    nlohmann_json::nlohmann_json
    Threads::Threads
  )

  add_executable(ar_fpv_arena_mapper
    arena_mapper_main.cpp
  )
  target_link_libraries(ar_fpv_arena_mapper PRIVATE
    ar_fpv_arena_mapper_lib
  )

  add_executable(ar_fpv_mesh_evaluator
    mesh_evaluator_main.cpp
  )
  target_link_libraries(ar_fpv_mesh_evaluator PRIVATE
    ar_fpv_arena_mapper_lib
  )

  add_executable(ar_fpv_mapping_counterfactual_bench
    mapping_counterfactual_bench.cpp
  )
  target_link_libraries(ar_fpv_mapping_counterfactual_bench PRIVATE
    ar_fpv_arena_mapper_lib
  )
endif()
