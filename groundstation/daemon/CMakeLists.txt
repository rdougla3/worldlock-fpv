find_package(SQLite3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

add_library(ar_fpv_gsd_lib
  db/groundstation_store.cpp
  blackbox/blackbox_recorder.cpp
  hardware/mast_bridge_receiver.cpp
  hardware/station_setup_probe.cpp
  fleet/crsf_bind_codec.cpp
  fleet/fleet_and_pilot_manager.cpp
  mapping/tile_cache_service.cpp
  mapping/scan_orchestrator.cpp
  scenario/scenario_game_modes.cpp
  race/race_timing_engine.cpp
  compositor/compositor_session_pool.cpp
  ipc/local_api_server.cpp
)

target_include_directories(ar_fpv_gsd_lib PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)

if(AR_FPV_PORTABLE_RELEASE)
  target_compile_definitions(ar_fpv_gsd_lib PUBLIC
    AR_FPV_REPO_ROOT_DIR=""
  )
else()
  target_compile_definitions(ar_fpv_gsd_lib PUBLIC
    AR_FPV_REPO_ROOT_DIR="${CMAKE_SOURCE_DIR}"
  )
endif()

target_link_libraries(ar_fpv_gsd_lib PUBLIC
  ar_fpv_interfaces
  ar_fpv_sei_codec
  ar_fpv_camera_models
  ar_fpv_compositor
  ar_fpv_peer_tracker
  ar_fpv_visual_design
  ar_fpv_occlusion_static
  ar_fpv_presenter_drm
  ar_fpv_presenter_window
  ar_fpv_transport_sei
  ar_fpv_elrs_controller
  ar_fpv_pad_calibrator
  ar_fpv_arena_mapper_lib
  SQLite::SQLite3
  nlohmann_json::nlohmann_json
  Threads::Threads
)

if(WIN32)
  target_link_libraries(ar_fpv_gsd_lib PUBLIC ws2_32 advapi32)
endif()

add_executable(ar_fpv_gsd
  gsd_main.cpp
)
target_link_libraries(ar_fpv_gsd PRIVATE
  ar_fpv_gsd_lib
)

install(TARGETS ar_fpv_gsd RUNTIME DESTINATION bin)
