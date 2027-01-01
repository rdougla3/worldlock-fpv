find_package(nlohmann_json REQUIRED)

add_library(ar_fpv_visual_design
  design_tokens.cpp
  mesh_primitives.cpp
  peer_visual_effects.cpp
  race_visual_effects.cpp
  battle_visual_effects.cpp
  pickup_and_spatial_effects.cpp
  scene_entity_visual_adapter.cpp
  asset_catalog.cpp
)

target_include_directories(ar_fpv_visual_design PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(ar_fpv_visual_design PUBLIC
  ar_fpv_interfaces
  ar_fpv_camera_models
  ar_fpv_compositor
  ar_fpv_peer_tracker
  nlohmann_json::nlohmann_json
)
