find_package(nlohmann_json REQUIRED)

add_library(ar_fpv_peer_tracker
  roi_projector_and_occlusion_gate.cpp
  chrominance_beacon_tracker.cpp
  ego_motion_contrast_tracker.cpp
  micro_heatmap_cnn_tracker.cpp
  peer_bias_kalman_filter.cpp
  peer_trail_geometry_builder.cpp
  peer_swarm_overlay_manager.cpp
  $<$<BOOL:${AR_FPV_ENABLE_VULKAN}>:vulkan_roi_compute_dispatcher.cpp>
)
target_include_directories(ar_fpv_peer_tracker PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../compositor
)
if(NOT MSVC)
  target_compile_options(ar_fpv_peer_tracker PRIVATE -Wno-missing-field-initializers)
endif()
target_link_libraries(ar_fpv_peer_tracker PUBLIC
  ar_fpv_interfaces
  ar_fpv_camera_models
  ar_fpv_pose_buffer
  ar_fpv_compositor
  nlohmann_json::nlohmann_json
)

if(AR_FPV_ENABLE_VULKAN)
  target_link_libraries(ar_fpv_peer_tracker PUBLIC Vulkan::Vulkan)
  target_compile_definitions(ar_fpv_peer_tracker PUBLIC AR_FPV_HAS_VULKAN=1)

  set(AR_FPV_PEER_SHADERS
    shaders/roi_chrominance_beacon.comp
    shaders/roi_ego_motion_contrast.comp
    shaders/roi_micro_heatmap_cnn.comp
  )
  set(AR_FPV_PEER_SPV_OUTPUTS "")
  foreach(SHADER_REL ${AR_FPV_PEER_SHADERS})
    get_filename_component(SHADER_NAME ${SHADER_REL} NAME)
    set(SHADER_SRC "${CMAKE_CURRENT_SOURCE_DIR}/${SHADER_REL}")
    set(SHADER_SPV "${CMAKE_CURRENT_BINARY_DIR}/${SHADER_NAME}.spv")
    if(AR_FPV_GLSLC)
      add_custom_command(
        OUTPUT ${SHADER_SPV}
        COMMAND ${AR_FPV_GLSLC} --target-env=vulkan1.2 -O ${SHADER_SRC} -o ${SHADER_SPV}
        DEPENDS ${SHADER_SRC}
        COMMENT "Compiling ROI Compute SPIR-V (glslc): ${SHADER_NAME}"
      )
    elseif(AR_FPV_GLSLANG)
      add_custom_command(
        OUTPUT ${SHADER_SPV}
        COMMAND ${AR_FPV_GLSLANG} --target-env vulkan1.2 -V ${SHADER_SRC} -o ${SHADER_SPV}
        DEPENDS ${SHADER_SRC}
        COMMENT "Compiling ROI Compute SPIR-V (glslangValidator): ${SHADER_NAME}"
      )
    endif()
    if(AR_FPV_GLSLC OR AR_FPV_GLSLANG)
      list(APPEND AR_FPV_PEER_SPV_OUTPUTS ${SHADER_SPV})
    endif()
  endforeach()

  if(AR_FPV_PEER_SPV_OUTPUTS)
    set(AR_FPV_EMBEDDED_PEER_HPP "${CMAKE_CURRENT_BINARY_DIR}/embedded_peer_roi_shaders.hpp")
    set(AR_FPV_PEER_SPECS
      "roi_beacon=roi_chrominance_beacon.comp.spv=${CMAKE_CURRENT_BINARY_DIR}/roi_chrominance_beacon.comp.spv"
      "roi_motion=roi_ego_motion_contrast.comp.spv=${CMAKE_CURRENT_BINARY_DIR}/roi_ego_motion_contrast.comp.spv"
      "roi_cnn=roi_micro_heatmap_cnn.comp.spv=${CMAKE_CURRENT_BINARY_DIR}/roi_micro_heatmap_cnn.comp.spv"
    )
    string(JOIN "," AR_FPV_PEER_SPECS_CSV ${AR_FPV_PEER_SPECS})
    add_custom_command(
      OUTPUT ${AR_FPV_EMBEDDED_PEER_HPP}
      COMMAND ${CMAKE_COMMAND}
        -DOUTPUT_HEADER=${AR_FPV_EMBEDDED_PEER_HPP}
        -DFUNC_NAME=lookup_peer_roi_shader_spv
        -DSPIRV_SPECS=${AR_FPV_PEER_SPECS_CSV}
        -P ${CMAKE_SOURCE_DIR}/cmake/embed_spirv_header.cmake
      DEPENDS ${AR_FPV_PEER_SPV_OUTPUTS} ${CMAKE_SOURCE_DIR}/cmake/embed_spirv_header.cmake
      COMMENT "Embedding peer ROI compute SPIR-V shaders into C++20 header"
    )
    add_custom_target(ar_fpv_peer_shaders ALL DEPENDS ${AR_FPV_PEER_SPV_OUTPUTS} ${AR_FPV_EMBEDDED_PEER_HPP})
    add_dependencies(ar_fpv_peer_tracker ar_fpv_peer_shaders)
    target_include_directories(ar_fpv_peer_tracker PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    target_compile_definitions(ar_fpv_peer_tracker PRIVATE AR_FPV_HAS_EMBEDDED_PEER_SPV=1)
    if(AR_FPV_PORTABLE_RELEASE)
      target_compile_definitions(ar_fpv_peer_tracker PUBLIC AR_FPV_PEER_SHADER_SPV_DIR="")
    else()
      target_compile_definitions(ar_fpv_peer_tracker PUBLIC
        AR_FPV_PEER_SHADER_SPV_DIR="${CMAKE_CURRENT_BINARY_DIR}"
      )
    endif()
  else()
    target_compile_definitions(ar_fpv_peer_tracker PUBLIC AR_FPV_PEER_SHADER_SPV_DIR="")
  endif()
endif()
