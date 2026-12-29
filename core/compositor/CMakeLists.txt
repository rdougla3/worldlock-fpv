find_package(nlohmann_json REQUIRED)

add_library(ar_fpv_compositor
  ar_compositor_engine.cpp
  virtual_entity_geometry.cpp
  $<$<BOOL:${AR_FPV_ENABLE_VULKAN}>:vulkan_multiview_pipeline.cpp>
)
target_include_directories(ar_fpv_compositor PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_compositor PUBLIC
  ar_fpv_interfaces
  ar_fpv_camera_models
  nlohmann_json::nlohmann_json
)

if(AR_FPV_ENABLE_VULKAN)
  target_link_libraries(ar_fpv_compositor PUBLIC Vulkan::Vulkan)
  target_compile_definitions(ar_fpv_compositor PUBLIC AR_FPV_HAS_VULKAN=1)

  # Compile GLSL 450 + GL_EXT_multiview shaders to SPIR-V using glslc or Ubuntu 24.04 glslangValidator
  set(AR_FPV_SHADERS
    shaders/multiview_depth_ar.vert
    shaders/multiview_depth_ar.frag
    shaders/fullscreen_ray_lut.vert
    shaders/fullscreen_ray_lut.frag
  )
  set(AR_FPV_SPV_OUTPUTS "")
  foreach(SHADER_REL ${AR_FPV_SHADERS})
    get_filename_component(SHADER_NAME ${SHADER_REL} NAME)
    set(SHADER_SRC "${CMAKE_CURRENT_SOURCE_DIR}/${SHADER_REL}")
    set(SHADER_SPV "${CMAKE_CURRENT_BINARY_DIR}/${SHADER_NAME}.spv")
    if(AR_FPV_GLSLC)
      add_custom_command(
        OUTPUT ${SHADER_SPV}
        COMMAND ${AR_FPV_GLSLC} --target-env=vulkan1.2 -O ${SHADER_SRC} -o ${SHADER_SPV}
        DEPENDS ${SHADER_SRC}
        COMMENT "Compiling SPIR-V (glslc): ${SHADER_NAME}"
      )
    elseif(AR_FPV_GLSLANG)
      add_custom_command(
        OUTPUT ${SHADER_SPV}
        COMMAND ${AR_FPV_GLSLANG} --target-env vulkan1.2 -V ${SHADER_SRC} -o ${SHADER_SPV}
        DEPENDS ${SHADER_SRC}
        COMMENT "Compiling SPIR-V (glslangValidator): ${SHADER_NAME}"
      )
    endif()
    if(AR_FPV_GLSLC OR AR_FPV_GLSLANG)
      list(APPEND AR_FPV_SPV_OUTPUTS ${SHADER_SPV})
    endif()
  endforeach()

  if(AR_FPV_SPV_OUTPUTS)
    add_custom_target(ar_fpv_shaders ALL DEPENDS ${AR_FPV_SPV_OUTPUTS})
    add_dependencies(ar_fpv_compositor ar_fpv_shaders)
    target_compile_definitions(ar_fpv_compositor PUBLIC
      AR_FPV_SHADER_SPV_DIR="${CMAKE_CURRENT_BINARY_DIR}"
    )
  endif()
endif()
