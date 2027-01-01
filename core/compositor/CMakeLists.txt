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
    shaders/ray_lut_ar_extract.frag
    shaders/bloom_downsample.frag
    shaders/bloom_upsample.frag
    shaders/fullscreen_ray_lut.frag
    shaders/screen_space_hud.vert
    shaders/screen_space_hud.frag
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
    set(AR_FPV_EMBEDDED_COMP_HPP "${CMAKE_CURRENT_BINARY_DIR}/embedded_compositor_shaders.hpp")
    set(AR_FPV_COMP_SPECS
      "mv_vert=multiview_depth_ar.vert.spv=${CMAKE_CURRENT_BINARY_DIR}/multiview_depth_ar.vert.spv"
      "mv_frag=multiview_depth_ar.frag.spv=${CMAKE_CURRENT_BINARY_DIR}/multiview_depth_ar.frag.spv"
      "lut_vert=fullscreen_ray_lut.vert.spv=${CMAKE_CURRENT_BINARY_DIR}/fullscreen_ray_lut.vert.spv"
      "ar_extract_frag=ray_lut_ar_extract.frag.spv=${CMAKE_CURRENT_BINARY_DIR}/ray_lut_ar_extract.frag.spv"
      "bloom_down_frag=bloom_downsample.frag.spv=${CMAKE_CURRENT_BINARY_DIR}/bloom_downsample.frag.spv"
      "bloom_up_frag=bloom_upsample.frag.spv=${CMAKE_CURRENT_BINARY_DIR}/bloom_upsample.frag.spv"
      "lut_frag=fullscreen_ray_lut.frag.spv=${CMAKE_CURRENT_BINARY_DIR}/fullscreen_ray_lut.frag.spv"
      "hud_vert=screen_space_hud.vert.spv=${CMAKE_CURRENT_BINARY_DIR}/screen_space_hud.vert.spv"
      "hud_frag=screen_space_hud.frag.spv=${CMAKE_CURRENT_BINARY_DIR}/screen_space_hud.frag.spv"
    )
    string(JOIN "," AR_FPV_COMP_SPECS_CSV ${AR_FPV_COMP_SPECS})
    add_custom_command(
      OUTPUT ${AR_FPV_EMBEDDED_COMP_HPP}
      COMMAND ${CMAKE_COMMAND}
        -DOUTPUT_HEADER=${AR_FPV_EMBEDDED_COMP_HPP}
        -DFUNC_NAME=lookup_compositor_shader_spv
        -DSPIRV_SPECS=${AR_FPV_COMP_SPECS_CSV}
        -P ${CMAKE_SOURCE_DIR}/cmake/embed_spirv_header.cmake
      DEPENDS ${AR_FPV_SPV_OUTPUTS} ${CMAKE_SOURCE_DIR}/cmake/embed_spirv_header.cmake
      COMMENT "Embedding compositor SPIR-V shaders into C++20 header"
    )
    add_custom_target(ar_fpv_shaders ALL DEPENDS ${AR_FPV_SPV_OUTPUTS} ${AR_FPV_EMBEDDED_COMP_HPP})
    add_dependencies(ar_fpv_compositor ar_fpv_shaders)
    target_include_directories(ar_fpv_compositor PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    target_compile_definitions(ar_fpv_compositor PRIVATE AR_FPV_HAS_EMBEDDED_COMP_SPV=1)
    if(AR_FPV_PORTABLE_RELEASE)
      target_compile_definitions(ar_fpv_compositor PUBLIC AR_FPV_SHADER_SPV_DIR="")
    else()
      target_compile_definitions(ar_fpv_compositor PUBLIC
        AR_FPV_SHADER_SPV_DIR="${CMAKE_CURRENT_BINARY_DIR}"
      )
    endif()
  else()
    target_compile_definitions(ar_fpv_compositor PUBLIC AR_FPV_SHADER_SPV_DIR="")
  endif()
endif()
