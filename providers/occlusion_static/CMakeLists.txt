add_library(ar_fpv_occlusion_static
  static_mesh_occlusion_provider.cpp
)
target_include_directories(ar_fpv_occlusion_static PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_occlusion_static PUBLIC ar_fpv_interfaces)

if(TARGET PkgConfig::TINYGLTF)
  target_compile_definitions(ar_fpv_occlusion_static PRIVATE AR_FPV_HAS_TINYGLTF=1)
  target_link_libraries(ar_fpv_occlusion_static PRIVATE PkgConfig::TINYGLTF)
endif()
