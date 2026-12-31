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
else()
  find_path(AR_FPV_TINYGLTF_INCLUDE_DIR NAMES tiny_gltf.h)
  if(AR_FPV_TINYGLTF_INCLUDE_DIR)
    message(STATUS "[ar_fpv] Found header/vcpkg tiny_gltf.h at ${AR_FPV_TINYGLTF_INCLUDE_DIR}")
    target_include_directories(ar_fpv_occlusion_static PRIVATE ${AR_FPV_TINYGLTF_INCLUDE_DIR})
    target_compile_definitions(ar_fpv_occlusion_static PRIVATE
      AR_FPV_HAS_TINYGLTF=1
      AR_FPV_TINYGLTF_HEADER_ONLY_IMPL=1
    )
  else()
    message(STATUS "[ar_fpv] Fetching header-only syoyo/tinygltf v2.9.3 for .glb mesh loading...")
    set(TINYGLTF_BUILD_LOADER_EXAMPLE OFF CACHE BOOL "" FORCE)
    set(TINYGLTF_HEADER_ONLY ON CACHE BOOL "" FORCE)
    set(TINYGLTF_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
      tinygltf_fetch
      GIT_REPOSITORY https://github.com/syoyo/tinygltf.git
      GIT_TAG v2.9.3
      GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(tinygltf_fetch)
    target_include_directories(ar_fpv_occlusion_static PRIVATE ${tinygltf_fetch_SOURCE_DIR})
    target_compile_definitions(ar_fpv_occlusion_static PRIVATE
      AR_FPV_HAS_TINYGLTF=1
      AR_FPV_TINYGLTF_HEADER_ONLY_IMPL=1
    )
  endif()
endif()
