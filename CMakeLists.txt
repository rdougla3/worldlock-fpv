cmake_minimum_required(VERSION 3.24)
project(ar_fpv VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(AR_FPV_BUILD_TESTS "Build Milestone unit tests" ON)
option(AR_FPV_ENABLE_VULKAN "Enable Vulkan compositor and display presenters" ON)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  option(AR_FPV_ENABLE_DRM "Enable Linux DRM/KMS direct lease presenter" ON)
else()
  option(AR_FPV_ENABLE_DRM "Enable Linux DRM/KMS direct lease presenter" OFF)
endif()
option(AR_FPV_BUILD_GROUNDSTATION "Build Groundstation daemon" ON)
option(AR_FPV_GSS_RELEASE_ONLY "Build only end-user Groundstation daemon, core libs, and GSS tests (skip SITL harnesses)" OFF)
option(AR_FPV_PORTABLE_RELEASE "Omit build-host filesystem paths for relocatable release binaries" OFF)

if(MSVC)
  add_compile_options(/W4 /permissive- /Zc:__cplusplus /EHsc /utf-8)
  add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES)
else()
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(AR_FPV_PORTABLE_RELEASE)
    add_compile_options(
      "-ffile-prefix-map=${CMAKE_BINARY_DIR}=."
      "-ffile-prefix-map=${CMAKE_SOURCE_DIR}=."
    )
  endif()
endif()

include(FetchContent)

# 1. Eigen3 (Supports both Eigen 3.4.x on Ubuntu 24.04 and Eigen 5.x on vcpkg / Homebrew)
find_package(Eigen3 REQUIRED NO_MODULE)

# 2. Sophus (Header-only Lie group SE(3)/SO(3); uses system package if installed, else FetchContent
#    with SOURCE_SUBDIR skip so Sophus's legacy CMakeLists doesn't reject Eigen 5.x)
find_package(Sophus QUIET)
if(NOT Sophus_FOUND)
  message(STATUS "[ar_fpv] System Sophus not found; fetching header-only strasdat/Sophus 1.24.6...")
  FetchContent_Declare(
    sophus
    GIT_REPOSITORY https://github.com/strasdat/Sophus.git
    GIT_TAG 1.24.6
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR "__header_only_skip_cmake__"
  )
  FetchContent_MakeAvailable(sophus)
  if(NOT TARGET Sophus::Sophus)
    add_library(Sophus::Sophus INTERFACE IMPORTED)
    target_include_directories(Sophus::Sophus INTERFACE ${sophus_SOURCE_DIR})
    target_compile_definitions(Sophus::Sophus INTERFACE SOPHUS_USE_BASIC_LOGGING=1)
    target_link_libraries(Sophus::Sophus INTERFACE Eigen3::Eigen)
  endif()
endif()

# 3. Vulkan & GLSL -> SPIR-V compiler (glslc or Ubuntu 24.04 glslangValidator)
if(AR_FPV_ENABLE_VULKAN)
  find_package(Vulkan REQUIRED)
  find_program(AR_FPV_GLSLC NAMES glslc)
  find_program(AR_FPV_GLSLANG NAMES glslangValidator)
  if(NOT AR_FPV_GLSLC AND NOT AR_FPV_GLSLANG)
    message(WARNING "[ar_fpv] Neither glslc nor glslangValidator found; install glslang-tools to compile SPIR-V shaders.")
  endif()
  find_package(glfw3 QUIET)
endif()

# 4. Linux libdrm (for DrmLeasePresenter) & FFmpeg libavcodec/libavutil (for NVENC + Vulkan Video)
find_package(PkgConfig QUIET)
if(AR_FPV_ENABLE_DRM AND PkgConfig_FOUND)
  pkg_check_modules(LIBDRM QUIET IMPORTED_TARGET libdrm)
endif()
if(PkgConfig_FOUND)
  pkg_check_modules(FFMPEG QUIET IMPORTED_TARGET libavcodec libavutil)
  pkg_check_modules(APRILTAG QUIET IMPORTED_TARGET apriltag)
  pkg_check_modules(TINYGLTF QUIET IMPORTED_TARGET tinygltf)
endif()

# Public interface headers target
add_library(ar_fpv_interfaces INTERFACE)
target_include_directories(ar_fpv_interfaces INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ar_fpv_interfaces INTERFACE Eigen3::Eigen Sophus::Sophus)

# Core libraries (Milestone 1)
add_subdirectory(core/sei_codec)
add_subdirectory(core/camera_models)
add_subdirectory(core/pose_buffer)
add_subdirectory(core/compositor)
add_subdirectory(core/peer_tracker)
add_subdirectory(core/visual_design)

# Pluggable providers
add_subdirectory(providers/occlusion_static)
add_subdirectory(providers/occlusion_depth)
add_subdirectory(providers/presenter_window)
add_subdirectory(providers/presenter_drm)
add_subdirectory(providers/transport_sei)

# Air-unit capture/stamper, SITL replay/loopback harnesses & pre-arm pad calibration tools
add_subdirectory(sim/controller)
add_subdirectory(sim/grader)
add_subdirectory(tools/pad_calibrator)
add_subdirectory(tools/perf_analyzer)
add_subdirectory(tools/arena_mapper)
add_subdirectory(tools/visual_showcase)

if(NOT AR_FPV_GSS_RELEASE_ONLY)
  add_subdirectory(air/capture_stamper)
  add_subdirectory(sim/injector)
  add_subdirectory(sim/benchmark)
  add_subdirectory(sim/sitl_bridge)
  add_subdirectory(sim/replay_runner)
  add_subdirectory(sim/loopback_profiler)
endif()

if(AR_FPV_BUILD_GROUNDSTATION)
  add_subdirectory(groundstation/daemon)
endif()

if(AR_FPV_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
