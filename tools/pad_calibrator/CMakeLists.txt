find_package(nlohmann_json QUIET)

add_library(ar_fpv_pad_calibrator
  pad_calibrator.cpp
)
target_include_directories(ar_fpv_pad_calibrator PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_pad_calibrator PUBLIC
  ar_fpv_interfaces
  ar_fpv_camera_models
)

if(TARGET nlohmann_json::nlohmann_json)
  target_link_libraries(ar_fpv_pad_calibrator PRIVATE nlohmann_json::nlohmann_json)
endif()

if(TARGET PkgConfig::APRILTAG)
  target_compile_definitions(ar_fpv_pad_calibrator PRIVATE AR_FPV_HAS_APRILTAG=1)
  target_link_libraries(ar_fpv_pad_calibrator PRIVATE PkgConfig::APRILTAG)
else()
  find_package(apriltag CONFIG QUIET)
  if(TARGET apriltag::apriltag)
    target_compile_definitions(ar_fpv_pad_calibrator PRIVATE AR_FPV_HAS_APRILTAG=1)
    target_link_libraries(ar_fpv_pad_calibrator PRIVATE apriltag::apriltag)
  elseif(TARGET apriltag)
    target_compile_definitions(ar_fpv_pad_calibrator PRIVATE AR_FPV_HAS_APRILTAG=1)
    target_link_libraries(ar_fpv_pad_calibrator PRIVATE apriltag)
  else()
    find_path(AR_FPV_APRILTAG_INC NAMES apriltag/apriltag.h)
    find_library(AR_FPV_APRILTAG_LIB NAMES apriltag)
    if(AR_FPV_APRILTAG_INC AND AR_FPV_APRILTAG_LIB)
      target_compile_definitions(ar_fpv_pad_calibrator PRIVATE AR_FPV_HAS_APRILTAG=1)
      target_include_directories(ar_fpv_pad_calibrator PRIVATE ${AR_FPV_APRILTAG_INC})
      target_link_libraries(ar_fpv_pad_calibrator PRIVATE ${AR_FPV_APRILTAG_LIB})
    else()
      message(STATUS "[ar_fpv] System apriltag not found; fetching AprilRobotics/apriltag v3.4.5...")
      enable_language(C)
      set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
      set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
      set(BUILD_PYTHON_WRAPPER OFF CACHE BOOL "" FORCE)
      set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
      FetchContent_Declare(
        apriltag_fetch
        GIT_REPOSITORY https://github.com/AprilRobotics/apriltag.git
        GIT_TAG v3.4.5
        GIT_SHALLOW TRUE
      )
      FetchContent_MakeAvailable(apriltag_fetch)
      # Mirror headers under <shim>/apriltag/*.h so #include <apriltag/apriltag.h> works in BUILD_INTERFACE
      set(AR_FPV_APRILTAG_SHIM_DIR "${CMAKE_CURRENT_BINARY_DIR}/apriltag_inc_shim")
      file(MAKE_DIRECTORY "${AR_FPV_APRILTAG_SHIM_DIR}/apriltag/common")
      file(GLOB AR_FPV_AT_ROOT_HDRS "${apriltag_fetch_SOURCE_DIR}/*.h")
      file(GLOB AR_FPV_AT_COMMON_HDRS "${apriltag_fetch_SOURCE_DIR}/common/*.h")
      file(COPY ${AR_FPV_AT_ROOT_HDRS} DESTINATION "${AR_FPV_APRILTAG_SHIM_DIR}/apriltag")
      file(COPY ${AR_FPV_AT_COMMON_HDRS} DESTINATION "${AR_FPV_APRILTAG_SHIM_DIR}/apriltag/common")
      target_compile_definitions(ar_fpv_pad_calibrator PRIVATE AR_FPV_HAS_APRILTAG=1)
      target_include_directories(ar_fpv_pad_calibrator PRIVATE "${AR_FPV_APRILTAG_SHIM_DIR}")
      target_link_libraries(ar_fpv_pad_calibrator PRIVATE apriltag)
    endif()
  endif()
endif()
