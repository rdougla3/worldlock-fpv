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
    endif()
  endif()
endif()
