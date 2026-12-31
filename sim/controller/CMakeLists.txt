add_library(ar_fpv_elrs_controller
  elrs_hid_controller.cpp
)
target_include_directories(ar_fpv_elrs_controller PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_elrs_controller PUBLIC
  ar_fpv_interfaces
)
if(WIN32)
  target_link_libraries(ar_fpv_elrs_controller PRIVATE winmm)
elseif(APPLE)
  target_link_libraries(ar_fpv_elrs_controller PRIVATE "-framework IOKit" "-framework CoreFoundation")
  if(glfw3_FOUND)
    target_link_libraries(ar_fpv_elrs_controller PRIVATE glfw)
    target_compile_definitions(ar_fpv_elrs_controller PRIVATE AR_FPV_HAS_GLFW_HID=1)
  endif()
elseif(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" AND glfw3_FOUND)
  target_link_libraries(ar_fpv_elrs_controller PRIVATE glfw)
  target_compile_definitions(ar_fpv_elrs_controller PRIVATE AR_FPV_HAS_GLFW_HID=1)
endif()
