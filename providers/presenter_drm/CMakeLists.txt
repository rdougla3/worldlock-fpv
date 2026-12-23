add_library(ar_fpv_presenter_drm
  drm_lease_presenter.cpp
)
target_include_directories(ar_fpv_presenter_drm PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_presenter_drm PUBLIC
  ar_fpv_interfaces
  ar_fpv_compositor
)
if(LIBDRM_FOUND)
  target_link_libraries(ar_fpv_presenter_drm PUBLIC PkgConfig::LIBDRM)
  target_compile_definitions(ar_fpv_presenter_drm PUBLIC AR_FPV_HAS_LIBDRM=1)
endif()
if(AR_FPV_ENABLE_VULKAN)
  target_link_libraries(ar_fpv_presenter_drm PUBLIC Vulkan::Vulkan)
  target_compile_definitions(ar_fpv_presenter_drm PUBLIC AR_FPV_HAS_VULKAN=1)
  find_package(X11 QUIET)
  if(X11_FOUND AND X11_Xrandr_FOUND)
    target_include_directories(ar_fpv_presenter_drm PRIVATE ${X11_INCLUDE_DIR} ${X11_Xrandr_INCLUDE_PATH})
    target_link_libraries(ar_fpv_presenter_drm PRIVATE ${X11_LIBRARIES} ${X11_Xrandr_LIB})
    target_compile_definitions(ar_fpv_presenter_drm PRIVATE AR_FPV_HAS_X11_XRANDR=1)
  endif()
endif()
