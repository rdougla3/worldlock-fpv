add_library(ar_fpv_presenter_drm
  drm_lease_presenter.cpp
)
target_include_directories(ar_fpv_presenter_drm PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_presenter_drm PUBLIC ar_fpv_interfaces)
if(LIBDRM_FOUND)
  target_link_libraries(ar_fpv_presenter_drm PUBLIC PkgConfig::LIBDRM)
  target_compile_definitions(ar_fpv_presenter_drm PUBLIC AR_FPV_HAS_LIBDRM=1)
endif()
