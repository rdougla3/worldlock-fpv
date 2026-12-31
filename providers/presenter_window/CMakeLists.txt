add_library(ar_fpv_presenter_window
  windowed_swapchain_presenter.cpp
)
target_include_directories(ar_fpv_presenter_window PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(ar_fpv_presenter_window PUBLIC
  ar_fpv_interfaces
  ar_fpv_compositor
)
if(AR_FPV_ENABLE_VULKAN)
  target_link_libraries(ar_fpv_presenter_window PUBLIC Vulkan::Vulkan)
  if(glfw3_FOUND)
    target_link_libraries(ar_fpv_presenter_window PUBLIC glfw)
    target_compile_definitions(ar_fpv_presenter_window PUBLIC AR_FPV_HAS_GLFW=1)
  endif()
endif()
if(WIN32)
  target_link_libraries(ar_fpv_presenter_window PRIVATE user32)
elseif(APPLE)
  target_link_libraries(ar_fpv_presenter_window PRIVATE "-framework CoreGraphics" "-framework CoreFoundation")
endif()
