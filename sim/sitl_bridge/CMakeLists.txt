if(EXISTS "/opt/ros/jazzy/share/rclcpp/cmake")
  list(APPEND CMAKE_PREFIX_PATH "/opt/ros/jazzy")
  if(NOT DEFINED ENV{AMENT_PREFIX_PATH} OR "$ENV{AMENT_PREFIX_PATH}" STREQUAL "")
    set(ENV{AMENT_PREFIX_PATH} "/opt/ros/jazzy")
  endif()
  if(EXISTS "/opt/ros/jazzy/lib/python3.12/site-packages")
    set(ENV{PYTHONPATH} "/opt/ros/jazzy/lib/python3.12/site-packages:$ENV{PYTHONPATH}")
  endif()
endif()

find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
find_package(geometry_msgs QUIET)
find_package(std_msgs QUIET)
find_package(nlohmann_json QUIET)

if(AR_FPV_ENABLE_VULKAN AND FFMPEG_FOUND AND rclcpp_FOUND AND sensor_msgs_FOUND AND geometry_msgs_FOUND AND std_msgs_FOUND AND nlohmann_json_FOUND)
  add_executable(ar_fpv_ros2_sitl_bridge
    ros2_sitl_bridge_main.cpp
  )
  set_target_properties(ar_fpv_ros2_sitl_bridge PROPERTIES
    BUILD_RPATH "/opt/ros/jazzy/lib"
  )
  target_link_libraries(ar_fpv_ros2_sitl_bridge PRIVATE
    ar_fpv_interfaces
    ar_fpv_camera_models
    ar_fpv_pose_buffer
    ar_fpv_sei_codec
    ar_fpv_compositor
    ar_fpv_peer_tracker
    ar_fpv_occlusion_static
    ar_fpv_capture_stamper
    ar_fpv_transport_sei
    ar_fpv_presenter_window
    ar_fpv_presenter_drm
    ar_fpv_pad_calibrator
    ar_fpv_sensor_injector
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${std_msgs_TARGETS}
    nlohmann_json::nlohmann_json
    PkgConfig::FFMPEG
  )
else()
  message(STATUS "[ar_fpv] ROS 2 Jazzy or Vulkan/FFmpeg not active in CMake environment; skipping ar_fpv_ros2_sitl_bridge.")
endif()
