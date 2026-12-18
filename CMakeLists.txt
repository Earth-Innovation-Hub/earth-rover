cmake_minimum_required(VERSION 3.8)
project(deepgis_vehicles)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mavros REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(event_camera_codecs REQUIRED)
find_package(event_camera_msgs REQUIRED)

# Include directories
include_directories(include)

# MAVROS2 Vehicle Interface Node
add_executable(vehicle_interface_node src/vehicle_interface_node.cpp)
ament_target_dependencies(vehicle_interface_node
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  std_msgs
  mavros
  mavros_msgs
  tf2
  tf2_ros
)

# Event camera: bins event packets into 30 Hz frames for the VCS
add_executable(event_frame_node src/event_frame_node.cpp)
ament_target_dependencies(event_frame_node
  rclcpp
  sensor_msgs
  std_msgs
  event_camera_codecs
  event_camera_msgs
)
# The decoder is inlined per event; keep it optimized whatever the build type.
target_compile_options(event_frame_node PRIVATE -O2)

# Install targets
install(TARGETS vehicle_interface_node event_frame_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

# Install scripts
install(PROGRAMS 
  scripts/test_gps_publisher.py
  scripts/deepgis_telemetry_publisher.py
  scripts/deepgis_pose_publisher.py
  scripts/deepgis_keyframe_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)
# Imported by deepgis_keyframe_publisher.py, so it sits beside it
install(FILES
  scripts/spectral_product.py
  DESTINATION lib/${PROJECT_NAME}
)

# SDR / ADS-B / landmark VIO moved to package radio_vio (packages/radio_vio).

# Install header files (only if include/ directory exists)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include")
  install(DIRECTORY include/
    DESTINATION include
  )
endif()

# Export dependencies
ament_export_dependencies(
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  std_msgs
  mavros
  mavros_msgs
  tf2
  tf2_ros
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

