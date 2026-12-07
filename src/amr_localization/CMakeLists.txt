cmake_minimum_required(VERSION 3.16)
project(amr_localization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(amr_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(glass_fusion_filter_node src/glass_fusion_filter_node.cpp)
ament_target_dependencies(glass_fusion_filter_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(degeneracy_monitor_node src/degeneracy_monitor_node.cpp)
ament_target_dependencies(degeneracy_monitor_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  amr_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS
  glass_fusion_filter_node
  degeneracy_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/generate_static_maps.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
