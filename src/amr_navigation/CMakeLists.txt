cmake_minimum_required(VERSION 3.16)
project(amr_navigation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_util REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(amr_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(xsimd REQUIRED)
find_package(xtensor REQUIRED)

include_directories(include)

add_library(glass_hazard_layer SHARED src/glass_hazard_layer.cpp)
ament_target_dependencies(glass_hazard_layer
  rclcpp
  rclcpp_lifecycle
  pluginlib
  nav2_costmap_2d
  sensor_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
)

add_library(degeneracy_speed_critic SHARED src/degeneracy_speed_critic.cpp)
ament_target_dependencies(degeneracy_speed_critic
  rclcpp
  rclcpp_lifecycle
  pluginlib
  nav2_core
  nav2_costmap_2d
  nav2_mppi_controller
  amr_msgs
)

add_library(jerk_smooth_critic SHARED src/jerk_smooth_critic.cpp)
ament_target_dependencies(jerk_smooth_critic
  rclcpp
  rclcpp_lifecycle
  pluginlib
  nav2_core
  nav2_costmap_2d
  nav2_mppi_controller
)

add_executable(dynamic_obstacle_tracker_node src/dynamic_obstacle_tracker_node.cpp)
ament_target_dependencies(dynamic_obstacle_tracker_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
)

target_link_libraries(degeneracy_speed_critic xtensor xtensor::use_xsimd)
target_link_libraries(jerk_smooth_critic xtensor xtensor::use_xsimd)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  target_compile_options(degeneracy_speed_critic PRIVATE -O3 -mavx2)
  target_compile_options(jerk_smooth_critic PRIVATE -O3 -mavx2)
endif()

pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller mppi_critics.xml)

install(TARGETS
  glass_hazard_layer
  degeneracy_speed_critic
  jerk_smooth_critic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  dynamic_obstacle_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(glass_hazard_layer degeneracy_speed_critic jerk_smooth_critic)
ament_package()
