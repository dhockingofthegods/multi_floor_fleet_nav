cmake_minimum_required(VERSION 3.16)
project(amr_safety_blackbox)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(amr_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)

add_executable(fault_injector_node src/fault_injector_node.cpp)
ament_target_dependencies(fault_injector_node
  rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs amr_msgs
)

add_executable(mcap_blackbox_node src/mcap_blackbox_node.cpp)
ament_target_dependencies(mcap_blackbox_node
  rclcpp std_msgs amr_msgs rosbag2_cpp rosbag2_storage
)

add_executable(safety_guardian_node src/safety_guardian_node.cpp)
ament_target_dependencies(safety_guardian_node
  rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs amr_msgs
)

install(TARGETS
  fault_injector_node
  mcap_blackbox_node
  safety_guardian_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
