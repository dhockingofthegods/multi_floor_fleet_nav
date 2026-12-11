cmake_minimum_required(VERSION 3.16)
project(amr_hunav_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hunav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_executable(hunav_gz_bridge_node src/hunav_gz_bridge_node.cpp)
ament_target_dependencies(hunav_gz_bridge_node
  rclcpp
  ament_index_cpp
  hunav_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  std_msgs
  tf2
)
target_link_libraries(hunav_gz_bridge_node
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
  yaml-cpp::yaml-cpp
)

install(TARGETS hunav_gz_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
