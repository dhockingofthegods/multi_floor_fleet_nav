cmake_minimum_required(VERSION 3.16)
project(amr_fleet_coordinator)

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
find_package(amr_msgs REQUIRED)

add_executable(fleet_coordinator_node src/fleet_coordinator_node.cpp)
ament_target_dependencies(fleet_coordinator_node
  rclcpp std_msgs geometry_msgs nav_msgs amr_msgs
)

install(TARGETS fleet_coordinator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/corridor_fleet_agent.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
