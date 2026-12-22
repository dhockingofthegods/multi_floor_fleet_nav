cmake_minimum_required(VERSION 3.16)
project(amr_fleet_coordinator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(amr_msgs REQUIRED)
find_package(rmf_lift_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(include)

add_executable(fleet_coordinator_node src/fleet_coordinator_node.cpp)
ament_target_dependencies(fleet_coordinator_node
  rclcpp std_msgs geometry_msgs nav_msgs amr_msgs
)

add_executable(fleet_dispatcher_node src/fleet_dispatcher_node.cpp)
ament_target_dependencies(fleet_dispatcher_node
  ament_index_cpp rclcpp std_msgs geometry_msgs nav_msgs amr_msgs rmf_lift_msgs
)
target_link_libraries(fleet_dispatcher_node yaml-cpp)

install(TARGETS
  fleet_coordinator_node
  fleet_dispatcher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/corridor_fleet_agent.py
  scripts/fms_robot_agent.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
