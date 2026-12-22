cmake_minimum_required(VERSION 3.16)
project(amr_fms_qt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(amr_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)

include_directories(include)

add_executable(fms_qt_app
  src/main.cpp
  src/ros_bridge.cpp
  src/map_canvas.cpp
  src/main_window.cpp
  include/amr_fms_qt/ros_bridge.hpp
  include/amr_fms_qt/map_canvas.hpp
  include/amr_fms_qt/main_window.hpp
)

ament_target_dependencies(fms_qt_app
  ament_index_cpp
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  amr_msgs
)

target_link_libraries(fms_qt_app
  Qt5::Widgets
  Qt5::Gui
  Qt5::Core
  yaml-cpp
)

install(TARGETS fms_qt_app
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
