cmake_minimum_required(VERSION 3.8)
project(amr_sim_world)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/generate_hospital_world.py
  scripts/elevator_controller_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
