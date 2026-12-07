cmake_minimum_required(VERSION 3.8)
project(amr_sim_world)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds config launch rmf_maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/generate_hospital_world.py
  scripts/elevator_controller_node.py
  scripts/customize_rmf_hotel.py
  scripts/setup_rmf_hotel.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
