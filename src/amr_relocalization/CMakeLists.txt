cmake_minimum_required(VERSION 3.16)
project(amr_relocalization)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/vpr_engine.py
  scripts/baro_altitude_node.py
  scripts/floor_verification_server.py
  scripts/capture_floor_references.py
  scripts/elevator_mission_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch reference_db
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
