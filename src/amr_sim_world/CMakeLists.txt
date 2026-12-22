cmake_minimum_required(VERSION 3.8)
project(amr_sim_world)

find_package(ament_cmake REQUIRED)

find_package(gz-sim8 QUIET)
find_package(gz-plugin2 QUIET)
find_package(rmf_building_sim_gz_plugins QUIET)

if(gz-sim8_FOUND AND gz-plugin2_FOUND AND rmf_building_sim_gz_plugins_FOUND)
  add_library(amr_lift_cmd_sanitizer SHARED
    src/lift_cmd_sanitizer_plugin.cpp
  )
  target_compile_features(amr_lift_cmd_sanitizer PUBLIC cxx_std_17)
  target_include_directories(amr_lift_cmd_sanitizer PRIVATE
    ${rmf_building_sim_gz_plugins_INCLUDE_DIRS}
  )
  target_link_libraries(amr_lift_cmd_sanitizer
    gz-sim8::gz-sim8
    gz-plugin2::register
  )
  install(TARGETS amr_lift_cmd_sanitizer
    LIBRARY DESTINATION lib
  )
else()
  message(STATUS "amr_sim_world: Gazebo/RMF plugin headers not found; skipping amr_lift_cmd_sanitizer plugin build")
endif()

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
