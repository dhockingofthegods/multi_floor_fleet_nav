cmake_minimum_required(VERSION 3.16)
project(amr_benchmarks)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/scenario_evaluator.py
  scripts/run_stage1_benchmark.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config results
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
