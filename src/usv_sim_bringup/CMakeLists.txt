cmake_minimum_required(VERSION 3.22)
project(usv_sim_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models launch config
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
)

install(PROGRAMS scripts/run_m1_baseline.py scripts/run_m2_validation.py
  scripts/run_m3_sitl_safety.py scripts/sim_mppi_thrust.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
