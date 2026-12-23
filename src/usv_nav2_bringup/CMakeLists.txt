cmake_minimum_required(VERSION 3.22)
project(usv_nav2_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch behavior_trees missions
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(vehicle_params test/test_vehicle_params.py)
  ament_add_pytest_test(lidar_integration test/test_lidar_integration.py)
  ament_add_pytest_test(rosbag_recording test/test_rosbag_recording.py)
  ament_add_pytest_test(ntrip_integration test/test_ntrip_integration.py)
  ament_add_pytest_test(field_trial_scripts test/test_field_trial_scripts.py)
  ament_add_pytest_test(lake_trial_missions test/test_lake_trial_missions.py)
  ament_add_pytest_test(bringup_optional_stacks test/test_bringup_optional_stacks.py)
  ament_add_pytest_test(param_builder test/test_param_builder.py)
endif()

ament_package()
